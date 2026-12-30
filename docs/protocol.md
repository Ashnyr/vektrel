# <img src="./assets/icons/arrow-left-right.svg" width="24" height="24" style="vertical-align: middle;"> Protocol

Vektrel's host and firmware talk over a plain UART link using a custom
binary protocol. This document covers the wire format, the message
types that travel over it, the connection lifecycle, and a short account of
real problems this protocol has run into and how they were addressed.

Flow control, the credit-based system that controls how many commands the
host is allowed to have in progress, is covered separately in
[`architecture.md`](./architecture.md), since it's as much a property of
how host and firmware coordinate as it is of the wire format itself.

## Why a custom protocol at all

There's no strong technical reason for a custom binary protocol
instead of something existing, and reusing an established one would
probably have been the more pragmatic choice. It was built this way
because the point of the exercise was learning: framing, resync, and
serialization boundaries are the kind of thing that's easy to wave away
when using someone else's protocol, and much harder to get subtly wrong
without noticing when you're the one writing them.

## Framing

Every message, in either direction, is wrapped in the same frame: 

```text
0xAA 0x55 | length (u16, big-endian) | payload
```

- `0xAA 0x55`: A fixed two-byte sync marker. Its only job is giving the
  receiver something recognizable to scan for when it has no idea where a
  frame boundary is (after a dropped byte, a truncated frame, or just
  after opening the port).
- `length`: The payload size in bytes, big-endian, read right after the
  sync bytes.
- `payload`: The serialized message body (see below).

Payloads are serialized with [Emblize](https://github.com/Ashnyr/Emblize),
a general-purpose binary serialization crate for embedded systems. It
wasn't written specifically for this project, though Vektrel is its main
user today, and it was built alongside this protocol for the same reason
the framing is custom. And it's not a claim that it's better than existing options
(`postcard`, `bincode`, etc. would have worked fine here too).

### Serializing directly into the frame

Earlier versions of the firmware serialized a message into its own
scratch buffer first, then copied it into the frame buffer before
transmitting. The fix was adding `serialize_into` to `emblize`, which
writes a message straight into a caller-provided `&mut [u8]`, removing
that intermediate copy entirely:

```rust
let mut frame = [0u8; MAX_PAYLOAD_SIZE + FRAME_HEADER_SIZE];

let len = match serialize_into(&msg, &mut frame[FRAME_HEADER_SIZE..]) {
    Ok(bytes) => bytes,
    Err(_) => { /* ... */ continue; }
};

let len_bytes = (len as u16).to_be_bytes();
frame[0] = 0xAA;
frame[1] = 0x55;
frame[2] = len_bytes[0];
frame[3] = len_bytes[1];

// Only the bytes actually used are sent, not the whole frame buffer.
let _ = tx.write_all(&frame[..4 + len]).await;
```

The frame header is written directly around the serialized payload, and
only `4 + len` bytes are ever put on the wire.

## Resynchronization

Serial links occasionally lose bytes, deliver a truncated frame, or start
mid-frame right after the connection opens. `FrameParser::poll_frame`
(in `emblize`, not part of this repository) is built around the
assumption that this will happen and recovers from it on every call,
rather than treating it as an exceptional case:

```rust
pub fn poll_frame(&mut self, out: &mut [u8]) -> Option<usize> {
    let sync_len = self.sync.len();
    if self.len() < sync_len {
        return None;
    }

    let position = match self.find_sync() {
        Some(p) => p,
        None => {
            let safe_discard = match self.find_first_sync_byte() {
                Some(0) => 1,
                Some(p) => p,
                None => self.len(),
            };
            self.discard(safe_discard);
            return None;
        }
    };
    // ...
}
```

Reading this top to bottom as a state machine:

1. **Not enough bytes buffered to even contain the sync marker.** Nothing
   to do, wait for more data.
2. **The full sync marker isn't found anywhere in the buffer.** Rather
   than throwing everything away, `find_first_sync_byte` looks for just
   the marker's *first* byte (`0xAA`) on its own. If it's sitting at the
   very front (`Some(0)`), the two-byte match must have failed on the
   second byte, so that lone `0xAA` is a false start, and exactly one
   byte is discarded before the search resumes from the next one. If
   it's found further in (`Some(p)`), everything before it is definitely
   junk and gets dropped, but the possible sync byte itself is kept in
   case its partner byte hasn't arrived yet. If it's not found at all,
   the entire buffer is junk and gets discarded outright.
3. **A full sync marker is found at `position`.** If there aren't yet
   enough bytes buffered for the length field, junk before `position` is
   dropped and the parser waits for more bytes; the sync marker itself
   is preserved.
4. **The declared `frame_length` is larger than the caller's `out`
   buffer.** This frame can't possibly be delivered as-is. Rather than
   discarding the whole thing (which assumes the sync match was
   correct), only one byte past `position` is discarded, treating the
   matched sync as a possible false positive and letting the next call
   re-scan from there.
5. **The payload hasn't fully arrived yet.** Junk before `position` is
   dropped, the still-incomplete frame is kept, and the parser waits.
6. **Everything needed is present.** The header is discarded, the
   payload is copied into `out` (handling the case where it wraps around
   the underlying ring buffer), and the frame is returned.

The result is that no single malformed or truncated frame can wedge the
parser. Worst case, it discards one byte and tries again on the next
call. Nothing here requires the sender and receiver to agree on a
recovery procedure; the parser always converges back to the next valid
frame on its own.

## Message types

Two independent channels exist on the firmware side, carrying different
kinds of outbound message:

- **`PROTOCOL_CH`**: Everything the host's correctness depends on: acks,
  responses to commands, and events (`SegmentCompleted`, `PlannerEmpty`,
  limit-switch triggers, etc.).
- **`LOG_CH`**: Free-text log lines. Lower priority, larger payloads, and
  safe to lose; see `link::try_send` and `can_send_logs` in
  `vektrel-firmware`'s `link.rs`.

Keeping them separate means a burst of log traffic can never compete with
the frame budget or channel capacity that acks and events need to stay
timely, and the protocol channel's message enum never has to pay the
storage cost of the largest log variant.  

On the command side (host → firmware), everything arrives as a `Command`
carrying an `id` and a `CommandKind`:

| `CommandKind` | Notes |
|---|---|
| `Handshake` | Starts the connection handshake; see [Handshake](#handshake). |
| `HandshakeAcknowledgment` | Completes the connection handshake. Works as an ACK |
| `Motion(MotionCommand)` | Motion-system commands, including motion, tool, homing, and path control. |
| `Stop` / `ReleaseStop` | Controls the firmware stop state. |
| `Start` | Requests execution to start. |
| `EnablePositionReports` / `DisablePositionReports` | Controls periodic position reports. |
| `Diag(DiagKind)` / `DiagReset(DiagKind)` | Requests or resets diagnostic data. |

And the firmware's outbound messages (host ← firmware):

| Message | Channel | Notes |
|---|---|---|
| `Message::Response(...)` | `PROTOCOL_CH` | Direct response to a request command that completes immediately. |
| `Message::Event(...)` | `PROTOCOL_CH` | Asynchronous notification produced when an operation or condition completes or occurs. |
| `Message::Ack(...)` | `PROTOCOL_CH` | Acknowledges a command by ID. Depending on the command, the acknowledgement may represent acceptance, initiation, or completion of the command's operation. |
| `Message::Log(...)` | `LOG_CH` | Human-readable text output. Lowest priority |
| `Message::Diag(...)` | `PROTOCOL_CH` | Diagnostic message used to report runtime information or count events. |

## Link lifecycle

The link moves through four states: `Disconnected → Handshaking →
Connected → Desynchronized`. Only `Connected` is considered valid for
normal traffic. See `link::send` / `link::try_send` in
`vektrel-firmware`, which refuse to send (and count the message as
dropped) outside of that state.

### Handshake

The host has no ack mechanism of its own, while the firmware does, so
the handshake is shaped as a three-way exchange where the *last* message
is a regular firmware-side command that the host sends specifically to
serve as its acknowledgment:

<p align="center">
    <img src="./assets/diagram-P01.svg" alt="Handshake diagram" width="60%">
</p>

1. The host sends `Handshake`. The firmware moves to `Handshaking` and replies 
   with an `Ack`, followed by `Response::SyncData` which contains the machine's
   initial synchronization data, including `buffer_slots`, the number of buffer
   slots available to the host once connected and the basis for the flow control
   described in [architecture.md](./architecture.md). The remaining fields let the 
   host initialize its local motion state to match the firmware's without hardcoding
   it on either side.

2. The host, having received the sync data, sends
   `HandshakeAcknowledgment` back. This is an ordinary `Command` like any
   other, but its purpose here is to play the role of the missing
   host-side ack, so it's the signal the firmware needs to confirm the host
   actually received the sync data and is ready to proceed.

3. The firmware transitions to `Connected` on receiving it. Because this
   command's entire purpose is already to act as an ack, the firmware
   doesn't reply to it with one, and the host knows not to expect one
   (`AckBehavior.not_required()` on the host side).

## Lessons learned

A short record of what this protocol's design actually had to account
for, kept here so the reasoning behind current invariants doesn't get lost.

**Message types carry distinct semantics.** `Response`, `Event`, `Ack`,
`Log`, and `Diag` are kept as separate message variants even though they
could all be represented by a single enum. The distinction makes their
roles explicit: responses return command results, events report asynchronous
occurrences or completions, acknowledgements signal command-specific
milestones, logs carry human-readable diagnostics, and diagnostic messages
carry structured diagnostic data. Collapsing them into a generic message
type would obscure these differences and make the protocol harder to reason
about.

**No recovery after `invalidate()`.** Right now, once the link is marked
`Desynchronized`, it stays that way: `send`/`try_send` will keep
refusing to transmit until the process is restarted. There's no
automatic path back to `Disconnected` or a fresh handshake attempt. The
link is meant to be able to resynchronize itself and re-handshake, but
that isn't built yet; see [Future work](./future-work.md#link-recovery).
