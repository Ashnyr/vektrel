#  <img src="./assets/icons/telescope.svg" width="24" height="24" style="vertical-align: middle;"> Future work

Changes that are planned or under evaluation, roughly ordered by how much
they would change the project. The last section collects known bugs and
limitations that are fixes rather than plans.

## Port the host to Rust

The host is currently a Python application: an async terminal UI built
around an Elm-style update loop. It will be rewritten in Rust. Python was a
good way to get the protocol and the streaming logic working, but everything
else in the project is Rust, and a Rust host can share code with it directly.
The G-code parser and the lowering pass, for example, exist today in two
places, in Python for the host and in Rust for the estimator, and would
become one. It also removes Python, `uv`, and their tooling from the
requirements of anyone who just wants to run the machine.

A likely follow-up is moving the protocol message types into a crate shared
by the firmware and the host. Today both sides define the same enums
independently, which means a mismatch between them (a reordered variant, for
instance) is only discovered at runtime, on the wire.

Until the port lands, the Python host remains the working implementation and
the one that [`vektrel-host`](../vektrel-host/README.md) documents.

## Link recovery

Once the link is marked `Desynchronized`, it stays that way until the
firmware is restarted. The state exists, but nothing brings the link back and
the call that sets it is disabled outside development, because a terminal
state reached by a transient condition is worse than the condition. See
[`protocol.md`](./protocol.md#lessons-learned) and
[`architecture.md`](./architecture.md#104-link-desynchronization).

Recovery needs two things. The first is detecting desynchronization reliably
enough that acting on it is safe, and then returning to `Disconnected` and
repeating the handshake without restarting the firmware. The second is
deciding what happens to the job. The host knows which commands were
outstanding and still holds the instructions, so in principle it can resume
from the last instruction it knows completed, but the firmware's position and
queued work have to be reconciled with that first, most likely by re-homing.
Retransmitting lost commands ([`architecture.md`](./architecture.md#102-a-lost-command))
belongs here too.

Resynchronizing the host's credit count against the firmware's real buffer
occupancy has been left unbuilt on purpose, because the goal so far has been
to remove the causes of credit loss, not to hide them. It may make sense as
an explicit step of recovery instead of a silent correction.

## What an acknowledgement is for

An `Ack` currently does three jobs with one mechanism: it releases flow
control, it tells the host the machine is alive, and it marks the point from
which a job could be recovered. These need different things. Flow control
wants a fast, reliable answer. Liveness does not need to be tied to any
particular command, and a periodic heartbeat would serve it better. A
recovery point only needs to be correct eventually, not quickly.

The mismatch is visible with barriers. A tool move acks when it finishes,
which depends on how much motion is still ahead of it, so a timeout tuned for
delivery fires on a perfectly healthy machine. `Home` acks when homing
starts instead, unlike the other barrier commands. Separating "received" from
"completed" for barriers, and dropping acks that carry no information, would
make the protocol simpler and the timeouts meaningful. See
[`architecture.md`](./architecture.md#42-barriers).

## Plain-text panic output

A panic is currently sent as a regular protocol frame, so reading it depends
on the host's parser still being in a usable state. The alternative is to
write the message to the UART as plain text with no framing at all. For the
host to display it, `FrameParser::poll_frame` in `emblize` would have to
return the bytes it discards while resynchronizing instead of dropping them,
and the host would print those.

This is under evaluation because the difficult part is not the transport.
Discarded bytes can also be genuine line noise, so the host needs a way to
tell panic text from garbage, for example a fixed marker before the message,
or showing only printable runs. Whether that is worth the extra machinery is
the open question. See [`firmware.md`](./firmware.md#logging-and-panics).
