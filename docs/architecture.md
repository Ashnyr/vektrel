# <img src="./assets/icons/drafting-compass.svg" width="24" height="24" style="vertical-align: middle;"> Architecture

This document describes Vektrel as a whole: the three components, and every
path a piece of information takes as it travels between them — from a file
on disk to a step pulse at a motor, and from a completed step back to a
number on the host's screen.

The individual components are documented separately:

- [`protocol.md`](./protocol.md): Wire format, message types, link lifecycle
- [`firmware.md`](./firmware.md): The ESP32 application's internal structure
- [`motion.md`](./motion.md): The planning and execution mathematics

This document deliberately overlaps with none of those in detail. Where a
flow crosses into one of them, it says so and moves on.

## Contents

- [1. Components](#1-components) 
- [2. Startup](#2-startup)
- [3. Loading a job](#3-loading-a-job)
- [4. Streaming](#4-streaming)
  - [4.1 Credits](#41-credits)
  - [4.2 Barriers](#42-barriers)
- [5. A segment, end to end](#5-a-segment-end-to-end)
- [6. Block lifecycle](#6-block-lifecycle)
  - [6.1 Why preparation is a separate stage](#61-why-preparation-is-a-separate-stage)
  - [6.2 Underruns, and why they're counted](#62-underruns-and-why-theyre-counted)
  - [6.3 Low-runway flushing](#63-low-runway-flushing)
- [7. Completion, back to the host](#7-completion-back-to-the-host)
- [8. Homing](#8-homing)
- [9. Diagnostics and telemetry](#9-diagnostics-and-telemetry)
- [10. Failure paths](#10-failure-paths)
  - [10.1 Frame corruption](#101-frame-corruption)
  - [10.2 A lost command](#102-a-lost-command)
  - [10.3 Buffer underrun](#103-buffer-underrun)
  - [10.4 Link desynchronization](#104-link-desynchronization)
  - [10.5 Panic](#105-panic)
- [11. Design consequences](#11-design-consequences)


## 1. Components

<p align="center">
    <img src="./assets/diagram-A01.svg" alt="System architecture diagram" width="70%">
</p>

**`vektrel-host`** converts input geometry into motion commands and streams
them. It holds the only complete picture of the job: which line of the file
is next, what has been acknowledged, and what the machine is doing right
now. It is the only component with a user interface.

**`vektrel-firmware`** owns the hardware and executes what it is told. It
holds real execution state (current position, feedrate, programming mode,
what's queued and prepared) but no knowledge of the job as a whole: it
doesn't know what file is being drawn, how far along it is, or what comes
after the last instruction it was given. It cannot read ahead, cannot
reorder, and cannot recover an instruction it never received.

**`vektrel-motion`** has no I/O at all. It is a library the firmware calls
into, and it could be compiled against a different firmware without change.

The asymmetry between the first two is deliberate and worth stating plainly:
job-level context lives entirely on the host. Every decision that requires
knowing where the job is going, not just where the machine is right now, is
made there.

## 2. Startup

Nothing meaningful happens until both sides agree that a link exists.

<p align="center">
    <img src="./assets/diagram-A02.svg" alt="Startup and handshake diagram" width="66%">
</p>

The firmware's side of this is described in
[`protocol.md`](./protocol.md#handshake). What matters architecturally is the
payload: `SyncData`, and specifically its buffer slot count.

That number is the basis of flow control for the rest of the session: it's
how many motion blocks the firmware's buffer can hold, and so how many
commands the host may have in flight at once. It's sent once, at connection
time, rather than assumed by either side.

Until the link reaches `Connected`, `link::send` and `link::try_send` refuse
to transmit and count the message as dropped. Log messages are the exception
in development builds, so that a failure *during* the handshake is still
observable.

## 3. Loading a job

Loading a file is entirely a host-side operation. The firmware is not
involved and does not know it happened.

<p align="center">
    <img src="./assets/diagram-A03.svg" alt="File input route diagram" width="65%">
</p>

SVG input is converted to G-code by `vpype` before the host's own parser sees
it. The simplification and merging passes there matter more than they might
appear to: they determine segment lengths and how many near-collinear points
survive, which propagates all the way down into junction angles, achievable
speed, and, as covered in
[`motion.md`](./motion.md#93-precision-and-edge-cases), whether any segment
is short enough to trigger arithmetic edge cases in the planner.

`tokenize_line` turns one G-code line into tokens; `lowering_pass` is what
actually interprets them. It interprets each token according to its meaning,
accounting for modal behavior such as absolute versus incremental positioning,
and uses that information to produce **IR instructions**, the form everything
downstream of parsing works with. The estimator in vektrel-motion has its own 
implementation of the same IR and consumes it directly, bypassing the firmware
entirely.

Instructions are queued locally, up to `MAX_BUFFER`. When the queue drops below
`LOW_WATERMARK`, the host reads more lines from the file to refill it.
The entire file is never loaded into memory.

## 4. Streaming

This is the central coordination mechanism of the system, and the one that
took the longest to get right.

### 4.1 Credits

The host holds `credits`, initialized to `N` from the handshake. Sending a
segment consumes one; receiving `SegmentCompleted` returns one.

<p align="center">
    <img src="./assets/diagram-A04.svg" alt="Credits diagram" width="60%">
</p>

In steady state the buffer sits full, the host sits at zero credits, and one
segment flows for every one completed. This is the desired condition: the
planner has maximum look-ahead available, and the link carries the minimum
traffic required to sustain it.

The alternative (the classic Grbl approach of sending one line and waiting
for `ok`) was rejected because of what it costs at these segment sizes. A
3 mm chord at 24 mm/s executes in about 130 ms; a round trip over UART plus
host-side processing is a small but non-trivial fraction of that, and every
bit of it is time the buffer spends draining rather than filling. Credits let
the host keep sending blocks as buffer space becomes available, without
waiting for an acknowledgment after each one.

### 4.2 Barriers

Some instructions cannot be pipelined. A pen-down must complete before the
segment after it begins drawing; a homing cycle must complete before
subsequent coordinates mean anything.

The host sends a barrier like any other command and then keeps streaming the
segments behind it. It only holds back the next barrier, because the firmware
tracks one pending barrier at a time.

<p align="center">
    <img src="./assets/diagram-A05.svg" alt="Actions concurrency gantt diagram" width="100%">
</p>

The firmware handles a barrier in two stages. The first runs in `cnc_task`, in
the order the commands arrived, and is only about ordering. It closes the path
that precedes the barrier with `flush()`, so every block already queued becomes
settled and can be prepared, and then decides whether the operation has to
wait. It does if the machine is stepping, if anything is prepared, or if any 
blocks are still in the planner. If nothing is pending, the operation is
marked busy and can start at once. If something is, the firmware records a
pending barrier together with a gate: how many of the blocks queued before the
barrier have yet to be prepared.

Doing this in `cnc_task`, and not in the task that runs the operation, matters.
Commands reach `cnc_task` in stream order, so the flush lands exactly between
the last segment before the barrier and the first one after it. A task that runs
on its own schedule would flush whenever it happens to be scheduled, by which
time later segments may already be in the planner and would count as part of the
path the operation has to wait for.

The gate covers the other half of the ordering problem. Segments that arrive
after the barrier are planned and settled normally, and left alone they would be
prepared right behind the earlier ones. The executor consumes the prepared queue
in order, so it would run straight through the barrier without ever going idle,
and the operation would end up waiting for blocks that came after it.
Preparation therefore stops once every block before the barrier has been
prepared. The prepared queue drains, execution goes idle, and that moment, an
empty prepared queue with the gate reached, is what releases the operation.

The second stage runs in `barrier_task`. If the barrier has to wait, it waits for
that release. Then it runs the operation, acks it, clears the busy flag, and lets
motion resume, preparing and starting whatever accumulated behind the barrier
while the operation ran. See [`firmware.md`](./firmware.md#barrier-operations)
for the mechanism.

The host learns the operation is done when the barrier's `Ack` arrives, sent
after the operation completes and not on receipt. `Home` is the exception, see
[§8](#8-homing).

`EndPath` is related but separate. It closes the path the same way, but it has
no operation and no gate, so it never waits and acks immediately. The host sends
it wherever a path has to be closed without a barrier attached, for instance
before a user-confirmation pause, so the motion already queued does not sit
unsettled while nothing is happening.

The cost of a barrier is still real: the firmware's prepared and settled work
drains while the operation runs, and refilling it afterward starts from wherever
`flush()` left off. On a drawing with frequent pen lifts this happens
constantly. The host does not have to stop enqueueing segments during the wait,
only block on sending the next barrier.

## 5. A segment, end to end

This is the primary path. Everything else in this document is either setup
for it or a variation on it.

<p align="center">
    <img src="./assets/diagram-A06.svg" alt="Segment end to end diagram" width="100%">
</p>

Note what the ack does *not* mean. `Ack(id)` confirms the command was
received and planned; it says nothing about the movement having been
executed. That's `SegmentCompleted`, which for a real block arrives much
later from the ISR. Conflating the two would break credit accounting, since
the credit is tied to buffer occupancy, not to command receipt.

The `NoOp` case is the one place those two collapse together on purpose. A
target identical to the current position produces no block at all, so
there's nothing for the executor to ever finish; `enqueue_movement`
synthesizes `SegmentCompleted` right there instead, so the credit this
segment consumed on the host side still comes back.

Starting execution is not something `cnc_task` does. `PREPARER_WAKE`
only tells `block_preparer_task` there may be new settled work; whether
anything actually starts running is decided later, in `finish_prepare`, once
a block has made it all the way to the prepared queue. See [§6](#6-block-lifecycle).

## 6. Block lifecycle

The segment above is now a `Block` sitting in the planner's queue. Getting it
from there to the motors involves three distinct execution contexts, and the
boundaries between them are the most performance-sensitive part of the
system.

<p align="center">
    <img src="./assets/diagram-A07.svg" alt="Block lifecycle diagram" width="100%">
</p>

### 6.1 Why preparation is a separate stage

`MotionExecutor::prepare` runs `compute_trapezoid`, which costs at least one
square root and several divisions. Measured on the real system, preparation
ran a few to a couple hundred microseconds depending on cache state, against
a typical step interval in the hundreds of microseconds. Doing that inline
in the ISR, once per block, directly extends the gap before the next step
pulse: a hitch at every block boundary, which at 60–120 blocks per
revolution is a periodic disturbance rather than an occasional one.

`block_preparer_task` does this work ahead of time instead, filling a
multi-slot prepared queue (not a single pending block) so the ISR, in the
common case, only has to pop something already sitting there and commit it:
a handful of field writes.

### 6.2 Underruns, and why they're counted

If the prepared queue is empty when the ISR needs a block, it does not
prepare one itself. It stops execution (`RUNNING = false`), and if there
was settled work the preparer hadn't gotten to yet, counts it as an
underrun. Resuming is left entirely to `block_preparer_task`: once it
prepares something and calls `finish_prepare`, `try_run` is what restarts
execution.

A rising underrun count means the preparer isn't keeping pace with how fast
blocks are being consumed, worth investigating as a scheduling problem
rather than silently tolerating. Note that an empty prepared queue isn't
inherently an underrun: it's also the normal state whenever nothing is
settled yet, for instance right after a barrier, or whenever the planner
itself is genuinely empty. The ISR has to tell these apart, and the order it
checks them in matters, since more than one can be true on the same tick;
see [`firmware.md`](./firmware.md#prepared-state-and-underruns).

### 6.3 Low-runway flushing

A prepared block that exits at speed assumes its successor will be
prepared in time to keep the motion continuous. Ordinarily that's a safe
assumption, since `block_preparer_task` runs well ahead of execution. It
stops being safe if the host stalls mid-path, or a braking chain turns out
to be longer than the buffer's lookahead: in either case the prepared queue
can run down toward empty with nothing behind it settled enough to prepare.

`next_to_prepare` watches for exactly that: while the machine is moving,
nothing is settled, and the prepared queue has fewer than a small runway
threshold left in it, it calls `planner.flush()` on the host's behalf. This
settles whatever's currently queued, even if normal entry-speed propagation
hadn't finished converging on it yet, so there's always something left to
prepare rather than the queue running completely dry. The cost is the same
as any other flush: the block that gets cut short decelerates to a stop
instead of continuing smoothly, a visible mark in the drawing at that exact
point rather than a stall.

This replaces an earlier design where a block could be prepared
optimistically against a guessed exit speed and then go stale if that guess
turned out wrong once more segments arrived. Preparing only ever happens
against `peek_settled()`, which by construction never changes after the
fact, so there's no longer a window where already-prepared state can become
incorrect out from under it.

## 7. Completion, back to the host

`try_send` rather than `send` is not a detail. The ISR cannot `.await`, so a
full `PROTOCOL_CH` means the event is dropped rather than delayed, and a
dropped `SegmentCompleted` permanently costs the host a credit. The channel
is sized with that in mind, and a dropped-message counter tracks the times it
wasn't enough.

Note the loop this closes: `SegmentCompleted` returns a credit, which
immediately allows `drain_queue` to send another segment, which the firmware
enqueues, which eventually completes. In steady state this cycle runs once
per block and is what keeps the buffer at depth.

## 8. Homing

Homing is a distinct mode, not a special kind of movement. It bypasses the
planner entirely, and it's the one barrier operation where the firmware's
own internal signaling, not just the host's ack, has to coordinate two
different things finishing.

<p align="center">
    <img src="./assets/diagram-A08.svg" alt="Homing diagram" width="72%">
</p>

Three things differ from normal execution:

**No blocks.** `ConstantVelocity` mode steps both axes at a fixed interval
with no trapezoid, no Bresenham, and no planner involvement. There is no
target position; the switch decides where the move ends.

**Limits gate stepping.** This is the only mode in which a triggered limit
switch suppresses a step. During `Trapezoidal` execution it must not,
because the executor's step accounting assumes commanded steps occur;
silently dropping one desynchronizes the firmware's idea of position from
reality with nothing surfacing an error. See
[`firmware.md`](./firmware.md#limit-switches-and-homing). This was a real
bug, and an expensive one to find.

**Position is defined, not measured.** Reaching a switch sets that axis to
zero. This is the only point in the entire system where the firmware's
position is established from something other than accumulated step counts,
and it's why everything downstream can treat position as known rather than
estimated.

Home acknowledges when homing *starts*, not when it finishes. Unlike tool
moves and dwells, whose completion times are determined by their configured
durations, homing has no fixed duration: it continues until the limit
switches establish the machine's position. The ack therefore signals
`HomeStarted`, while `HomeFinished` is emitted as an event when the operation
actually completes. The host keeps `awaiting_barrier` set until
`HomeFinished` arrives, so the early ack does not allow subsequent commands
to cross the barrier. See [§4.2](#42-barriers).

## 9. Diagnostics and telemetry

Two separate paths, with different shapes for different purposes.

<p align="center">
    <img src="./assets/diagram-A09.svg" alt="Diagnostics and telemetry comparison diagram" width="68%">
</p>

**Telemetry is pushed** because position updates exist purely to keep the UI
current. Polling for them would spend a command and a round trip per update,
on the same UART the job is streaming over, for information the host never
acts on. Pushing costs the host nothing beyond enabling the stream.

**Diagnostics are pulled** because they're for investigating something
specific, usually after observing odd behavior. Streaming every counter and
timing stat continuously would add permanent traffic to the link in exchange
for data nobody is reading most of the time.

The asymmetry reflects what the data is for: one is a live display, the
other is an investigation tool. Both matter more than they normally would,
because on this hardware there's no debugger and no second UART. See
[`firmware.md`](./firmware.md#diagnostics) and
[`vektrel-diagnostics`](../vektrel-diagnostics/README.md) for what's
actually tracked.

## 10. Failure paths

What happens when things go wrong, and, where the answer is "nothing,"
saying so.

### 10.1 Frame corruption

Handled entirely within `FrameParser`. A corrupted or truncated frame causes
at most one byte to be discarded before the parser resynchronizes on the next
sync marker. No coordination between host and firmware is required, and the
parser converges back to the next valid frame on its own. See
[`protocol.md`](./protocol.md#resynchronization).

What is *not* handled: a frame whose length field survives corruption but
whose payload does not. The framing layer will deliver it; the deserializer
has to reject it. A frame that fails to deserialize is logged and dropped.

### 10.2 A lost command

The firmware never receives it, so it's never acked, and the host's pending
ack for that id eventually times out. The host reports it and continues.

The gap: there's no retransmission. The movement simply doesn't happen, and
the physical path is wrong from that point forward, since every subsequent
absolute coordinate is relative to a position the machine never reached. The
host has the information needed to retransmit (it knows which ids are
outstanding and holds the instructions locally), but nothing acts on it.

### 10.3 Buffer underrun

The ISR checks these conditions in order and applies the first that holds. In
every case it sets `RUNNING` to false and does not reschedule the timer.

| Prepared queue empty and... | Meaning | Action |
|---|---|---|
| a barrier's gate has been reached | Everything before the barrier has run | Mark the operation busy, wake `barrier_task`, wake the preparer |
| settled blocks exist | The preparer did not keep up | Count an underrun |
| the planner is empty | Nothing left to do | Send `PlannerEmpty` |
| none of the above | Only unsettled blocks remain | Nothing, wait for more segments or the end of the path |

The barrier is checked first because the gate holds back, on purpose, the blocks
that follow it. They can be settled and waiting at the moment the gate is
reached, and checked first they would look like an underrun.

### 10.4 Link desynchronization

`invalidate()` moves the link to `Desynchronized`, after which `send` and
`try_send` refuse to transmit.

There's no recovery path. The state is terminal until the firmware is
restarted: there's no automatic return to `Disconnected`, no re-handshake,
and no way for the host to request one. This is a known gap rather than a
decision. The call is currently disabled outside development precisely
because a terminal state reached by a transient condition is worse than the
condition.

### 10.5 Panic

`PanicUart` bypasses tasks, channels, and link state entirely, writing
directly to UART0 with blocking I/O. Motion stops because nothing is
rescheduling the timer, but the motors remain energized in whatever state
they were last commanded to, and nothing on the host distinguishes "firmware
panicked" from "firmware stopped responding".

## 11. Design consequences

A few properties of this architecture that follow from the decisions above,
collected because they're easy to miss when reading any single component.

**Buffer depth is a motion parameter.** It looks like a memory setting and
behaves like a speed setting. Changing `N` changes how fast the machine can
run, for reasons that live in the planner rather than anywhere near the
protocol code that transmits it.

**A barrier costs settled lookahead, not the ability to keep enqueueing.**
Segments the host sends after a barrier still land in the planner and get
planned normally; what a barrier actually drains is whatever was already
settled and prepared from before it, and that has to rebuild from wherever
`flush()` left off. On a drawing with frequent pen lifts, this still happens
constantly, just not in the form of the host having to stop sending
entirely.

**The firmware holds execution state, not job-level context.** It knows
where it is and what's queued; it doesn't know what file is being drawn or
what comes after the last instruction it's seen. Every recovery mechanism
that needs job-level knowledge has to live on the host, and several of them
don't exist yet.

**Timing problems surface far from their cause.** More than one bug in this 
project has looked, at first, like a hardware or network capacity problem,
and turned out to be something else entirely once actually measured, not
assumed. That gap between symptom and cause is why the diagnostic counters
in section 9 exist.