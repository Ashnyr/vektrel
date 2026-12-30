# <img src="./assets/icons/cpu.svg" width="24" height="24" style="vertical-align: middle;"> Firmware

`vektrel-firmware` is the ESP32 application: everything that owns real
hardware, runs the timer interrupt, and speaks the wire protocol described in
[`protocol.md`](./protocol.md). This document covers how the firmware is
organized internally, how tasks interact with the hardware, and the lower-level
decisions that matter to its real-time behavior.

For the system-level flow from input file to machine motion, see
[`architecture.md`](./architecture.md). For the underlying planning and
execution logic, see [`motion.md`](./motion.md)

## Runtime model

The firmware runs on a single-core Xtensa executor using Embassy (on dual-core hardware, with only one core utilized), which makes
its tasks cooperative rather than parallel: only one runs at a time, and a task
only gives the executor a chance to run something else when it reaches an
`.await`. A task that blocks or waits without yielding therefore stalls
everything else, which is the constraint most of the task boundaries below are
drawn around. These limits exist to isolate operations that may wait,
not to express concurrency.

The timer ISR sits outside that model entirely. It runs asynchronously from the
task executor and on the timing-critical path to the stepper drivers, where
every microsecond spent is a microsecond added to the delay before the next
step pulse. Work that can be done anywhere else is done anywhere else.

<p align="center">
    <img src="./assets/diagram-F01.svg" alt="Firmware diagram" width="50%">
</p>

## Initialization and ownership

`MotionSystem` is the piece of firmware state that connects the hardware to
`vektrel-motion`: it owns both stepper controllers, both limit inputs, the
execution timer, and the `MotionPlanner` / `MotionExecutor` pair. It is
initialized once at startup and never torn down, which is what allows the rest
of the runtime to treat it as always present rather than threading a
"not initialized yet" case through code that will never encounter it in
practice.

Both the ISR and the motion-related tasks need to reach that same state, and
they do so through `MOTION_SYSTEM`, a `critical_section::Mutex` that wraps a
`RefCell`. The shape follows from the constraints rather than from picking a
pattern: it has to be `static`, since the ISR has no caller to receive a
reference from and nothing owns the system for a bounded scope; a `static`
can't be mutable without proving that concurrent access from the ISR and tasks
never overlaps, which nothing here can prove at compile time; and routing
everything through message passing instead doesn’t fit, because code outside
the ISR (`enqueue_movement`, `finish_prepare`) calls directly into the system and
mutates it. What’s needed is mutual exclusion, though not a blocking OS lock:
a construct that proves no overlapping critical section exists, which is what
`critical_section::Mutex` provides. The `RefCell` inside it covers the remaining
gap: the mutex proves exclusive access to the cell, not that a particular
borrow of its contents is unique, so that part is checked at runtime instead.

## Tasks

The firmware uses a small number of tasks with deliberately narrow
responsibilities:

| Task | Owns |
|---|---|
| `command_task` | Reading and framing bytes from UART, deserializing `Command`s, and routing them |
| `message_task` | Serializing and writing outbound `Message`s to UART |
| `cnc_task` | Interpreting motion commands, updating machine state, and enqueueing movement |
| `barrier_task` | Running tool moves, dwells, and homing without blocking `cnc_task` |
| `block_preparer_task` | Preparing motion state outside the ISR |
| `telemetry_task` | Periodically reporting live machine state |

The split is mainly about avoiding unnecessary blocking and keeping the
real-time path short. In this context, since they share the system's state
and coordinate through channels, signals, and atomic operations, these are
not independent processes.

### Why barrier operations aren't handled in `cnc_task`

Tool moves, dwells, and homing all share the same problem: each is an
operation that can take far longer than a single task iteration, and doing
any of them inline in `cnc_task` means awaiting its completion before the
task can receive another command. The cost of that pause is what it does
elsewhere. While the `.await` is pending, no new segments can be enqueued
either, and if the host had already streamed several segments ahead, the
motion buffer can drain toward empty just as the operation finishes,
throwing away exactly the look-ahead the buffer exists to provide.

`barrier_task` moves that wait into a separate task. `cnc_task` does only the
part that has to happen in stream order, which is quick (see
[Barrier operations](#barrier-operations)), hands the command over `BARRIER_CH`,
and returns to receiving. Segments keep flowing into the buffer while the
operation runs; only the decision to *start* executing them is held back. That's
why `BUSY_OPERATION` and `RUNNING` are separate states rather than one: `RUNNING`
answers whether the executor is currently stepping, `BUSY_OPERATION` answers
whether starting it is safe yet. Collapsing them would either block enqueueing
during a barrier operation or allow motion to begin before it finishes.

### Barrier operations

A barrier has two halves with different timing requirements, so it is handled
in two places.

**Registering it** has to happen in stream order, so it runs in `cnc_task` as
soon as the command arrives (`MotionSystem::register_barrier`). It flushes the
path and works out whether anything from before the barrier is still pending:
the executor stepping, a prepared block, or blocks still in the planner. If not,
it marks the operation busy and the operation can start immediately. If so, it
records `pending_barrier` and `barrier_gate`, the number of planner blocks that
still have to be prepared before the barrier, and wakes the preparer, because
the flush just settled blocks it does not know about yet. The `must_wait`
result travels with the command to `barrier_task`.

**Running it** happens in `barrier_task`. If `must_wait` is set it waits on
`BARRIER_WAKE`, then runs the operation, sends the ack, clears
`BUSY_OPERATION`, wakes the preparer, and calls `try_run` so whatever
accumulated behind the barrier starts.

The gate keeps the two halves consistent. While it is set, `next_to_prepare`
stops handing out blocks once every block before the barrier has been prepared,
so nothing after the barrier can enter the queue the barrier is waiting on.
When the ISR finds the prepared queue empty with the gate reached, it marks the
operation busy itself, in the same critical section that observed the
condition, and signals `BARRIER_WAKE`. Setting the flag there and not in
`barrier_task` after waking closes a window in which a block from the next path
could be prepared and started between the wake-up and the start of the
operation.

Homing is the one operation `barrier_task` cannot simply await: it hands
control to `ConstantVelocity` mode and the ISR's own limit handling, so nothing
inside `barrier_task` resolves when homing is done. `HOME_DONE`, signaled by the
ISR once both limits are reached, is what it waits on instead.

### Why block preparation isn't done in the ISR

Preparing a block runs `compute_trapezoid`, which involves several
floating-point operations including square roots and divisions. That's cheap
relative to the machine as a whole, but doing it inline in the timer interrupt
measurably increased the interrupt's worst-case duration.

`block_preparer_task` does that work ahead of time instead, waiting on
`PREPARER_WAKE` and keeping the prepared queue topped up so the ISR, in the
common case, only has to commit state that's already sitting there ready to
go. See [The ISR](#the-isr) for how the ISR handles the uncommon case.

### `telemetry_task`

Telemetry reports the machine's live position periodically so the host UI stays
current without polling for it. Polling would work, but each request is a round
trip through the same UART path that commands and events use, spent entirely on
keeping a display up to date; streaming position on a timer instead costs the
host nothing beyond turning the stream on or off. The rate is deliberately
modest — as this is not motion capture and is only intended for status
visibility, there's no reason to run it anywhere near the step or timer
frequency.

## The ISR

`isr.rs` contains the timer handler, the firmware's hard real-time path, where
anything executed contributes directly to the time before the next step pulse.
Two constraints follow: expensive work stays out of it wherever possible, and
while it holds the critical section used to reach `MotionSystem`, no task can
enter that same section.

The second point cuts both ways. The ISR briefly delays task access, and
planning work performed by a task briefly delays the ISR, which is why
`MotionPlanner` keeps its recalculation window bounded rather than walking the
entire planner buffer on every update, and why that work is kept as cheap as it
practically can be.

### Prepared state and underruns

When the ISR needs the next block, it checks whether the prepared queue has
one waiting. The normal path is small: apply the required direction state,
commit the prepared execution state, and signal `block_preparer_task` to keep
the queue topped up.

If nothing is prepared, the ISR does not prepare one itself. It stops
(`RUNNING = false`) and works out why. If a barrier's gate has been reached,
the path before it has drained and the barrier is released. Otherwise, if
settled work was waiting, it counts an underrun; and if the planner is empty, it
reports that. The order matters, because the gate holds back the blocks that
follow a barrier on purpose, and they must not be mistaken for an underrun.
Resuming is left to `block_preparer_task` and `try_run`. A rising underrun count
means the preparer is not keeping pace with execution, which is worth
investigating rather than silently absorbing.

## Hardware semantics

### Stepper outputs

`StepperMotor` is the controller for the step/dir interface. It isn't a general
hardware abstraction layer. Instead, it manages the timing and state required
by this machine's step/dir drivers, while GPIO access stays a firmware concern.
The division of responsibility is that the motion library decides what motion
should happen and the firmware owns the pins and the timer that make it happen,
with the ISR producing the step timing that ultimately reaches the drivers.

### Limit switches and homing

Limit inputs mean different things during homing and normal execution. During
homing, a triggered limit is expected to stop motion toward that limit.
During normal execution it must never silently suppress a
step, because the executor's step accounting assumes commanded steps actually
occur; dropping one because of a switch reading moves the physical machine away
from the position the firmware believes it's at, with nothing surfacing an
error.

This isn't hypothetical. With an unconditional limit check, electrical noise on
a limit input was enough to eat steps during normal drawing, desynchronizing the
machine with no obvious software failure to point at.

### Pen / tool

Moving the servo takes on the order of hundreds of milliseconds, long
enough that doing it synchronously anywhere on the stepper timing path isn't
an option. It's driven as its own `.await` in `barrier_task` instead (see
[Tasks](#tasks)), with nothing in this section beyond that.

## Shared state and synchronization

### Flags and barrier state

Three flags describe different runtime conditions and are kept separate:

- **`STOP`** is an immediate halt request. The ISR checks it first and skips
  the rest of the tick when it is set.
- **`RUNNING`** indicates that motion or homing is currently executing. It is
  used to avoid starting execution again when new motion is enqueued.
- **`BUSY_OPERATION`** indicates that a barrier operation (tool, dwell, or
  homing) is in progress or about to start. It is set by `cnc_task` when a
  barrier has nothing to wait for, or by the ISR at the moment it releases a
  waiting barrier, and cleared by `barrier_task` when the operation finishes.
  Motion may be buffered while it is set, but it must not be started.

An idle machine is not the same thing as a stopped machine: `!RUNNING` is a
normal state the machine passes through constantly, while `STOP` is an explicit
halt condition someone asked for.

A barrier that has to wait adds three more pieces of state. `pending_barrier`
records that it is waiting for earlier motion. `barrier_gate` counts the planner
blocks before it that have not been prepared yet. `BARRIER_WAKE` is the ISR's
signal that it can run. No queue is needed between the two sides, since the
host keeps one barrier outstanding at a time.

### Atomics

The firmware uses atomics for small pieces of state read from both task and
interrupt context — the flags above and the diagnostic counters. Their current
uses only require each value to be observed as an independent flag or counter;
none of them establish a happens-before relationship for other shared data, and
there's no second core whose view of memory needs to be reconciled.
`Ordering::Relaxed` is sufficient for all of them in these roles.

### Signals and channels

Channels and signals are used where a task should wake another task or hand off
work rather than performing the operation itself — most importantly for barrier 
operations and block preparation, where the work either waits or is non-trivial
and shouldn't happen synchronously on the calling path. The protocol-facing
channels are documented in [`protocol.md`](./protocol.md); what matters here is
only the ownership and scheduling those channels make possible.

## Design decisions

### `OneShotTimer`, not a fixed periodic tick

Step intervals aren't constant, they change on every step during acceleration
and deceleration. A fixed periodic timer would need additional software on top
to emulate a variable interval, either accumulating fractional delays or
skipping and repeating ticks, and that software would itself run in the ISR.

A one-shot timer lets each interrupt schedule the exact delay the current
execution state calls for, re-arming the hardware with the next step interval
after every tick rather than approximating variable timing on top of a
fixed-rate interrupt.

### Keep the real-time path explicit

The firmware deliberately doesn’t hide timer-critical work behind a generic
scheduler or background abstraction. The timer ISR, the prepared block state,
and the stepper outputs stay visible in the design because their timing *is*
part of the machine's behavior, not an implementation detail underneath it.

That visibility is also what makes a missed preparation deadline measurable
rather than invisible: the ISR counts an underrun instead of quietly doing the
work itself.

## Diagnostics

Counters and timing statistics live in their own crate,
[`vektrel-diagnostics`](../vektrel-diagnostics/README.md), shared between the
firmware and `vektrel-motion`'s host-side tooling rather than duplicated in
each. The board has no separate debug UART, no probe or JTAG connection
available for normal development, and the one UART that exists is already
the host link, so this is the firmware's only real way to inspect itself
without cutting the connection the whole protocol exists to maintain.

Three types cover what’s needed: `Counter` for occurrence counts (underruns,
dropped messages), `TimeStats` for min/max/average duration of a single
repeated span, and `IntervalStats` for the same idea split across several
phases within one span. See the crate's README for the full API and usage.

Diagnostics are queried on demand rather than streamed continuously. They
exist for investigating behavior and timing problems, and not as a permanent
high-volume instrumentation stream layered onto normal operation.

## Logging and panics

Normal firmware logs travel through the protocol as `Log` messages, the
only observation path this hardware has, which makes them useful well
beyond debugging: it's how the firmware reports that it's doing anything at
all.

Panics take a separate path through `PanicUart`, bypassing tasks, channels,
and link state entirely to write directly to UART0 with blocking I/O, since
none of that can be assumed healthy once the panic handler runs. The
message is collected into a single `String<256>` and sent as one
protocol-framed message rather than one frame per `write!` call, to avoid
turning a single logical panic into several small frames

Reusing the normal protocol framing here is a convenience and not a guarantee:
the host can decode a panic through the parser it already runs, but reading one
depends on that parser still working. See
[Future work](./future-work.md#plain-text-panic-output).