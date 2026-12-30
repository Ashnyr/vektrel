# <img src="./assets/icons/move-3d.svg" width="24" height="24" style="vertical-align: middle;"> Motion

## Overview

`vektrel-motion` answers one question: given the coordinates a tool should pass
through, at what exact moments should each motor take a step?

Between those two things lie the geometry of a path, the physics of acceleration,
the discrete nature of stepper motors, and the arithmetic limits of doing all of it
in real time on a small processor. The crate has no hardware dependencies. It takes
target positions in and produces step pulses and delays out.

It is split along a line that shows up repeatedly in the sections below:

<p align="center">
    <img src="./assets/diagram-M01.svg" alt="Overview diagram" width="76%">
</p>

The planner works once per segment and can afford square roots and trigonometry.
The executor works once per step and has to stay cheap. Keeping the expensive
mathematics on the planner's side of the line is what makes the executor's side
affordable.

## Contents

- [1. From a geometric path to physical motion](#1-from-a-geometric-path-to-physical-motion)
  - [1.1 A geometric segment](#11-a-geometric-segment)
  - [1.2 Why position alone is not enough](#12-why-position-alone-is-not-enough)
  - [1.3 Acceleration and velocity limits](#13-acceleration-and-velocity-limits)
- [2. Continuous motion model](#2-continuous-motion-model)
  - [2.1 Motion along a segment](#21-motion-along-a-segment)
  - [2.2 Distributing the motion between the axes](#22-distributing-the-motion-between-the-axes)
- [3. From continuous motion to step pulses](#3-from-continuous-motion-to-step-pulses)
  - [3.1 The discrete nature of stepper motors](#31-the-discrete-nature-of-stepper-motors)
  - [3.2 Spatial interpolation](#32-spatial-interpolation)
  - [3.3 Bresenham stepping](#33-bresenham-stepping)
  - [3.4 Temporal interpolation](#34-temporal-interpolation)
- [4. Stepper acceleration](#4-stepper-acceleration)
  - [4.1 Step times under constant acceleration](#41-step-times-under-constant-acceleration)
  - [4.2 The cost of the exact solution](#42-the-cost-of-the-exact-solution)
  - [4.3 Deriving the recurrence](#43-deriving-the-recurrence)
  - [4.4 The initial interval](#44-the-initial-interval)
  - [4.5 Running the recurrence](#45-running-the-recurrence)
  - [4.6 Fixed-point representation](#46-fixed-point-representation)
  - [4.7 Numerical considerations](#47-numerical-considerations)
- [5. Motion profiles](#5-motion-profiles)
  - [5.1 Acceleration, cruising, and deceleration](#51-acceleration-cruising-and-deceleration)
  - [5.2 Phase boundaries](#52-phase-boundaries)
  - [5.3 When the block is too short](#53-when-the-block-is-too-short)
  - [5.4 Phase selection per step](#54-phase-selection-per-step)
- [6. Multi-segment motion planning](#6-multi-segment-motion-planning)
  - [6.1 Why each segment cannot be planned independently](#61-why-each-segment-cannot-be-planned-independently)
  - [6.2 Block](#62-block)
  - [6.3 Junctions](#63-junctions)
  - [6.4 Junction speed and junction deviation](#64-junction-speed-and-junction-deviation)
  - [6.5 Look-ahead](#65-look-ahead)
- [7. Propagating velocity constraints](#7-propagating-velocity-constraints)
  - [7.1 Maximum entry speed](#71-maximum-entry-speed)
  - [7.2 Backward pass](#72-backward-pass)
  - [7.3 Forward pass](#73-forward-pass)
  - [7.4 Consistency between adjacent blocks](#74-consistency-between-adjacent-blocks)
- [8. From planned blocks to execution](#8-from-planned-blocks-to-execution)
  - [8.1 Prepared execution state](#81-prepared-execution-state)
  - [8.2 Step timing](#82-step-timing)
  - [8.3 Block boundaries](#83-block-boundaries)
  - [8.4 Backlash compensation](#84-backlash-compensation)
- [9. Numerical and implementation details](#9-numerical-and-implementation-details)
  - [9.1 Squared velocities](#91-squared-velocities)
  - [9.2 Numeric types across the boundary](#92-numeric-types-across-the-boundary)
  - [9.3 Precision and edge cases](#93-precision-and-edge-cases)
- [References](#references)

## 1. From a geometric path to physical motion

### 1.1 A geometric segment

The input to the whole system is a sequence of coordinates. A single move from
the current position $(x_0, y_0)$ to a target $(x_1, y_1)$ is a straight line
segment with displacement components $\Delta x = x_1 - x_0$ and
$\Delta y = y_1 - y_0$, and length $L = \sqrt{\Delta x^2 + \Delta y^2}$.

<p align="center">
    <img src="./assets/diagram-M02.svg" alt="Cartesian segment diagram" width="44%">
</p>

That is the entire geometric content of a move. Curves, arcs, and anything else
in the source drawing have already been approximated by sequences of such
segments before they reach the planner. How many segments, and how short, is
decided by whatever produces them (typically a tolerance on how far a segment
may stray from the curve, and a minimum segment length), and nothing in this
library constrains it. It does depend on the result: segment lengths and the
angles between consecutive segments determine how fast the machine can go
([§6](#6-multi-segment-motion-planning)), and very short segments stress the
arithmetic in ways described in [§9.3](#93-precision-and-edge-cases).

The unit direction vector $\hat{u} = (\Delta x / L,\ \Delta y / L)$ is computed
at the same time as $L$. It matters later, when two segments meet and the angle
between them has to be measured.

### 1.2 Why position alone is not enough

If the machine could change velocity instantaneously, a path would be fully
described by its coordinates. It cannot. Motors have finite torque, the
carriage has mass, and belts have elasticity, so velocity has to change
gradually too.

This has a consequence that shapes everything in this document: a segment
cannot be executed in isolation from its neighbors. Take a path that runs
along one axis and then turns onto the other. At the corner, the first axis has
to go from full speed to standstill and the second from standstill to full
speed, in zero distance:

<p align="center">
    <img src="./assets/diagram-M03.svg" alt="Diagram" width="58%">
</p>

No real machine can do this. Something has to give: either the machine slows
down before the corner, or it overshoots and rounds the corner off. Deciding how
much to slow down, and where to start slowing, is the planner's entire purpose.

### 1.3 Acceleration and velocity limits

The physics reduces to two numbers:

- **Maximum acceleration** $a$ (mm/s²), measured along the path and assumed
  constant. Real machines do not have a single scalar acceleration limit, but
  one conservative value is a reasonable model for a light cartesian machine,
  and it makes every equation below solvable in closed form.
- **Feedrate** $v_{nom}$ (mm/s), the programmed speed for a move. It is a limit
  the machine should not exceed, not a speed it is obliged to reach. Short
  segments frequently never get there.

From constant acceleration comes the most used equation in this document, the
relation between speed and distance:

$$
v^2 = u^2 + 2as \qquad\Longleftrightarrow\qquad s = \frac{v^2 - u^2}{2a}
$$

with $u$ the initial speed, $v$ the final speed, and $s$ the distance covered.
The second form answers the question the planner asks over and over: how much
distance does it take to change from one speed to another? It involves only
squared speeds, which is not incidental; see [§9.1](#91-squared-velocities).

## 2. Continuous motion model

Before discretizing anything, it is worth being precise about the continuous
motion that the rest of the document approximates.

### 2.1 Motion along a segment

A point on a segment is described by a single parameter $s \in [0, L]$, the
distance traveled from the start:

$$
P(s) = (x_0, y_0) + s\,\hat{u}
$$

This reduces a two-dimensional problem to a one-dimensional one. Therefore,
the planner does not reason about $x$ and $y$ speeds independently. Instead,
the planner analyzes speed along the path, $\dot{s}$, and the geometry
distributes it between the axes. That is why acceleration and feedrate are
scalar quantities rather than per-axis vectors.

With constant acceleration $a$ from an entry speed $v_{entry}$, the distance
traveled and the speed along the path as functions of time are

$$
s(t) = v_{entry}\,t + \tfrac12 a t^2, \qquad v(t) = \dot{s}(t) = v_{entry} + a t
$$

Nothing in the implementation evaluates these expressions. It is here
because it is the ground truth that the step timing of
[§4](#4-stepper-acceleration) approximates incrementally.

### 2.2 Distributing the motion between the axes

The per-axis speeds follow from the direction vector, $v_x = v\,\hat{u}_x$ and
$v_y = v\,\hat{u}_y$, and the same decomposition applies to acceleration. Since
$|\hat{u}_x|, |\hat{u}_y| \le 1$, no axis ever accelerates faster than $a$, and
a diagonal move splits the acceleration between the two axes.

On a curved path $\hat{u}$ rotates, so each axis speed varies even when the
path speed is constant, and passes through zero wherever the path runs
parallel to the other axis. A motor at a very low step rate behaves
differently from one at cruise speed (more mechanical resonance, a different
sound), so such a path does not sound uniform even when it is executed
perfectly. That is geometry, not a planning defect.

In the continuous model, keeping the axes synchronized costs nothing. Both are
driven by the same $s(t)$, so they arrive at the end of the segment together
by construction, and the path stays straight because $P(s)$ is linear in $s$.
None of this survives discretization intact. Once motion is made of finite
steps, the axes can only be approximately synchronized, and keeping that
approximation from drifting is the subject of the next section.

## 3. From continuous motion to step pulses

### 3.1 The discrete nature of stepper motors

A stepper motor does not accept a position; it only accepts a pulse and moves by
one fixed increment. With $k$ steps per millimeter the positional resolution is
$1/k$ mm (0.0125 mm for $k = 80$), and nothing finer can be expressed.

That imposes two separate discretizations, and it helps to keep them apart:

1. **Spatial:** the continuous line $P(s)$ becomes a sequence of integer step
   counts on each axis. This decides *which* steps happen.
2. **Temporal:** the continuous $s(t)$ becomes a sequence of delays between
   steps. This decides *when* they happen.

The first is Bresenham's algorithm ([§3.3](#33-bresenham-stepping)), the second
is Austin's recurrence ([§4](#4-stepper-acceleration)). They are independent,
and the executor runs both on every tick.

### 3.2 Spatial interpolation

Converting a segment to step counts is a rounding operation:

$$
n_x = \text{round}(\Delta x \cdot k), \qquad
n_y = \text{round}(\Delta y \cdot k)
$$

The signs of $n_x$ and $n_y$ become the direction outputs, and their absolute
values the step counts. The axis with more steps is the **major axis** and the
other the **minor axis**. Write $M = \max(|n_x|, |n_y|)$ and
$m = \min(|n_x|, |n_y|)$, so that $m \le M$. The segment is executed as $M$
ticks, with the major axis stepping on every one of them, and the minor axis has
to fit its $m$ steps into those same $M$ ticks as evenly as possible. That is
exactly the problem Bresenham's line algorithm solves.

Rounding moves each endpoint by at most half a step per axis, and a segment that
rounds to zero steps on both axes produces no motion at all.

### 3.3 Bresenham stepping

The direct way to place the minor axis steps is to step whenever the ideal
position $i\,m/M$ crosses an integer, which needs a multiplication and a
division on every tick. Bresenham's insight is that the same decisions can be
made with an integer error accumulator and nothing but addition and comparison:

```text
each tick:
    step the major axis
    error += m
    if error >= M:
        step the minor axis
        error -= M
```

The accumulator holds the minor axis's debt, scaled by $M$. After $i$ ticks it
equals $i\,m - S_i M$, where $S_i$ is the number of minor steps taken so far,
and because the rule steps whenever the debt reaches $M$ it always stays in
$[0, M)$. That is the same as saying $S_i = \lfloor i\,m/M \rfloor$: the minor
axis is at all times exactly at the floor of the ideal position, never more than
one step behind the line. Because $m \le M$, the error can exceed $M$ by less
than $M$ after the addition, so a single `if` is enough and a loop is never
needed.

A worked example with $M = 7$ and $m = 3$:

| tick | error after `+= m` | minor step? | error afterwards |
|---:|---:|:---:|---:|
| 1 | 3 |   | 3 |
| 2 | 6 |   | 6 |
| 3 | 9 | ✓ | 2 |
| 4 | 5 |   | 5 |
| 5 | 8 | ✓ | 1 |
| 6 | 4 |   | 4 |
| 7 | 7 | ✓ | 0 |

<br/>

Three properties make this suitable for code that runs once per step. It is
integer arithmetic only, with no division and no floating point. It has no
accumulated rounding drift, since the error returns to exactly zero after $M$
ticks ($M\,m - m\,M = 0$), at which point the minor axis has taken exactly $m$
steps. And the deviation from the ideal line never exceeds one step.

### 3.4 Temporal interpolation

Bresenham decides which axes step on a tick and says nothing about when the tick
happens. The delay $\Delta t$ between ticks is what encodes speed, but how it
relates to the speed along the path is not the same for every segment. Each tick
advances the major axis by one step, which is $1/k$ mm, and advances the path by

$$
d = \frac{L}{M} \ \text{mm}
$$

For a move along an axis $L = M/k$, so $d = 1/k$. For any other direction the
path advances further per tick, up to $\sqrt{2}/k$ at 45°. The speed along the
path is $v = d / \Delta t$, and equivalently the number of ticks per millimeter
of path is $M/L$:

| direction of the segment | $d \cdot k$ | ticks per mm of path |
|---:|---:|---:|
| 0° (along an axis) | 1.000 | $k$ |
| 15° | 1.035 | $0.966\,k$ |
| 30° | 1.155 | $0.866\,k$ |
| 45° | 1.414 | $0.707\,k$ |

This factor is a property of each segment, and not of the machine. The planner
reasons in millimeters along the path and the step generator in ticks, and
$M/L$ is the bridge between the two. Every conversion in the next sections of a
distance, a speed, or an acceleration into ticks uses it, and where
[§4](#4-stepper-acceleration) writes $\Delta x$ for the distance advanced per
step, for a segment it means this $d$.

Changing speed means changing $\Delta t$ from tick to tick, and doing it
smoothly. That is the next section.

## 4. Stepper acceleration

Section 3 split step generation into two questions: which axis steps on each
tick, and when each tick happens. This section answers the second one for the
case that matters, constant acceleration. It starts from the kinematics, shows
why the exact answer is too expensive to evaluate step by step, derives the
incremental recurrence that replaces it, and then covers what makes that
recurrence usable in practice: its starting value, how it behaves across block
boundaries, and the arithmetic it runs on.

### 4.1 Step times under constant acceleration

Starting from rest with constant acceleration $a$, the motor position is
$x(t) = \tfrac12 a t^2$. A stepper moves in fixed increments $\Delta x$, so the
$n$-th step must be issued at the instant the motor has traveled
$n\Delta x$. Setting $n\Delta x = \tfrac12 a t_n^2$ gives the time of step $n$,
and the delay between consecutive steps follows by subtraction:

$$
t_n = \sqrt{\frac{2n\Delta x}{a}}, \qquad
\Delta t_n = t_{n+1} - t_n = \sqrt{\frac{2\Delta x}{a}}\left(\sqrt{n+1} - \sqrt{n}\right)
$$

Counting in timer ticks at frequency $f_t$ instead of seconds, $c_n = f_t \Delta t_n$,
which is conveniently written as

$$
c_n = c_0\left(\sqrt{n+1} - \sqrt{n}\right), \qquad c_0 = f_t\sqrt{\frac{2\Delta x}{a}}
$$

Two things follow. First, $c_0$ is the delay between standstill and the first
step, and it is the only place the acceleration appears: solving for it gives
$a = 2\Delta x f_t^2 / c_0^2$. A larger acceleration is just a smaller $c_0$;
the shape of the ramp is the same for every acceleration. Second, the delays
shrink quickly at first and ever more slowly afterwards, which is what a
speed that rises linearly in time looks like when sampled once per step:


<p align="center">
    <img src="./assets/diagram-M04.svg" alt="Step pulses by phase diagram" width="68%">
    <p align="center">
        step pulses, one bar each (spacing = delay between steps)
    </p>
</p>

### 4.2 The cost of the exact solution

Evaluating $c_n$ as written takes two square roots per step. That is already
too much for code that runs once per step on a microcontroller, and there is a
second problem: for large $n$, $\sqrt{n+1}$ and $\sqrt{n}$ are almost equal, so
their difference loses most of its significant digits to cancellation. What is
wanted instead is a rule that produces $c_n$ from $c_{n-1}$ using nothing more
expensive than a multiplication and a division. That is David Austin's
approach.

### 4.3 Deriving the recurrence

Dividing consecutive delays cancels $c_0$ and leaves a ratio that depends only
on $n$:

$$
\frac{c_n}{c_{n-1}} = \frac{\sqrt{n+1} - \sqrt{n}}{\sqrt{n} - \sqrt{n-1}}
$$

Two algebraic steps put it in a form that can be expanded. (1) Rewrite each
difference of square roots as $\sqrt{m+1} - \sqrt{m} = 1/(\sqrt{m+1} + \sqrt{m})$,
which turns the ratio into $(\sqrt{n} + \sqrt{n-1})/(\sqrt{n+1} + \sqrt{n})$.
(2) Divide numerator and denominator by $\sqrt{n}$. The result depends only on
$1/n$:

$$
\frac{c_n}{c_{n-1}} = \frac{1 + \sqrt{1 - 1/n}}{1 + \sqrt{1 + 1/n}}
$$

Beyond the first few steps $1/n$ is small, so the square roots can be replaced
by their Taylor expansion,
$\sqrt{1 \pm u} = 1 \pm \tfrac{u}{2} - \tfrac{u^2}{8} \pm \tfrac{u^3}{16} + O(u^4)$,
evaluated at $u = 1/n$. (The $O(u^4)$ stands for the terms left out and says
only that they shrink at least as fast as $u^4$ does.) Substituting gives

$$
\frac{c_n}{c_{n-1}} = \frac{2 - \frac{1}{2n} - \frac{1}{8n^2} - \cdots}{2 + \frac{1}{2n} - \frac{1}{8n^2} + \cdots}
$$

The $1/(8n^2)$ term is identical in numerator and denominator. Cross-multiplying
shows that dropping it changes the ratio only at order $n^{-3}$, the same order
as the terms already discarded, so what remains is

$$
\frac{c_n}{c_{n-1}} \approx \frac{2 - \frac{1}{2n}}{2 + \frac{1}{2n}} = \frac{4n - 1}{4n + 1}
$$

Since $4n - 1 = (4n + 1) - 2$, multiplying by $c_{n-1}$ gives Austin's recurrence:

$$
\,c_n = c_{n-1} - \frac{2\,c_{n-1}}{4n + 1}\  
$$

How good is the approximation depends strongly on $n$. It is poor for the very
first step and negligible after a handful:

| $n$ | exact $c_n / c_{n-1}$ | $(4n-1)/(4n+1)$ | error |
|---:|---:|---:|---:|
| 1 | 0.4142 | 0.6000 | +44.9 % |
| 2 | 0.7673 | 0.7778 | +1.4 % |
| 3 | 0.8430 | 0.8462 | +0.4 % |
| 5 | 0.9041 | 0.9048 | +0.08 % |
| 10 | 0.9511 | 0.9512 | +0.009 % |

The approximation always overestimates the ratio, meaning every delay it
produces is slightly too long. The next section shows why that matters more
than the small percentages suggest.

### 4.4 The initial interval

The recurrence needs a starting value. Using the exact $c_0$ is the obvious
choice and gives a poor result, because the first multiplier, $3/5$, is far
from the exact ratio of $0.414$. Each delay is derived from the previous one,
so that overestimate is not forgotten after the first step. It is inherited by
every later delay and stays as an almost constant factor for the whole ramp:

| $n$ | exact $c_n / c_0$ | recurrence from $c_0$ | recurrence from $0.676\,c_0$ |
|---:|---:|---:|---:|
| 1 | 0.4142 | 0.6000 (+44.9 %) | 0.4056 (−2.1 %) |
| 2 | 0.3178 | 0.4667 (+46.8 %) | 0.3155 (−0.75 %) |
| 3 | 0.2679 | 0.3949 (+47.4 %) | 0.2669 (−0.38 %) |
| 10 | 0.1543 | 0.2282 (+47.9 %) | 0.1543 (−0.04 %) |
| 200 | 0.0353 | 0.0522 (+47.9 %) | 0.0353 (0.00 %) |

Scaling every delay by a factor $k$ leaves the positions unchanged and
stretches the times by $k$, which is the same as dividing the acceleration by
$k^2$. A ramp that is about 48 % too slow in every delay therefore accelerates
roughly 2.2 times more gently than requested, not just hesitates at the first
step.

The fix is to choose the starting value so that the recurrence agrees with the
exact curve where the approximation is good, for large $n$. There the exact
delay behaves as $c_n \approx c_0 / (2\sqrt{n})$. The recurrence, started from
some $c_0'$, produces

$$
c_n = c_0' \prod_{i=1}^{n} \frac{4i - 1}{4i + 1}
    = c_0' \, \frac{\Gamma(5/4)}{\Gamma(3/4)} \, \frac{\Gamma(n + 3/4)}{\Gamma(n + 5/4)}
    \approx c_0' \, \frac{0.7397}{\sqrt{n}}
$$

where $\Gamma$ is the gamma function (the product is the standard rewriting of
$\prod (i - \tfrac14)/(i + \tfrac14)$, and the last ratio behaves as $n^{-1/2}$).
Equating the two asymptotic forms gives

$$
c_0' = \frac{c_0}{2 \cdot 0.7397} \approx 0.676\,c_0
$$

which reproduces the correction factor published by Austin. It is not a tuning
constant and should not be adjusted empirically. What remains after applying it
is the small residual of the table above: about 2 % at the first step,
vanishing within a few steps, well below what the mechanics can resolve.

Measuring distance in ticks, so that $\Delta x = 1$ (the path advances $d$ per
tick, [§3.4](#34-temporal-interpolation)), and acceleration in ticks per second
squared, $a_{ticks} = a\,M/L$ for a segment, the initial delay of a block that
starts from rest is $c_0' = 0.676\sqrt{2 / a_{ticks}}$ seconds.

### 4.5 Running the recurrence

The pair $(c, n)$ is the state of the ramp: the current delay and the index it
corresponds to, and the two only mean something together. $n$ is the index at
which the ramp reaches delay $c$, which in terms of speed is
$n \approx v^2 k_b / (2a)$, with $k_b = M/L$ the segment's ticks per millimeter
([§3.4](#34-temporal-interpolation)). Every operation that changes the speed
has to keep that true: accelerating shortens $c$ and raises $n$, and
decelerating has to lengthen $c$ and lower $n$ by the same amount.

An implementation that counts $n$ up while accelerating but uses a separate
local countdown while decelerating breaks this. A block ends with $c$ at a low
speed and $n$ still at its peak, and the next ramp behaves as if the machine
were already fast: the correction $2c/(4n+1)$ is tiny and the block crawls.
Within a path the error only accumulates, because $n$ never comes back down,
until the next start from rest resets it.

<p align="center">
    <img src="./assets/diagram-M05.svg" alt="(c, n) derived from the plan at each boundary" width="70%">
</p>

There are two consistent ways to keep the state honest. One is to carry
$(c, n)$ across the boundary and lower $n$ during deceleration too. The other,
which this library uses, is to derive both from the plan at the start of every
block: from rest, $c = c_0'$ and $n = 1$ ([§4.4](#44-the-initial-interval));
otherwise $c = 1/(v_{in}\,k_b)$ and $n = \lfloor v_{in}^2 k_b / 2a \rfloor$.
That costs one division and a square root per block, in preparation, discards
any drift inherited from the previous block, and leaves nothing to rescale when
consecutive blocks have different ticks per millimeter. It has to be done in
fixed point with the fractional bits kept, since truncating $c$ to whole
microseconds would add a small discontinuity at every boundary.

Deceleration is the same ramp traversed backwards. Inverting the recurrence
gives $c_{n-1} = c_n (4n + 1)/(4n - 1)$: the delays grow, with $n$ counting
down. When the destination is a standstill, $n$ counts down to the start of the
ramp and the delay grows without bound, as it should. When it is a nonzero exit
speed the countdown ends at the exit index,
$n_{exit} = v_{exit}^2 k_b / 2a$, instead of 0 ([§8.2](#82-step-timing)).
During cruising the delay is left unchanged.

### 4.6 Fixed-point representation

The delay is stored as a signed 32-bit fixed-point number with 24 integer bits
and 8 fractional bits (`I24F8`), in microseconds. That covers delays up to about
±8.4 seconds, far more than any step will ever need, with a resolution of
1/256 µs. One step of the recurrence is then a doubling, an integer division,
and a subtraction:

```rust
// c ← c − 2c / (4n + 1), in I24F8
let delta = (two * c) / I24F8::from_num(4 * n + 1);
c -= delta;
n += 1;
```

The fractional bits are what make this safe to iterate. Because each delay is
derived from the previous one, a rounding error is inherited by every later
delay in the ramp: it does not amplify, but it is never corrected either. A
delay truncated to whole microseconds is wrong by up to 1 µs, which at
100 µs per step is a 1 % speed error that persists for the rest of the ramp.
With eight fractional bits the same error is about 0.004 %.

The choice of fixed point over floating point rests on three properties rather
than on a measured speed difference. The per-step work is integer arithmetic
whose cost does not depend on whether the target has a floating-point unit. The
results are reproducible bit for bit on any target, which matters when the same
executor runs off-device, for instance to estimate how long a job will take. And
the planner, which runs once per segment rather than once per step, can keep
using floating point where its range is useful (see [§9.2](#92-numeric-types-across-the-boundary)).

### 4.7 Numerical considerations

Two behaviors of this recurrence are worth knowing about.

**The reversed recurrence grows fastest at the end.** The factor
$(4n+1)/(4n-1)$ is $5/3$ at $n = 1$ and tends to 1 for large $n$, so most of the
growth in the delays is concentrated in the last few steps of a deceleration.
Decelerating to a standstill, that is correct. Decelerating to a nonzero exit 
speed, a countdown that ended at zero would overshoot the target delay in exactly
those last steps, which is why it is offset to end at the exit index and bounded
by a clamp [§8.2](#82-step-timing).

**A degenerate profile can inflate the delay without bound.** If anything
upstream produces a profile that should not exist (a `NaN` speed, or phase
boundaries that both collapse to zero, see [§5.4](#54-phase-selection-per-step)),
the deceleration branch can be entered at the first step of a block and
lengthen the delay until it is thousands of times too long. A fixed upper
bound on the delay, a few tens of milliseconds, backstops this so that the
machine slows down visibly instead of appearing to freeze. It is a safety net,
not a fix: reaching it means something upstream produced a profile that should
not exist, and the right response is to find that cause rather than to raise
the bound.

## 5. Motion profiles

### 5.1 Acceleration, cruising, and deceleration

A block is executed in up to three phases: accelerate from the entry speed
toward the nominal speed, cruise at the nominal speed, and decelerate to the
exit speed. The profile is called a trapezoid because that is the shape of
speed against time, where the ramps are straight lines. Against distance, which
is what the planner works with, it is $v^2$ that is piecewise linear: from
$v^2 = u^2 + 2as$ it rises with slope $2a$ during acceleration and falls with
slope $-2a$ during deceleration.

<p align="center">
    <img src="./assets/diagram-M06.svg" alt="Trapezoidal speed profile diagram" width="78%">
</p>

Not every block has all three phases. When the entry speed or the exit speed
already equals the nominal speed, the corresponding ramp has length zero. When
the block is too short for both ramps, the cruise phase disappears and the
profile becomes a triangle ([§5.3](#53-when-the-block-is-too-short)).

### 5.2 Phase boundaries

The distance each ramp needs follows directly from the speed-distance relation
of [§1.3](#13-acceleration-and-velocity-limits):

$$
s_{acc} = \frac{v_{nom}^2 - v_{entry}^2}{2a}, \qquad
s_{dec} = \frac{v_{nom}^2 - v_{exit}^2}{2a}
$$

The entry and exit speeds are supplied by the planner
([§7](#7-propagating-velocity-constraints)) and the nominal speed by the
programmed feedrate. If $s_{acc} + s_{dec} \le L$ there is room to cruise, and
acceleration ends at distance $s_{acc}$ from the start of the block while
deceleration begins at $L - s_{dec}$, also measured from the start. The step
generator works in ticks, so both boundaries are converted using the segment's
own ticks per millimeter, $M/L$ ([§3.4](#34-temporal-interpolation)), and
truncated to whole ticks:

$$
i_{acc} = \left\lfloor s_{acc}\,\frac{M}{L} \right\rfloor, \qquad
i_{dec} = \left\lfloor (L - s_{dec})\,\frac{M}{L} \right\rfloor
$$

Truncation is the natural way to turn a distance into a tick index, and it has
a consequence: a ramp shorter than one tick gets boundary 0 and is skipped
entirely ([§5.4](#54-phase-selection-per-step)).

### 5.3 When the block is too short

If $s_{acc} + s_{dec} > L$, the block cannot reach the nominal speed. The
machine accelerates until it runs out of room and then has to start
decelerating at once, which gives a triangular profile with a peak speed
$v_{peak} < v_{nom}$.

To find the peak, split the block into an accelerating part of length $s_1$ and
a decelerating part of length $s_2$, with $s_1 + s_2 = L$. Both parts meet at
the peak, so $v_{peak}^2 = v_{entry}^2 + 2a s_1$ and
$v_{peak}^2 = v_{exit}^2 + 2a s_2$. Adding the two equations and substituting
$s_1 + s_2 = L$ gives

$$
v_{peak}^2 = \frac{v_{entry}^2 + v_{exit}^2 + 2aL}{2}, \qquad
s_1 = \frac{v_{peak}^2 - v_{entry}^2}{2a}
$$

Both boundaries then fall at the same tick, $i_{acc} = i_{dec} = \lfloor s_1 M/L \rfloor$.
Setting them equal is how the profile says "no cruise": the moment acceleration
ends, deceleration begins.

<p align="center">
    <img src="./assets/diagram-M07.svg" alt="Triangular speed profile diagram" width="62%">
</p>

This holds only if the entry and exit speeds are compatible with the length of
the block, that is, $|v_{entry}^2 - v_{exit}^2| \le 2aL$. Otherwise the block is
too short to change from one speed to the other at all, and $v_{peak}^2$ would
fall below one of them. Guaranteeing that this never happens is the job of the
planner ([§7](#7-propagating-velocity-constraints)), and it is the reason
entry speeds cannot be chosen independently for each block.

### 5.4 Phase selection per step

The step generator does not keep the current phase as explicit state. On every
tick it compares the tick index $i$ with the two boundaries:

| tick index | phase | delay |
|---|---|---|
| $i < i_{acc}$ | accelerate | shrinks ([§4.3](#43-deriving-the-recurrence)) |
| $i \ge i_{dec}$ | decelerate | grows ([§4.5](#45-running-the-recurrence)) |
| otherwise | cruise | unchanged |

Cruising is the implicit third case: neither branch applies, so the delay is
simply not touched, which is exactly what constant speed means.

The structure has one sharp edge. If both boundaries end up at zero, the
second row applies from the very first tick, and the block decelerates from
its start whatever it was supposed to do. The two ways to get there are a
non-finite speed, where converting a `NaN` to an integer silently yields 0, and
truncation: a block short enough that both ramps are shorter than one tick has
$i_{acc} = i_{dec} = 0$ even though every quantity was computed correctly. In
both cases the symptom is a delay that grows instead of shrinking, far from the
arithmetic that caused it ([§4.7](#47-numerical-considerations),
[§9.3](#93-precision-and-edge-cases)).

## 6. Multi-segment motion planning

### 6.1 Why each segment cannot be planned independently

Everything in the previous sections describes one block in isolation. If blocks
were really planned that way, each would have to start and end at rest, because
rest is the only speed the planner could guarantee without knowing what comes
next. The machine would stop completely at every junction. For a curve that has
been approximated by many short segments, that means a stop at every vertex:
slow, noisy, and hard on the mechanics.

Doing better requires reasoning about sequences of blocks. Two questions have to
be answered for every junction. How fast may the machine pass through it, given
the angle between the two segments ([§6.3](#63-junctions) and
[§6.4](#64-junction-speed-and-junction-deviation))? And can it actually be going
that fast when it gets there, given how far in advance it would have had to start
slowing down ([§6.5](#65-look-ahead))?

### 6.2 Block

A block is one planned segment. The planner keeps the following quantities for
each block, all of them speeds stored squared ([§9.1](#91-squared-velocities)):

| Quantity | Meaning |
|---|---|
| $L$ | length of the segment |
| $a$ | acceleration along the path |
| $v_{nom}^2$ | programmed speed, squared |
| $v_{junc}^2$ | speed limit imposed by the corner into this block |
| $v_{max}^2$ | ceiling on the entry speed, fixed when the block is created |
| $v_{in}^2$ | entry speed actually planned |

The last two are easy to confuse and the next sections depend on the difference.
$v_{max}^2$ is an upper bound derived from information the block carries with
it: its corner, its feedrate, and its predecessor's feedrate. It never changes.
$v_{in}^2$ is the working value. It starts at the ceiling and is lowered by the
planner whenever the surrounding blocks leave too little distance to reach it,
because there is no room to accelerate up to it or none to brake down from it.

### 6.3 Junctions

Where two segments meet, the direction of travel changes from $\hat{u}_{prev}$
to $\hat{u}_{curr}$. What matters for the speed limit is how sharp the corner is,
and the natural way to measure an angle between two unit vectors is their dot
product. The sign convention needs care here, because there are two angles to
choose from:

<p align="center">
    <img src="./assets/diagram-M08.svg" alt="Junctions diagram" width="80%">
</p>

The dot product of the two direction vectors is $\cos\varphi$, the cosine of the
turn. The junction speed formula of the next section is written in terms of the
interior angle $\theta = \pi - \varphi$, the angle between the previous direction
reversed and the current one, so the quantity to compute is

$$
\cos\theta = -\,\hat{u}_{prev} \cdot \hat{u}_{curr}
$$

Using the un-negated dot product is an easy mistake, and not a subtle one. It
swaps the two special cases below: a straight continuation is read as a full
reversal and assigned a junction speed of zero, so the machine brakes to a stop
at junctions that are not corners at all.

Two unit vectors computed in floating point can have a dot product a few ulps
outside $[-1, 1]$, and the next section takes a square root of an expression
that goes negative when that happens. The value therefore has to be clamped to
$[-1, 1]$ first ([§9.3](#93-precision-and-edge-cases)).

### 6.4 Junction speed and junction deviation

The question at a corner is how fast the machine can go through it. The
*junction deviation* model, which comes from Grbl, answers it by pretending that
the corner is taken along a circular arc that departs from the sharp corner by at
most a configured distance $\delta$. A larger $\delta$ allows a wider arc, which
cuts the corner and goes faster, and a smaller $\delta$ keeps the path closer to
the programmed corner at the cost of speed.

Geometrically, for two segments that meet at interior angle $\theta$, an arc of
radius $R$ tangent to both has its center on the bisector at distance
$R/\sin(\theta/2)$ from the vertex. Its closest approach to the vertex is
therefore

$$
\delta = R\left(\frac{1}{\sin(\theta/2)} - 1\right)
\quad\Longrightarrow\quad
R = \frac{\delta\,\sin(\theta/2)}{1 - \sin(\theta/2)}
$$

Following an arc of radius $R$ at speed $v$ needs a centripetal acceleration of
$v^2/R$, and limiting it to the available acceleration $a$ gives the junction
speed:

$$
v_{junc}^2 = aR = \frac{a\,\delta\,\sin(\theta/2)}{1 - \sin(\theta/2)}
$$

The half-angle sine does not require computing $\theta$. It follows from the
cosine of the previous section through the identity
$\sin(\theta/2) = \sqrt{(1 - \cos\theta)/2}$, which is one square root per
segment instead of an inverse cosine followed by a sine.

The expression has the right limits. For a straight continuation
($\theta \to 180°$) the denominator goes to zero and the limit grows without
bound, which is correct because a straight line imposes no limit. For a full
reversal ($\theta \to 0°$) the numerator goes to zero and so does the speed, as
it should. Both ends are therefore handled as explicit special cases, with the
junction speed set to the nominal speed and to zero respectively, instead of
being left to the formula where it is numerically awkward.

In terms of the turn angle $\varphi$, the speed falls roughly as the inverse of
the angle: $v_{junc} \approx \sqrt{8a\delta}\,/\,\varphi$ for small turns. For
$a = 500$ mm/s² and $\delta = 0.02$ mm:

| turn $\varphi$ | 1° | 3° | 6° | 10° | 20° | 45° | 90° |
|---|---:|---:|---:|---:|---:|---:|---:|
| $v_{junc}$ (mm/s) | 512 | 171 | 85 | 51 | 25.5 | 11.0 | 4.9 |

Gentle turns impose almost no limit compared with typical feedrates, and sharp
ones force the machine down to a crawl. This is also why the number of segments
used to approximate a curve affects how fast it can be drawn: more segments mean
smaller turns at each vertex.

### 6.5 Look-ahead

Knowing the speed limit at each junction is not enough, because reaching a
junction at its permitted speed requires having started to slow down far enough
in advance. The distance needed to change from $v_{nom}$ to $v_{junc}$ is
$(v_{nom}^2 - v_{junc}^2)/2a$, and it can span several blocks when the segments
are short. The planner therefore keeps a queue of blocks and reasons over all of
them at once.

How much of the path the planner can see sets a hard ceiling on speed. The newest
block in the queue has no successor yet, so the planner has to assume that the
machine must be able to stop at its end. If the queued blocks add up to a
distance $D$, the entry speed of the first one cannot exceed

$$
v_{max} = \sqrt{2aD}
$$

or, put the other way round, planning an approach at speed $v$ needs
$D \ge v^2 / 2a$. This is a property of how much path is visible, not of how
well the planner computes, and it does not depend on any particular segment
length. What it does mean is that queue depth should be measured in distance, not
in blocks. With $N$ blocks of average length $\bar{L}$, the visible distance is
$N\bar{L}$ and the blocks needed are about $v^2 / (2a\bar{L})$:

| target speed | distance from rest ($a = 500$ mm/s²) | blocks of 0.5 mm | blocks of 3 mm |
|---:|---:|---:|---:|
| 50 mm/s | 2.5 mm | 5 | 1 |
| 100 mm/s | 10 mm | 20 | 4 |
| 200 mm/s | 40 mm | 80 | 14 |

Short segments need a deep queue, and a queue that is too shallow does not fail
visibly. The machine simply plans a lower speed than the feedrate asks for,
because it cannot yet see far enough ahead to know that going faster is safe.

---

## 7. Propagating velocity constraints

After every block is appended, the planner resolves the entry speeds of the
queued blocks into values that are consistent with their neighbors and with the
available acceleration. It takes two passes, because the two constraints involved
point in opposite directions along the queue. Whether a block can decelerate in
time depends on what comes after it, and whether it can accelerate to a given
speed depends on what came before. A single sweep in either direction cannot see
both.

<p align="center">
    <img src="./assets/diagram-M09.svg" alt="Backward and forward pass diagram" width="auto">
</p>

### 7.1 Maximum entry speed

When a block is created it gets its ceiling, which is the lowest of three
independent limits:

$$
v_{max,i}^2 = \min\left(v_{junc,i}^2,\ v_{nom,i}^2,\ v_{nom,i-1}^2\right)
$$

the corner leading into the block, the block's own feedrate, and the feedrate of
the block before it, since the machine cannot enter this block faster than the
previous one was allowed to run. The first block of a path has no predecessor to
continue from and starts at rest, so its ceiling is zero. Neither pass ever
raises $v_{in}^2$ above its ceiling.

### 7.2 Backward pass

The backward pass walks from the newest block toward the front of the queue,
making sure every block can brake down to whatever its successor needs. It starts
by seeding the newest block. With nothing after it, the only safe assumption is
that the machine must stop at its end, so its entry speed is limited by the
distance it has available to brake inside itself:

$$
v_{in,N}^2 = \min\left(v_{max,N}^2,\ 2aL_N\right)
$$

That is $v^2 = 2as$ with a final speed of zero. Each earlier block is then limited
by what its successor needs plus what it can shed over its own length:

$$
v_{in,i}^2 = \min\left(v_{max,i}^2,\ v_{in,i+1}^2 + 2aL_i\right)
$$

A block that already sits at its ceiling cannot be constrained any further by
this pass, which is a cheap reason to skip it.

### 7.3 Forward pass

The forward pass walks the other way, enforcing that every block can actually be
reached by accelerating from its predecessor. If a block is entered at $v_{in,i}$,
the fastest its successor can be entered is

$$
v_{in,i+1}^2 \le v_{in,i}^2 + 2aL_i
$$

and any plan that asks for more is lowered to that. A worked example with four
blocks of $L = 2$ mm each and $a = 500$ mm/s², so that $2aL = 2000$ mm²/s²,
starting at rest and ending at rest:

| | B0 | B1 | B2 | B3 |
|---|---:|---:|---:|---:|
| ceiling $v_{max}^2$ | 0 | 10000 | 10000 | 10000 |
| after the backward pass | 0 | 6000 | 4000 | 2000 |
| after the forward pass | 0 | 2000 | 4000 | 2000 |
| entry speed (mm/s) | 0 | 44.7 | 63.2 | 44.7 |

The backward pass alone lets B1 enter at 77 mm/s, which the machine cannot reach
from rest within the 2 mm of B0, and the forward pass corrects that. The result
accelerates over the first two blocks and brakes over the last two, a triangle
spread across the whole queue.

Running both passes over the entire queue after every append would cost time
proportional to its length. It is not necessary, because a block's entry speed
eventually stops changing, and from that point neither pass has to visit it. A
block is final in either of two cases:

1. It has reached its ceiling, which nothing can raise.
2. It is limited by acceleration alone, from a predecessor that is itself final.
   That value depends only on blocks that will not change, and appending more
   blocks can only relax braking limits, never tighten them: the newest block's
   braking limit of $2aL$ is replaced, once a successor exists, by
   $v_{in,next}^2 + 2aL \ge 2aL$. So the acceleration limit stays the binding
   one.

The planner keeps a boundary between the blocks that are final and the ones that
are not. Both passes stop at that boundary, so the cost of an append depends on
how many blocks are still undecided and not on the size of the queue.

### 7.4 Consistency between adjacent blocks

After both passes, the unsettled part of the queue satisfies two properties. The
exit speed of every block is the entry speed of the next one, and every block can
actually go from its entry speed to its exit speed within its own length, that
is, $|v_{in,i}^2 - v_{in,i+1}^2| \le 2aL_i$. The first is what lets
[§5](#5-motion-profiles) work with one entry speed and one exit speed per block,
and the second is the condition for the triangular profile of
[§5.3](#53-when-the-block-is-too-short) to exist at all.

A block's exit speed is not known until its successor's entry speed is final, so
a block can only be handed to the step generator when both are. This is easy to
get subtly wrong. If a block is prepared while it is the only one in the queue,
the only available exit speed is zero, and the profile built for it brakes to a
stop. When a successor arrives a moment later the planner computes a nonzero
entry speed for it, but the profile already prepared still stops. One way around
that is to prepare optimistically and redo the work whenever the guess turns out
to be wrong. The planner instead releases only blocks whose exit speed is already
final, so there is nothing to invalidate afterwards.

Two operations follow from this. Ending a path declares that nothing else will
arrive after the newest block: every queued block becomes final, the newest one
exits at rest, and the next block that arrives starts a new path from rest. And
because ending a path is the only way to release the last blocks of a path, a
consumer that is about to run out of final blocks can end the path early. The
cost is a stop at that point in the drawing, in exchange for not stalling.

## 8. From planned blocks to execution

The planner's output is a sequence of blocks whose entry and exit speeds are
settled. Turning one into pulses has two stages with very different costs: working
out everything that is constant for the block, which needs square roots and
divisions, and executing it tick by tick, which must not. This section covers how
the two are kept apart and what the second one does.

### 8.1 Prepared execution state

Preparing a block computes everything that does not change while it runs: the tick
counts $M$ and $m$ with the major and minor axis, the phase boundaries $i_{acc}$
and $i_{dec}$ ([§5](#5-motion-profiles)), the delay the block should leave at
([§8.2](#82-step-timing)), and the delay and ramp index it starts at, derived
from its entry speed ([§4.4](#44-the-initial-interval), [§4.5](#45-running-the-recurrence)).
Everything else is state that changes on every tick:

| Computed once per block | Updated while stepping |
|---|---|
| $M$, $m$, major and minor axis, directions | tick index $i$ |
| $i_{acc}$, $i_{dec}$ | Bresenham error |
| exit delay $c_{exit}$ | current delay $c$ and ramp index $n$ |
| starting pair $(c, n)$, from the entry speed | backlash steps still owed |

The first column is where the square roots and divisions live. The second column
is touched on every tick and has to stay cheap. Splitting them means the expensive
part can run ahead of time, concurrently with a previous block, without ever
sitting between two steps.

That only works if preparation leaves the second column alone. The obvious
implementation of the restart case does not: a block that starts from rest needs
$c_0'$ in the delay variable, and writing it there at preparation time looks
harmless. But preparation of the next block runs while the current one is still
executing, so the write overwrites the timing of a block that is mid-way through
its ramp. The value belongs to the next block and the variable belongs to the
current one. Preparation therefore has to be a pure computation. It produces the
restarting pair and carries it along with the prepared block, and the pair is applied
only when the block becomes the current one ([§8.3](#83-block-boundaries)).

### 8.2 Step timing

On every tick the delay is advanced according to the phase of
[§5.4](#54-phase-selection-per-step), and then bounded:

```text
if i < i_acc:   advance the recurrence          (c shrinks, n counts up)
                c ← max(c, c_nom)               (never faster than the nominal speed)
elif i ≥ i_dec: advance the reversed recurrence (c grows, n counts down to n_exit)
                c ← min(c, c_exit)              (if the block has an exit speed)
c ← min(c, c_max)                               (safety bound, §4.7)
```

Two things make deceleration land on the right speed. The countdown ends at the
index of the exit speed, so deceleration mirrors acceleration, and a clamp
against $c_{exit}$ bounds whatever the recurrence still overshoots. The delays
are computed once during preparation, from the distance the path advances per
tick, $d = L/M$ ([§3.4](#34-temporal-interpolation)):

$$
c_{nom} = \frac{d}{v_{nom}}, \qquad c_{exit} = \frac{d}{v_{exit}}, \qquad
n_{exit} = \frac{v_{exit}^2}{2\,a\,d}
$$

For low exit speeds $n_{exit}$ is below one and rounds to zero, which is exactly
where the overshoot of the reversed recurrence is largest, so the clamp stays:
whatever the recurrence produces, the delay is not allowed past the value the
next block expects. A block that must end at rest has no exit delay, and the
recurrence is left to run its course, with only the safety bound above it.

### 8.3 Block boundaries

Making a prepared block the current one is deliberately cheap, because it
happens between two steps. Every prepared block carries the delay and ramp index
for its own entry speed, computed during preparation, and committing it installs
them together with the block's counters. The only other work at a boundary is
checking for a direction reversal ([§8.4](#84-backlash-compensation)).

Because the state is anchored to the plan at every boundary, a sequence of
blocks whose exit and entry speeds agree still executes as one continuous
profile, and a block can never inherit a state that disagrees with the speed it
was planned to enter at.

### 8.4 Backlash compensation

Backlash is slack in the drive train, such as belt stretch, pulley play, or
coupling tolerance, that has to be taken up before a direction reversal produces
any carriage movement. Its effect is that the first steps after a reversal turn
the motor without moving the tool, so a corner comes out rounded or clipped even
though every step count is exactly right.

Compensation is a per-axis number of extra steps issued when an axis changes
direction, before the real steps of the new block. They run at a fixed cadence and
outside the speed profile entirely, since they are mechanical setup and not
programmed motion. They are also invisible to everything else. The block that
follows is not started or finished by them, no segment is reported as complete,
and nothing in the planner's bookkeeping changes.

Two limitations are worth stating. Compensation corrects slack, not compliance: a
gantry that flexes under load produces an error that depends on position and load,
and no fixed number of steps can remove it. The two are easy to confuse when
measuring. And over-compensating is not harmless. It trades the rounded corner for
a small outward bulge at each reversal, a different artifact and not a better one,
so it is better to under-compensate slightly.

---

## 9. Numerical and implementation details

### 9.1 Squared velocities

Every speed in the planner is stored squared. The reason is that
$v^2 = u^2 + 2as$, the relation behind nearly every planning decision, is linear in
the squared speeds. Comparing speeds, propagating limits in both directions across
the queue, and computing phase boundaries then need no square root at all, and
since squaring is monotonic for non-negative values, `min` and `<` work directly on
the squared quantities.

Square roots appear only where a squared speed has to become something physical,
and always at a rate far below one per tick: once per segment for the length and
the junction half-angle, and once per block for the entry, cruise, and exit delays.

### 9.2 Numeric types across the boundary

The planner works in single-precision floating point. It runs once per segment,
where the cost of floating point is irrelevant, and the range of squared speeds is
convenient to hold in a float. The step generator works on integers and on the
fixed-point delay of [§4.6](#46-fixed-point-representation), since that is what
runs on every tick.

The conversion happens exactly once per block, during preparation. Delays are
computed in floating point and converted to fixed point there, the phase boundaries
become tick counts, and after that nothing in the per-tick path uses floating
point. That is one more reason the preparation boundary of
[§8.1](#81-prepared-execution-state) is a natural place to divide the library.

### 9.3 Precision and edge cases

A set of narrow cases, each of which produces a visible malfunction far from the
arithmetic that causes it. Most of them come from reasonable assumptions that
happen not to hold in floating point.

**A dot product of unit vectors is not exactly within $[-1, 1]$.** Two unit
vectors computed in single precision can have a dot product a few ulps outside the
mathematical range, and the junction speed ([§6.4](#64-junction-speed-and-junction-deviation))
takes the square root of an expression that becomes negative when that happens.
The square root of a negative number is a silent `NaN`, not an error. Clamping the
cosine to $[-1, 1]$ costs nothing and removes the whole class of failures.

**A `NaN` becomes a perfectly ordinary number.** Once a `NaN` enters an entry
speed, it flows into the phase boundaries. In languages where float-to-integer
conversion saturates, as in Rust, converting a `NaN` gives 0. Both boundaries are
then zero, the rule of [§5.4](#54-phase-selection-per-step) selects deceleration
from the first tick, and the delay grows. Nothing in that sequence points back at a
`NaN`.

**Truncation can collapse the boundaries without any `NaN`.** A segment whose
acceleration and braking ramps are each shorter than one tick gets
$i_{acc} = i_{dec} = 0$ from entirely correct arithmetic, with the same result as
above. This is a consequence of segment length alone, and it is more likely with
machine-generated geometry, where simplification can leave very short segments next
to long ones.

**Deceleration overshoots at low exit speeds.** Covered in
[§8.2](#82-step-timing). The error of the reversed recurrence is largest exactly
where the exit speed is lowest.

The common thread is that none of these crashes. Each produces plausible numbers
that travel through the rest of the system unchallenged and show up as odd
mechanical behavior. The stages rely on a handful of invariants that make them
visible if checked where one stage hands over to the next:

- every speed is finite and non-negative,
- $v_{in}^2 \le v_{max}^2$ for every block,
- $|v_{in,i}^2 - v_{in,i+1}^2| \le 2aL_i$ for every adjacent pair,
- $0 \le i_{acc} \le i_{dec} \le M$ for every prepared block.
- $n \approx v_{in}^2 k_b / 2a$ whenever a block starts, so that $(c, n)$ describes a single speed.

## References

- David Austin, *Generate stepper-motor speed profiles in real time*, Embedded
  Systems Programming, January 2005. The step interval recurrence of
  [§4](#4-stepper-acceleration) and its initial-delay correction.
- Atmel (now Microchip), application note *AVR446: Linear speed control of
  stepper motor*. A companion treatment of the same recurrence.
- **Grbl** (`gnea/grbl`). The origin of the junction deviation model of
  [§6.4](#64-junction-speed-and-junction-deviation) and the reference for the
  backward and forward passes of [§7](#7-propagating-velocity-constraints). `planner.c`
  and `stepper.c` are the relevant files.
- J. E. Bresenham, *Algorithm for computer control of a digital plotter*, IBM
  Systems Journal 4(1), 1965. The line-stepping algorithm of
  [§3.3](#33-bresenham-stepping).
- NIST Digital Library of Mathematical Functions, §5.11. The asymptotic behavior of
  gamma function ratios used to derive the initial-delay correction in
  [§4.4](#44-the-initial-interval).
