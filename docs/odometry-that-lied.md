# The odometry frame that lied

A field note on a failure mode worth recognising, because it does not throw,
does not time out, and decodes perfectly.

## The symptom

A closed-loop relative move on a tracked chassis behaved as if the robot
never moved. The odometry frame arrived at ~50 Hz, used the documented CAN
layout, and decoded into:

```
left_wheel_mm  = 1
right_wheel_mm = 0
```

Every time. Before the test, after a 20 cm creep, after a half-metre straight
line, and after the robot had been driven around by hand with the handheld
remote.

The software was not obviously wrong: the feed was fresh, the sequence
counter advanced, the timestamps moved, the safety layer was happy. That is
the trap — **liveness was verified, correctness was not**. Every layer
downstream trusted the numbers because nothing about the transport was
broken.

## What made it diagnosable

Three things, in this order.

**1. An independent measure of "did it really move".**

The chassis also broadcasts its own velocity, separately from the wheel
counters. Integrating that over the commanded window gave ~0.18 m, matching
the 20 cm command. So the robot moved, and the counters did not notice. That
single cross-check split the problem in half: not a command problem, an
odometry problem.

**2. A whole-bus capture, diffed per frame ID.**

Rather than staring at the suspect frame, capture *everything* and ask "which
frame ID changes while the robot drives?".

```
ID     frames   payloads   verdict
0x221     599        101   varies
0x252     599        115   varies       <- motor position counters
0x253     599        114   varies       <- motor position counters
0x311     595          1   CONSTANT     <- documented wheel odometry
0x241     599        256   varies (remote, counter only)
```

One constant frame among a dozen live ones is unambiguous. It also proved
there was no *other* odometry frame hiding on the bus — the usual alternative
explanation ("wrong bus, wrong bitrate, wrong frame") was ruled out rather
than argued about.

**3. Two independent observations of the same constant.**

One capture is an anecdote. Three captures — during a straight line, during a
pivot turn, and during manually driven motion — all showing the same frozen
payload, is a finding.

## The recovery

The motor position counters in the per-motor state frames *do* track wheel
rotation. They are not a substitute for free: they are per-motor, mirrored in
sign depending on gearbox mounting, they reset on chassis power cycle, and
they need a pulses-per-metre constant.

But they work, and they can be integrated into the same "left/right
millimetres" shape the rest of the controller expects, which meant the fix
stayed in one layer:

```yaml
odometry_source: "pulse"          # or "can311"
wheel_pulses_per_meter: 213973.0
left_wheel_motor: 3               # counts down when driving forward
right_wheel_motor: 2
```

Three defensive details that came out of it:

- **Refuse to start without the scale.** A missing constant silently
  produces zero travel, which is exactly the bug being fixed.
- **Discard impossible jumps.** A single frame cannot carry more travel than
  the top speed allows; anything larger is a counter reset. Rebase, do not
  integrate.
- **Keep the broken frame visible.** The raw `0x311` payload is still
  published for diagnostics, so a future firmware fix is easy to spot.

## Lessons that generalise

1. **Fresh is not correct.** Check that a value *changes* when it should, not
   just that frames arrive.
2. **Capture the whole bus, then diff.** It costs one command and replaces a
   lot of speculation.
3. **Find an independent witness.** Any second measurement — chassis
   velocity, a tape measure, a person watching — turns "is this broken?" into
   "which half is broken?".
4. **Fail closed on the value being wrong, not just on the wire being down.**
   The safety checks all passed while the odometry was lying, because they
   watched the transport.
