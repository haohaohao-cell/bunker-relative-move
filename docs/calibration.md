# Calibrating a tracked chassis

Two numbers have to be measured on the actual robot. Neither can be read off
a datasheet, and both are cheap to get wrong by double digits.

## 1. Effective track width `wheel_track_m`

This is **not** the mechanical distance between the track centres. When a
tracked robot pivots, the tracks scrub sideways; the wheels turn further than
the body rotates. The controller needs the width that makes its own rotation
model agree with the real one, which is always larger than the geometric
value.

Procedure:

1. Clear at least 2 m. Emergency stop in hand. A heavy tracked robot sweeps a
   full circle when it turns in place.
2. Mark the starting heading on the floor with tape, aligned to a straight
   edge of the chassis.
3. Command a pure rotation, e.g. 90 degrees.
4. Measure the **actual** rotation.
5. Back out the width from the wheel travel the odometry reported:

```
W_eff = (dRight - dLeft) / theta_radians
```

Repeat three times. Runs that disagree by more than 2% mean something else is
wrong (slip on a dirty floor, a loose track, a badly measured angle) — fix
that before writing the number into a config.

**Angle precision dominates.** `W_eff` is inversely proportional to the
measured angle, so a 5-degree error at 90 degrees is a 6% error in `W`. A
floor line and a 180-degree turn beat eyeballing.

## 2. Distance scale `distance_scale`

True distance ÷ odometry distance, from a straight run measured with a tape.

```
distance_scale = tape_distance / wheel_distance
```

Two traps:

- **Measure the path, not the chord.** If the robot curves slightly, the
  straight-line distance between start and end is shorter than the distance
  the centre of the robot travelled. Keep the run straight, or accept a small
  systematic bias.
- **Longer is better.** Start and stop transients (acceleration lag, track
  scrub at low speed) are roughly fixed, so they contaminate short runs more.

Three runs, spread under 1%, or find out why.

## 3. Pulses per metre (if your odometry is raw counters)

If the wheel travel arrives as encoder pulses rather than millimetres:

```
wheel_pulses_per_meter = total_pulses / tape_distance
```

- Use the **sum of both sides** over a straight run, or each side separately
  and compare. A large left/right disagreement means the run was not straight
  and you are measuring the curve, not the scale.
- Signs are a per-chassis fact, not a convention. On mirrored gearboxes one
  side counts down while driving forward. Determine it with one straight run
  plus one pivot: the side that reverses relative to the other during a pivot
  is the one that goes backwards.

## 4. Sanity checks before trusting any of it

- Drive forward 1 m: both wheel counters increase by the same sign and roughly
  the same magnitude (within a few percent).
- Pivot left: the left counter decreases, the right increases.
- Command a positive yaw rate and confirm the robot actually turns
  counter-clockwise. If it turns the other way, every heading correction in
  the closed loop diverges instead of converging.
- Stop the robot and confirm the counters stop. A counter that keeps creeping
  while stationary will integrate phantom distance.

## 5. Dead band and stopping distance

Two more numbers that are not in any spec sheet:

- **Dead band.** The smallest speed that actually moves the chassis. Command
  below it and the robot sits still while the controller believes it is
  driving.
- **Stopping distance.** How far the base coasts after a zero command. Divide
  by the speed at that moment to get `stop_lead_s`; without it a heavy robot
  parks past its target every time.
