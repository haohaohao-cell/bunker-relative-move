# bunker-relative-move

[![tests](https://github.com/haohaohao-cell/bunker-relative-move/actions/workflows/tests.yml/badge.svg)](https://github.com/haohaohao-cell/bunker-relative-move/actions/workflows/tests.yml)
[![license: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![python: 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)

Closed-loop relative motion for a skid-steer / tracked robot using **wheel odometry only**.
No GPS, no LiDAR, no SLAM, no IMU. Pure Python, standard library only.

```
go 2.0 m forward in the starting body frame, then turn 90 degrees, then stop.
```

You hand it a distance and an angle. It drives there, verifies that it arrived,
and refuses to claim success when it did not.

```python
from bunker_relative_move import BunkerPoseTracker, BunkerRelativeController, MotionSafety

tracker = BunkerPoseTracker(wheel_track_m=0.49, distance_scale=1.0)
safety  = MotionSafety(speed=0.3, yaw_speed=radians(25))
pose    = tracker.update(snapshot)                 # from your encoder feedback
safety.check(pose, now)
vx, vyaw, done = controller.step(pose, now)        # command the base
```

`wheel_track_m` is the **effective** track width, measured on the robot, not
the datasheet number. See [docs/calibration.md](docs/calibration.md).

## Why this exists

"Drive forward two metres" is trivial if you have a map. The hard case is a
cheap tracked chassis whose only feedback is two wheel counters that lie:

- **Counters reset.** A chassis reboot drops them to zero mid-move.
- **Counters freeze.** Some firmware ships a wheel-odometry CAN frame that
  exists, decodes cleanly, and never changes value. Every closed-loop move
  then sees zero travel and stalls, or worse, runs to its deadline. This is
  not hypothetical — it happened, and the write-up is in
  [docs/odometry-that-lied.md](docs/odometry-that-lied.md).
- **Tracks scrub.** A 56 kg tracked robot pivoting in place does not rotate
  the amount its wheels turned. `wheel_track_m` absorbs that error, which is
  why it must be measured rather than looked up.
- **Feedback goes stale.** CAN comes and goes. Commanding motion against a
  frozen feed is how robots hit walls.

So the interesting part of this project is not the PID loop. It is the
**fail-closed contract**: every way the odometry can be wrong has a named
detector, and the controller reports `error` instead of a false `completed`.

## What it does

| Piece | Responsibility |
|---|---|
| `BunkerPoseTracker` | Integrates left/right wheel millimetres into a body-frame pose. Detects duplicate frames, counter jumps and resets. |
| `MotionSafety` | Latches on stale feedback, odometry jumps, overspeed, tilt and timeout. |
| `BunkerRelativeController` | Two-phase translate → rotate, with bounded overshoot correction and a settle check. |

Behaviour worth knowing:

- **Two bands, not one.** The card accepts 8 cm / 5°, but internally it aims
  at 2 cm / 1.5°. If you aim at the acceptance band, lag and coasting land
  you outside it.
- **Settle is proven from feedback, not from a timer.** The move only advances
  a phase when new odometry frames arrive *and* the counters stop moving.
- **Coasting is predictable.** `stop_lead_s` compensates for the distance the
  base travels after the last zero command.
- **Overshoot is corrected, not hidden.** It may back up at ≤ 0.08 m/s to
  recover a small overshoot. Reverse is never exposed to the caller.
- **No false completion.** If the residual is still outside the band after
  two corrections, the result is `error` with the measured residual.

## Run it

No robot required.

```bash
# 37 unit tests, no dependencies
python -m unittest discover -s tests -v

# full closed-loop move against a simulated chassis
python examples/simulate_move.py
python examples/simulate_move.py --x 1.5 --angle 180 --track 0.49
```

```
$ python examples/simulate_move.py
t=  0.00s  phase=translate x=0.000m yaw=   0.0deg
t=  8.60s  phase=rotate    x=1.980m yaw=   0.0deg
t= 13.38s  phase=done      x=1.980m yaw=  88.7deg

position error 0.020 m
angle error    1.34 deg
```

## Scope and limits

This is a motion primitive, not navigation. It deliberately has no map, no
absolute frame, no obstacle avoidance and no lateral motion. It assumes flat
ground and a calibrated chassis. It will happily drive into something if you
ask it to — the acceptance band is about accuracy, not safety.

The simulator is kinematic: it does not model track slip, so a passing
simulation means the control logic is sane, not that your robot is
calibrated. That part is done with a tape measure.

## Provenance

Written for an AgileX **Bunker Mini 2.0** and shipped as a driver card in
[`4paradigm/phanthymotus-driver`](https://github.com/4paradigm/phanthymotus-driver)
(PR #639). This repository is the standalone, robot-free core: the same
algorithm with the ROS/CAN/MCP plumbing left out, so it can be read, tested
and reused on any differential or skid-steer base.

## 中文简介

只用左右轮里程计的闭环相对位移控制：走 x 米、转 θ 度，全程闭环，并且在
数据不可信时**拒绝报成功**。零依赖纯 Python，37 个单元测试不需要机器人和
ROS 就能跑。有效轮距必须实测，不能抄数据手册——履带原地转向会打滑，标称值
和闭环要的值差得很远。

## License

MIT. See [LICENSE](LICENSE).
