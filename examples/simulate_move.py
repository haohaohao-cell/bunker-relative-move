#!/usr/bin/env python3
"""Run a closed-loop relative move against a simulated skid-steer chassis.

No robot, no ROS, no CAN. The simulator integrates the commanded
(vx, vyaw) into left/right wheel millimetres, and the same numbers are fed
back into `BunkerPoseTracker` exactly like the driver feeds raw odometry.

    python examples/simulate_move.py
    python examples/simulate_move.py --x 1.5 --angle 180 --track 0.49

Exit code is 0 when the move reports `completed`.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from bunker_relative_move import (  # noqa: E402
    BunkerPoseTracker,
    BunkerRelativeController,
    ControllerError,
    MotionSafety,
    SafetyViolation,
)

DT = 0.02          # 50 Hz, same as the driver command loop
SETTLE_PAD = 0.05  # stop commanding slightly before a phase change


def snap(left_mm: float, right_mm: float, seq: int, age_ms: float = 0.0) -> dict:
    return {
        "wheel_odometry_raw": {
            "left_wheel_mm": left_mm,
            "right_wheel_mm": right_mm,
        },
        "wheel_odometry_seq": seq,
        "wheel_odometry_age_ms": age_ms,
    }


def step_chassis(state: dict, vx: float, vyaw: float, track: float,
                 dt: float) -> None:
    """Advance the simulated chassis by one control tick."""
    v_left = vx - vyaw * track / 2.0
    v_right = vx + vyaw * track / 2.0
    state["left_mm"] += v_left * dt * 1000.0
    state["right_mm"] += v_right * dt * 1000.0
    state["x"] += vx * math.cos(state["yaw"]) * dt
    state["y"] += vx * math.sin(state["yaw"]) * dt
    state["yaw"] = (state["yaw"] + vyaw * dt + math.pi) % (2 * math.pi) - math.pi


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--x", type=float, default=2.0, help="forward metres")
    parser.add_argument("--angle", type=float, default=90.0, help="degrees")
    parser.add_argument("--track", type=float, default=0.49,
                        help="true track width of the simulated chassis")
    parser.add_argument("--scale", type=float, default=1.0,
                        help="odometry distance scale (1.0 = perfect)")
    parser.add_argument("--speed", type=float, default=0.3)
    parser.add_argument("--timeout", type=float, default=120.0)
    args = parser.parse_args()

    tracker = BunkerPoseTracker(args.track, args.scale)
    safety = MotionSafety(args.speed, math.radians(25))
    controller = BunkerRelativeController(
        tracker.update(snap(0, 0, 1), now=0.0),
        args.x, math.radians(args.angle),
        args.speed, 0.08, math.radians(25), math.radians(10),
        now=0.0,
        deadline=args.timeout,
    )

    state = {"x": 0.0, "y": 0.0, "yaw": 0.0, "left_mm": 0.0, "right_mm": 0.0}
    seq, t = 1, 0.0
    last_phase = None

    while t < args.timeout:
        pose = tracker.update(snap(state["left_mm"], state["right_mm"], seq),
                              now=t)
        safety.check(pose, t)
        vx, vyaw, done = controller.step(pose, t)
        if controller.phase != last_phase:
            last_phase = controller.phase
            print(f"t={t:6.2f}s  phase={last_phase:9s} "
                  f"x={pose['x']:5.3f}m yaw={math.degrees(pose['yaw']):6.1f}deg")
        if done:
            break
        step_chassis(state, vx, vyaw, args.track, DT)
        seq += 1
        t += DT

    try:
        controller.step(pose, t)
    except ControllerError as exc:
        print(f"\ncontroller error: {exc}")
        return 1

    result = controller.result()
    print(f"\nphase          {result['phase']}")
    print(f"target         x={args.x} m, angle={args.angle} deg")
    print(f"final pose     x={pose['x']:.3f} m  y={pose['y']:.3f} m  "
          f"yaw={math.degrees(pose['yaw']):.2f} deg")
    print(f"position error {result.get('position_error_m', float('nan')):.3f} m")
    print(f"angle error    {result.get('angle_error_deg', float('nan')):.2f} deg")
    print(f"corrections    {result['corrections']}")
    print(f"sim time       {t:.2f} s")
    return 0 if controller.done else 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (SafetyViolation, ControllerError) as exc:
        print(f"aborted: {type(exc).__name__}: {exc}")
        raise SystemExit(1)
