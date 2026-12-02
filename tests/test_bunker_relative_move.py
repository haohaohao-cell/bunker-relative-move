"""Unit tests for the relative-move math layer.

No ROS, no CAN, no robot. Run from the repository root:

    python -m unittest discover -s tests -v
"""

from __future__ import annotations

import math
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from bunker_relative_move import (  # noqa: E402
    BunkerPoseTracker,
    BunkerRelativeController,
    ControllerError,
    ControllerStalled,
    FeedbackMissing,
    MotionSafety,
    OdomReset,
    PositionResidual,
    SafetyViolation,
    wrap,
)


def snap(left_mm: float, right_mm: float, *, seq: int, age_ms: float = 0.0) -> dict:
    return {
        "wheel_odometry_raw": {
            "left_wheel_mm": left_mm,
            "right_wheel_mm": right_mm,
        },
        "wheel_odometry_seq": seq,
        "wheel_odometry_age_ms": age_ms,
    }


def pose(x: float = 0.0, y: float = 0.0, yaw: float = 0.0,
         *, stamp: float = 0.0, speed: float = 0.0, yaw_rate: float = 0.0,
         generation: int = 0, roll: float = 0.0, pitch: float = 0.0) -> dict:
    return {
        "x": x, "y": y, "yaw": yaw,
        "odom_yaw": wrap(yaw), "raw_yaw": wrap(yaw),
        "odom_stamp": stamp, "odom_generation": generation,
        "speed": speed, "yaw_rate": yaw_rate, "angular_speed": abs(yaw_rate),
        "roll": roll, "pitch": pitch,
    }


# ---------------------------------------------------------------------------
# Tracker
# ---------------------------------------------------------------------------


class TrackerTests(unittest.TestCase):
    def test_straight_one_metre(self):
        tracker = BunkerPoseTracker(0.575)
        tracker.update(snap(0, 0, seq=1), now=0.0)
        result = tracker.update(snap(1000, 1000, seq=2), now=1.0)
        self.assertAlmostEqual(result["x"], 1.0, places=6)
        self.assertAlmostEqual(result["y"], 0.0, places=6)
        self.assertAlmostEqual(result["yaw"], 0.0, places=6)
        self.assertAlmostEqual(result["speed"], 1.0, places=6)
        self.assertAlmostEqual(result["odom_yaw"], 0.0, places=6)

    def test_90_degree_turn(self):
        tracker = BunkerPoseTracker(0.575)
        tracker.update(snap(0, 0, seq=1), now=0.0)
        result = tracker.update(snap(0, 903, seq=2), now=1.0)
        # 903 mm / 575 mm = 1.570435 rad; close enough to 90 deg, but not
        # exactly pi/2 (the exact 90-degree differential is 903.2 mm).
        self.assertAlmostEqual(result["yaw"], math.pi / 2, delta=1e-3)
        d_theta = 0.903 / 0.575
        half = d_theta / 2.0
        ds = 0.903 / 2.0
        self.assertAlmostEqual(result["x"], ds * math.cos(half), places=6)
        self.assertAlmostEqual(result["y"], ds * math.sin(half), places=6)
        self.assertAlmostEqual(result["yaw_rate"], math.pi / 2, delta=1e-3)

    def test_duplicate_sequence_is_not_integrated_twice(self):
        tracker = BunkerPoseTracker(0.575)
        tracker.update(snap(0, 0, seq=1), now=0.0)
        tracker.update(snap(1000, 1000, seq=2), now=1.0)
        first = tracker.snapshot()
        second = tracker.update(snap(1000, 1000, seq=2), now=2.0)
        self.assertAlmostEqual(first["x"], second["x"], places=9)
        self.assertEqual(first["odom_stamp"], second["odom_stamp"])
        self.assertGreater(second["feedback_age_s"], 0.0)

    def test_distance_scale(self):
        tracker = BunkerPoseTracker(0.575, distance_scale=1.1, max_delta_m=2.0)
        tracker.update(snap(0, 0, seq=1), now=0.0)
        result = tracker.update(snap(1000, 1000, seq=2), now=1.0)
        self.assertAlmostEqual(result["x"], 1.1, places=6)

    def test_counter_jump_resets_and_raises(self):
        tracker = BunkerPoseTracker(0.575)
        tracker.update(snap(0, 0, seq=1), now=0.0)
        with self.assertRaises(OdomReset) as ctx:
            tracker.update(snap(2000, 2000, seq=2), now=1.0)
        self.assertEqual(ctx.exception.generation, 1)
        result = tracker.snapshot()
        self.assertAlmostEqual(result["x"], 0.0)
        self.assertAlmostEqual(result["y"], 0.0)
        self.assertEqual(result["odom_generation"], 1)

    def test_missing_raw_feedback(self):
        tracker = BunkerPoseTracker(0.575)
        with self.assertRaises(FeedbackMissing):
            tracker.update({"wheel_odometry_seq": 1, "wheel_odometry_age_ms": 0})

    def test_missing_seq_requires_can_runtime_change(self):
        tracker = BunkerPoseTracker(0.575)
        with self.assertRaises(FeedbackMissing):
            tracker.update({
                "wheel_odometry_raw": {"left_wheel_mm": 0, "right_wheel_mm": 0},
                "wheel_odometry_age_ms": 0,
            })

    def test_invalid_track_width(self):
        with self.assertRaises(ValueError):
            BunkerPoseTracker(0.0)

class SafetyTests(unittest.TestCase):
    def make(self) -> MotionSafety:
        return MotionSafety(0.3, math.radians(25.0))

    def test_valid_pose_passes(self):
        safety = self.make()
        safety.check(pose(stamp=0.1), now=0.1)

    def test_stale_feedback(self):
        safety = self.make()
        with self.assertRaises(SafetyViolation) as ctx:
            safety.check(pose(stamp=0.0), now=0.6)
        self.assertEqual(ctx.exception.reason, "feedback_stale")

    def test_position_jump(self):
        safety = self.make()
        safety.check(pose(stamp=0.0), now=0.0)
        with self.assertRaises(SafetyViolation) as ctx:
            safety.check(pose(x=0.5, stamp=0.1), now=0.1)
        self.assertEqual(ctx.exception.reason, "position_jump")

    def test_heading_jump(self):
        safety = self.make()
        safety.check(pose(stamp=0.0), now=0.0)
        with self.assertRaises(SafetyViolation) as ctx:
            safety.check(pose(yaw=1.0, stamp=0.1), now=0.1)
        self.assertEqual(ctx.exception.reason, "attitude_jump")

    def test_odom_generation_change(self):
        safety = self.make()
        safety.check(pose(stamp=0.0, generation=0), now=0.0)
        with self.assertRaises(SafetyViolation) as ctx:
            safety.check(pose(stamp=0.1, generation=1), now=0.1)
        self.assertEqual(ctx.exception.reason, "odom_reset")

    def test_linear_overspeed_is_sustained(self):
        safety = self.make()
        with self.assertRaises(SafetyViolation) as ctx:
            for tick in range(5):
                safety.check(pose(speed=1.0, stamp=tick * 0.1), now=tick * 0.1)
        self.assertEqual(ctx.exception.reason, "linear_overspeed")

    def test_nonfinite_feedback(self):
        safety = self.make()
        with self.assertRaises(SafetyViolation) as ctx:
            safety.check(pose(x=float("nan")), now=0.0)
        self.assertEqual(ctx.exception.reason, "feedback_invalid")

    def test_tilt_is_inactive_without_imu(self):
        safety = self.make()
        safety.check(pose(stamp=0.0, roll=0.0, pitch=0.0), now=0.0)


# ---------------------------------------------------------------------------
# Controller
# ---------------------------------------------------------------------------


class Sim:
    """Differential robot for controller tests.

    Default is ideal (no slip, no lag). ``tau`` adds a first-order velocity
    lag and the dead bands drop small commands, as a heavy tracked base does.
    """

    def __init__(self, tau: float = 0.0, lin_deadband: float = 0.0,
                 yaw_deadband: float = 0.0):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.speed = 0.0
        self.yaw_rate = 0.0
        self.vx = 0.0
        self.stamp = 0.0
        self.tau = tau
        self.lin_deadband = lin_deadband
        self.yaw_deadband = yaw_deadband

    def pose(self) -> dict:
        result = pose(self.x, self.y, self.yaw, stamp=self.stamp,
                      speed=self.speed, yaw_rate=self.yaw_rate)
        result["vx"] = self.vx
        return result

    def apply(self, vx: float, vyaw: float, dt: float = 0.05) -> None:
        if abs(vx) < self.lin_deadband:
            vx = 0.0
        if abs(vyaw) < self.yaw_deadband:
            vyaw = 0.0
        if self.tau > 0:
            k = min(1.0, dt / self.tau)
            vx = self.vx + (vx - self.vx) * k
            vyaw = self.yaw_rate + (vyaw - self.yaw_rate) * k
        mid = self.yaw + vyaw * dt / 2.0
        self.x += vx * dt * math.cos(mid)
        self.y += vx * dt * math.sin(mid)
        self.yaw += vyaw * dt
        self.vx = vx
        self.speed = abs(vx)
        self.yaw_rate = vyaw
        self.stamp += dt

    def coast(self, seconds: float = 1.5) -> None:
        for _ in range(int(seconds / 0.05)):
            self.apply(0.0, 0.0)


def run(controller: BunkerRelativeController, sim: Sim,
        max_steps: int = 4000, dt: float = 0.05) -> None:
    for _ in range(max_steps):
        vx, vyaw, done = controller.step(sim.pose(), sim.stamp)
        if done:
            return
        sim.apply(vx, vyaw, dt)
    raise AssertionError("controller did not converge")


def make_controller(sim: Sim, x: float, angle_deg: float,
                    *, sign: int = 1, **kwargs) -> BunkerRelativeController:
    return BunkerRelativeController(
        sim.pose(), x, math.radians(angle_deg) * sign,
        0.3, 0.08, math.radians(25.0), math.radians(10.0), sim.stamp, **kwargs,
    )


def final_error(controller: BunkerRelativeController, sim: Sim) -> tuple[float, float]:
    """Ground-truth error after the plant has coasted to rest."""
    sim.coast()
    position = math.hypot(controller.target_x - sim.x, controller.target_y - sim.y)
    angle = abs(math.degrees(wrap(controller.target_yaw - sim.yaw)))
    return position, angle


# Aim band is 2 cm / 1.5 deg; allow a little discretization slack.
AIM_POS = 0.025
AIM_DEG = 2.0


class ControllerTests(unittest.TestCase):
    def test_noop(self):
        sim = Sim()
        controller = make_controller(sim, 0.0, 0.0)
        self.assertTrue(controller.done)
        self.assertEqual(controller.step(sim.pose(), 0.0), (0.0, 0.0, True))

    def test_forward_half_metre(self):
        sim = Sim()
        controller = make_controller(sim, 0.5, 0.0)
        run(controller, sim)
        self.assertLessEqual(controller.error["position_error_m"], 0.08)
        self.assertLessEqual(abs(math.degrees(wrap(sim.yaw))), 5.0)

    def test_forward_one_metre(self):
        sim = Sim()
        controller = make_controller(sim, 1.0, 0.0)
        run(controller, sim)
        self.assertLessEqual(controller.error["position_error_m"], 0.08)

    def test_pure_turn_90_left(self):
        sim = Sim()
        controller = make_controller(sim, 0.0, 90.0, sign=1)
        run(controller, sim)
        self.assertLessEqual(abs(math.degrees(wrap(sim.yaw - math.pi / 2))), 5.0)
        self.assertLessEqual(controller.error["position_error_m"], 0.08)

    def test_pure_turn_90_right(self):
        sim = Sim()
        controller = make_controller(sim, 0.0, 90.0, sign=-1)
        run(controller, sim)
        self.assertLessEqual(abs(math.degrees(wrap(sim.yaw + math.pi / 2))), 5.0)

    def test_forward_then_turn(self):
        sim = Sim()
        controller = make_controller(sim, 0.5, 90.0, sign=1)
        run(controller, sim)
        self.assertLessEqual(controller.error["position_error_m"], 0.08)
        self.assertLessEqual(
            abs(math.degrees(wrap(sim.yaw - math.pi / 2))), 5.0)

    def test_half_turn_left_keeps_direction(self):
        sim = Sim()
        controller = make_controller(sim, 0.0, 180.0, sign=1)
        run(controller, sim)
        self.assertLessEqual(abs(math.degrees(wrap(sim.yaw - math.pi))), 5.0)

    def test_half_turn_right_keeps_direction(self):
        sim = Sim()
        controller = make_controller(sim, 0.0, 180.0, sign=-1)
        run(controller, sim)
        self.assertLessEqual(abs(math.degrees(wrap(sim.yaw + math.pi))), 5.0)

    def test_stall_is_detected(self):
        sim = Sim()
        controller = make_controller(sim, 1.0, 0.0)
        controller.stall_s = 10.0
        with self.assertRaises(ControllerStalled):
            for tick in range(300):
                controller.step(sim.pose(), tick * 0.05)

    def test_deadline_is_enforced(self):
        sim = Sim()
        controller = make_controller(sim, 1.0, 0.0)
        controller.deadline = 0.2
        with self.assertRaises(ControllerError) as ctx:
            controller.step(sim.pose(), 0.3)
        self.assertEqual(ctx.exception.reason, "timeout")

    def test_negative_x_is_rejected(self):
        sim = Sim()
        with self.assertRaises(ValueError):
            BunkerRelativeController(
                sim.pose(), -0.5, 0.0, 0.3, 0.08,
                math.radians(25.0), math.radians(10.0), 0.0)

    def test_reopen_after_stop(self):
        sim = Sim()
        controller = make_controller(sim, 0.0, 90.0)
        controller.done, controller.phase = True, "done"
        # On goal: nothing to do.
        self.assertFalse(controller.reopen(pose(0.0, 0.0, math.radians(90)), 1.0))
        # Heading drifted after stopping: back to rotate, one correction spent.
        self.assertTrue(controller.reopen(pose(0.0, 0.0, math.radians(80)), 2.0))
        self.assertEqual((controller.phase, controller.corrections, controller.done),
                         ("rotate", 1, False))
        # Position drifted: back to translate.
        self.assertTrue(controller.reopen(pose(0.2, 0.0, math.radians(90)), 3.0))
        self.assertEqual(controller.phase, "translate")
        # Budget (2) exhausted: report the residual instead of claiming success.
        with self.assertRaises(PositionResidual):
            controller.reopen(pose(0.2, 0.0, math.radians(90)), 4.0)


GOALS = [(0.5, 0), (1.0, 0), (2.0, 0), (0.0, 30), (0.0, 90), (0.5, 90), (0.0, 180)]


class ConvergenceTests(unittest.TestCase):
    """The final error must sit well inside 8 cm / 5 deg, not on its edge."""

    @staticmethod
    def run_like_device(controller, sim):
        """Mirror device._run_relative: run, stop and coast, re-check."""
        while True:
            run(controller, sim)
            sim.coast()
            if not controller.reopen(sim.pose(), sim.stamp):
                return

    def check(self, sim_kwargs, controller_kwargs=None, pos_max=AIM_POS, deg_max=AIM_DEG):
        corrections = 0
        for x, angle in GOALS:
            for sign in (1, -1):
                with self.subTest(x=x, angle=angle, sign=sign):
                    sim = Sim(**sim_kwargs)
                    controller = make_controller(sim, x, angle, sign=sign,
                                                 **(controller_kwargs or {}))
                    self.run_like_device(controller, sim)
                    position, heading = final_error(controller, sim)
                    self.assertLessEqual(position, pos_max)
                    self.assertLessEqual(heading, deg_max)
                    corrections += controller.corrections
        return corrections

    def test_ideal_plant_lands_in_aim_band(self):
        self.assertEqual(self.check({}), 0)

    def test_lag_and_dead_band_land_in_aim_band(self):
        self.assertEqual(
            self.check({"tau": 0.3, "lin_deadband": 0.04, "yaw_deadband": math.radians(8)}), 0)

    def test_heavy_lag_needs_stop_lead_to_reach_aim_band(self):
        heavy = {"tau": 0.5, "lin_deadband": 0.07, "yaw_deadband": math.radians(9.5)}
        # Without prediction the heading coasts past 5 deg; the post-stop
        # re-check catches it, at the cost of correction cycles.
        self.assertGreater(self.check(heavy, pos_max=0.08, deg_max=5.0), 0)
        # A calibrated stop_lead_s lands in the aim band first time.
        self.assertEqual(self.check(heavy, {"stop_lead_s": 0.5}), 0)

    def test_dead_band_above_min_speed_is_reported_as_stalled(self):
        # Commands below 0.09 m/s are swallowed but creep speed is 0.08: the
        # base cannot close the last 11 cm. Report it, never claim success.
        sim = Sim(lin_deadband=0.09)
        controller = make_controller(sim, 0.5, 0.0)
        with self.assertRaises(ControllerStalled):
            run(controller, sim)

    def test_raising_min_speed_beats_a_larger_dead_band(self):
        # The calibration remedy for the case above: raise min_speed_m_s
        # above the measured dead band and the move converges again.
        sim = Sim(lin_deadband=0.09)
        controller = BunkerRelativeController(
            sim.pose(), 0.5, 0.0, 0.3, 0.12, math.radians(25.0),
            math.radians(10.0), sim.stamp)
        self.assertEqual(controller.creep_speed, 0.12)
        self.assertEqual(controller.reverse_creep_speed, 0.08)
        run(controller, sim)
        position, _ = final_error(controller, sim)
        self.assertLessEqual(position, 0.08)

    def test_holds_inside_tolerance_when_aim_band_is_unreachable(self):
        # Stuck 5 cm short (inside 8 cm, outside the 2 cm aim band): after
        # creep_s the controller holds, settles and moves on to rotate.
        sim = Sim()
        controller = make_controller(sim, 1.0, 90.0)
        stuck = pose(0.95, 0.0, 0.0)
        t = 0.0
        while controller.phase == "translate":
            stuck["odom_stamp"] = t
            vx, _, _ = controller.step(stuck, t)
            t += 0.05
            self.assertLess(t, controller.creep_s + controller.settle_s + 0.5)
        self.assertEqual(controller.phase, "rotate")
        self.assertGreaterEqual(t, controller.creep_s)

    def test_hold_is_released_if_error_leaves_tolerance(self):
        sim = Sim()
        controller = make_controller(sim, 1.0, 0.0)
        near = pose(0.99, 0.0, 0.0, stamp=1.0)
        controller.step(near, 1.0)
        self.assertTrue(controller.holding)
        far = pose(0.85, 0.0, 0.0, stamp=1.05, speed=0.1)
        vx, _, done = controller.step(far, 1.05)
        self.assertFalse(controller.holding)
        self.assertGreater(vx, 0.0)
        self.assertFalse(done)

    def test_creep_floor_inside_tolerance(self):
        sim = Sim()
        controller = make_controller(sim, 1.0, 0.0)
        # 5 cm short: proportional term alone (0.04 m/s) would sit in the dead
        # band; the command is floored at the creep speed.
        vx, _, _ = controller.step(pose(0.95, 0.0, 0.0, stamp=1.0), 1.0)
        self.assertAlmostEqual(vx, 0.08)

    def test_invalid_aim_settings(self):
        sim = Sim()
        for kwargs in ({"aim_position": 0.1}, {"aim_angle": math.radians(6)},
                       {"aim_position": 0.0}, {"creep_s": 0.0}, {"stop_lead_s": -0.1}):
            with self.subTest(**kwargs), self.assertRaises(ValueError):
                make_controller(sim, 1.0, 0.0, **kwargs)


if __name__ == "__main__":
    unittest.main(verbosity=2)
