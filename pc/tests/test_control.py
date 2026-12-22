"""Hardware-free tests of the control logic.

Run:  cd pc && python -m unittest discover -s tests -v
"""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import config as cfg  # noqa: E402
from control import (Controller, Detection, PIDController, SafetyGate,  # noqa: E402
                     WorldFramePredictor, parse_detections, px_error_to_deg)


def det(cx=None, cy=None, conf=0.9):
    cx = cfg.FRAME_WIDTH / 2 if cx is None else cx
    cy = (cfg.FRAME_HEIGHT / 2 + cfg.NOZZLE_OFFSET_Y) if cy is None else cy
    return Detection(16, "dog", conf, cx, cy, (0, 0, 10, 10))


def fake_result(items):
    """items: list of (class_id, conf)"""
    boxes = [SimpleNamespace(conf=[c], cls=[k], xyxy=[[10, 10, 50, 50]]) for k, c in items]
    return SimpleNamespace(boxes=boxes)


class PIDTests(unittest.TestCase):
    def test_proportional_output(self):
        pid = PIDController(0.5, 0, 0, 0, 180)
        self.assertAlmostEqual(pid.update(10.0, 90.0, now=0.0), 5.0)

    def test_integrator_frozen_when_saturated(self):
        pid = PIDController(0, 1.0, 0, 0, 180)
        pid.update(10, 180, now=0.0)
        pid.update(10, 180, now=1.0)       # saturated high, error pushes further
        self.assertEqual(pid._integral, 0.0)
        pid.update(10, 90, now=2.0)        # not saturated -> integrates
        self.assertGreater(pid._integral, 0.0)

    def test_integrator_runs_when_error_points_away_from_saturation(self):
        pid = PIDController(0, 1.0, 0, 0, 180)
        pid.update(-10, 180, now=0.0)
        pid.update(-10, 180, now=1.0)
        self.assertLess(pid._integral, 0.0)


class PredictorTests(unittest.TestCase):
    def test_constant_velocity_extrapolation(self):
        p = WorldFramePredictor(3)
        p.predict(0.0, 0.0)
        az, el = p.predict(1.0, 2.0)
        self.assertAlmostEqual(az, 4.0)
        self.assertAlmostEqual(el, 8.0)

    def test_first_sample_passes_through(self):
        self.assertEqual(WorldFramePredictor(3).predict(5.0, 6.0), (5.0, 6.0))


class ParseTests(unittest.TestCase):
    def test_person_uses_lower_threshold_than_target(self):
        targets, person = parse_detections(fake_result([(0, cfg.PERSON_CONF_THRESHOLD + 0.01)]))
        self.assertTrue(person)
        targets, person = parse_detections(fake_result([(16, cfg.PERSON_CONF_THRESHOLD + 0.01)]))
        self.assertEqual(targets, [])

    def test_low_confidence_person_ignored(self):
        _, person = parse_detections(fake_result([(0, cfg.PERSON_CONF_THRESHOLD - 0.05)]))
        self.assertFalse(person)

    def test_target_classes_only(self):
        targets, _ = parse_detections(fake_result([(2, 0.99), (15, 0.8), (16, 0.7)]))
        self.assertEqual([t.label for t in targets], ["cat", "dog"])


class SafetyGateTests(unittest.TestCase):
    def test_locks_immediately(self):
        g = SafetyGate(hold_s=2.0, clear_frames=3)
        self.assertTrue(g.update(True, 0.0))

    def test_single_missed_frame_does_not_release(self):
        g = SafetyGate(hold_s=2.0, clear_frames=3)
        g.update(True, 0.0)
        self.assertTrue(g.update(False, 0.1))

    def test_needs_both_time_and_frames(self):
        g = SafetyGate(hold_s=2.0, clear_frames=3)
        g.update(True, 0.0)
        for t in (0.1, 0.2, 0.3, 0.4):
            self.assertTrue(g.update(False, t))      # enough frames, too early
        self.assertFalse(g.update(False, 2.5))       # time passed and frames clear

    def test_new_detection_restarts_hold(self):
        g = SafetyGate(hold_s=2.0, clear_frames=2)
        g.update(True, 0.0)
        g.update(False, 1.0)
        g.update(True, 1.5)
        self.assertTrue(g.update(False, 2.5))        # 1.0 s after the last detection only
        self.assertTrue(g.update(False, 3.0))
        self.assertFalse(g.update(False, 3.6))


class ControllerTests(unittest.TestCase):
    def test_converges_and_fires_on_static_target(self):
        c = Controller()
        t, fired = 0.0, False
        # static world target 20 degrees to the right of the home heading (-90)
        target_az = -70.0
        for _ in range(200):
            heading = -c.pan
            dx_px = (target_az - heading) * cfg.FRAME_WIDTH / cfg.CAMERA_FOV_H
            r = c.step([det(cx=cfg.FRAME_WIDTH / 2 + dx_px)], False, t)
            fired = fired or r.fire
            t += 0.1
        self.assertTrue(fired)
        self.assertLess(abs(-c.pan - target_az), 1.0)

    def test_person_blocks_fire_and_motion(self):
        c = Controller()
        pan0, tilt0 = c.pan, c.tilt
        for i in range(20):
            r = c.step([det(cx=900)], True, i * 0.1)
            self.assertFalse(r.fire)
            self.assertTrue(r.locked)
        self.assertEqual((c.pan, c.tilt), (pan0, tilt0))

    def test_never_fires_while_gate_holds(self):
        c = Controller()
        c.step([det()], True, 0.0)
        for i in range(1, 8):                        # person gone, hold still active
            r = c.step([det()], False, i * 0.1)
            self.assertFalse(r.fire)
            self.assertTrue(r.locked)

    def test_fire_needs_stable_frames(self):
        c = Controller()
        results = [c.step([det()], False, i * 0.1) for i in range(cfg.FIRE_STABLE_FRAMES + 1)]
        self.assertFalse(any(r.fire for r in results[:cfg.FIRE_STABLE_FRAMES - 1]))
        self.assertTrue(results[-1].fire)

    def test_returns_home_after_target_lost(self):
        c = Controller()
        for i in range(10):
            c.step([det(cx=900)], False, i * 0.1)
        self.assertNotEqual(c.pan, cfg.PAN_HOME)
        c.step([], False, 1.0 + cfg.LOST_TARGET_TIMEOUT + 0.5)
        self.assertEqual((c.pan, c.tilt), (cfg.PAN_HOME, cfg.TILT_HOME))

    def test_angles_stay_in_limits(self):
        c = Controller()
        for i in range(500):
            c.step([det(cx=cfg.FRAME_WIDTH - 1, cy=cfg.FRAME_HEIGHT - 1)], False, i * 0.05)
        self.assertTrue(cfg.PAN_MIN <= c.pan <= cfg.PAN_MAX)
        self.assertTrue(cfg.TILT_MIN <= c.tilt <= cfg.TILT_MAX)

    def test_px_to_deg(self):
        self.assertAlmostEqual(px_error_to_deg(cfg.FRAME_WIDTH, cfg.FRAME_WIDTH, cfg.CAMERA_FOV_H), cfg.CAMERA_FOV_H)


if __name__ == "__main__":
    unittest.main()
