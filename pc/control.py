"""Control logic of the animal deterrent system.

Pure Python (no camera, serial or neural network imports), so the whole
decision chain can be tested without hardware.

    detections -> SafetyGate -> target selection -> world-frame prediction
    -> PID (pan, tilt) -> firing decision -> StepResult
"""
from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass, field

import config as cfg


# =====================================================================
# Data types
# =====================================================================

@dataclass
class Detection:
    class_id: int
    label: str
    conf: float
    cx: float
    cy: float
    box: tuple[int, int, int, int]


@dataclass
class StepResult:
    pan: float
    tilt: float
    fire: bool
    locked: bool                      # safety lock active (person present / hold)
    target: Detection | None = None
    aim_px: tuple[float, float] | None = None   # predicted aim point in image pixels


def clamp(v: float, lo: float, hi: float) -> float:
    return min(max(v, lo), hi)


def px_error_to_deg(err_px: float, frame_size: int, fov_deg: float) -> float:
    """Convert a pixel error to an angular error using the camera FOV."""
    return err_px * (fov_deg / frame_size)


def parse_detections(result) -> tuple[list[Detection], bool]:
    """Split YOLO output into deterrable targets and a person-present flag.

    A person counts at PERSON_CONF_THRESHOLD, a target only at CONF_THRESHOLD.
    """
    targets: list[Detection] = []
    person_present = False
    for box in result.boxes:
        conf = float(box.conf[0])
        class_id = int(box.cls[0])
        if class_id == cfg.PERSON_CLASS_ID:
            if conf >= cfg.PERSON_CONF_THRESHOLD:
                person_present = True
            continue
        if conf < cfg.CONF_THRESHOLD:
            continue
        if class_id in cfg.TARGET_CLASSES:
            x1, y1, x2, y2 = (int(v) for v in box.xyxy[0])
            targets.append(Detection(class_id, cfg.TARGET_CLASSES[class_id], conf,
                                     (x1 + x2) / 2.0, (y1 + y2) / 2.0, (x1, y1, x2, y2)))
    return targets, person_present


# =====================================================================
# PID controller with anti-windup
# =====================================================================

class PIDController:
    """Discrete-time PID controller with conditional anti-windup.

    The integrator is frozen whenever the actuator output is saturated.
    `now` can be passed to update() so tests and simulations are deterministic.
    """

    def __init__(self, kp: float, ki: float, kd: float,
                 output_min: float, output_max: float, clock=time.monotonic) -> None:
        self.kp, self.ki, self.kd = kp, ki, kd
        self.output_min, self.output_max = output_min, output_max
        self._clock = clock
        self._integral = 0.0
        self._prev_error: float | None = None
        self._prev_time: float | None = None

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = None
        self._prev_time = None

    def update(self, error: float, current_output: float, now: float | None = None) -> float:
        """Return the control correction (degrees) for the given error."""
        now = self._clock() if now is None else now
        dt = (now - self._prev_time) if self._prev_time is not None else 0.0
        self._prev_time = now

        p_term = self.kp * error
        d_term = 0.0
        if self._prev_error is not None and dt > 0:
            d_term = self.kd * (error - self._prev_error) / dt
        self._prev_error = error

        saturated_high = current_output >= self.output_max and error > 0
        saturated_low = current_output <= self.output_min and error < 0
        if dt > 0 and not (saturated_high or saturated_low):
            self._integral += error * dt
        return p_term + self.ki * self._integral + d_term


# =====================================================================
# Predictive aiming (world frame)
# =====================================================================

class WorldFramePredictor:
    """Constant-velocity extrapolation of the target's WORLD angles.

    The inputs are the target azimuth/elevation in a fixed world frame, i.e.
    the camera heading is already added to the in-image angular offset. This
    removes the camera's own motion from the velocity estimate. (Extrapolating
    image coordinates, as the first version did, feeds the camera motion back
    into the loop and makes it unstable; see thesis section 7.4.)
    """

    def __init__(self, lookahead_frames: int) -> None:
        self.lookahead = lookahead_frames
        self._hist: deque[tuple[float, float]] = deque(maxlen=2)

    def reset(self) -> None:
        self._hist.clear()

    def predict(self, az: float, el: float, pan: float = 0.0, tilt: float = 0.0) -> tuple[float, float]:
        self._hist.append((az, el))
        if len(self._hist) < 2:
            return az, el
        (a0, e0), (a1, e1) = self._hist
        return a1 + (a1 - a0) * self.lookahead, e1 + (e1 - e0) * self.lookahead


# =====================================================================
# Safety gate (person exclusion with hysteresis)
# =====================================================================

class SafetyGate:
    """Latches a lock while a person is (or was recently) visible.

    Lock on: immediately, on a single detection above the person threshold.
    Lock off: only after PERSON_HOLD_S seconds AND PERSON_CLEAR_FRAMES
    consecutive person-free frames. A missed detection in a single frame
    therefore cannot release the lock.
    """

    def __init__(self, hold_s: float = cfg.PERSON_HOLD_S,
                 clear_frames: int = cfg.PERSON_CLEAR_FRAMES) -> None:
        self.hold_s = hold_s
        self.clear_frames = clear_frames
        self.locked = False
        self._last_person: float | None = None
        self._clear = 0

    def update(self, person_present: bool, now: float) -> bool:
        if person_present:
            self.locked = True
            self._last_person = now
            self._clear = 0
        elif self.locked:
            self._clear += 1
            if self._clear >= self.clear_frames and (self._last_person is None or now - self._last_person >= self.hold_s):
                self.locked = False
        return self.locked


# =====================================================================
# Controller
# =====================================================================

class Controller:
    """One call of step() per processed camera frame."""

    def __init__(self, predictor=None, gate: SafetyGate | None = None) -> None:
        self.pid_pan = PIDController(cfg.PID_KP, cfg.PID_KI, cfg.PID_KD, cfg.PAN_MIN, cfg.PAN_MAX)
        self.pid_tilt = PIDController(cfg.PID_KP, cfg.PID_KI, cfg.PID_KD, cfg.TILT_MIN, cfg.TILT_MAX)
        self.predictor = predictor if predictor is not None else WorldFramePredictor(cfg.PRED_FRAMES)
        self.gate = gate if gate is not None else SafetyGate()
        self.pan = float(cfg.PAN_HOME)
        self.tilt = float(cfg.TILT_HOME)
        self.on_target_frames = 0
        self.last_target_time: float | None = None
        self.cx0 = cfg.FRAME_WIDTH / 2.0
        self.cy0 = cfg.FRAME_HEIGHT / 2.0 + cfg.NOZZLE_OFFSET_Y   # aim point compensates the nozzle offset

    def _reset_tracking(self) -> None:
        self.pid_pan.reset()
        self.pid_tilt.reset()
        self.predictor.reset()
        self.on_target_frames = 0

    def step(self, targets: list[Detection], person_present: bool, now: float,
             pan_meas: float | None = None, tilt_meas: float | None = None) -> StepResult:
        """Process one frame.

        pan_meas / tilt_meas: the camera heading angles at the time the frame was
        captured, if a measurement exists (servo feedback, encoder, IMU). Without
        them the controller uses its own last command, which is only an
        approximation (hobby servos give no feedback and lag behind the command).
        """
        locked = self.gate.update(person_present, now)
        if locked:
            # Safety first: no motion, no fire, tracking state cleared.
            self._reset_tracking()
            return StepResult(self.pan, self.tilt, False, True)

        if not targets:
            self.on_target_frames = 0
            self.predictor.reset()
            if self.last_target_time is None or now - self.last_target_time > cfg.LOST_TARGET_TIMEOUT:
                if (self.pan, self.tilt) != (cfg.PAN_HOME, cfg.TILT_HOME):
                    self._reset_tracking()
                    self.pan, self.tilt = float(cfg.PAN_HOME), float(cfg.TILT_HOME)
            return StepResult(self.pan, self.tilt, False, False)

        target = max(targets, key=lambda d: d.conf)
        self.last_target_time = now

        # Target position in the world frame: camera heading + in-image offset.
        # Heading is -pan (pan decreases for a target to the right) and +tilt.
        pan_h = self.pan if pan_meas is None else pan_meas
        tilt_h = self.tilt if tilt_meas is None else tilt_meas
        az = -pan_h + px_error_to_deg(target.cx - self.cx0, cfg.FRAME_WIDTH, cfg.CAMERA_FOV_H)
        el = tilt_h + px_error_to_deg(target.cy - self.cy0, cfg.FRAME_HEIGHT, cfg.CAMERA_FOV_V)
        az_p, el_p = self.predictor.predict(az, el, pan_h, tilt_h)

        half_h, half_v = cfg.CAMERA_FOV_H / 2.0, cfg.CAMERA_FOV_V / 2.0
        err_pan = clamp(az_p + pan_h, -half_h, half_h)
        err_tilt = clamp(el_p - tilt_h, -half_v, half_v)

        self.pan -= self.pid_pan.update(err_pan, self.pan, now)
        self.tilt += self.pid_tilt.update(err_tilt, self.tilt, now)
        self.pan = clamp(self.pan, cfg.PAN_MIN, cfg.PAN_MAX)
        self.tilt = clamp(self.tilt, cfg.TILT_MIN, cfg.TILT_MAX)

        err_px_x = err_pan * cfg.FRAME_WIDTH / cfg.CAMERA_FOV_H
        err_px_y = err_tilt * cfg.FRAME_HEIGHT / cfg.CAMERA_FOV_V
        if (err_px_x ** 2 + err_px_y ** 2) ** 0.5 <= cfg.FIRE_ERROR_PX:
            self.on_target_frames += 1
        else:
            self.on_target_frames = 0
        fire = self.on_target_frames >= cfg.FIRE_STABLE_FRAMES

        aim = (self.cx0 + err_px_x, self.cy0 + err_px_y)
        return StepResult(self.pan, self.tilt, fire, False, target, aim)
