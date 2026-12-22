"""
Intelligent Machine-Vision-Based Animal Deterrent System
=========================================================
Author: Szatmari Zalan (AOLGK8)
SZTE TTIK - BProf Thesis, 2025

Pipeline:
    Camera -> YOLO11 detection -> safety gate -> target selection
    -> world-frame predictive aiming -> PID control (pan/tilt)
    -> serial command -> Arduino Uno
    (decision logic: control.py, constants: config.py)

Serial protocol (115200 baud, ASCII line):
    "PAN,TILT,FIRE\n"   e.g. "92,101,1\n"
    PAN / TILT : servo angles in degrees [0..180]
    FIRE       : 1 = laser + pump active, 0 = idle

Safety: if a person is detected above PERSON_CONF_THRESHOLD the system
immediately disarms and stays disarmed until the person has been absent for
PERSON_HOLD_S seconds and PERSON_CLEAR_FRAMES consecutive frames.
"""

from __future__ import annotations

import sys
import time
from dataclasses import dataclass, field

import cv2
from ultralytics import YOLO

import config as cfg
from control import Controller, parse_detections

try:
    import serial  # pyserial
except ImportError:
    serial = None

WINDOW_NAME = "Allat-riaszto | q = kilepes"


# =====================================================================
# Serial link (with hardware-free test mode)
# =====================================================================

class SerialLink:
    """Sends 'PAN,TILT,FIRE\\n' commands; in test mode only logs them.

    Identical commands are not resent immediately, but a heartbeat repeats the
    last command every HEARTBEAT_S seconds so that the Arduino watchdog (2 s)
    does not trigger while the head is simply holding a steady aim.
    """

    HEARTBEAT_S = 0.5

    def __init__(self, port: str, baud: int, test_mode: bool) -> None:
        self.test_mode = test_mode
        self._conn = None
        self._last_cmd: str | None = None
        self._last_sent = 0.0
        if not test_mode:
            if serial is None:
                raise RuntimeError("pyserial is not installed (pip install pyserial)")
            self._conn = serial.Serial(port, baud, timeout=0.05)
            time.sleep(2.0)  # Arduino auto-resets on serial open
            print(f"[SERIAL] Connected: {port} @ {baud} baud")
        else:
            print("[SERIAL] TEST MODE - commands are printed, no hardware needed")

    def send(self, pan: int, tilt: int, fire: bool) -> None:
        cmd = f"{pan},{tilt},{int(fire)}\n"
        now = time.monotonic()
        if cmd == self._last_cmd and now - self._last_sent < self.HEARTBEAT_S:
            return  # do not flood the UART with identical commands
        self._last_cmd = cmd
        self._last_sent = now
        if self.test_mode:
            print(f"[SERIAL:TEST] -> {cmd.strip()}")
        else:
            assert self._conn is not None
            self._conn.write(cmd.encode("ascii"))

    def close(self) -> None:
        if self._conn is not None:
            try:
                self._last_cmd = None
                self.send(cfg.PAN_HOME, cfg.TILT_HOME, False)
                time.sleep(0.1)
            finally:
                self._conn.close()


# =====================================================================
# Runtime statistics
# =====================================================================

@dataclass
class Stats:
    frames: int = 0
    started: float = field(default_factory=time.monotonic)
    latencies_ms: list[float] = field(default_factory=list)

    def add(self, latency_ms: float) -> None:
        self.frames += 1
        self.latencies_ms.append(latency_ms)

    @property
    def fps(self) -> float:
        elapsed = time.monotonic() - self.started
        return self.frames / elapsed if elapsed > 0 else 0.0

    @property
    def avg_latency(self) -> float:
        return sum(self.latencies_ms) / len(self.latencies_ms) if self.latencies_ms else 0.0

    def summary(self) -> str:
        lat = sorted(self.latencies_ms)
        p95 = lat[int(0.95 * (len(lat) - 1))] if lat else 0.0
        return (
            "\n===== Run summary =====\n"
            f"Frames processed : {self.frames}\n"
            f"Average FPS      : {self.fps:.1f}\n"
            f"Avg YOLO latency : {self.avg_latency:.1f} ms\n"
            f"p95 YOLO latency : {p95:.1f} ms\n"
            f"Max YOLO latency : {max(lat, default=0):.1f} ms\n"
            "=======================\n"
        )


# =====================================================================
# Main loop
# =====================================================================

def main() -> int:
    print("[INIT] Loading YOLO11 model...")
    model = YOLO(cfg.MODEL_PATH)

    cap = cv2.VideoCapture(cfg.CAMERA_INDEX)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.FRAME_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.FRAME_HEIGHT)
    if not cap.isOpened():
        print("[ERROR] Camera could not be opened.")
        return 1

    link = SerialLink(cfg.SERIAL_PORT, cfg.SERIAL_BAUD, cfg.TESZT_MOD)
    ctrl = Controller()
    stats = Stats()
    was_locked = False

    print("[RUN] Press 'q' in the video window to quit.")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("[ERROR] Frame grab failed.")
                break

            t0 = time.perf_counter()
            result = model(frame, verbose=False)[0]
            latency_ms = (time.perf_counter() - t0) * 1000.0
            stats.add(latency_ms)

            targets, person_present = parse_detections(result)
            res = ctrl.step(targets, person_present, time.monotonic())
            link.send(int(res.pan), int(res.tilt), res.fire)

            if res.locked != was_locked:
                print("[SAFETY] Person detected - system disarmed." if res.locked
                      else "[SAFETY] Person gone - system re-armed.")
                was_locked = res.locked

            # ---------------- Overlay ----------------
            if res.target is not None and res.aim_px is not None:
                x1, y1, x2, y2 = res.target.box
                color = (0, 0, 255) if res.fire else (0, 200, 0)
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                cv2.putText(frame, f"{res.target.label} {res.target.conf:.2f}",
                            (x1, y1 - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                cv2.circle(frame, (int(res.aim_px[0]), int(res.aim_px[1])), 6, (255, 0, 255), -1)
            cv2.drawMarker(frame, (int(ctrl.cx0), int(ctrl.cy0)),
                           (255, 255, 0), cv2.MARKER_CROSS, 24, 2)
            hud = f"FPS: {stats.fps:.1f} | YOLO: {latency_ms:.0f} ms | " \
                  f"PAN: {int(res.pan)} TILT: {int(res.tilt)}"
            cv2.putText(frame, hud, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
            if res.locked:
                cv2.putText(frame, "SAFETY LOCK: PERSON DETECTED", (10, cfg.FRAME_HEIGHT - 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            elif res.fire:
                cv2.putText(frame, "FIRING", (10, cfg.FRAME_HEIGHT - 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

            cv2.imshow(WINDOW_NAME, frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        cv2.destroyAllWindows()
        link.close()
        print(stats.summary())

    return 0


if __name__ == "__main__":
    sys.exit(main())
