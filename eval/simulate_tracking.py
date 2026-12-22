"""Software-in-the-loop simulation of the pan axis control loop.

The REAL Controller from pc/control.py (PID, predictor, safety gate, firing
logic) is used, driven with a simulated clock. Everything else is a model:

  * camera on the pan axis, pixel error = angle error * (W / FOV)
  * detection noise (Gaussian, SIGMA_PX)
  * processing latency per frame (measured YOLO CPU latency from
    eval/results.json + fixed capture/serial overhead)
  * MG996R-like servo: first-order lag (TAU) + slew-rate limit (RATE_MAX);
    the controller does NOT see the servo state, only its own command
  * target: constant angular speed, direction reversal every PERIOD s

It is NOT a hardware measurement; it compares controller variants under the
stated model assumptions.

Predictor modes:
  off        no prediction (current default, PRED_FRAMES = 0)
  image      legacy image-space predictor
  world      world-frame predictor, heading = the controller's own command
  world_fb   world-frame predictor, heading measured at capture time (feedback)
"""
import json, sys
from collections import deque
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE.parent / "pc"))
import config as cfg  # noqa: E402
import control  # noqa: E402

W, FOV = cfg.FRAME_WIDTH, cfg.CAMERA_FOV_H
PX_PER_DEG = W / FOV
DT = 0.001
OVERHEAD_MS = 15.0
SIGMA_PX = 3.0
RATE_MAX = 300.0
TAU = 0.05
T_END = 20.0
PRED = 3                   # lookahead frames used in the prediction modes


class ImageSpacePredictor:
    """The FIRST version of the predictor (kept only for the comparison):
    constant-velocity extrapolation of the IMAGE coordinates."""

    def __init__(self, lookahead):
        self.lookahead = lookahead
        self._h = deque(maxlen=2)

    def reset(self):
        self._h.clear()

    def predict(self, az, el, pan, tilt):
        px = W / 2 + (az + pan) * PX_PER_DEG           # back to image x
        self._h.append(px)
        if len(self._h) < 2:
            return az, el
        pxp = self._h[1] + (self._h[1] - self._h[0]) * self.lookahead
        pxp = min(max(pxp, 0.0), W - 1.0)
        return -pan + (pxp - W / 2) / PX_PER_DEG, el


MODES = ("off", "image", "world", "world_fb")


def make_predictor(mode):
    if mode == "off":
        return control.WorldFramePredictor(0)
    if mode == "image":
        return ImageSpacePredictor(PRED)
    return control.WorldFramePredictor(PRED)


def target_az(t, speed_dps, period, kind):
    if kind == "step":
        return -90.0 + 30.0                              # 30 deg off the home heading
    amp = speed_dps * period / 2.0
    ph = (t % (2 * period)) / period
    tri = ph if ph <= 1 else 2 - ph
    return -90.0 - amp / 2 + amp * tri


def run(latency_ms, mode, speed_dps, period=3.0, seed=1, kind="track"):
    rng = np.random.default_rng(seed)
    ctrl = control.Controller(predictor=make_predictor(mode))
    pan_actual = float(cfg.PAN_HOME)
    cmd_q = deque()
    frame_period = (latency_ms + OVERHEAD_MS) / 1000.0
    next_cap = 0.0
    ts, errs, fires = [], [], []
    for i in range(int(T_END / DT)):
        t = i * DT
        heading = -pan_actual
        tgt = target_az(t, speed_dps, period, kind)
        err_px_true = (tgt - heading) * PX_PER_DEG
        if t >= next_cap:
            next_cap += frame_period
            cx = W / 2 + err_px_true + rng.normal(0, SIGMA_PX)
            d = control.Detection(16, "dog", 0.9, cx, ctrl.cy0, (0, 0, 1, 1))
            res = ctrl.step([d], False, t + frame_period, pan_meas=(pan_actual if mode == "world_fb" else None))    # result ready after the latency
            cmd_q.append((t + frame_period, res.pan))
            fires.append((t + frame_period, res.fire))
        pan_cmd = None
        while cmd_q and cmd_q[0][0] <= t:
            pan_cmd = cmd_q.popleft()[1]
        if pan_cmd is not None:
            run.cmd = pan_cmd
        cmd = getattr(run, "cmd", float(cfg.PAN_HOME)) if t > 0 else float(cfg.PAN_HOME)
        v = max(-RATE_MAX, min(RATE_MAX, (cmd - pan_actual) / TAU))
        pan_actual += v * DT
        ts.append(t); errs.append(err_px_true)
    run.cmd = float(cfg.PAN_HOME)
    return np.array(ts), np.array(errs), fires


def metrics_track(ts, errs, t_skip=3.0):
    m = ts >= t_skip
    e = np.abs(errs[m])
    return {"rms_px": float(np.sqrt(np.mean(errs[m] ** 2))),
            "p95_px": float(np.percentile(e, 95)),
            "within45": float(np.mean(e <= cfg.FIRE_ERROR_PX) * 100)}


def metrics_step(ts, errs):
    outside = np.where(np.abs(errs) > cfg.FIRE_ERROR_PX)[0]
    settle = float(ts[outside[-1] + 1]) if len(outside) and outside[-1] + 1 < len(ts) else (0.0 if not len(outside) else None)
    return {"initial_px": float(errs[0]), "settle_s": settle,
            "overshoot_px": float(max(0.0, -errs.min())) if errs[0] > 0 else float(max(0.0, errs.max()))}


def avg_track(L, mode, sp):
    rs = [metrics_track(*run(L, mode, sp, seed=s)[:2]) for s in range(5)]
    return {k: float(np.mean([r[k] for r in rs])) for k in rs[0]}


def main():
    # mean per-image CPU latency from the interleaved benchmark (eval/latency_benchmark.py)
    bench = json.loads((HERE / "latency_results.json").read_text())["models"]
    lat = {k.replace(".pt", ""): v["mean"] for k, v in bench.items() if k.startswith("yolo11")}
    out = {"assumptions": dict(OVERHEAD_MS=OVERHEAD_MS, SIGMA_PX=SIGMA_PX, RATE_MAX=RATE_MAX, TAU=TAU,
                               T_END=T_END, PX_PER_DEG=PX_PER_DEG, latency_ms=lat,
                               gains=[cfg.PID_KP, cfg.PID_KI, cfg.PID_KD], pred_frames=PRED),
           "track": {}, "step": {}, "tuning": {}}
    speeds = [10.0, 20.0, 30.0]
    for name, L in lat.items():
        for sp in speeds:
            for mode in MODES:
                out["track"][f"{name}|{sp}|{mode}"] = avg_track(L, mode, sp)
        out["step"][name] = {}
        for mode in MODES:
            ts, e, _ = run(L, mode, 0, kind="step")
            out["step"][name][mode] = metrics_step(ts, e)
    # gain comparison (YOLOv8n latency, no prediction = current default)
    base = (cfg.PID_KP, cfg.PID_KI, cfg.PID_KD)
    L = lat["yolo11n"]
    for gains in [(0.12, 0.002, 0.05), (0.3, 0.0, 0.0), (0.5, 0.0, 0.0), (0.8, 0.0, 0.0)]:
        cfg.PID_KP, cfg.PID_KI, cfg.PID_KD = gains
        row = {str(sp): avg_track(L, "off", sp) for sp in speeds}
        ts, e, _ = run(L, "off", 0, kind="step")
        row["step"] = metrics_step(ts, e)
        out["tuning"]["/".join(str(g) for g in gains)] = row
    cfg.PID_KP, cfg.PID_KI, cfg.PID_KD = base
    (HERE / "sim_results.json").write_text(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
