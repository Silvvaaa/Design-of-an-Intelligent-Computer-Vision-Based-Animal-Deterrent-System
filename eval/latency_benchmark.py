"""Back-to-back CPU latency benchmark of all models (mean, median, p95).

Models are measured in interleaved rounds on the same images so that drift of
the machine state (temperature, background load) hits every model equally.
Image: 100 fixed subset images, batch 1, 640 px, CPU, per-image
preprocess + inference + postprocess time reported by Ultralytics.
"""
import json
from pathlib import Path

import numpy as np
from ultralytics import YOLO

HERE = Path(__file__).parent
IMGS = sorted((HERE / "data" / "subset" / "images").glob("*.jpg"))[:100]
MODELS = ["yolo11n.pt", "yolov8n.pt", "yolo11s.pt", "yolov8s.pt", "yolo11m.pt", "yolov8m.pt"]
ROUNDS = 3

models = {m: YOLO(str(HERE / m)) for m in MODELS}
for m in models.values():                       # warm-up
    m.predict(str(IMGS[0]), imgsz=640, device="cpu", verbose=False)
times = {m: [] for m in MODELS}
for r in range(ROUNDS):
    for name, model in models.items():
        for p in IMGS:
            res = model.predict(str(p), imgsz=640, device="cpu", verbose=False)[0]
            times[name].append(sum(res.speed.values()))
out = {"n_images": len(IMGS), "rounds": ROUNDS, "models": {}}
for name, v in times.items():
    a = np.array(v)
    out["models"][name] = {"mean": float(a.mean()), "median": float(np.median(a)),
                           "p95": float(np.percentile(a, 95)), "max": float(a.max())}
    print(name, {k: round(x, 1) for k, x in out["models"][name].items()}, flush=True)
(HERE / "latency_results.json").write_text(json.dumps(out, indent=2))
