"""Effect of the person confidence threshold on the safety statistics.

One prediction pass per model at conf=0.25; the thresholds are applied
afterwards. Target (cat/dog) threshold stays at the system value 0.60.
Single images only: the temporal hold of SafetyGate is NOT represented here.
"""
import json, sys
from pathlib import Path
from ultralytics import YOLO

HERE = Path(__file__).parent
IMG = HERE / "data" / "subset" / "images"
LAB = HERE / "data" / "subset" / "labels"
THRS = [0.60, 0.50, 0.35, 0.25]
TARGET_THR = 0.60

gt = {f.stem: {int(l.split()[0]) for l in f.read_text().splitlines() if l.strip()} for f in LAB.glob("*.txt")}
old = HERE / "safety_results.json"
out = json.loads(old.read_text()) if old.exists() else {"thresholds": THRS, "models": {}}
for name in (sys.argv[1:] or ["yolov8n.pt", "yolov8s.pt", "yolov8m.pt", "yolo11n.pt", "yolo11s.pt", "yolo11m.pt"]):
    model = YOLO(str(HERE / name))
    dets = {}
    for stem in gt:
        r = model.predict(str(IMG / f"{stem}.jpg"), conf=0.25, imgsz=640, device="cpu", verbose=False)[0]
        dets[stem] = [(int(c), float(s)) for c, s in zip(r.boxes.cls.tolist(), r.boxes.conf.tolist())]
    rows = {}
    for thr in THRS:
        st = dict(person_imgs=0, person_hit=0, unsafe_fire=0, no_person_imgs=0, false_person_alarm=0,
                  target_imgs=0, target_blocked=0)
        for stem, cls in gt.items():
            person = any(c == 0 and s >= thr for c, s in dets[stem])
            target = any(c in (15, 16) and s >= TARGET_THR for c, s in dets[stem])
            if 0 in cls:
                st["person_imgs"] += 1; st["person_hit"] += person
                st["unsafe_fire"] += (target and not person)
            else:
                st["no_person_imgs"] += 1; st["false_person_alarm"] += person
                if cls & {15, 16}:
                    st["target_imgs"] += 1; st["target_blocked"] += person
        rows[str(thr)] = st
    out["models"][name] = rows
    print(name, rows, flush=True)
    (HERE / "safety_results.json").write_text(json.dumps(out, indent=2))
