"""Evaluate pretrained YOLO11 and YOLOv8 n/s/m on the fixed COCO val2017 subset.

Outputs eval/results.json with
  * COCO mAP@0.50 and mAP@[.50:.95] per class (conf=0.001, imgsz=640)
  * CPU latency per image (preprocess / inference / postprocess, batch 1)
  * image-level statistics at the system threshold (conf=0.60), incl. the
    safety-relevant "would fire although a person is present" count.
"""
import json, sys, time, platform
from pathlib import Path

import torch
from ultralytics import YOLO

HERE = Path(__file__).parent
DATA = HERE / "subset.yaml"
IMG_DIR = HERE / "data" / "subset" / "images"
LAB_DIR = HERE / "data" / "subset" / "labels"
MODELS = sys.argv[1:] or ["yolov8n.pt", "yolov8s.pt", "yolov8m.pt", "yolo11n.pt", "yolo11s.pt", "yolo11m.pt"]
CLASSES = {0: "person", 14: "bird", 15: "cat", 16: "dog"}
CONF_SYS = 0.60
IMGSZ = 640
LARGE_PERSON_AREA = 0.02   # fraction of image area


def load_gt():
    gt = {}
    for f in LAB_DIR.glob("*.txt"):
        rows = [l.split() for l in f.read_text().splitlines() if l.strip()]
        gt[f.stem] = [(int(r[0]), float(r[3]) * float(r[4])) for r in rows]
    return gt


def image_level(model, gt):
    st = dict(person_imgs=0, person_hit=0, large_person_imgs=0, large_person_hit=0,
              cat_dog_imgs=0, cat_dog_hit=0, person_imgs_with_target_det=0,
              unsafe_fire_imgs=0, no_person_imgs=0, false_fire_imgs=0)
    for stem, objs in gt.items():
        res = model.predict(str(IMG_DIR / f"{stem}.jpg"), conf=CONF_SYS, imgsz=IMGSZ,
                            device="cpu", verbose=False)[0]
        det = {int(c) for c in res.boxes.cls.tolist()}
        has_person_det = 0 in det
        has_target_det = bool(det & {15, 16})
        gt_cls = {c for c, _ in objs}
        gt_person = 0 in gt_cls
        gt_large_person = any(c == 0 and a >= LARGE_PERSON_AREA for c, a in objs)
        gt_target = bool(gt_cls & {15, 16})
        if gt_person:
            st["person_imgs"] += 1; st["person_hit"] += has_person_det
            if has_target_det:
                st["person_imgs_with_target_det"] += 1
            # fire would be allowed only if a target is detected and no person is
            if has_target_det and not has_person_det:
                st["unsafe_fire_imgs"] += 1
        else:
            st["no_person_imgs"] += 1
        if gt_large_person:
            st["large_person_imgs"] += 1; st["large_person_hit"] += has_person_det
        if gt_target:
            st["cat_dog_imgs"] += 1; st["cat_dog_hit"] += has_target_det
        if not gt_target and has_target_det and not has_person_det:
            st["false_fire_imgs"] += 1
    return st


def main():
    gt = load_gt()
    old = HERE / "results.json"
    prev = json.loads(old.read_text()) if old.exists() else None   # keep earlier models, add the new ones
    out = {"env": {"machine": platform.processor() or platform.machine(),
                   "platform": platform.platform(), "torch": torch.__version__,
                   "threads": torch.get_num_threads(), "imgsz": IMGSZ,
                   "n_images": len(gt), "conf_system": CONF_SYS}, "models": prev["models"] if prev else {}}
    for name in MODELS:
        model = YOLO(name)
        # warm-up
        model.predict(str(next(IMG_DIR.glob("*.jpg"))), imgsz=IMGSZ, device="cpu", verbose=False)
        m = model.val(data=str(DATA), imgsz=IMGSZ, conf=0.001, iou=0.7, batch=1, device="cpu",
                      classes=list(CLASSES), plots=False, verbose=False, workers=0)
        per_class = {}
        for i, ci in enumerate(m.box.ap_class_index):
            per_class[CLASSES[int(ci)]] = {"map50": float(m.box.ap50[i]), "map": float(m.box.all_ap[i].mean())}
        t0 = time.time()
        stats = image_level(model, gt)
        out["models"][name] = {
            "map50": float(m.box.map50), "map50_95": float(m.box.map),
            "per_class": per_class, "speed_ms": {k: float(v) for k, v in m.speed.items()},
            "image_level": stats, "image_level_seconds": time.time() - t0,
        }
        print(name, out["models"][name]["map50"], out["models"][name]["map50_95"],
              out["models"][name]["speed_ms"], flush=True)
        (HERE / "results.json").write_text(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
