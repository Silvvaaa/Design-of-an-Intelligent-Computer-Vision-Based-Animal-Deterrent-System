"""Build a fixed, reproducible COCO val2017 subset for the 4 relevant classes.

COCO ids: 0 person, 14 bird, 15 cat, 16 dog.
For every class N_PER_CLASS images containing that class are drawn with a
fixed seed; the union is the test set. Only these 4 classes are kept in the
label files.
"""
import random, shutil, zipfile
from pathlib import Path

N_PER_CLASS = 150
SEED = 42
KEEP = {0: "person", 14: "bird", 15: "cat", 16: "dog"}
HERE = Path(__file__).parent
DATA = HERE / "data"

if not (DATA / "val2017").exists():
    zipfile.ZipFile(DATA / "val2017.zip").extractall(DATA)
if not (DATA / "coco").exists():
    zipfile.ZipFile(DATA / "labels.zip").extractall(DATA)
lab_dir = DATA / "coco" / "labels" / "val2017"

per_img = {}
for f in sorted(lab_dir.glob("*.txt")):
    rows = [l.split() for l in f.read_text().splitlines() if l.strip()]
    kept = [r for r in rows if int(r[0]) in KEEP]
    if kept:
        per_img[f.stem] = kept

rng = random.Random(SEED)
chosen = set()
for cid in KEEP:
    pool = sorted(k for k, v in per_img.items() if any(int(r[0]) == cid for r in v))
    chosen |= set(rng.sample(pool, min(N_PER_CLASS, len(pool))))

out = DATA / "subset"
shutil.rmtree(out, ignore_errors=True)
(out / "images").mkdir(parents=True); (out / "labels").mkdir()
for stem in sorted(chosen):
    shutil.copy(DATA / "val2017" / f"{stem}.jpg", out / "images" / f"{stem}.jpg")
    (out / "labels" / f"{stem}.txt").write_text(
        "\n".join(" ".join(r) for r in per_img[stem]) + "\n")

names = "\n".join(f"  {i}: {n}" for i, n in enumerate(
    ["person","bicycle","car","motorcycle","airplane","bus","train","truck","boat",
     "traffic light","fire hydrant","stop sign","parking meter","bench","bird","cat","dog"]))
(HERE / "subset.yaml").write_text(
    f"path: {out.resolve()}\ntrain: images\nval: images\nnames:\n{names}\n")

cnt = {n: [0, 0] for n in KEEP.values()}
for stem in chosen:
    seen = set()
    for r in per_img[stem]:
        n = KEEP[int(r[0])]; cnt[n][1] += 1
        if n not in seen: cnt[n][0] += 1; seen.add(n)
print(len(chosen), "images"); print(cnt)
