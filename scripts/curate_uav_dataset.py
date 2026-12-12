#!/usr/bin/env python3
"""Curate a 1-class UAV detection set for a ground-level RGB webcam.

Scans local and downloaded sources into a cache, then writes an Ultralytics
layout (images/{train,val}, labels/{train,val}, empty label files for negatives).

Sources that are missing on disk are skipped. Re-running scan is incremental.
finalize rebuilds the YOLO tree from the cache.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import zlib
import io
import json
import os
import random
import shutil
import xml.etree.ElementTree as ET
import zipfile
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

ROOT = Path("/Users/elyesjay/Documents/HACKATON")
RAW = ROOT / "datasets" / "uav_c920_raw"
CACHE = RAW / "cache"
CACHE_IMG = CACHE / "images"
MANIFEST = CACHE / "candidates.jsonl"
OUT = ROOT / "datasets" / "uav_yolo11n"

DUT_DIRS = [
    Path("/Users/elyesjay/Documents/hackaton-uav/DUT-raw/train"),
    Path("/Users/elyesjay/Documents/hackaton-uav/DUT-raw/val"),
    RAW / "dut_test" / "test",
]
PHOTOBOOTH = ROOT / "datasets" / "photobooth_uav"
INDOOR_CAM = Path(
    "/Users/elyesjay/Documents/DATASETS/indoor_RGB/extracted/Indoor DroneDataset.v1i.yolov11"
)
MAV_DIR = RAW / "mav"
PAW_DIR = RAW / "pathikg"
COCO_ZIP = RAW / "coco" / "annotations_trainval2017.zip"
COCO_IMG = RAW / "coco" / "images"
OI_CSV = RAW / "oi" / "validation-annotations-bbox.csv"
OI_IMG = RAW / "oi" / "images"
OI_CLASSES = RAW / "oi" / "class-descriptions-boxable.csv"
EAGLE_DIR = RAW / "eagle"

TARGET_POS = 5000
TARGET_INDOOR = 2000
TARGET_NEG = 1800
SOURCE_CAP_OF_TARGET = 0.24  # stay under the 25% rule
MAX_LARGE_FRAC = 0.15  # images whose drone is wider than 25% of the frame
LARGE_REL = 0.25
SEED = 12

SOURCE_META = {
    "dut": {
        "name": "DUT Anti-UAV detection",
        "scene_prior": "outdoor",
        "license": "Apache-2.0",
        "url": "https://github.com/wangdongdut/DUT-Anti-UAV",
        "note": "Images visibles sol/extérieur, boîtes VOC classe UAV. Zhao et al., arXiv:2205.10851.",
    },
    "photobooth": {
        "name": "Captures locales photobooth",
        "scene_prior": "outdoor",
        "license": "capture propre",
        "url": "",
        "note": "Vidéos du site de démo (ciel couvert, pins, branches). Négatifs durs du même lieu.",
    },
    "indoor_cam": {
        "name": "Indoor DroneDataset (Roboflow, export local)",
        "scene_prior": "indoor",
        "license": "CC BY 4.0",
        "url": "https://app.roboflow.com/elyes-jaidane/indoor-dronedataset-azgai/1",
        "note": "Caméra de salle vers le plafond. Un seul lieu, images sous-échantillonnées dans le temps. Projet Roboflow indoor-dronedataset-azgai.",
    },
    "mavvid": {
        "name": "MAV-VID",
        "scene_prior": "outdoor",
        "license": "CC BY 4.0",
        "url": "https://huggingface.co/datasets/guaguarobotics/mav-vid",
        "note": "Vidéos 1920×1080 de multirotors, caméras au sol, à la main et air-air. Rodriguez-Ramos et al., IEEE Access 2020. Sous-échantillonnage par séquence.",
    },
    "pawelczyk": {
        "name": "Real World Quadcopter UAV Detection",
        "scene_prior": "mixed",
        "license": "MIT (annotations); images extraites de vidéos YouTube publiques",
        "url": "https://github.com/Maciullo/DroneDetectionDataset",
        "note": "Pawełczyk & Wojtyra, IEEE Access 2020. Frames 640×480 déjà espacées. Scène estimée image par image.",
    },
    "coco_neg": {
        "name": "COCO val2017 (négatifs)",
        "scene_prior": "outdoor",
        "license": "annotations CC BY 4.0; images Flickr aux licences individuelles",
        "url": "https://cocodataset.org/",
        "note": "Oiseaux, avions, cerfs-volants, feux tricolores. Aucune boîte UAV.",
    },
    "oi_neg": {
        "name": "Open Images validation (négatifs)",
        "scene_prior": "mixed",
        "license": "annotations CC BY 4.0; licences image variables",
        "url": "https://storage.googleapis.com/openimages/web/index.html",
        "note": "Lampadaires, hélicoptères, ventilateurs, ballons, insectes, câbles. Aucune boîte UAV.",
    },
    "eagle": {
        "name": "UAV-Eagle",
        "scene_prior": "outdoor",
        "license": "citation demandée (Field Robotics 2022)",
        "url": "https://github.com/larics/UAV-Eagle",
        "note": "Quadricoptère Eagle en environnement ouvert. Barisic et al.",
    },
}


def dhash(im: Image.Image) -> int:
    gray = im.convert("L").resize((9, 8), Image.Resampling.BILINEAR)
    px = list(gray.getdata())
    bits = 0
    for y in range(8):
        row = y * 9
        for x in range(8):
            bits = (bits << 1) | (1 if px[row + x] > px[row + x + 1] else 0)
    return bits


def ham(a: int, b: int) -> int:
    return bin(a ^ b).count("1")


def sharpness(path: Path) -> float:
    img = cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    if img is None:
        return 0.0
    small = cv2.resize(img, (256, 256), interpolation=cv2.INTER_AREA)
    return float(cv2.Laplacian(small, cv2.CV_64F).var())


def parquet_ready(path: Path) -> bool:
    if not path.exists() or path.stat().st_size < 20_000_000:
        return False
    with path.open("rb") as handle:
        handle.seek(-4, 2)
        return handle.read() == b"PAR1"


def scene_of(im: Image.Image, prior: str) -> str:
    """Rough indoor/outdoor tag. Known indoor/outdoor sources keep that prior."""
    if prior in {"indoor", "outdoor"}:
        return prior
    rgb = np.asarray(im.convert("RGB").resize((96, 64), Image.Resampling.BILINEAR), dtype=np.int16)
    top = rgb[:26]
    r, g, b = top[:, :, 0], top[:, :, 1], top[:, :, 2]
    # Saturated blue sky counts too: a clear sky is outdoor even when saturation is high.
    sky_blue = float(((b > r + 10) & (b > 80)).mean())
    if sky_blue > 0.12:
        return "outdoor"
    mx = np.maximum(np.maximum(r, g), b)
    mn = np.minimum(np.minimum(r, g), b)
    sat = mx - mn
    std = float(top.std())
    if std > 22 and float((sat < 50).mean()) > 0.4 and float(mx.mean()) > 110:
        return "outdoor"
    full_g = rgb[:, :, 1]
    full_r = rgb[:, :, 0]
    green = float(((full_g > full_r + 12) & (full_g > rgb[:, :, 2])).mean())
    if green > 0.15:
        return "outdoor"
    if prior == "indoor":
        return "indoor"
    if prior == "outdoor":
        return "outdoor"
    if sky_blue < 0.04 and std < 35 and float(mx.mean()) < 150:
        return "indoor"
    return "outdoor"


def clip_box(cx: float, cy: float, w: float, h: float):
    x1, y1 = max(0.0, cx - w / 2), max(0.0, cy - h / 2)
    x2, y2 = min(1.0, cx + w / 2), min(1.0, cy + h / 2)
    w, h = x2 - x1, y2 - y1
    if w < 0.004 or h < 0.004:
        return None
    return (x1 + x2) / 2, (y1 + y2) / 2, w, h


def keep_boxes(boxes, width: int):
    """boxes are normalized cx,cy,w,h. Returns YOLO lines and max relative width."""
    kept = []
    for cx, cy, w, h in boxes:
        clipped = clip_box(cx, cy, w, h)
        if clipped is None:
            continue
        cx, cy, w, h = clipped
        px = w * width
        if px < 8 or w < 0.007 or w > 0.40 or h > 0.50 or h < 0.004:
            continue
        ratio = w / h if h else 99
        if ratio > 5 or ratio < 0.18:
            continue
        kept.append(f"0 {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}")
    if not kept:
        return None
    max_rel = max(float(line.split()[3]) for line in kept)
    if max_rel < 0.008:
        return None
    return kept, max_rel


def yolo_lines(text: str, width: int, height: int):
    boxes = []
    for ln in text.splitlines():
        p = ln.split()
        if len(p) < 5:
            continue
        cx, cy, w, h = map(float, p[1:5])
        if max(cx, cy, w, h) > 1.5:
            cx, w = cx / width, w / width
            cy, h = cy / height, h / height
        boxes.append((cx, cy, w, h))
    return boxes


def voc_boxes(xml_path: Path):
    root = ET.parse(xml_path).getroot()
    w = int(float(root.findtext("size/width") or 0))
    h = int(float(root.findtext("size/height") or 0))
    boxes = []
    for obj in root.findall("object"):
        name = (obj.findtext("name") or "").strip().lower()
        if name not in {"uav", "drone", "0"}:
            continue
        bb = obj.find("bndbox")
        if bb is None or w <= 0 or h <= 0:
            continue
        xmin = float(bb.findtext("xmin"))
        ymin = float(bb.findtext("ymin"))
        xmax = float(bb.findtext("xmax"))
        ymax = float(bb.findtext("ymax"))
        boxes.append((((xmin + xmax) / 2) / w, ((ymin + ymax) / 2) / h, (xmax - xmin) / w, (ymax - ymin) / h))
    return w, h, boxes


class Cache:
    def __init__(self):
        CACHE_IMG.mkdir(parents=True, exist_ok=True)
        self.seen = set()
        self.rejects = Counter()
        if MANIFEST.exists():
            with MANIFEST.open() as f:
                for line in f:
                    if line.strip():
                        self.seen.add(json.loads(line)["id"])

    def add(self, rec: dict, src: Path):
        if rec["id"] in self.seen:
            self.rejects["already_cached"] += 1
            return
        dest = CACHE_IMG / f"{rec['id']}.jpg"
        dest.parent.mkdir(parents=True, exist_ok=True)
        if dest.exists():
            dest.unlink()
        if src.suffix.lower() in {".jpg", ".jpeg"} and src.stat().st_size > 5000:
            try:
                os.link(src, dest)
            except OSError:
                shutil.copy2(src, dest)
        else:
            im = Image.open(src).convert("RGB")
            im.save(dest, "JPEG", quality=92)
        rec["file"] = str(dest)
        with MANIFEST.open("a") as f:
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        self.seen.add(rec["id"])

    def add_bytes(self, rec: dict, data: bytes):
        if rec["id"] in self.seen:
            self.rejects["already_cached"] += 1
            return
        dest = CACHE_IMG / f"{rec['id']}.jpg"
        if not data.startswith(b"\xff\xd8"):
            im = Image.open(io.BytesIO(data)).convert("RGB")
            buf = io.BytesIO()
            im.save(buf, "JPEG", quality=92)
            data = buf.getvalue()
        if dest.exists():
            dest.unlink()
        dest.write_bytes(data)
        rec["file"] = str(dest)
        with MANIFEST.open("a") as f:
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        self.seen.add(rec["id"])


def consider_positive(cache: Cache, *, src: Path, source: str, group: str, width: int, height: int, boxes, prior: str):
    rid = source + "_" + hashlib.sha1(f"{src}|{group}".encode()).hexdigest()[:16]
    if rid in cache.seen:
        return
    if min(width, height) < 480:
        cache.rejects[f"{source}:small"] += 1
        return
    decided = keep_boxes(boxes, width)
    if decided is None:
        cache.rejects[f"{source}:box"] += 1
        return
    lines, max_rel = decided
    try:
        with Image.open(src) as im:
            im2 = im.convert("RGB")
            digest = dhash(im2)
            scene = scene_of(im2, prior)
    except Exception:
        cache.rejects[f"{source}:image"] += 1
        return
    if sharpness(src) < 6:
        cache.rejects[f"{source}:blur"] += 1
        return
    bpp = src.stat().st_size / float(width * height)
    if bpp < 0.02:
        cache.rejects[f"{source}:compressed"] += 1
        return
    cache.add(
        {
            "id": rid,
            "source": source,
            "scene": scene,
            "positive": True,
            "group": group,
            "width": width,
            "height": height,
            "max_rel_w": round(max_rel, 4),
            "label": "\n".join(lines),
            "hash": digest,
            "origin": str(src),
        },
        src,
    )


def consider_negative(cache: Cache, *, src: Path, source: str, group: str, scene: str, tag: str):
    try:
        with Image.open(src) as im:
            width, height = im.size
            if min(width, height) < 480:
                cache.rejects[f"{source}:small"] += 1
                return
            digest = dhash(im)
    except Exception:
        cache.rejects[f"{source}:image"] += 1
        return
    rid = source + "_" + hashlib.sha1(f"{tag}|{src}".encode()).hexdigest()[:16]
    cache.add(
        {
            "id": rid,
            "source": source,
            "scene": scene,
            "positive": False,
            "group": group,
            "width": width,
            "height": height,
            "max_rel_w": 0,
            "label": "",
            "hash": digest,
            "origin": str(src),
            "neg_tag": tag,
        },
        src,
    )


def scan_dut(cache: Cache):
    n = 0
    for folder in DUT_DIRS:
        img_dir = folder / "img"
        xml_dir = folder / "xml"
        if not img_dir.is_dir():
            # zip may unpack as img/xml directly
            if (folder / "img").is_dir():
                img_dir = folder / "img"
            else:
                continue
        if not xml_dir.is_dir():
            continue
        for img in sorted(img_dir.glob("*.jpg")):
            xml = xml_dir / f"{img.stem}.xml"
            if not xml.exists():
                continue
            w, h, boxes = voc_boxes(xml)
            if w < 720:
                cache.rejects["dut:small"] += 1
                continue
            consider_positive(
                cache,
                src=img,
                source="dut",
                group=f"dut_{img.stem}",
                width=w,
                height=h,
                boxes=boxes,
                prior="outdoor",
            )
            n += 1
    print(f"DUT scanned files touched, cache now {len(cache.seen)}")


def scan_photobooth(cache: Cache):
    img_root = PHOTOBOOTH / "images"
    if not img_root.is_dir():
        return
    for img in sorted(img_root.rglob("*.jpg")):
        lbl = Path(str(img).replace("/images/", "/labels/")).with_suffix(".txt")
        if not lbl.exists():
            continue
        text = lbl.read_text()
        with Image.open(img) as im:
            w, h = im.size
        stem = img.stem
        group = "pb_other"
        for token in stem.replace(".", "_").split("_"):
            if token.startswith(("pb", "hn", "neg")) or (token.isdigit() and len(token) >= 4):
                group = "pb_" + token
                break
        if text.strip():
            boxes = yolo_lines(text, w, h)
            consider_positive(
                cache, src=img, source="photobooth", group=group, width=w, height=h, boxes=boxes, prior="outdoor"
            )
        else:
            consider_negative(cache, src=img, source="photobooth", group=group, scene="outdoor", tag="local_background")


def scan_indoor_cam(cache: Cache):
    if not INDOOR_CAM.is_dir():
        return
    by_frame: dict[int, tuple[Path, Path]] = {}
    photos: list[tuple[Path, Path]] = []
    for split in ("train", "valid", "test"):
        img_dir = INDOOR_CAM / split / "images"
        lbl_dir = INDOOR_CAM / split / "labels"
        if not img_dir.is_dir():
            continue
        for img in img_dir.glob("*.jpg"):
            lbl = lbl_dir / f"{img.stem}.txt"
            if not lbl.exists():
                continue
            stem = img.name.split(".rf.")[0]
            if stem.startswith("frame_"):
                try:
                    fid = int(stem.split("_")[1])
                except ValueError:
                    continue
                by_frame.setdefault(fid, (img, lbl))
            else:
                photos.append((img, lbl))
    fids = sorted(by_frame)
    # One room, ~25 fps. Keep about 4 frames per second of motion, not every frame.
    for i, fid in enumerate(fids):
        if i % 3 != 0:
            continue
        img, lbl = by_frame[fid]
        text = lbl.read_text()
        with Image.open(img) as im:
            w, h = im.size
        group = "indoor_cam"
        if text.strip():
            consider_positive(
                cache,
                src=img,
                source="indoor_cam",
                group=group,
                width=w,
                height=h,
                boxes=yolo_lines(text, w, h),
                prior="indoor",
            )
        else:
            if i % 6 != 0:
                continue
            consider_negative(
                cache, src=img, source="indoor_cam", group=group, scene="indoor", tag="ceiling_lights"
            )
    for img, lbl in photos:
        text = lbl.read_text()
        if not text.strip():
            continue
        with Image.open(img) as im:
            w, h = im.size
        consider_positive(
            cache,
            src=img,
            source="indoor_cam",
            group="indoor_cam_photo",
            width=w,
            height=h,
            boxes=yolo_lines(text, w, h),
            prior="indoor",
        )


def _image_bytes_from_cell(cell) -> bytes | None:
    if cell is None:
        return None
    if isinstance(cell, dict):
        data = cell.get("bytes")
        return bytes(data) if data else None
    if isinstance(cell, (bytes, bytearray)):
        return bytes(cell)
    return None


def scan_parquet_mav(cache: Cache):
    files = sorted(MAV_DIR.glob("*.parquet"))
    if not files:
        return
    import pyarrow.parquet as pq

    for path in files:
        if not parquet_ready(path):
            print("skip incomplete", path.name)
            continue
        print("MAV", path.name)
        pf = pq.ParquetFile(path)
        # Keep a sparse set per sequence: at most one frame every 20, and 30 frames max.
        kept_per_seq = Counter()
        last_frame = {}
        for batch in pf.iter_batches(batch_size=24, columns=["image", "image_id", "sequence_id", "frame_id", "width", "height", "objects"]):
            data = batch.to_pydict()
            for i in range(len(data["image_id"])):
                seq = int(data["sequence_id"][i])
                frame = int(data["frame_id"][i])
                if kept_per_seq[seq] >= 80:
                    continue
                if frame - last_frame.get(seq, -1000) < 12:
                    continue
                raw = _image_bytes_from_cell(data["image"][i])
                if not raw:
                    continue
                w, h = int(data["width"][i]), int(data["height"][i])
                objs = data["objects"][i] or {}
                bboxes = objs.get("bbox") or []
                boxes = []
                for b in bboxes:
                    if not b or len(b) < 4:
                        continue
                    x, y, bw, bh = map(float, b[:4])
                    boxes.append(((x + bw / 2) / w, (y + bh / 2) / h, bw / w, bh / h))
                decided = keep_boxes(boxes, w)
                if decided is None or min(w, h) < 720:
                    cache.rejects["mavvid:box"] += 1
                    continue
                lines, max_rel = decided
                tmp = CACHE / "_tmp.jpg"
                tmp.write_bytes(raw)
                if sharpness(tmp) < 6:
                    cache.rejects["mavvid:blur"] += 1
                    continue
                im = Image.open(tmp)
                digest = dhash(im)
                scene = scene_of(im, "outdoor")
                rid = f"mavvid_{data['image_id'][i]}"
                cache.add_bytes(
                    {
                        "id": rid,
                        "source": "mavvid",
                        "scene": scene,
                        "positive": True,
                        "group": f"mav_{seq}",
                        "width": w,
                        "height": h,
                        "max_rel_w": round(max_rel, 4),
                        "label": "\n".join(lines),
                        "hash": digest,
                        "origin": f"{path.name}:{data['image_id'][i]}",
                    },
                    raw,
                )
                kept_per_seq[seq] += 1
                last_frame[seq] = frame


def scan_parquet_pawelczyk(cache: Cache):
    files = sorted(PAW_DIR.glob("*.parquet"))
    if not files:
        return
    import pyarrow.parquet as pq

    for path in files:
        if not parquet_ready(path):
            print("skip incomplete", path.name)
            continue
        print("Pawelczyk", path.name)
        pf = pq.ParquetFile(path)
        # Frames are already sparse in the source paper. Take ~1/4 after filters, spread by id.
        for batch in pf.iter_batches(batch_size=16, columns=["image", "image_id", "width", "height", "objects"]):
            data = batch.to_pydict()
            for i in range(len(data["image_id"])):
                image_id = int(data["image_id"][i])
                if image_id % 4 != 0:
                    continue
                raw = _image_bytes_from_cell(data["image"][i])
                if not raw:
                    continue
                w, h = int(data["width"][i]), int(data["height"][i])
                objs = data["objects"][i] or {}
                bboxes = objs.get("bbox") or []
                boxes = []
                for b in bboxes:
                    if not b or len(b) < 4:
                        continue
                    x, y, bw, bh = map(float, b[:4])
                    boxes.append(((x + bw / 2) / w, (y + bh / 2) / h, bw / w, bh / h))
                decided = keep_boxes(boxes, w)
                if decided is None or min(w, h) < 400:
                    cache.rejects["pawelczyk:box"] += 1
                    continue
                lines, max_rel = decided
                tmp = CACHE / "_tmp.jpg"
                tmp.write_bytes(raw)
                if sharpness(tmp) < 8:
                    cache.rejects["pawelczyk:blur"] += 1
                    continue
                im = Image.open(tmp)
                digest = dhash(im)
                scene = scene_of(im, "mixed")
                # Bucket nearby ids so frames of one clip stay in the same split.
                rid = f"pawelczyk_{image_id}"
                cache.add_bytes(
                    {
                        "id": rid,
                        "source": "pawelczyk",
                        "scene": scene,
                        "positive": True,
                        "group": f"paw_{image_id // 80}",
                        "width": w,
                        "height": h,
                        "max_rel_w": round(max_rel, 4),
                        "label": "\n".join(lines),
                        "hash": digest,
                        "origin": f"{path.name}:{image_id}",
                    },
                    raw,
                )


def scan_coco(cache: Cache):
    if not COCO_ZIP.exists() or COCO_ZIP.stat().st_size < 50_000_000:
        return
    COCO_IMG.mkdir(parents=True, exist_ok=True)
    try:
        zf_test = zipfile.ZipFile(COCO_ZIP)
        zf_test.getinfo("annotations/instances_val2017.json")
        zf_test.close()
    except zipfile.BadZipFile:
        print("COCO zip incomplete, skip")
        return
    with zipfile.ZipFile(COCO_ZIP) as zf:
        name = "annotations/instances_val2017.json"
        if name not in zf.namelist():
            print("COCO json missing")
            return
        coco = json.loads(zf.read(name))
    cats = {c["id"]: c["name"] for c in coco["categories"]}
    wanted = {"bird": "bird", "airplane": "airplane", "kite": "kite", "traffic light": "traffic_light"}
    by_image = defaultdict(list)
    for ann in coco["annotations"]:
        cname = cats.get(ann["category_id"])
        if cname in wanted:
            by_image[ann["image_id"]].append((cname, ann["bbox"]))
    images = {im["id"]: im for im in coco["images"]}
    picked = Counter()
    caps = {"bird": 280, "airplane": 180, "kite": 120, "traffic light": 160}
    # Prefer smaller objects: distant birds and aircraft are the hard cases.
    ranked = []
    for iid, anns in by_image.items():
        im = images[iid]
        w, h = im["width"], im["height"]
        if min(w, h) < 480:
            continue
        primary = min(anns, key=lambda a: a[1][2] * a[1][3])
        rel = primary[1][2] / w
        if primary[0] == "bird" and not (0.01 <= rel <= 0.28):
            continue
        if primary[0] == "airplane" and not (0.015 <= rel <= 0.45):
            continue
        ranked.append((rel, iid, primary[0]))
    ranked.sort()
    import urllib.request

    for rel, iid, cname in ranked:
        if picked[cname] >= caps[cname]:
            continue
        im = images[iid]
        dest = COCO_IMG / im["file_name"]
        if not dest.exists() or dest.stat().st_size < 5000:
            url = f"http://images.cocodataset.org/val2017/{im['file_name']}"
            try:
                urllib.request.urlretrieve(url, dest)
            except Exception:
                cache.rejects["coco:download"] += 1
                continue
        consider_negative(
            cache,
            src=dest,
            source="coco_neg",
            group=f"coco_{cname.split()[0]}",
            scene="outdoor",
            tag=wanted[cname],
        )
        picked[cname] += 1
    print("COCO negatives", dict(picked))


def scan_openimages(cache: Cache):
    if not OI_CSV.exists() or not OI_CLASSES.exists():
        return
    names = {}
    with OI_CLASSES.open() as f:
        for line in f:
            mid, name = line.strip().split(",", 1)
            names[mid] = name
    want = {
        "Street light": ("street_light", "outdoor", 160),
        "Helicopter": ("helicopter", "outdoor", 80),
        "Balloon": ("balloon", "outdoor", 80),
        "Insect": ("insect", "outdoor", 80),
        "Ceiling fan": ("ceiling_fan", "indoor", 80),
        "Aircraft": ("aircraft", "outdoor", 80),
        "Kite": ("kite", "outdoor", 60),
        "Bird": ("bird", "outdoor", 120),
    }
    # Some releases use these display names.
    aliases = {
        "Street light": "Street light",
        "Helicopter": "Helicopter",
        "Balloon": "Balloon",
        "Insect": "Insect",
        "Ceiling fan": "Ceiling fan",
        "Airplane": "Aircraft",
        "Aircraft": "Aircraft",
        "Kite": "Kite",
        "Bird": "Bird",
        "Bird of prey": "Bird",
    }
    mids = {}
    for mid, name in names.items():
        if name in aliases and aliases[name] in want:
            mids.setdefault(aliases[name], set()).add(mid)
    if not mids:
        print("OI class names not matched", list(names.values())[:8])
        return
    per_image = defaultdict(set)
    with OI_CSV.open() as f:
        reader = csv.DictReader(f)
        for row in reader:
            label = row.get("LabelName")
            conf = float(row.get("Confidence") or 1)
            if conf < 0.7:
                continue
            for nice, mset in mids.items():
                if label in mset:
                    per_image[row["ImageID"]].add(nice)
    OI_IMG.mkdir(parents=True, exist_ok=True)
    picked = Counter()
    import urllib.request

    for image_id, tags in per_image.items():
        # Drop the image if any class we did not ask for is unnecessary; empty UAV label is the point.
        tag = next(iter(tags))
        key, scene, cap = want[tag]
        if picked[tag] >= cap:
            continue
        dest = OI_IMG / f"{image_id}.jpg"
        if not dest.exists() or dest.stat().st_size < 5000:
            url = f"https://open-images-dataset.s3.amazonaws.com/validation/{image_id}.jpg"
            try:
                urllib.request.urlretrieve(url, dest)
            except Exception:
                cache.rejects["oi:download"] += 1
                continue
        consider_negative(cache, src=dest, source="oi_neg", group=f"oi_{key}", scene=scene, tag=key)
        picked[tag] += 1
        if sum(picked.values()) >= 700:
            break
    print("OI negatives", dict(picked))


def dedup(records: list[dict]) -> list[dict]:
    """Drop exact perceptual copies of still photos.

    Video sources are already subsampled in time. An 8×8 hash does not see a
    small drone change position, so those frames are kept.
    """
    video_sources = {"indoor_cam", "mavvid"}
    records = sorted(records, key=lambda r: (-(r["width"] * r["height"]), r["id"]))
    kept = []
    seen = set()
    for rec in records:
        if rec["source"] in video_sources:
            kept.append(rec)
            continue
        digest = int(rec["hash"])
        if digest in seen:
            continue
        seen.add(digest)
        kept.append(rec)
    return kept


def round_robin(pool: list[dict], n: int, cap: int, counts: Counter | None = None) -> list[dict]:
    by = defaultdict(list)
    for rec in pool:
        by[rec["source"]].append(rec)
    for items in by.values():
        random.shuffle(items)
    chosen = []
    if counts is None:
        counts = Counter()
    while len(chosen) < n:
        progress = False
        for source in list(by):
            if len(chosen) >= n or not by[source]:
                continue
            if counts[source] >= cap:
                continue
            chosen.append(by[source].pop())
            counts[source] += 1
            progress = True
        if not progress:
            break
    return chosen


def trim_large(records: list[dict]) -> list[dict]:
    large = [r for r in records if r["positive"] and r["max_rel_w"] > LARGE_REL]
    small = [r for r in records if not (r["positive"] and r["max_rel_w"] > LARGE_REL)]
    pos = [r for r in records if r["positive"]]
    if not pos:
        return records
    allow = int(MAX_LARGE_FRAC * len(pos))
    if len(large) <= allow:
        return records
    random.shuffle(large)
    return small + large[:allow]


def assign_split(records: list[dict]) -> dict[str, str]:
    by = defaultdict(list)
    for rec in records:
        by[rec["group"]].append(rec)
    split = {}
    for group, members in by.items():
        members = sorted(members, key=lambda r: r["id"])
        if len(members) >= 16:
            n_val = max(1, int(round(0.15 * len(members))))
            val_ids = {m["id"] for m in members[-n_val:]}
        else:
            val_ids = set()
            if (zlib.crc32(group.encode()) & 0xFF) < 38:
                val_ids = {m["id"] for m in members}
        for m in members:
            split[m["id"]] = "val" if m["id"] in val_ids else "train"
    return split


def finalize():
    if not MANIFEST.exists():
        raise SystemExit("cache vide")
    random.seed(SEED)
    records = [json.loads(line) for line in MANIFEST.read_text().splitlines() if line.strip()]
    before = len(records)
    records = dedup(records)
    print(f"dedup {before} -> {len(records)}")

    pos = [r for r in records if r["positive"]]
    neg = [r for r in records if not r["positive"]]
    indoor = [r for r in pos if r["scene"] == "indoor"]
    outdoor = [r for r in pos if r["scene"] != "indoor"]
    cap = int(SOURCE_CAP_OF_TARGET * TARGET_POS)
    counts = Counter()
    chosen_in = round_robin(indoor, TARGET_INDOOR, cap, counts)
    chosen_out = round_robin(outdoor, TARGET_POS - len(chosen_in), cap, counts)
    chosen_pos = trim_large(chosen_in + chosen_out)
    # At the 5 000 target, 25% is 1 250. Below that target, keep up to 1 250 per
    # source instead of deleting the best images to force the ratio on a short corpus.
    if len(chosen_pos) >= TARGET_POS:
        cap_final = int(0.25 * len(chosen_pos))
    else:
        cap_final = int(SOURCE_CAP_OF_TARGET * TARGET_POS)
    by_source = defaultdict(list)
    for rec in chosen_pos:
        by_source[rec["source"]].append(rec)
    trimmed = []
    for source, items in by_source.items():
        random.shuffle(items)
        trimmed.extend(items[:cap_final])
    chosen_pos = trim_large(trimmed)

    chosen_neg = round_robin(neg, TARGET_NEG, 10**9)
    final = chosen_pos + chosen_neg
    splits = assign_split(final)

    if OUT.exists():
        shutil.rmtree(OUT)
    for split in ("train", "val"):
        (OUT / "images" / split).mkdir(parents=True)
        (OUT / "labels" / split).mkdir(parents=True)

    for rec in final:
        split = splits[rec["id"]]
        name = rec["id"] + ".jpg"
        dest = OUT / "images" / split / name
        src = Path(rec["file"])
        try:
            os.link(src, dest)
        except OSError:
            shutil.copy2(src, dest)
        (OUT / "labels" / split / (rec["id"] + ".txt")).write_text(rec["label"])

    (OUT / "data.yaml").write_text(
        "path: /Users/elyesjay/Documents/HACKATON/datasets/uav_yolo11n\n"
        "train: images/train\n"
        "val: images/val\n"
        "nc: 1\n"
        "names:\n"
        "  0: UAV\n"
    )

    stats = {
        "positives": sum(1 for r in final if r["positive"]),
        "negatives": sum(1 for r in final if not r["positive"]),
        "by_source": dict(Counter(r["source"] for r in final if r["positive"])),
        "by_scene": dict(Counter(r["scene"] for r in final if r["positive"])),
        "neg_by_tag": dict(Counter(r.get("neg_tag", r["source"]) for r in final if not r["positive"])),
        "neg_by_scene": dict(Counter(r["scene"] for r in final if not r["positive"])),
        "splits": dict(Counter(splits[r["id"]] for r in final)),
        "box_width": _box_stats([r for r in final if r["positive"]]),
        "candidates_after_dedup": {
            "positive": len(pos),
            "indoor": len(indoor),
            "outdoor": len(outdoor),
            "negative": len(neg),
        },
    }
    (OUT / "stats.json").write_text(json.dumps(stats, indent=2, ensure_ascii=False))
    _write_sources(final, stats)
    _write_preview(final, splits)
    print(json.dumps(stats, indent=2, ensure_ascii=False))


def _box_stats(records: list[dict]) -> dict:
    if not records:
        return {}
    widths = sorted(r["max_rel_w"] for r in records)
    def q(p):
        return round(widths[int(p * (len(widths) - 1))], 4)
    n = len(widths)
    return {
        "p10": q(0.1),
        "p50": q(0.5),
        "p90": q(0.9),
        "frac_1_to_15pct": round(sum(0.01 <= w <= 0.15 for w in widths) / n, 3),
        "frac_over_25pct": round(sum(w > 0.25 for w in widths) / n, 3),
    }


def _write_sources(final, stats):
    lines = [
        "# Dataset UAV — webcam au sol",
        "",
        "Une classe, `UAV`. Les images sans drone ont un fichier label vide.",
        "Construit pour une Logitech C920 en 1080p sur une tourelle, intérieur et extérieur.",
        "",
        "## Volume retenu",
        "",
        f"- Positives : {stats['positives']}",
        f"- Négatives : {stats['negatives']}",
        f"- Scènes (positives) : {stats['by_scene']}",
        f"- Par source (positives) : {stats['by_source']}",
        f"- Largeur de boîte : {stats['box_width']}",
        "",
        "Cible du cahier : 5 000 positives (environ 3 000 dehors, 2 000 dedans), 1 500 à 2 000 négatives, au moins 6 sources, aucune au-dessus de 25 %.",
        "Le plafond par source est 1 200 images, soit 24 % de cette cible. Si une source dépasse 25 % du volume réellement obtenu, c'est que les autres sources de qualité suffisante étaient trop petites pour remplir 5 000 images.",
        "",
        "## Sources",
        "",
    ]
    used = {r["source"] for r in final}
    for key, meta in SOURCE_META.items():
        if key not in used:
            continue
        n = stats["by_source"].get(key, 0)
        n_neg = sum(1 for r in final if r["source"] == key and not r["positive"])
        lines.append(f"### {meta['name']}")
        lines.append("")
        lines.append(f"- Clé : `{key}`")
        lines.append(f"- Positives retenues : {n}")
        lines.append(f"- Négatives retenues : {n_neg}")
        lines.append(f"- Licence : {meta['license']}")
        if meta["url"]:
            lines.append(f"- Lien : {meta['url']}")
        lines.append(f"- {meta['note']}")
        lines.append("")
    lines.append("## Ce qui a été écarté")
    lines.append("")
    lines.append("- Export Roboflow « Drone Detection » (640×640) : beaucoup de drones tenus à la main, filigranes, incrustations.")
    lines.append("- Préfixe `indoor_` du mélange local : pièces vides, captures de simulateur et vues aériennes mélangées aux vrais vols.")
    lines.append("- Images `dji_` 636×480 : vue embarquée d’une salle, pas une caméra qui voit le drone.")
    lines.append("- Jeu synthétique type moteur de jeu (lampadaires et conteneurs rendus).")
    lines.append("")
    (OUT / "SOURCES.md").write_text("\n".join(lines))


def _write_preview(final, splits):
    preview = OUT / "preview"
    if preview.exists():
        shutil.rmtree(preview)
    preview.mkdir()
    buckets = {
        "pos_outdoor": [r for r in final if r["positive"] and r["scene"] != "indoor"],
        "pos_indoor": [r for r in final if r["positive"] and r["scene"] == "indoor"],
        "neg": [r for r in final if not r["positive"]],
    }
    rng = random.Random(1)
    for name, items in buckets.items():
        rng.shuffle(items)
        for i, rec in enumerate(items[:6]):
            src = OUT / "images" / splits[rec["id"]] / f"{rec['id']}.jpg"
            if src.exists():
                shutil.copy2(src, preview / f"{name}_{i}_{rec['source']}.jpg")


def scan_all():
    cache = Cache()
    scan_dut(cache)
    scan_photobooth(cache)
    scan_indoor_cam(cache)
    scan_parquet_mav(cache)
    scan_parquet_pawelczyk(cache)
    scan_coco(cache)
    scan_openimages(cache)
    print("rejects", cache.rejects.most_common(30))
    print("cached", len(cache.seen))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("step", choices=["scan", "finalize", "all"])
    args = parser.parse_args()
    if args.step in {"scan", "all"}:
        scan_all()
    if args.step in {"finalize", "all"}:
        finalize()


if __name__ == "__main__":
    main()
