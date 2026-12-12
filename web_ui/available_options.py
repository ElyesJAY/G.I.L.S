"""Ce que l'utilisateur peut choisir dans l'interface : modèles, caméras, résolutions.

Tout est détecté automatiquement sur la machine (rien à configurer à la main).
"""

import re
import shutil
import subprocess
from pathlib import Path
from typing import Optional

from settings import FALLBACK_CAMERA_MODES, MEDIA_DIR, MODELS_DIR

# Vidéos connues du dossier media/. La cadence n'est pas lue sur la Jetson (pas de ffprobe).
VIDEO_FILE_MODES = {
    "indoor_60fps.mp4": {"w": 1080, "h": 1920, "fps": 60, "label": "Indoor FPV  ·  1080×1920 · 60 fps"},
    "uhd_1080x1920_25fps.mp4": {"w": 1080, "h": 1920, "fps": 25, "label": "Video  ·  1080×1920 · 25 fps"},
    "hd_1080x1920_30fps.mp4": {"w": 1080, "h": 1920, "fps": 30, "label": "Video  ·  1080×1920 · 30 fps"},
    "portrait_1080x1920_30fps.mp4": {"w": 1080, "h": 1920, "fps": 30, "label": "Video  ·  1080×1920 · 30 fps"},
}


def list_models() -> list[dict]:
    """Fichiers .engine (rapides) et .onnx (construits au 1er lancement) du dossier models/."""
    models = []
    if MODELS_DIR.is_dir():
        for path in sorted(MODELS_DIR.iterdir()):
            if path.suffix in {".engine", ".onnx"}:
                kind = "TensorRT" if path.suffix == ".engine" else "ONNX (build on first run)"
                models.append({"id": path.name, "label": f"{path.name}  ·  {path.stat().st_size / 1e6:.1f} MB  ·  {kind}"})
    return models


def list_video_files() -> list[dict]:
    """Fichiers MP4 du dossier media/, proposés dans le même menu que les caméras."""
    videos = []
    for name, info in VIDEO_FILE_MODES.items():
        if (MEDIA_DIR / name).is_file():
            videos.append({"device": f"file:{name}", "label": info["label"]})
    return videos


def video_file_path(device: str) -> Optional[Path]:
    """`file:indoor_60fps.mp4` -> chemin dans media/, ou None si ce n'est pas une source fichier."""
    if not device.startswith("file:"):
        return None
    name = device.removeprefix("file:")
    if name not in VIDEO_FILE_MODES:
        return None
    path = (MEDIA_DIR / name).resolve()
    if MEDIA_DIR.resolve() not in path.parents or not path.is_file():
        return None
    return path


def list_cameras() -> list[dict]:
    """Caméras branchées, lues dans /sys/class/video4linux (une entrée par caméra)."""
    cameras = []
    base = Path("/sys/class/video4linux")
    if not base.is_dir():
        return cameras
    for node in sorted(base.glob("video*"), key=lambda p: int(re.sub(r"\D", "", p.name) or 0)):
        try:
            # Chaque caméra expose plusieurs "videoN"; seul celui d'index 0 transporte l'image
            if (node / "index").read_text().strip() != "0":
                continue
            name = (node / "name").read_text().strip()
        except OSError:
            continue
        cameras.append({"device": f"/dev/{node.name}", "label": f"{name}  ·  /dev/{node.name}"})
    return cameras


def list_camera_modes(device: str) -> list[dict]:
    """Résolutions et cadences MJPEG de la caméra (lues avec `v4l2-ctl`), de la plus grande à la plus petite."""
    if device.startswith("file:"):
        name = device.removeprefix("file:")
        info = VIDEO_FILE_MODES.get(name)
        if info and video_file_path(device):
            return [{"w": info["w"], "h": info["h"], "fps": info["fps"]}]
        return []
    if not re.fullmatch(r"/dev/video\d+", device) or not shutil.which("v4l2-ctl"):
        return FALLBACK_CAMERA_MODES
    try:
        output = subprocess.run(
            ["v4l2-ctl", "-d", device, "--list-formats-ext"], capture_output=True, text=True, timeout=4
        ).stdout
    except (OSError, subprocess.SubprocessError):
        return FALLBACK_CAMERA_MODES

    modes, in_mjpeg_section, size = [], False, None
    for line in output.splitlines():
        if re.search(r"'\w{4}'", line):  # début d'une section de format, ex: 'MJPG'
            in_mjpeg_section = "'MJPG'" in line
            continue
        if not in_mjpeg_section:
            continue
        size_match = re.search(r"Size: Discrete (\d+)x(\d+)", line)
        if size_match:
            size = (int(size_match.group(1)), int(size_match.group(2)))
            continue
        fps_match = re.search(r"\((\d+(?:\.\d+)?) fps\)", line)
        if fps_match and size:
            fps = round(float(fps_match.group(1)))
            if fps == 30:
                modes.append({"w": size[0], "h": size[1], "fps": fps})

    unique = {(m["w"], m["h"]): m for m in modes}
    modes = sorted(unique.values(), key=lambda m: -m["w"] * m["h"])
    return modes or [m for m in FALLBACK_CAMERA_MODES if m["fps"] == 30]
