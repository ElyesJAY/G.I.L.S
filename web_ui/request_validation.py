"""Vérification de tout ce que le navigateur envoie.

Le bouton Start lance un programme sur la Jetson : on ne fait donc JAMAIS confiance aux
valeurs reçues. Chaque champ est contrôlé (liste de choix, bornes, format) avant d'être utilisé.
"""

import os
import re
from pathlib import Path

from available_options import video_file_path
from settings import MODELS_DIR


class ApiError(Exception):
    """Erreur à afficher à l'utilisateur dans l'interface (renvoyée en HTTP 400)."""


def read_number(data: dict, key: str, default, minimum, maximum, cast=float):
    """Lit un nombre dans `data` et vérifie qu'il est entre `minimum` et `maximum`."""
    try:
        value = cast(data.get(key, default))
    except (TypeError, ValueError):
        raise ApiError(f"Invalid value: {key}")
    if not minimum <= value <= maximum:
        raise ApiError(f"{key} out of range ({minimum}..{maximum})")
    return value


def validate_hostname(host: str) -> str:
    if not re.fullmatch(r"[A-Za-z0-9_.\-]+", host):
        raise ApiError("Invalid hostname")
    return host


def validate_udp_destination(host: str, port) -> tuple[str, int]:
    return validate_hostname(host), read_number({"p": port}, "p", 5005, 1, 65535, int)


def validate_run_parameters(data: dict, demo_mode: bool, model_required: bool = True) -> dict:
    """Transforme la requête du navigateur en paramètres sûrs pour lancer la détection."""
    device = str(data.get("device", ""))
    file_path = video_file_path(device)
    if file_path is None and device.startswith("file:"):
        raise ApiError("Video file not found")
    if file_path is None and not re.fullmatch(r"/dev/video\d+", device) and not demo_mode:
        raise ApiError("Choose a camera source")

    decoder = str(data.get("decoder", "nvv4l2"))
    if decoder not in {"nvv4l2", "nvjpeg", "sw"}:
        raise ApiError("Invalid decoder")

    model = os.path.basename(str(data.get("model", "")))  # basename: interdit les chemins "../../"
    if model_required and not demo_mode:
        if not model or not (MODELS_DIR / model).is_file() or Path(model).suffix not in {".engine", ".onnx"}:
            raise ApiError("Choose a model")

    udp_output = None
    host = str(data.get("turret_host", "")).strip()
    if host:
        udp_output = validate_udp_destination(host, data.get("turret_port"))

    return {
        "device": device or "demo",
        "file": str(file_path) if file_path else None,
        "model": model or "demo.engine",
        "width": read_number(data, "width", 1920, 160, 7680, int),
        "height": read_number(data, "height", 1080, 120, 4320, int),
        "fps": read_number(data, "fps", 30, 1, 240, int),
        "decoder": decoder,
        "conf": read_number(data, "conf", 0.35, 0.01, 0.99),
        "nms_iou": read_number(data, "nms_iou", 0.45, 0.05, 0.95),
        "track": bool(data.get("track", False)),
        "turret": udp_output,  # destination UDP optionnelle (clé historique, utilisée par l'interface)
    }
