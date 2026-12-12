"""Lecture des options de la ligne de commande (--device, --width, --conf, ...).

Toutes les options ont une valeur par défaut : `python3 detection/run_detection.py` suffit.
"""

import argparse
from pathlib import Path

from settings import DEFAULT_ENGINE_PATH, DEFAULT_ONNX_PATH


def split_host_and_port(value: str) -> tuple[str, int]:
    """'192.168.1.10:5005' -> ('192.168.1.10', 5005)"""
    host, _, port = value.rpartition(":")
    if not host or not port.isdigit():
        raise SystemExit(f"Format attendu HOTE:PORT, reçu '{value}'")
    return host, int(port)


def read_command_line_options() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Détection de drones en temps réel (DeepStream + TensorRT)")

    # ---- Caméra
    camera = parser.add_argument_group("caméra")
    camera.add_argument("--device", default="/dev/video0", help="périphérique V4L2 de la caméra")
    camera.add_argument("--file", type=Path, default=None, help="fichier MP4 à la place de la caméra (lu en boucle)")
    camera.add_argument("--width", type=int, default=1920, help="largeur demandée à la caméra")
    camera.add_argument("--height", type=int, default=1080, help="hauteur demandée à la caméra")
    camera.add_argument("--fps", type=int, default=30, help="images par seconde demandées à la caméra")
    camera.add_argument(
        "--decoder",
        choices=["nvv4l2", "nvjpeg", "sw"],
        default="nvv4l2",
        help="décodeur MJPEG: nvv4l2 (matériel, défaut), nvjpeg, sw (CPU, secours)",
    )
    camera.add_argument(
        "--auto-fps",
        action="store_true",
        help="laisse l'exposition auto baisser la cadence en lumière faible (désactivé par défaut)",
    )
    camera.add_argument(
        "--exposure",
        type=int,
        default=0,
        metavar="N",
        help="temps d'exposition manuel en unités de 100 µs (0 = auto). Court = moins de flou",
    )

    # ---- Intelligence artificielle
    inference = parser.add_argument_group("inférence")
    inference.add_argument("--onnx", type=Path, default=DEFAULT_ONNX_PATH, help="modèle ONNX (si pas d'engine)")
    inference.add_argument("--engine", type=Path, default=DEFAULT_ENGINE_PATH, help="moteur TensorRT")
    inference.add_argument("--conf", type=float, default=0.35, help="seuil de confiance minimum")
    inference.add_argument("--nms-iou", type=float, default=0.45, help="seuil de fusion des boîtes qui se chevauchent")
    inference.add_argument("--fp32", action="store_true", help="FP32 au lieu de FP16 (si l'engine est reconstruit)")
    inference.add_argument("--track", action="store_true", help="active le suivi (IDs stables entre les images)")

    # ---- Sorties
    output = parser.add_argument_group("sorties")
    output.add_argument("--udp", metavar="HOTE:PORT", help="envoie un JSON (cible détectée) par image en UDP")
    output.add_argument("--preview", metavar="HOTE:PORT", help="flux RTP/JPEG annoté vers HOTE:PORT")
    output.add_argument("--preview-tcp", type=int, metavar="PORT", help="flux JPEG annoté sur 127.0.0.1:PORT (interface web)")
    output.add_argument("--preview-width", type=int, default=640)
    output.add_argument("--preview-height", type=int, default=360)
    output.add_argument("--sw-jpeg", action="store_true", help="encode le flux annoté en JPEG sur CPU (secours)")
    output.add_argument("--stats-every", type=int, default=60, help="affiche les stats toutes les N images (0 = jamais)")
    output.add_argument("--latency", action="store_true", help="active la mesure de latence intégrée de DeepStream")

    return parser.parse_args()
