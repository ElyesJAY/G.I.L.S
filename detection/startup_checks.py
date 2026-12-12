"""Vérifications faites AVANT de démarrer le pipeline, pour échouer avec un message clair."""

import argparse
import sys
from pathlib import Path

from settings import YOLO_DECODER_LIB


def check_everything_is_ready(options: argparse.Namespace) -> None:
    """Quitte le programme avec un message d'erreur si un prérequis manque."""
    errors = []

    if options.file:
        if not Path(options.file).is_file():
            errors.append(f"Vidéo introuvable: {options.file}")
    elif not Path(options.device).exists():
        errors.append(f"Caméra introuvable: {options.device}  (liste: ls /dev/video*)")
    if not YOLO_DECODER_LIB.exists():
        errors.append(f"Décodeur YOLO non compilé: {YOLO_DECODER_LIB}  ->  bash scripts/compile_yolo_decoder.sh")
    if not options.engine.exists() and not options.onnx.exists():
        errors.append(f"Ni moteur TensorRT ni ONNX trouvés ({options.engine.name} / {options.onnx.name}) dans models/")

    if errors:
        print("\n".join(f"ERREUR: {e}" for e in errors), file=sys.stderr)
        raise SystemExit(1)

    if not options.engine.exists():
        print(
            f"NOTE: {options.engine.name} n'existe pas. TensorRT va le construire depuis l'ONNX "
            "pendant ce lancement (2 à 5 min, sans message). Mieux: bash scripts/build_tensorrt_engine.sh",
            flush=True,
        )
