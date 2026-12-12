#!/usr/bin/env python3
"""POINT D'ENTRÉE de la détection. À lancer sur la Jetson :

    python3 detection/run_detection.py                       # sans écran, affiche les stats
    python3 detection/run_detection.py --device /dev/video2 --width 1280 --height 720
    python3 detection/run_detection.py --conf 0.6 --track    # seuil 0.6 + suivi

Ce fichier ne fait que chaîner les étapes. Le détail est dans les autres fichiers :

    command_line_options.py   lit les options
    startup_checks.py         vérifie que tout est prêt (caméra, modèle...)
    camera_tuning.py          règle la caméra (garde le bon nombre d'images/s)
    pipeline_builder.py       construit le pipeline DeepStream
        inference_config.py   configuration du bloc d'IA
        frame_analyzer.py     analyse chaque image (choix de la cible, stats)
"""

import argparse
import multiprocessing as mp
import os

from camera_tuning import apply_camera_settings
from command_line_options import read_command_line_options
from pipeline_builder import build_pipeline
from startup_checks import check_everything_is_ready


def run_pipeline(options: argparse.Namespace) -> None:
    pipeline = build_pipeline(options)
    print("Pipeline démarrée. Ctrl-C pour arrêter.", flush=True)
    pipeline.start().wait()


def main() -> int:
    options = read_command_line_options()
    check_everything_is_ready(options)
    apply_camera_settings(options)

    if options.latency:
        os.environ["NVDS_ENABLE_LATENCY_MEASUREMENT"] = "1"
        os.environ["NVDS_ENABLE_COMPONENT_LATENCY_MEASUREMENT"] = "1"

    # Le pipeline tourne dans un process enfant pour que Ctrl-C l'arrête toujours proprement
    # (recommandation de la documentation DeepStream Service Maker).
    worker = mp.Process(target=run_pipeline, args=(options,), daemon=True)
    worker.start()
    try:
        worker.join()
    except KeyboardInterrupt:
        print("\nArrêt...", flush=True)
        worker.terminate()
        worker.join(timeout=5)
    return worker.exitcode or 0


if __name__ == "__main__":
    raise SystemExit(main())
