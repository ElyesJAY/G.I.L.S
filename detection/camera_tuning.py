"""Réglages de la caméra USB faits avant le lancement (via la commande `v4l2-ctl`).

Problème résolu : par défaut une caméra USB baisse sa cadence (30 -> 15 images/s) quand
la lumière est faible, car elle allonge son temps d'exposition. On désactive ce comportement
pour que le pipeline reçoive vraiment le nombre d'images demandé.
"""

import argparse
import shutil
import subprocess


def apply_camera_settings(options: argparse.Namespace) -> None:
    if options.file or not shutil.which("v4l2-ctl"):
        return

    controls = []
    if not options.auto_fps:
        controls.append("exposure_dynamic_framerate=0")
    if options.exposure > 0:
        controls += ["auto_exposure=1", f"exposure_time_absolute={options.exposure}"]  # 1 = exposition manuelle

    for control in controls:
        result = subprocess.run(["v4l2-ctl", "-d", options.device, "-c", control], capture_output=True, text=True)
        status = "ok" if result.returncode == 0 else f"ignoré ({result.stderr.strip()})"
        print(f"caméra {control}: {status}", flush=True)
