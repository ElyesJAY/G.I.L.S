"""Arrêt propre d'un programme lancé par l'interface (détection ou aperçu caméra)."""

import os
import signal
import subprocess


def stop_process_group(process: subprocess.Popen, polite_signal: int, patience_seconds: float) -> None:
    """Demande poliment au programme (et à ses sous-programmes) de s'arrêter, puis force si besoin.

    Le programme est lancé avec `start_new_session=True`: lui et ses enfants forment un "groupe"
    qu'on peut arrêter d'un coup.
    """
    try:
        os.killpg(os.getpgid(process.pid), polite_signal)
        process.wait(timeout=patience_seconds)
    except subprocess.TimeoutExpired:
        _force_kill(process)
    except (OSError, ProcessLookupError):
        pass  # déjà arrêté


def _force_kill(process: subprocess.Popen) -> None:
    try:
        os.killpg(os.getpgid(process.pid), signal.SIGKILL)
    except (OSError, ProcessLookupError):
        pass
