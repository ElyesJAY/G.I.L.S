"""Le chef d'orchestre de l'interface : démarre / arrête la détection et l'aperçu caméra,
reçoit la télémétrie, garde les logs et prépare l'état envoyé au navigateur.

États possibles (`self.state`) :
    idle      rien ne tourne
    preview   aperçu de la caméra brute (sans IA)
    starting  la détection démarre (chargement du moteur TensorRT)
    running   la détection tourne (premières images reçues)
    stopping  arrêt en cours
    error     la détection ou l'aperçu s'est arrêté sur une erreur
"""

import collections
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Optional

from demo_simulator import run_demo_simulation
from frame_hub import FrameHub
from process_control import stop_process_group
from request_validation import ApiError, validate_run_parameters, validate_udp_destination
from settings import (
    ANNOTATED_VIDEO_PORT,
    DETECTION_SCRIPT,
    MODELS_DIR,
    PROJECT_ROOT,
    RAW_CAMERA_PORT,
    TELEMETRY_UDP_PORT,
)
from tracking_status import TrackingStatus

ACTIVE_STATES = {"starting", "running", "stopping"}
ERROR_PATTERN = re.compile(r"error|traceback|failed|not found|introuvable|missing", re.I)


class DetectionManager:
    def __init__(self, hub: FrameHub, demo_mode: bool):
        self.hub = hub
        self.demo_mode = demo_mode
        self.lock = threading.RLock()  # protège l'état: plusieurs threads y accèdent

        self.state = "idle"
        self.detection_process: Optional[subprocess.Popen] = None
        self.preview_process: Optional[subprocess.Popen] = None
        self.stop_requested = False
        self.request_id = 0
        self.started_at: Optional[float] = None
        self.updated_at: Optional[float] = None
        self.error: Optional[str] = None
        self.params: Optional[dict] = None

        self.logs: collections.deque[str] = collections.deque(maxlen=500)
        self.log_total = 0  # nombre total de lignes écrites (sert de curseur pour le navigateur)

        self.udp_forward_target: Optional[tuple[str, int]] = None  # copie optionnelle de la télémétrie
        self.udp_forward_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self.packet_arrival_times: collections.deque[float] = collections.deque(maxlen=30)
        self.telemetry = self._empty_telemetry()
        self.demo_generation = 0  # change pour arrêter la boucle de démo en cours
        self.tracking = TrackingStatus()  # VERROUILLÉ / PERDU / RECHERCHE
        self.turret = None  # TurretController, renseigné par run_web_ui.py

        self.log("Server ready." + (" (demo mode)" if demo_mode else ""))

    # ------------------------------------------------------------------ logs
    @staticmethod
    def _empty_telemetry() -> dict:
        return {"fps": 0.0, "frame_ms": 0.0, "n": 0, "w": 0, "h": 0, "seq": 0, "frames": 0, "target": None, "t": None}

    def log(self, line: str) -> None:
        with self.lock:
            self._append_log_locked(line)
            self.updated_at = time.time()

    def _append_log_locked(self, line: str) -> None:
        self.logs.append(f"{time.strftime('%H:%M:%S')}  {line}")
        self.log_total += 1

    def _last_error_line(self) -> Optional[str]:
        for line in reversed(self.logs):
            if ERROR_PATTERN.search(line):
                return line.split("  ", 1)[-1][:300]
        return self.logs[-1].split("  ", 1)[-1][:300] if self.logs else None

    # ------------------------------------------------------------------ télémétrie (JSON reçu de la détection)
    def handle_telemetry_packet(self, packet: bytes) -> None:
        try:
            message = json.loads(packet)
        except ValueError:
            return
        now = time.time()
        with self.lock:
            self.packet_arrival_times.append(now)
            fps = self._measure_fps()
            self.telemetry.update(
                fps=round(fps, 1),
                frame_ms=round(1000.0 / fps, 1) if fps else 0.0,
                n=message.get("n", 0),
                w=message.get("w", 0),
                h=message.get("h", 0),
                seq=message.get("seq", 0),
                frames=self.telemetry["frames"] + 1,
                target=message.get("target"),
                t=now,
            )
            self.tracking.update(message.get("target"), now)
            self.updated_at = now
            if self.state == "starting":
                self.state = "running"
                self._append_log_locked("First result received, pipeline running.")
            forward_target = self.udp_forward_target

        if self.turret is not None:  # la tourelle reçoit la cible directement, sans relais UDP
            self.turret.on_target(message.get("target"))
        if forward_target:  # copie du message vers une destination UDP choisie dans l'interface
            try:
                self.udp_forward_socket.sendto(packet, forward_target)
            except OSError:
                pass

    def _measure_fps(self) -> float:
        times = self.packet_arrival_times
        if len(times) >= 2 and times[-1] > times[0]:
            return (len(times) - 1) / (times[-1] - times[0])
        return 0.0

    def set_udp_forward_target(self, host: str, port) -> None:
        host = (host or "").strip()
        with self.lock:
            if not host:
                self.udp_forward_target = None
                return
            self.udp_forward_target = validate_udp_destination(host, port)
            destination = self.udp_forward_target
        self.log(f"UDP output: udp://{destination[0]}:{destination[1]}")

    # ------------------------------------------------------------------ détection (bouton Start / Stop)
    def start_detection(self, request: dict) -> None:
        params = validate_run_parameters(request, self.demo_mode)
        self._wait_until_not_stopping(timeout_seconds=10)
        with self.lock:
            if self.state in ACTIVE_STATES:
                raise ApiError("Pipeline already active — click Stop and wait 1–2 s")
            self._stop_preview_locked()
            self.request_id += 1
            request_id = self.request_id
            self.params = params
            self.udp_forward_target = params["turret"]
            self.error = None
            self.stop_requested = False
            self.telemetry = self._empty_telemetry()
            self.packet_arrival_times.clear()
            self.tracking.reset()
            self.started_at = time.time()
            self.state = "starting"
            self.hub.set_active_source("run")

            if self.demo_mode:
                self._start_demo_locked(raw_camera_only=False)
                self.log(f"[demo] run #{request_id} {params['width']}x{params['height']}@{params['fps']}  conf={params['conf']}")
                return

            command = self._build_detection_command(params)
            self._append_log_locked(f"run #{request_id}: {' '.join(command[2:])}")
            try:
                self.detection_process = subprocess.Popen(
                    command,
                    cwd=str(PROJECT_ROOT),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    start_new_session=True,
                )
            except OSError as e:
                self.state, self.error = "error", str(e)
                raise ApiError(f"Could not start: {e}")
            threading.Thread(target=self._read_process_output, args=(self.detection_process, "detection"), daemon=True).start()

    @staticmethod
    def _build_detection_command(params: dict) -> list[str]:
        """La ligne de commande équivalente à ce qu'on taperait à la main dans un terminal."""
        command = [sys.executable, "-u", str(DETECTION_SCRIPT)]
        command += ["--device", params["device"], "--width", str(params["width"]), "--height", str(params["height"])]
        if params.get("file"):
            command += ["--file", params["file"]]
        command += ["--fps", str(params["fps"]), "--decoder", params["decoder"]]
        command += ["--conf", str(params["conf"]), "--nms-iou", str(params["nms_iou"])]
        if params["track"]:
            command.append("--track")

        if params["model"].endswith(".engine"):
            command += ["--engine", str(MODELS_DIR / params["model"])]
        else:  # ONNX: TensorRT construira l'engine au premier lancement
            stem = Path(params["model"]).stem
            command += ["--onnx", str(MODELS_DIR / params["model"]), "--engine", str(MODELS_DIR / f"{stem}_b1_fp16.engine")]

        if params.get("file") and params["height"] >= params["width"]:
            preview_height = 960
            preview_width = max(2, round(960 * params["width"] / params["height"] / 2) * 2)
        else:
            preview_width = 960
            preview_height = max(2, round(960 * params["height"] / params["width"] / 2) * 2)
        command += ["--udp", f"127.0.0.1:{TELEMETRY_UDP_PORT}", "--preview-tcp", str(ANNOTATED_VIDEO_PORT)]
        command += ["--preview-width", str(preview_width), "--preview-height", str(preview_height), "--stats-every", "60"]
        return command

    def stop_detection(self) -> None:
        with self.lock:
            if self.state == "preview":
                self._stop_preview_locked()
                self.state = "idle"
                self.hub.set_active_source("idle")
                return
            if self.state == "stopping":
                process = self.detection_process
            elif self.state in {"starting", "running"}:
                self.stop_requested = True
                self.state = "stopping"
                process = self.detection_process
                self.demo_generation += 1  # arrête la démo si elle tourne
            else:
                return
        self.log("Stop requested.")
        if self.demo_mode or process is None:
            self._on_detection_finished(None, requested=True)
            return
        threading.Thread(target=self.stop_detection_process, args=(process,), daemon=True).start()

    def stop_detection_process(self, process: subprocess.Popen) -> None:
        stop_process_group(process, signal.SIGINT, patience_seconds=6)  # Ctrl-C, puis force après 6 s
        # Débloque le thread qui lit stdout (sinon l'état peut rester "stopping")
        try:
            if process.stdout:
                process.stdout.close()
        except OSError:
            pass
        # Garantit le retour à idle même si le lecteur de logs est bloqué
        with self.lock:
            stuck = self.state == "stopping" and (
                self.detection_process is process or self.detection_process is None
            )
            if stuck:
                self.detection_process = None
        if stuck:
            self._on_detection_finished(process.poll(), requested=True)

    def _wait_until_not_stopping(self, timeout_seconds: float) -> None:
        """Attend la fin d'un Stop en cours (évite 'Pipeline already active' juste après Stop)."""
        deadline = time.time() + timeout_seconds
        while time.time() < deadline:
            with self.lock:
                if self.state != "stopping":
                    return
            time.sleep(0.1)
        # Stop coincé: on force idle pour pouvoir relancer
        with self.lock:
            if self.state == "stopping":
                process = self.detection_process
                self.detection_process = None
        if process is not None:
            stop_process_group(process, signal.SIGKILL, patience_seconds=1)
        self._on_detection_finished(None, requested=True)

    def _on_detection_finished(self, exit_code, requested: bool) -> None:
        with self.lock:
            if self.state in {"idle", "preview"}:
                return  # déjà nettoyé (Stop + lecteur stdout)
            self.hub.set_active_source("idle")
            self.telemetry["fps"] = 0.0
            self.detection_process = None
            if requested or exit_code in (0, None):
                self.state = "idle"
                self.log("Pipeline stopped.")
            else:
                self.state = "error"
                self.error = self._last_error_line() or f"run_detection.py exited with code {exit_code}"
                self.log(f"Pipeline error (code {exit_code}).")

    # ------------------------------------------------------------------ aperçu caméra brute (bouton "Visualiser flux")
    def set_camera_preview(self, request: dict, enabled: bool) -> None:
        if not enabled:
            with self.lock:
                if self.state == "preview":
                    self._stop_preview_locked()
                    self.state = "idle"
                    self.hub.set_active_source("idle")
            return

        params = validate_run_parameters(request, self.demo_mode, model_required=False)
        with self.lock:
            if self.state in ACTIVE_STATES:
                raise ApiError("Stop the pipeline before viewing the camera")
            self._stop_preview_locked()
            self.error = None
            self.telemetry = self._empty_telemetry()
            self.params = params
            self.state = "preview"
            self.started_at = time.time()
            self.hub.set_active_source("preview")

            if self.demo_mode:
                self._start_demo_locked(raw_camera_only=True)
                self.log("[demo] raw camera preview")
                return

            self._keep_camera_framerate_stable(params["device"])
            if params.get("file"):
                command = [
                    "gst-launch-1.0", "-q",
                    "nvurisrcbin", f"uri=file://{params['file']}", "file-loop=1", "!",
                    "nvvideoconvert", "!", "video/x-raw,format=I420", "!",
                    "jpegenc", "quality=80", "!",
                    "tcpserversink", "host=127.0.0.1", f"port={RAW_CAMERA_PORT}", "sync=true",
                ]
            else:
                command = [
                    "gst-launch-1.0", "-q", "v4l2src", f"device={params['device']}", "!",
                    f"image/jpeg,width={params['width']},height={params['height']},framerate={params['fps']}/1", "!",
                    "tcpserversink", "host=127.0.0.1", f"port={RAW_CAMERA_PORT}", "sync=false",
                ]  # fmt: skip
            self._append_log_locked(f"preview: {' '.join(command)}")
            try:
                self.preview_process = subprocess.Popen(
                    command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1, start_new_session=True
                )
            except OSError as e:
                self.state, self.error = "error", f"gst-launch-1.0 not found: {e}"
                self.hub.set_active_source("idle")
                raise ApiError(self.error)
            threading.Thread(target=self._read_process_output, args=(self.preview_process, "preview"), daemon=True).start()

    @staticmethod
    def _keep_camera_framerate_stable(device: str) -> None:
        """Empêche la caméra de baisser sa cadence en lumière faible (voir detection/camera_tuning.py)."""
        if device.startswith("/dev/") and shutil.which("v4l2-ctl"):
            subprocess.run(["v4l2-ctl", "-d", device, "-c", "exposure_dynamic_framerate=0"], capture_output=True, timeout=3)

    def _stop_preview_locked(self) -> None:
        self.demo_generation += 1  # arrête la démo si elle tourne
        process, self.preview_process = self.preview_process, None
        if process and process.poll() is None:
            stop_process_group(process, signal.SIGTERM, patience_seconds=2)

    # ------------------------------------------------------------------ lecture de la sortie des programmes lancés
    def _read_process_output(self, process: subprocess.Popen, kind: str) -> None:
        """Copie chaque ligne affichée par le programme dans les logs de l'interface, puis réagit à sa fin."""
        for line in process.stdout:
            line = line.rstrip()
            if line:
                self.log(line)
        exit_code = process.wait()

        with self.lock:
            if kind == "detection":
                if self.detection_process is not process:
                    return
                self.detection_process = None
                requested = self.stop_requested
            else:
                if self.preview_process is not process:
                    return
                self.preview_process = None

        if kind == "detection":
            self._on_detection_finished(exit_code, requested)
        else:
            with self.lock:
                if self.state == "preview":  # l'aperçu s'est arrêté tout seul: c'est une erreur
                    self.state, self.error = "error", self._last_error_line() or f"gst-launch exited ({exit_code})"
                    self.hub.set_active_source("idle")

    # ------------------------------------------------------------------ mode démo
    def _start_demo_locked(self, raw_camera_only: bool) -> None:
        self.demo_generation += 1
        threading.Thread(
            target=run_demo_simulation, args=(self, self.demo_generation, raw_camera_only), daemon=True
        ).start()

    # ------------------------------------------------------------------ état envoyé au navigateur
    def build_status_snapshot(self, log_cursor: int):
        """Retourne (état complet, nouveau curseur de logs). Envoyé ~10 fois par seconde au navigateur."""
        with self.lock:
            new_line_count = min(self.log_total - log_cursor, len(self.logs))
            new_lines = list(self.logs)[-new_line_count:] if new_line_count > 0 else []

            telemetry = dict(self.telemetry)
            age_ms = int((time.time() - telemetry["t"]) * 1000) if telemetry["t"] else None
            telemetry.pop("t", None)
            telemetry["age_ms"] = age_ms  # ancienneté du dernier résultat: sert à savoir si le flux est "vivant"

            active = self.state in ACTIVE_STATES
            forward = self.udp_forward_target
            snapshot = {
                "run": {
                    "state": self.state,
                    "pipeline": "uav-detect" if active else ("camera-preview" if self.state == "preview" else None),
                    "request": f"#{self.request_id}" if self.request_id else None,
                    "worker": (self.detection_process.pid if self.detection_process else None)
                    or ("demo" if self.demo_mode and active else None),
                    "started": self.started_at if self.state != "idle" else None,
                    "updated": self.updated_at,
                    "error": self.error,
                    "turret": f"{forward[0]}:{forward[1]}" if forward else None,
                },
                "params": self.params,
                "tel": telemetry,
                "tracking": self.tracking.snapshot(time.time(), self.state == "running"),
                "turret": self.turret.status() if self.turret is not None else None,
                "logs": new_lines,
                "demo": self.demo_mode,
            }
            return snapshot, self.log_total

    # ------------------------------------------------------------------ fermeture du serveur
    def shutdown(self) -> None:
        if self.detection_process:
            self.stop_detection_process(self.detection_process)
        with self.lock:
            self._stop_preview_locked()
