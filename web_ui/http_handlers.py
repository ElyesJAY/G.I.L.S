"""Les "pages" du serveur web : tout ce que le navigateur peut demander.

    GET  /                  la page web (index.html, style.css, js/...)
    GET  /api/options       modèles et caméras disponibles
    GET  /api/formats       résolutions d'une caméra           (?device=/dev/video0)
    GET  /api/events        état en direct (Server-Sent Events, ~10 fois par seconde)
    GET  /stream.mjpg       la vidéo en direct (MJPEG)
    POST /api/start         lance la détection
    POST /api/stop          arrête la détection ou l'aperçu
    POST /api/preview       affiche / arrête la caméra brute
    POST /api/turret        change la destination UDP de la télémétrie
    POST /api/turret/mode   mode de la tourelle : {"mode": "stop" | "manual" | "auto"}
    POST /api/turret/estop  arrêt d'urgence de la tourelle
    POST /api/turret/keys   mode manuel : touches enfoncées {"keys": 0..15}, à confirmer toutes les 0,1 s
    POST /api/turret/settings  {"invert_horizontal", "invert_vertical", "manual_speed"}
    POST /api/turret/zero   la position actuelle devient 0° / 0°
    POST /api/turret/home   retour en position initiale (0° / 0°), en mode manuel
"""

import json
import mimetypes
import socket
import time
from http.server import BaseHTTPRequestHandler
from urllib.parse import parse_qs, urlparse

from available_options import list_camera_modes, list_cameras, list_models, list_video_files
from detection_manager import DetectionManager
from frame_hub import FrameHub
from request_validation import ApiError
from settings import STATIC_DIR, TELEMETRY_UDP_PORT
from turret_controller import TurretController

MAX_REQUEST_BYTES = 65536


class WebRequestHandler(BaseHTTPRequestHandler):
    server_version = "uav-ui"
    manager: DetectionManager  # renseignés dans run_web_ui.py
    hub: FrameHub
    turret: TurretController

    def log_message(self, fmt, *args):  # pas de ligne de log pour chaque requête
        pass

    # ------------------------------------------------------------------ outils
    def _send_json(self, obj, status: int = 200) -> None:
        body = json.dumps(obj).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _read_json_body(self) -> dict:
        length = int(self.headers.get("Content-Length") or 0)
        if length <= 0:
            return {}
        if length > MAX_REQUEST_BYTES:
            raise ApiError("Request body too large")
        try:
            request = json.loads(self.rfile.read(length))
        except ValueError:
            raise ApiError("Invalid JSON")
        if not isinstance(request, dict):
            raise ApiError("Expected a JSON object")
        return request

    # ------------------------------------------------------------------ GET
    def do_GET(self):
        url = urlparse(self.path)
        try:
            if url.path == "/api/options":
                self._send_available_options()
            elif url.path == "/api/formats":
                device = parse_qs(url.query).get("device", [""])[0]
                self._send_json({"formats": list_camera_modes(device)})
            elif url.path == "/api/events":
                self._stream_live_status()
            elif url.path == "/stream.mjpg":
                self._stream_video()
            else:
                self._send_static_file(url.path)
        except (BrokenPipeError, ConnectionResetError):
            pass  # le navigateur a fermé la page

    def _send_available_options(self) -> None:
        models, cameras = list_models(), list_video_files() + list_cameras()
        if self.manager.demo_mode:
            models = models or [{"id": "demo.engine", "label": "demo.engine  ·  TensorRT"}]
            cameras = cameras or [{"device": "demo", "label": "Demo camera  ·  /dev/video0"}]
        self._send_json({"models": models, "sources": cameras, "demo": self.manager.demo_mode})

    def _send_static_file(self, url_path: str) -> None:
        relative = "index.html" if url_path in {"", "/"} else url_path.lstrip("/")
        file = (STATIC_DIR / relative).resolve()
        if STATIC_DIR.resolve() not in file.parents or not file.is_file():  # interdit de sortir du dossier static/
            return self._send_json({"error": "not found"}, 404)
        data = file.read_bytes()
        content_type = mimetypes.guess_type(file.name)[0] or "application/octet-stream"
        if file.suffix == ".woff2":
            content_type = "font/woff2"
        elif file.suffix == ".js":
            content_type = "text/javascript"
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "public, max-age=86400" if file.suffix == ".woff2" else "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _stream_live_status(self) -> None:
        """Server-Sent Events: la connexion reste ouverte et on pousse l'état en continu."""
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()
        log_cursor = max(0, self.manager.log_total - 150)  # un nouvel onglet reçoit les 150 dernières lignes
        while True:
            snapshot, log_cursor = self.manager.build_status_snapshot(log_cursor)
            self.wfile.write(b"data: " + json.dumps(snapshot).encode() + b"\n\n")
            self.wfile.flush()
            time.sleep(0.1)

    def _stream_video(self) -> None:
        """MJPEG: une suite d'images JPEG dans une réponse HTTP qui ne se termine jamais."""
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)  # pas de délai d'envoi
        # Petit buffer d'envoi : au plus ~1 image en attente dans le noyau, pas une file qui grossit
        self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 128 * 1024)
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Pragma", "no-cache")
        self.end_headers()
        last_sequence = -1
        while True:
            frame, last_sequence = self.hub.wait_for_new_frame(last_sequence, 2.0)
            if frame is None:
                continue
            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(frame))
            self.wfile.write(frame)
            self.wfile.write(b"\r\n")
            self.wfile.flush()

    # ------------------------------------------------------------------ POST
    def do_POST(self):
        url = urlparse(self.path)
        try:
            request = self._read_json_body()
            if url.path == "/api/start":
                self.manager.start_detection(request)
            elif url.path == "/api/stop":
                self.manager.stop_detection()
            elif url.path == "/api/preview":
                self.manager.set_camera_preview(request, bool(request.get("on")))
            elif url.path == "/api/turret":
                self.manager.set_udp_forward_target(request.get("host", ""), request.get("port"))
            elif url.path == "/api/turret/mode":
                self.turret.set_mode(str(request.get("mode", "")))
            elif url.path == "/api/turret/estop":
                self.turret.emergency_stop()
            elif url.path == "/api/turret/keys":
                self.turret.set_manual_keys(request.get("keys"))
            elif url.path == "/api/turret/settings":
                self.turret.update_settings(request)
            elif url.path == "/api/turret/zero":
                self.turret.zero_here()
            elif url.path == "/api/turret/home":
                self.turret.go_home()
            else:
                return self._send_json({"error": "not found"}, 404)
            self._send_json({"ok": True})
        except ApiError as e:
            self._send_json({"error": str(e)}, 400)
        except (BrokenPipeError, ConnectionResetError):
            pass


def listen_for_telemetry(manager: DetectionManager) -> None:
    """Écoute en boucle les messages UDP envoyés par run_detection.py (un par image)."""
    udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    udp_socket.bind(("127.0.0.1", TELEMETRY_UDP_PORT))
    while True:
        packet, _ = udp_socket.recvfrom(8192)
        manager.handle_telemetry_packet(packet)
