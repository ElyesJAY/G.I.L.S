"""Pilotage de la tourelle (ESP32 + moteurs pas à pas) directement par le serveur web.

Le serveur ouvre lui-même le port série de l'ESP32 : plus besoin de lancer
Gilles/camera_to_esp32.py à côté (et il ne faut PAS le lancer en même temps : le port est
réservé par ce fichier). La cible arrive ici sans relais UDP, donc avec moins de latence.
Le protocole série et la loi de commande du suivi viennent de Gilles/camera_to_esp32.py.

Modes (choisis dans l'interface) :
  stop    moteurs arrêtés. C'est le mode au démarrage, après une reconnexion et après ARRÊT D'URGENCE
  manual  flèches du clavier ou boutons de l'interface
  auto    la tourelle suit la cible détectée

Sécurité :
  - l'ESP32 coupe les moteurs s'il ne reçoit rien pendant 0,25 s ; on renvoie la commande toutes les 50 ms ;
  - en manuel, les touches sont relâchées si le navigateur ne confirme plus qu'elles sont enfoncées
    (onglet fermé, réseau coupé...) ;
  - en auto, la tourelle s'arrête si la cible n'est plus vue depuis TARGET_HOLD_S.

L'ESP32 envoie « P <vertical> <horizontal> » 10 fois par seconde : ce sont les positions affichées.
"""

import fcntl
import glob
import os
import re
import sys
import termios
import threading
import time
from typing import Callable, Optional

from request_validation import ApiError
from settings import (
    AUTO_DEAD_ZONE,
    AUTO_FAST_US,
    AUTO_SLOW_US,
    CAMERA_HFOV_DEG,
    MANUAL_SPEEDS_US,
    PAN_STEPS_PER_TURN,
    PROJECT_ROOT,
    TILT_MAX_STEPS,
    TURRET_PORT_PATTERNS,
)

sys.path.insert(0, str(PROJECT_ROOT / "Gilles"))
try:
    import camera_to_esp32 as esp32  # protocole série + loi de commande, partagés avec l'outil en ligne de commande
except ImportError as import_error:  # dossier Gilles/ absent : l'interface marche, sans tourelle
    esp32 = None
    ESP32_IMPORT_ERROR = str(import_error)

HEARTBEAT_S = 0.05  # renvoi de la commande (l'ESP32 coupe après 0,25 s sans rien)
MANUAL_KEYS_TIMEOUT_S = 0.35  # le navigateur confirme les touches toutes les 0,1 s
TARGET_HOLD_S = 0.10  # une détection manquée (~3 images) ne stoppe pas la tourelle
RECONNECT_EVERY_S = 2.0
POSITION_STALE_S = 1.0
ZERO_POSITION_FRAME = bytes((0xFF, 0xC0))
POSITION_LINE = re.compile(rb"P (-?\d{1,9}) (-?\d{1,9})")
MODES = ("stop", "manual", "auto")


# ---------------------------------------------------------------------- liaisons
class SerialLink:
    """Le vrai ESP32, sur un port série USB."""

    def __init__(self, path: str):
        self.path = path
        self.fd = esp32.open_esp32_serial_port(path)
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)  # personne d'autre ne peut ouvrir le port
        except OSError:
            pass
        self.buffer = b""

    def write(self, frame: bytes) -> None:
        try:
            os.write(self.fd, frame)
        except BlockingIOError:
            pass  # le prochain envoi, 50 ms plus tard, répète la commande

    def read_positions(self) -> Optional[tuple[int, int]]:
        if not os.path.exists(self.path):
            raise OSError("serial port unplugged")
        try:
            data = os.read(self.fd, 4096)
        except BlockingIOError:
            data = b""
        *lines, rest = (self.buffer + data).split(b"\n")
        self.buffer = rest[-64:]
        latest = None
        for line in lines:
            match = POSITION_LINE.fullmatch(line.strip())
            if match:
                latest = (int(match.group(1)), int(match.group(2)))
        return latest

    def close(self) -> None:
        os.close(self.fd)


class SimulatedLink:
    """Fausse tourelle pour tester l'interface sans ESP32 (mode démo, ou --turret-port sim).

    Imite le firmware : vitesse = 500 000 / délai pas/s, arrêt sans trame depuis 0,25 s,
    vertical borné entre 0 et TILT_MAX_STEPS, horizontal remis à 0 après un tour.
    """

    path = "simulator"

    def __init__(self):
        self.keys, self.delay_us = 0, 10000
        self.pitch, self.yaw = 0.0, 0.0
        self.last_frame_at = self.last_step_at = self.last_report_at = time.monotonic()

    def write(self, frame: bytes) -> None:
        if frame == ZERO_POSITION_FRAME:
            self.pitch = self.yaw = 0.0
        elif len(frame) == 4 and frame[0] == 0xFF and frame[1] & 0xF0 == 0xB0:
            self.keys, self.delay_us = frame[1] & 0x0F, (frame[2] << 7) | frame[3]
            self.last_frame_at = time.monotonic()

    def read_positions(self) -> Optional[tuple[int, int]]:
        now = time.monotonic()
        steps = 500000.0 / max(self.delay_us, 100) * (now - self.last_step_at)
        self.last_step_at = now
        keys = self.keys if now - self.last_frame_at < 0.25 else 0
        tilt = (1 if keys & esp32.KEY_UP else 0) - (1 if keys & esp32.KEY_DOWN else 0)
        pan = (1 if keys & esp32.KEY_RIGHT else 0) - (1 if keys & esp32.KEY_LEFT else 0)
        self.pitch = min(max(self.pitch + tilt * steps, 0.0), TILT_MAX_STEPS)
        self.yaw += pan * steps
        if abs(self.yaw) >= PAN_STEPS_PER_TURN:
            self.yaw = 0.0
        if now - self.last_report_at < 0.1:
            return None
        self.last_report_at = now
        return round(self.pitch), round(self.yaw)

    def close(self) -> None:
        pass


# ---------------------------------------------------------------------- contrôleur
class TurretController:
    def __init__(self, port_setting: str, log: Callable[[str], None]):
        """port_setting : "auto" (cherche l'ESP32), "sim" (simulateur), "off", ou un chemin /dev/..."""
        self.port_setting = port_setting
        self.log = log
        self.lock = threading.Lock()
        self.wake = threading.Event()

        self.link = None
        self.error: Optional[str] = None
        self.next_connect_at = 0.0
        self.zero_requested = False

        self.mode = "stop"
        self.manual_keys, self.manual_keys_at = 0, 0.0
        self.manual_speed = "normal"
        self.invert_horizontal = self.invert_vertical = False
        self.target_offset: Optional[tuple[float, float]] = None
        self.target_at = 0.0
        self.positions: Optional[tuple[int, int]] = None
        self.positions_at = 0.0
        self.command = (0, 10000)

        self.enabled = port_setting != "off" and esp32 is not None
        if esp32 is None:
            self.error = f"Gilles/camera_to_esp32.py not found ({ESP32_IMPORT_ERROR})"
        elif port_setting == "off":
            self.error = "disabled (--turret-port off)"

    def start(self) -> None:
        if self.enabled:
            threading.Thread(target=self._run, name="turret", daemon=True).start()

    # ------------------------------------------------------------------ commandes venant de l'interface
    def set_mode(self, mode: str) -> None:
        if mode not in MODES:
            raise ApiError("Unknown turret mode")
        with self.lock:
            if mode != "stop" and self.link is None:
                raise ApiError("Turret not connected")
            previous, self.mode = self.mode, mode
            self.manual_keys = 0
        self.wake.set()
        if previous != mode:
            self.log(f"Turret mode: {mode}")

    def emergency_stop(self) -> None:
        with self.lock:
            self.mode, self.manual_keys = "stop", 0
        self.wake.set()
        self.log("Turret: EMERGENCY STOP")

    def set_manual_keys(self, keys) -> None:
        try:
            keys = int(keys)
        except (TypeError, ValueError):
            raise ApiError("Invalid keys")
        with self.lock:
            if self.mode != "manual":
                return  # touches ignorées hors du mode manuel
            self.manual_keys, self.manual_keys_at = keys & 0x0F, time.monotonic()
        self.wake.set()

    def update_settings(self, request: dict) -> None:
        with self.lock:
            if "invert_horizontal" in request:
                self.invert_horizontal = bool(request["invert_horizontal"])
            if "invert_vertical" in request:
                self.invert_vertical = bool(request["invert_vertical"])
            if "manual_speed" in request:
                if request["manual_speed"] not in MANUAL_SPEEDS_US:
                    raise ApiError("Invalid manual speed")
                self.manual_speed = request["manual_speed"]
        self.wake.set()

    def zero_here(self) -> None:
        with self.lock:
            if self.link is None:
                raise ApiError("Turret not connected")
            self.zero_requested = True
        self.wake.set()
        self.log("Turret: current position set as 0° / 0°")

    # ------------------------------------------------------------------ cible venant de la détection
    def on_target(self, target: Optional[dict]) -> None:
        """Appelé pour chaque image analysée (thread de télémétrie)."""
        if not target:
            return  # la cible est gardée TARGET_HOLD_S, puis la tourelle s'arrête
        try:
            offset = (float(target["ex"]), float(target["ey"]))
        except (KeyError, TypeError, ValueError):
            return
        with self.lock:
            self.target_offset, self.target_at = offset, time.monotonic()
            auto = self.mode == "auto"
        if auto:
            self.wake.set()  # réagit tout de suite, sans attendre le prochain tour de boucle

    # ------------------------------------------------------------------ boucle principale
    def _run(self) -> None:
        next_send_at = 0.0
        while True:
            self.wake.wait(0.01)
            self.wake.clear()
            now = time.monotonic()
            if self.link is None:
                if now >= self.next_connect_at:
                    self._try_to_connect(now)
                continue
            try:
                positions = self.link.read_positions()
                with self.lock:
                    if positions is not None:
                        self.positions, self.positions_at = positions, now
                    command = self._command_locked(now)
                    changed, self.command = command != self.command, command
                    zero, self.zero_requested = self.zero_requested, False
                if zero:
                    self.link.write(ZERO_POSITION_FRAME)
                if changed or now >= next_send_at:
                    self.link.write(esp32.build_speed_command_frame(*command))
                    next_send_at = now + HEARTBEAT_S
            except OSError as error:
                self._disconnect(f"serial link lost ({error})", now)

    def _command_locked(self, now: float) -> tuple[int, int]:
        """(touches, délai de demi-pas) à envoyer à l'ESP32 pour le mode courant."""
        keys, delay_us = 0, esp32.SLOWEST_STEP_DELAY_US
        if self.mode == "manual" and now - self.manual_keys_at < MANUAL_KEYS_TIMEOUT_S:
            keys, delay_us = self.manual_keys, MANUAL_SPEEDS_US[self.manual_speed]
        elif self.mode == "auto" and self.target_offset and now - self.target_at < TARGET_HOLD_S:
            ex, ey = self.target_offset
            keys, delay_us = esp32.motor_command_for_offset(
                ex, ey, AUTO_DEAD_ZONE, AUTO_SLOW_US, AUTO_FAST_US, False, False
            )
        return self._apply_inversion_locked(keys), delay_us

    def _apply_inversion_locked(self, keys: int) -> int:
        """Inverse un axe en échangeant ses deux touches (moteur câblé à l'envers)."""
        if self.invert_horizontal and bool(keys & esp32.KEY_RIGHT) != bool(keys & esp32.KEY_LEFT):
            keys ^= esp32.KEY_RIGHT | esp32.KEY_LEFT
        if self.invert_vertical and bool(keys & esp32.KEY_UP) != bool(keys & esp32.KEY_DOWN):
            keys ^= esp32.KEY_UP | esp32.KEY_DOWN
        return keys

    # ------------------------------------------------------------------ connexion
    def _choose_port(self) -> Optional[str]:
        if self.port_setting == "sim":
            return "sim"
        if self.port_setting != "auto":
            return self.port_setting if os.path.exists(self.port_setting) else None
        for pattern in TURRET_PORT_PATTERNS:
            found = sorted(glob.glob(pattern))
            if found:
                return found[0]
        return None

    def _try_to_connect(self, now: float) -> None:
        self.next_connect_at = now + RECONNECT_EVERY_S
        port = self._choose_port()
        if port is None:
            with self.lock:
                self.error = "no ESP32 found" if self.port_setting == "auto" else f"{self.port_setting} not found"
            return
        try:
            link = SimulatedLink() if port == "sim" else SerialLink(port)
        except OSError as error:
            with self.lock:
                self.error = f"cannot open {port} ({error})"
            return
        with self.lock:
            self.link, self.error = link, None
            self.mode, self.manual_keys, self.positions = "stop", 0, None
        self.log(f"Turret connected: {link.path} (mode stop)")

    def _disconnect(self, reason: str, now: float) -> None:
        with self.lock:
            link, self.link = self.link, None
            self.mode, self.error, self.positions = "stop", reason, None
        self.next_connect_at = now + RECONNECT_EVERY_S
        try:
            link.close()
        except OSError:
            pass
        self.log(f"Turret disconnected: {reason}")

    def shutdown(self) -> None:
        with self.lock:
            link = self.link
        if link is not None:
            try:
                link.write(esp32.build_speed_command_frame(0, esp32.SLOWEST_STEP_DELAY_US))
                link.close()
            except OSError:
                pass

    # ------------------------------------------------------------------ état envoyé au navigateur
    def status(self) -> dict:
        now = time.monotonic()
        with self.lock:
            positions = self.positions if now - self.positions_at < POSITION_STALE_S else None
            keys, delay_us = self.command
            return {
                "enabled": self.enabled,
                "connected": self.link is not None,
                "port": self.link.path if self.link is not None else None,
                "error": self.error,
                "mode": self.mode,
                "manual_speed": self.manual_speed,
                "invert_horizontal": self.invert_horizontal,
                "invert_vertical": self.invert_vertical,
                "positions": None if positions is None else {
                    "pitch": positions[0],
                    "yaw": positions[1],
                    "pitch_deg": round(positions[0] * 90.0 / TILT_MAX_STEPS, 1),
                    "yaw_deg": round(positions[1] * 360.0 / PAN_STEPS_PER_TURN, 1),
                },
                "command": {
                    "keys": keys,
                    "delay_us": delay_us,
                    "deg_per_s": round(500000.0 / delay_us * 360.0 / PAN_STEPS_PER_TURN) if keys else 0,
                    "label": esp32.describe_motor_command(keys, delay_us) if esp32 else "—",
                },
                "auto_dead_zone": AUTO_DEAD_ZONE,
                "camera_hfov_deg": CAMERA_HFOV_DEG,
            }
