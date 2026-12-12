"""Pilotage de la tourelle (ESP32 + moteurs pas à pas) directement par le serveur web.

Le serveur ouvre lui-même le port série de l'ESP32 (câble USB). La cible arrive ici sans
relais UDP, donc avec moins de latence. Le protocole série vient de Gilles/camera_to_esp32.py,
le firmware de Gilles/src/main.cpp.

Modes (choisis dans l'interface) :
  stop    moteurs arrêtés. C'est le mode au démarrage, après une reconnexion et après ARRÊT D'URGENCE
  manual  flèches du clavier ou boutons de l'interface
  auto    la tourelle suit la cible détectée. Le suivi tourne sur l'ESP32 : il reçoit la cible de
          chaque image, la replace dans le repère de la tourelle au moment de la prise de vue
          (latence compensée), la filtre (Kalman), anticipe et pilote les moteurs. Cible perdue :
          il continue sur la prédiction un court instant, puis revient au repos.

Sécurité :
  - l'ESP32 demande l'arrêt après 0,25 s sans commande valide, suivi USB compris (serveur arrêté,
    câble débranché) ; le freinage conserve le couple. On renvoie la commande toutes les 50 ms ;
  - son suivi automatique n'est actif qu'en mode auto : la commande de suivi (coupé / actif) est
    renvoyée avec chaque commande. Un redémarrage détecté impose le mode stop ;
  - en manuel, les touches sont relâchées si le navigateur ne confirme plus qu'elles sont enfoncées
    (onglet fermé, réseau coupé...).

L'ESP32 envoie « P <vertical> <horizontal> <état du suivi> <détection> <visée> G1 <démarrage> »
10 fois par seconde : positions affichées, et en suivi auto la cible telle que l'ESP32 la voit et
la direction qu'il vise (prédiction comprise), dessinées sur la vidéo et la boussole.
"""

import fcntl
import glob
import math
import os
import re
import select
import sys
import termios
import threading
import time
from typing import Callable, Optional

from request_validation import ApiError
from settings import (
    CAMERA_HFOV_DEG,
    MANUAL_SPEEDS_US,
    PAN_STEPS_PER_TURN,
    PROJECT_ROOT,
    TILT_MAX_STEPS,
    TURRET_PORT_PATTERNS,
)

sys.path.insert(0, str(PROJECT_ROOT / "Gilles"))
try:
    import camera_to_esp32 as esp32  # protocole série de l'ESP32 (trames, ouverture du port)
except ImportError as import_error:  # dossier Gilles/ absent : l'interface marche, sans tourelle
    esp32 = None
    ESP32_IMPORT_ERROR = str(import_error)

HEARTBEAT_S = 0.05  # renvoi de la commande (l'ESP32 coupe après 0,25 s sans rien)
MANUAL_KEYS_TIMEOUT_S = 0.35  # le navigateur confirme les touches toutes les 0,1 s
RECONNECT_EVERY_S = 2.0
POSITION_STALE_S = 1.0
CONNECT_TIMEOUT_S = 2.0  # laisse à l'ESP32 le temps de démarrer après l'ouverture USB
WRITE_TIMEOUT_S = 0.05  # ne pas bloquer le fil série au-delà d'un battement
TARGET_STALE_S = 0.3
HOME_TIMEOUT_S = 30.0  # abandon du retour en position initiale s'il n'arrive pas (axe bloqué)
ZERO_POSITION_FRAME = bytes((0xFF, 0xC0))
# G1 identifie le protocole avec arrêt sur perte USB ; l'identifiant change à chaque démarrage.
# Angles du suivi (détection yaw / pitch, visée yaw / pitch) en dixièmes de degré, « - » si absents.
ANGLE = rb"(-?\d{1,6}|-)"
POSITION_LINE = re.compile(rb"P (-?\d{1,9}) (-?\d{1,9}) ([DITCR]) " + b" ".join([ANGLE] * 4) + rb" G1 (\d{1,10})")
TrackingAngles = tuple[Optional[float], Optional[float], Optional[float], Optional[float]]
NO_ANGLES: TrackingAngles = (None, None, None, None)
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
        """Transmet toute la trame, ou signale une liaison bloquée ; aucun octet perdu en silence."""
        remaining = memoryview(frame)
        deadline = time.monotonic() + WRITE_TIMEOUT_S
        while remaining:
            if time.monotonic() >= deadline:
                raise TimeoutError("serial write timed out")
            try:
                written = os.write(self.fd, remaining)
            except BlockingIOError:
                select.select([], [self.fd], [], max(0.0, deadline - time.monotonic()))
                continue
            except InterruptedError:
                continue
            if written <= 0:
                raise OSError("serial write returned no bytes")
            remaining = remaining[written:]

    def read_positions(self) -> Optional[tuple[int, int, str, int, TrackingAngles]]:
        """Dernière ligne P compatible : (vertical, horizontal, état, démarrage, angles du suivi), ou None."""
        if not os.path.exists(self.path):
            raise OSError("serial port unplugged")
        try:
            data = os.read(self.fd, 4096)
        except BlockingIOError:
            data = b""
        *lines, rest = (self.buffer + data).split(b"\n")
        self.buffer = rest[-96:]
        latest = None
        for line in lines:
            match = POSITION_LINE.fullmatch(line.strip())
            if match and int(match.group(8)) <= 0xFFFFFFFF:
                angles = tuple(None if value == b"-" else int(value) / 10 for value in match.group(4, 5, 6, 7))
                latest = (int(match.group(1)), int(match.group(2)), match.group(3).decode(), int(match.group(8)), angles)
        return latest

    def close(self) -> None:
        try:
            fcntl.ioctl(self.fd, termios.TIOCNXCL)  # libère aussi le verrou si le simulateur garde le PTY ouvert
        except OSError:
            pass
        finally:
            os.close(self.fd)


class SimulatedLink:
    """Fausse tourelle pour tester l'interface sans ESP32 (mode démo, ou --turret-port sim).

    Imite le firmware : vitesse = 500 000 / délai pas/s, arrêt sans trame depuis 0,25 s,
    vertical borné entre 0 et TILT_MAX_STEPS, horizontal remis à 0 après un tour.
    Son suivi automatique est une simple loi proportionnelle vers la dernière cible reçue, sans
    prédiction ni retour au repos : il ne valide pas le suivi. Pour essayer le vrai firmware sans
    tourelle : Gilles/simulateur.sh.
    """

    path = "simulator"
    TRACKING_GAIN_PER_S = 3.0  # vitesse (°/s) par degré d'écart
    TRACKING_MAX_DEG_PER_S = 60.0
    TARGET_TIMEOUT_S = 0.3  # comme DETECTION_TIMEOUT_MS du firmware

    def __init__(self):
        self.keys, self.delay_us = 0, 10000
        self.pitch, self.yaw = 0.0, 0.0
        self.last_frame_at = self.last_step_at = self.last_report_at = time.monotonic()
        self.tracking, self.target, self.target_at = False, None, 0.0
        self.boot_id = time.monotonic_ns() & 0xFFFFFFFF
        self.stop_latched = False
        self.goto: Optional[tuple[int, int]] = None  # (vertical, horizontal) visés, en pas

    def write(self, frame: bytes) -> None:
        if frame == ZERO_POSITION_FRAME:
            self.pitch = self.yaw = 0.0
            self.keys, self.target = 0, None
        elif len(frame) == 10 and frame[:2] == b"\xff\xd0":  # aller à une position (comme le firmware)
            def position(b: bytes) -> int:
                value = (b[0] << 14) | (b[1] << 7) | b[2]
                return value - (1 << 21) if value & (1 << 20) else value
            self.goto = (position(frame[2:5]), position(frame[5:8]))
            self.keys, self.delay_us = 0, (frame[8] << 7) | frame[9]
            self.tracking, self.target = False, None
            self.last_frame_at = time.monotonic()
        elif len(frame) == 4 and frame[0] == 0xFF and frame[1] & 0xF0 == 0xB0:
            self.keys, self.delay_us = frame[1] & 0x0F, (frame[2] << 7) | frame[3]
            self.goto = None
            self.last_frame_at = time.monotonic()
            if self.keys:
                self.tracking, self.target = False, None  # comme le firmware : une touche coupe le suivi
        elif frame in (esp32.build_auto_tracking_frame(True), esp32.build_auto_tracking_frame(False)):
            self.last_frame_at = time.monotonic()
            if frame[1] == 0xE0:
                self.stop_latched = False
            elif self.stop_latched:
                return
            if self.tracking != (frame[1] == 0xE1):
                self.tracking, self.target = frame[1] == 0xE1, None  # seul un changement remet à zéro
        elif frame == esp32.NO_TARGET_FRAME:
            self.target = None
        elif len(frame) == 6 and frame[:2] == b"\xff\xf0":
            scale = esp32.VISION_SCALE
            self.target = (((frame[2] << 7) | frame[3]) / scale * 2 - 1, ((frame[4] << 7) | frame[5]) / scale * 2 - 1)
            self.target_at = time.monotonic()

    def _tracking_speeds(self, now: float) -> tuple[float, float]:
        """Vitesses (vertical, horizontal) en pas/s vers la dernière cible, ou (0, 0)."""
        if not self.tracking or self.target is None or now - self.target_at > self.TARGET_TIMEOUT_S:
            return 0.0, 0.0
        half_h = math.radians(CAMERA_HFOV_DEG) / 2
        half_v = math.atan(math.tan(half_h) * 9 / 16)  # image 16:9
        yaw_error = math.degrees(math.atan(self.target[0] * math.tan(half_h)))
        pitch_error = -math.degrees(math.atan(self.target[1] * math.tan(half_v)))  # +y = bas
        clamp = lambda v: max(-self.TRACKING_MAX_DEG_PER_S, min(self.TRACKING_MAX_DEG_PER_S, v))
        return (clamp(self.TRACKING_GAIN_PER_S * pitch_error) * TILT_MAX_STEPS / 90.0,
                clamp(self.TRACKING_GAIN_PER_S * yaw_error) * PAN_STEPS_PER_TURN / 360.0)

    def read_positions(self) -> Optional[tuple[int, int, str, int, TrackingAngles]]:
        now = time.monotonic()
        seconds = now - self.last_step_at
        steps = 500000.0 / max(self.delay_us, 100) * seconds
        self.last_step_at = now
        if self.tracking and now - self.last_frame_at >= 0.25:
            self.tracking, self.target, self.stop_latched = False, None, True
        keys = self.keys if now - self.last_frame_at < 0.25 else 0
        tilt = (1 if keys & esp32.KEY_UP else 0) - (1 if keys & esp32.KEY_DOWN else 0)
        pan = (1 if keys & esp32.KEY_RIGHT else 0) - (1 if keys & esp32.KEY_LEFT else 0)
        tilt_speed, pan_speed = self._tracking_speeds(now)
        self.pitch = min(max(self.pitch + tilt * steps + tilt_speed * seconds, 0.0), TILT_MAX_STEPS)
        self.yaw += pan * steps + pan_speed * seconds
        if self.goto is not None and now - self.last_frame_at < 0.25:
            toward = lambda value, goal: goal if abs(goal - value) <= steps else value + math.copysign(steps, goal - value)
            self.pitch, self.yaw = toward(self.pitch, self.goto[0]), toward(self.yaw, self.goto[1])
        if abs(self.yaw) >= PAN_STEPS_PER_TURN:
            self.yaw = 0.0
        if now - self.last_report_at < 0.1:
            return None
        self.last_report_at = now
        seen = self.target is not None and now - self.target_at <= self.TARGET_TIMEOUT_S
        state = ("T" if seen else "I") if self.tracking else "D"
        angles = NO_ANGLES
        if self.tracking and seen:  # détection seulement : pas de prédiction dans ce simulateur
            half_h = math.radians(CAMERA_HFOV_DEG) / 2
            yaw = self.yaw * 360.0 / PAN_STEPS_PER_TURN + math.degrees(math.atan(self.target[0] * math.tan(half_h)))
            pitch = self.pitch * 90.0 / TILT_MAX_STEPS - math.degrees(math.atan(self.target[1] * math.tan(half_h) * 9 / 16))
            angles = (round(yaw, 1), round(pitch, 1), None, None)
        return round(self.pitch), round(self.yaw), state, self.boot_id, angles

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
        self.stopping = threading.Event()  # demandé par shutdown() : le fil arrête les moteurs et ferme le port
        self.thread: Optional[threading.Thread] = None

        self.link = None
        self.ready = False  # port ouvert ET réponse compatible confirmant l'arrêt
        self.stop_sent = False
        self.opened_at = 0.0
        self.boot_id: Optional[int] = None
        self.auto_confirmed = False
        self.port_cursor = 0
        self.error: Optional[str] = None
        self.next_connect_at = 0.0
        self.zero_requested = False

        self.mode = "stop"
        self.manual_keys, self.manual_keys_at = 0, 0.0
        self.manual_speed = "normal"
        self.invert_horizontal = self.invert_vertical = False
        self.target_frame: Optional[bytes] = None  # dernière cible pas encore envoyée à l'ESP32
        self.target_at = 0.0
        self.positions: Optional[tuple[int, int, str, int, TrackingAngles]] = None
        self.positions_at = 0.0
        self.command = (0, 10000)
        self.command_auto = False  # suivi automatique de l'ESP32 demandé avec la dernière commande
        self.command_homing = False  # retour en position initiale envoyé avec la dernière commande
        self.homing = False  # retour en position initiale (0° / 0°) en cours, en mode manuel
        self.homing_since = 0.0

        self.enabled = port_setting != "off" and esp32 is not None
        if esp32 is None:
            self.error = f"Gilles/camera_to_esp32.py not found ({ESP32_IMPORT_ERROR})"
        elif port_setting == "off":
            self.error = "disabled (--turret-port off)"

    def start(self) -> None:
        if self.enabled and self.thread is None and not self.stopping.is_set():
            self.thread = threading.Thread(target=self._run, name="turret", daemon=True)
            self.thread.start()

    # ------------------------------------------------------------------ commandes venant de l'interface
    def set_mode(self, mode: str) -> None:
        if mode not in MODES:
            raise ApiError("Unknown turret mode")
        with self.lock:
            if mode != "stop" and (not self.ready or self.stopping.is_set()):
                raise ApiError("Turret not connected")
            previous, self.mode = self.mode, mode
            self.manual_keys = 0
            self.homing = False
            self.target_frame = None
            self.auto_confirmed = False
        self.wake.set()
        if previous != mode:
            self.log(f"Turret mode: {mode}")

    def emergency_stop(self) -> None:
        with self.lock:
            self.mode, self.manual_keys = "stop", 0
            self.target_frame = None
            self.auto_confirmed = False
            self.homing = False
        self.wake.set()
        self.log("Turret: EMERGENCY STOP")

    def set_manual_keys(self, keys) -> None:
        if type(keys) is not int or not 0 <= keys <= 15:
            raise ApiError("Invalid keys")
        with self.lock:
            if self.mode != "manual":
                return  # touches ignorées hors du mode manuel
            self.manual_keys, self.manual_keys_at = keys, time.monotonic()
            if keys:
                self.homing = False  # une flèche reprend la main sur le retour en position initiale
        self.wake.set()

    def update_settings(self, request: dict) -> None:
        # Valider l'ensemble avant de modifier un réglage, même si une requête mélange les champs.
        for key in ("invert_horizontal", "invert_vertical"):
            if key in request and type(request[key]) is not bool:
                raise ApiError(f"Invalid value: {key}")
        if "manual_speed" in request and (
            not isinstance(request["manual_speed"], str) or request["manual_speed"] not in MANUAL_SPEEDS_US
        ):
            raise ApiError("Invalid manual speed")
        with self.lock:
            if "invert_horizontal" in request:
                self.invert_horizontal = bool(request["invert_horizontal"])
            if "invert_vertical" in request:
                self.invert_vertical = bool(request["invert_vertical"])
            if "manual_speed" in request:
                self.manual_speed = request["manual_speed"]
        self.wake.set()

    def zero_here(self) -> None:
        with self.lock:
            if not self.ready or self.stopping.is_set():
                raise ApiError("Turret not connected")
            self.zero_requested = True
            self.homing = False
        self.wake.set()
        self.log("Turret: current position set as 0° / 0°")

    def go_home(self) -> None:
        """Ramène la tourelle en position initiale (0° horizontal, horizon), en passant en manuel."""
        with self.lock:
            if not self.ready or self.stopping.is_set():
                raise ApiError("Turret not connected")
            previous, self.mode = self.mode, "manual"
            self.manual_keys, self.target_frame, self.auto_confirmed = 0, None, False
            self.homing, self.homing_since = True, time.monotonic()
        self.wake.set()
        if previous != "manual":
            self.log("Turret mode: manual")
        self.log("Turret: returning to initial position (0° / 0°)")

    # ------------------------------------------------------------------ cible venant de la détection
    def on_target(self, target: Optional[dict]) -> None:
        """Appelé pour chaque image analysée (thread de télémétrie) : la cible, ou son absence,
        part vers l'ESP32 en mode auto. C'est lui qui gère les détections manquées. Seule la
        dernière mesure disponible est envoyée (pas de file d'attente qui ajouterait du retard)."""
        if esp32 is None:
            return  # dossier Gilles/ absent : pas de tourelle
        frame = esp32.NO_TARGET_FRAME
        if target:
            try:
                frame = esp32.build_target_frame(float(target["ex"]), float(target["ey"]))
            except (KeyError, TypeError, ValueError, OverflowError):
                pass  # mesure invalide : signaler une absence de cible
        with self.lock:
            if self.mode != "auto" or not self.ready or self.stopping.is_set():
                return
            self.target_frame = frame
            self.target_at = time.monotonic()
        self.wake.set()  # réagit tout de suite, sans attendre le prochain tour de boucle

    # ------------------------------------------------------------------ boucle principale
    def _run(self) -> None:
        next_send_at = 0.0
        try:
            while not self.stopping.is_set():
                self.wake.wait(0.01)
                self.wake.clear()
                if self.stopping.is_set():
                    break
                now = time.monotonic()
                if self.link is None:
                    if now >= self.next_connect_at:
                        self._try_to_connect(now)
                        next_send_at = 0.0
                    continue
                try:
                    positions = self.link.read_positions()
                    if positions is not None and self._record_positions(positions, now):
                        next_send_at = 0.0  # arrêt prioritaire après redémarrage ou sécurité firmware
                    with self.lock:
                        if self.ready:
                            if now - self.positions_at >= POSITION_STALE_S:
                                raise OSError("ESP32 position reports timed out")
                        elif now - self.opened_at >= CONNECT_TIMEOUT_S:
                            raise OSError("no G1 stop confirmation (check port and flash the matching firmware)")
                        home_abandoned = self.homing and now - self.homing_since > HOME_TIMEOUT_S
                        if home_abandoned:
                            self.homing = False
                        command = self._command_locked(now)
                        auto = self.mode == "auto"
                        homing = self.homing
                        changed = command != self.command or auto != self.command_auto or homing != self.command_homing
                        self.command, self.command_auto, self.command_homing = command, auto, homing
                        zero, self.zero_requested = self.zero_requested, False
                        target_frame, self.target_frame = self.target_frame, None
                        if now - self.target_at > TARGET_STALE_S:
                            target_frame = None
                    if home_abandoned:
                        self.log("Turret: initial position not reached in 30 s, return abandoned")
                    if zero:
                        self.link.write(ZERO_POSITION_FRAME)
                    if changed or now >= next_send_at:
                        self.link.write(esp32.build_auto_tracking_frame(auto))
                        if homing:  # renvoyée à chaque battement, sinon l'ESP32 abandonne le déplacement
                            self.link.write(esp32.build_goto_frame(0, 0, MANUAL_SPEEDS_US[self.manual_speed]))
                        else:
                            self.link.write(esp32.build_speed_command_frame(*command))
                        if not auto:
                            self.stop_sent = True
                        next_send_at = time.monotonic() + HEARTBEAT_S
                    if auto and target_frame is not None:
                        self.link.write(target_frame)
                except OSError as error:
                    self._disconnect(f"serial link lost ({error})", now)
        finally:
            self._stop_and_close()

    def _record_positions(self, positions: tuple[int, int, str, int, TrackingAngles], now: float) -> bool:
        """Confirme le firmware et impose un nouvel arrêt si l'ESP32 redémarre ou coupe le suivi."""
        message = None
        with self.lock:
            restarted = self.boot_id is not None and positions[3] != self.boot_id
            auto_stopped = self.mode == "auto" and self.auto_confirmed and positions[2] == "D"
            if restarted or auto_stopped:
                self._reset_commands_locked()
                self.ready = self.stop_sent = False
                self.opened_at = now
                self.error = "ESP32 restarted" if restarted else "ESP32 stopped automatic tracking"
                message = f"Turret: {self.error} (mode stop)"
            self.boot_id = positions[3]
            self.positions, self.positions_at = positions, now
            if not self.ready and self.stop_sent and positions[2] == "D":
                self.ready, self.error = True, None
                message = f"Turret connected: {self.link.path} (mode stop, firmware G1 confirmed)"
            if self.mode == "auto" and positions[2] != "D":
                self.auto_confirmed = True
            if self.homing and positions[0] == 0 and positions[1] == 0:
                self.homing = False
                message = "Turret: initial position reached (0° / 0°)"
        if message:
            self.log(message)
        return restarted or auto_stopped

    def _reset_commands_locked(self) -> None:
        self.mode, self.manual_keys = "stop", 0
        self.target_frame, self.zero_requested = None, False
        self.command = (0, esp32.SLOWEST_STEP_DELAY_US)
        self.command_auto = self.auto_confirmed = False
        self.homing = self.command_homing = False

    def _command_locked(self, now: float) -> tuple[int, int]:
        """(touches, délai de demi-pas) à envoyer à l'ESP32 pour le mode courant.
        En auto, aucune touche : c'est le suivi de l'ESP32 qui pilote les moteurs."""
        keys, delay_us = 0, esp32.SLOWEST_STEP_DELAY_US
        if self.mode == "manual" and now - self.manual_keys_at < MANUAL_KEYS_TIMEOUT_S:
            keys, delay_us = self.manual_keys, MANUAL_SPEEDS_US[self.manual_speed]
        return self._apply_inversion_locked(keys), delay_us

    def _apply_inversion_locked(self, keys: int) -> int:
        """Inverse un axe en échangeant ses deux touches (moteur câblé à l'envers). Mode manuel
        seulement : le suivi de l'ESP32 suit le sens réglé dans le firmware (MIX, forwardHigh)."""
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
        ports = list(dict.fromkeys(port for pattern in TURRET_PORT_PATTERNS for port in sorted(glob.glob(pattern))))
        if not ports:
            return None
        port = ports[self.port_cursor % len(ports)]
        self.port_cursor += 1  # essayer aussi les autres ports si le premier est occupé ou incompatible
        return port

    def _try_to_connect(self, now: float) -> None:
        self.next_connect_at = now + RECONNECT_EVERY_S
        port = self._choose_port()
        if port is None:
            with self.lock:
                self.error = "no ESP32 found" if self.port_setting == "auto" else f"{self.port_setting} not found"
            return
        try:
            link = SimulatedLink() if port == "sim" else SerialLink(port)
        except (OSError, termios.error) as error:
            with self.lock:
                self.error = f"cannot open {port} ({error})"
            return
        with self.lock:
            self.link, self.error = link, "waiting for ESP32 G1 stop confirmation"
            self.ready = self.stop_sent = False
            self.opened_at, self.boot_id, self.positions = time.monotonic(), None, None
            self._reset_commands_locked()
        self.log(f"Turret port opened: {link.path} (waiting for firmware)")

    def _disconnect(self, reason: str, now: float) -> None:
        self._stop_and_close()
        with self.lock:
            self.error = reason
        self.next_connect_at = now + RECONNECT_EVERY_S
        self.log(f"Turret disconnected: {reason}")

    def _stop_and_close(self) -> None:
        """Fin du fil : suivi coupé, moteurs arrêtés, port fermé (seul ce fil écrit sur le port)."""
        with self.lock:
            link, self.link = self.link, None
            self.ready = self.stop_sent = False
            self.positions, self.boot_id = None, None
            self._reset_commands_locked()
        if link is not None:
            try:
                link.write(esp32.build_auto_tracking_frame(False))
                link.write(esp32.build_speed_command_frame(0, esp32.SLOWEST_STEP_DELAY_US))
            except OSError:
                pass
            finally:
                try:
                    link.close()
                except OSError:
                    pass

    def shutdown(self) -> None:
        """Arrête les moteurs et ferme le port avant la fermeture du serveur, puis attend le fil."""
        self.stopping.set()
        self.wake.set()
        if self.thread is not None:
            self.thread.join()

    # ------------------------------------------------------------------ état envoyé au navigateur
    def status(self) -> dict:
        now = time.monotonic()
        with self.lock:
            connected = self.ready and now - self.positions_at < POSITION_STALE_S and not self.stopping.is_set()
            positions = self.positions if connected else None
            keys, delay_us = self.command
            pan = bool(keys & esp32.KEY_RIGHT) != bool(keys & esp32.KEY_LEFT) if esp32 else False
            tilt = bool(keys & esp32.KEY_UP) != bool(keys & esp32.KEY_DOWN) if esp32 else False
            # Une diagonale a deux vitesses angulaires : conserver seulement les pas/s du libellé.
            degrees_per_step = (360.0 / PAN_STEPS_PER_TURN if pan else 90.0 / TILT_MAX_STEPS) if pan != tilt else 0
            tracking = positions[2] if positions is not None else None
            angles = positions[4] if positions is not None and self.mode == "auto" else NO_ANGLES
            direction = lambda yaw, pitch: None if yaw is None or pitch is None else {"yaw_deg": yaw, "pitch_deg": pitch}
            if self.mode == "auto":
                label = esp32.describe_tracking_state(tracking) if positions is not None else "suivi ESP32"
            elif self.homing:
                label, degrees_per_step = "retour en position initiale", 0
            else:
                label = esp32.describe_motor_command(keys, delay_us) if esp32 else "—"
            return {
                "enabled": self.enabled,
                "connected": connected,
                "port": self.link.path if self.link is not None else None,
                "error": self.error,
                "mode": self.mode,
                "homing": self.homing,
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
                    "deg_per_s": round(500000.0 / delay_us * degrees_per_step),
                    "label": label,
                },
                "tracking": tracking,  # état du suivi de l'ESP32 : D, I, T, C, R (None si inconnu)
                # En auto : la cible telle que l'ESP32 la voit, et la direction qu'il vise (prédiction
                # comprise), en degrés dans le repère de la tourelle (yaw 0 = départ, pitch 0 = horizon).
                "detection": direction(angles[0], angles[1]),
                "aim": direction(angles[2], angles[3]),
                "camera_hfov_deg": CAMERA_HFOV_DEG,
            }
