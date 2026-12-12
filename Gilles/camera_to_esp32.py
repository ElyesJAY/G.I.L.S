"""Protocole série de l'ESP32 de la tourelle (firmware Gilles/src/main.cpp).

Utilisé par web_ui/turret_controller.py, qui ouvre le port et envoie les trames. Le suivi
automatique tourne SUR L'ESP32 : on lui transmet la dernière cible disponible, il en
déduit la direction de la cible avec la position qu'avait la tourelle au moment de la prise
de vue (latence compensée), la filtre (Kalman), anticipe et pilote les moteurs.

Trames envoyées (0xFF, un en-tête, puis des octets de 7 bits) :
  0xFF 0xB0|touches d1 d2     touches maintenues + demi-période du signal de pas (µs, 2 x 7 bits)
  0xFF 0xC0                   zéro ici : la position actuelle devient horizon / horizontal 0
  0xFF 0xD0 p1 p2 p3 y1 y2 y3 d1 d2   aller à (vertical, horizontal) en pas (21 bits chacun), demi-période
  0xFF 0xE0 / 0xFF 0xE1       suivi automatique de l'ESP32 coupé / actif
  0xFF 0xF0 x1 x2 y1 y2       cible : centre de la boîte, 0..16383 depuis le coin haut gauche (14 bits)
  0xFF 0xF1                   aucune cible dans l'image
Reçu de l'ESP32, 10 fois par seconde :
  P <vertical> <horizontal> <état> <détection yaw> <détection pitch> <visée yaw> <visée pitch> G1 <boot>
  (positions en pas, angles en dixièmes de degré, « - » si absents ; boot change au redémarrage)

Sans commande valide pendant 0,25 s, l'ESP32 demande l'arrêt du mouvement manuel et du suivi
USB, avec freinage et maintien du couple. F0/F1 ne remplacent pas ce battement. Après une
coupure, le suivi exige E0 avant un nouveau E1. Des touches enfoncées coupent aussi le suivi ;
une trame sans touche ne le coupe pas. G1 est requis par le serveur pour confirmer le firmware.
"""

import math
import os
import struct
import termios
from typing import Optional

BAUD_RATE = termios.B115200
KEY_UP, KEY_DOWN, KEY_RIGHT, KEY_LEFT = 1, 2, 4, 8  # mêmes bits que KEY_*_BIT du firmware
FASTEST_STEP_DELAY_US = 25  # MIN_HALF_PERIOD_US du firmware
SLOWEST_STEP_DELAY_US = 10000  # MAX_HALF_PERIOD_US du firmware
VISION_SCALE = 16383  # 14 bits
NO_TARGET_FRAME = bytes((0xFF, 0xF1))
# État du suivi automatique de l'ESP32 (3e champ de la ligne P)
TRACKING_STATES = {
    "D": "suivi ESP32 coupé",
    "I": "en attente de cible",
    "T": "cible suivie",
    "C": "cible perdue, prédiction",
    "R": "retour au repos",
}


def open_esp32_serial_port(path: str) -> int:
    """Ouvre le port en 115200 bauds, octets bruts, sans blocage. Renvoie le descripteur.

    DTR et RTS sont relâchés aussitôt : sur la carte ESP32, ils commandent EN et GPIO0, et
    les laisser actifs pourrait redémarrer l'ESP32 ou le bloquer en mode téléversement.
    """
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attributes = termios.tcgetattr(fd)
        attributes[0] = 0  # iflag : aucune transformation à l'entrée
        attributes[1] = 0  # oflag : aucune transformation à la sortie
        attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # 8 bits, sans HUPCL
        attributes[3] = 0  # lflag : mode brut
        attributes[4] = attributes[5] = BAUD_RATE
        attributes[6][termios.VMIN] = 0
        attributes[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attributes)
        termios.tcflush(fd, termios.TCIOFLUSH)
        try:
            import fcntl
            fcntl.ioctl(fd, termios.TIOCMBIC, struct.pack("I", termios.TIOCM_DTR | termios.TIOCM_RTS))
        except (ImportError, AttributeError, OSError):
            pass  # adaptateur sans lignes de contrôle : rien à relâcher
    except (termios.error, OSError):
        os.close(fd)
        raise
    return fd


def build_speed_command_frame(keys: int, delay_us: int) -> bytes:
    """Touches maintenues (bits KEY_*) et demi-période du signal de pas en µs (petit = rapide)."""
    delay_us = max(FASTEST_STEP_DELAY_US, min(SLOWEST_STEP_DELAY_US, int(delay_us)))
    return bytes((0xFF, 0xB0 | (keys & 0x0F), delay_us >> 7, delay_us & 0x7F))


def build_goto_frame(pitch_steps: int, yaw_steps: int, delay_us: int) -> bytes:
    """Aller à une position absolue (pas d'axe), chaque axe vers sa cible. Comme les touches, la
    trame doit être renvoyée avant 0,25 s, sinon l'ESP32 abandonne le déplacement."""
    def position(value: int) -> tuple[int, int, int]:
        value = int(value) & 0x1FFFFF  # 21 bits, complément à deux
        return value >> 14, (value >> 7) & 0x7F, value & 0x7F

    delay_us = max(FASTEST_STEP_DELAY_US, min(SLOWEST_STEP_DELAY_US, int(delay_us)))
    return bytes((0xFF, 0xD0, *position(pitch_steps), *position(yaw_steps), delay_us >> 7, delay_us & 0x7F))


def build_auto_tracking_frame(enabled: bool) -> bytes:
    """Active ou coupe le suivi automatique fait par l'ESP32."""
    return bytes((0xFF, 0xE1 if enabled else 0xE0))


def build_target_frame(ex: float, ey: float) -> bytes:
    """Cible à l'écart (ex, ey) du centre de l'image, chacun entre -1 et +1 (+x droite, +y bas).
    Lève ValueError si une valeur n'est pas un nombre fini (mesure invalide)."""
    if not (math.isfinite(ex) and math.isfinite(ey)):
        raise ValueError("target offset is not finite")
    x = round(max(0.0, min(1.0, (ex + 1.0) / 2.0)) * VISION_SCALE)
    y = round(max(0.0, min(1.0, (ey + 1.0) / 2.0)) * VISION_SCALE)
    return bytes((0xFF, 0xF0, x >> 7, x & 0x7F, y >> 7, y & 0x7F))


def describe_motor_command(keys: int, delay_us: int) -> str:
    """Texte court d'une commande, affiché dans le panneau tourelle."""
    arrows = [arrow for bit, arrow in ((KEY_UP, "↑"), (KEY_DOWN, "↓"), (KEY_LEFT, "←"), (KEY_RIGHT, "→")) if keys & bit]
    if not arrows:
        return "arrêt"
    return f"{' '.join(arrows)}  {500000 / max(delay_us, FASTEST_STEP_DELAY_US):.0f} pas/s"


def describe_tracking_state(state: Optional[str]) -> str:
    return TRACKING_STATES.get(state or "", "état du suivi inconnu")
