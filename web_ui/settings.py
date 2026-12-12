"""Chemins, ports et constantes partagés par tous les fichiers de `web_ui/`."""

from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
STATIC_DIR = Path(__file__).resolve().parent / "static"  # page web (HTML, CSS, JavaScript)
MODELS_DIR = PROJECT_ROOT / "models"
MEDIA_DIR = PROJECT_ROOT / "media"  # fichiers vidéo proposés comme source (démo)
DETECTION_SCRIPT = PROJECT_ROOT / "detection" / "run_detection.py"  # le programme lancé par le bouton Start

# Ports locaux (127.0.0.1) utilisés entre le programme de détection et ce serveur web
TELEMETRY_UDP_PORT = 5005  # détection -> serveur: un JSON par image (cible, nombre de détections)
ANNOTATED_VIDEO_PORT = 5600  # détection -> serveur: images JPEG avec les boîtes dessinées (TCP)
RAW_CAMERA_PORT = 5601  # aperçu de la caméra brute, sans IA (TCP)

# --- Tourelle (ESP32 branché en USB) -------------------------------------------------
# Ports série essayés quand --turret-port vaut "auto" (le premier trouvé est utilisé).
# Pas de /dev/cu.usbmodem* : sur le Mac, c'est la console série de la Jetson, pas l'ESP32.
TURRET_PORT_PATTERNS = [
    "/dev/ttyUSB*", "/dev/ttyACM*",  # Jetson / Linux
    "/dev/cu.usbserial*", "/dev/cu.SLAB_USBtoUART*", "/dev/cu.wchusbserial*",  # Mac
]
# Course des moteurs : doit correspondre à Gilles/src/main.cpp
PAN_STEPS_PER_TURN = 1680  # horizontal : 1680 pas = 360°
TILT_MAX_STEPS = 165  # vertical : 0 = horizon, 165 pas = 90° (caméra à la verticale)
# Champ de vision horizontal de la caméra, en degrés. Approximation : sert seulement à la boussole.
CAMERA_HFOV_DEG = 65.0
# Suivi automatique : réglages doux pour commencer (mêmes rôles que les options de camera_to_esp32.py)
AUTO_DEAD_ZONE = 0.10  # --dead-zone : pas de mouvement si la cible est à moins de 10 % du centre
AUTO_SLOW_US = 6000  # --slow-us : délai de pas quand la cible sort à peine de la zone morte
AUTO_FAST_US = 1500  # --fast-us : délai de pas quand la cible est au bord de l'image (~70°/s)
# Vitesses du mode manuel (délai d'un demi-pas, en µs : petit = rapide)
MANUAL_SPEEDS_US = {"slow": 4000, "normal": 1500, "fast": 600}

# Résolutions proposées si on ne peut pas interroger la caméra
FALLBACK_CAMERA_MODES = [
    {"w": 1920, "h": 1080, "fps": 30},
    {"w": 1280, "h": 720, "fps": 30},
    {"w": 640, "h": 480, "fps": 30},
]
