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
# Course des moteurs : doit correspondre au bloc 1 de Gilles/src/main.cpp (micro-pas 1/32)
PAN_STEPS_PER_TURN = 12800  # horizontal : 12800 pas = 360° (PAN_TURN_CW_STEPS)
TILT_MAX_STEPS = 1600  # vertical : 0 = horizon, 1600 pas = 90° (TILT_MAX_STEPS)
# Champ de vision horizontal de la caméra, en degrés : celle du modèle du firmware (bloc 6,
# Logitech C920 en 1920 x 1080, 78° en diagonale, soit 70,4° en horizontal). Sert à la boussole.
CAMERA_HFOV_DEG = 70.4
# Suivi automatique : il tourne sur l'ESP32 (filtre de Kalman, latence compensée), ses
# réglages sont dans le bloc 6 de Gilles/src/main.cpp.
# Vitesses du mode manuel (délai d'un demi-pas, en µs : petit = rapide)
MANUAL_SPEEDS_US = {"slow": 4000, "normal": 1500, "fast": 600}

# Résolutions proposées si on ne peut pas interroger la caméra
FALLBACK_CAMERA_MODES = [
    {"w": 1920, "h": 1080, "fps": 30},
    {"w": 1280, "h": 720, "fps": 30},
    {"w": 640, "h": 480, "fps": 30},
]
