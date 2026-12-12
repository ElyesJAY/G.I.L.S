"""Chemins et constantes partagés par tous les fichiers de `detection/`.

Si un fichier doit changer de place, on ne modifie que ce fichier-ci.
"""

import os
from pathlib import Path

# Racine du projet (le dossier qui contient detection/, models/, web_ui/...)
PROJECT_ROOT = Path(__file__).resolve().parents[1]

# --- Modèle d'IA ---------------------------------------------------------------------
DEFAULT_ONNX_PATH = PROJECT_ROOT / "models" / "best.onnx"
DEFAULT_ENGINE_PATH = PROJECT_ROOT / "models" / "best_b1_fp16.engine"

# Petite librairie C++ qui transforme la sortie brute de YOLO11 en boîtes (voir yolo11_decoder.cpp)
YOLO_DECODER_LIB = PROJECT_ROOT / "detection" / "libyolo11_decoder.so"

# --- DeepStream ----------------------------------------------------------------------
DEEPSTREAM_ROOT = Path(os.environ.get("DS_ROOT", "/opt/nvidia/deepstream/deepstream"))
TRACKER_LIB = DEEPSTREAM_ROOT / "lib" / "libnvds_nvmultiobjecttracker.so"
TRACKER_CONFIG = DEEPSTREAM_ROOT / "samples" / "configs" / "deepstream-app" / "config_tracker_NvDCF_perf.yml"

# --- Fichiers temporaires générés à chaque lancement ---------------------------------
NVINFER_CONFIG_PATH = Path("/tmp/uav_nvinfer_config.txt")
CLASS_LABELS_PATH = Path("/tmp/uav_class_labels.txt")

# Valeur utilisée par DeepStream quand un objet n'a pas (encore) d'identifiant de suivi
NO_TRACKER_ID = 0xFFFFFFFFFFFFFFFF
