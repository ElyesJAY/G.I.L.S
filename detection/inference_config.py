"""Écrit le fichier de configuration de l'élément `nvinfer` (le bloc d'IA de DeepStream).

Le fichier est régénéré à chaque lancement : les chemins et les seuils choisis dans
l'interface sont donc toujours pris en compte.

Deux familles de modèles :
  - modèle drone (ex. best_b1_fp16.engine) : 1 seule classe, "UAV" ;
  - modèle personne, reconnu à son nom qui commence par "person_"
    (ex. person_yolo11n_b1_fp16.engine) : YOLO COCO générique à 80 classes, dont on ne
    garde que la classe 0 ("person"). Sert à tester la tourelle sans drone.
"""

import argparse
from pathlib import Path

from settings import CLASS_LABELS_PATH, NVINFER_CONFIG_PATH, YOLO_DECODER_LIB

PERSON_MODEL_PREFIX = "person_"
COCO_CLASS_COUNT = 80
COCO_PERSON_CLASS_ID = 0


def is_person_model(options: argparse.Namespace) -> bool:
    return options.engine.name.startswith(PERSON_MODEL_PREFIX)


def onnx_matching_engine(options: argparse.Namespace) -> Path:
    """L'ONNX qui correspond à l'engine choisi (person_x_b1_fp16.engine -> person_x.onnx).

    Si l'engine doit être reconstruit, TensorRT ne repartira donc jamais du mauvais modèle.
    """
    stem = options.engine.name.removesuffix("_b1_fp16.engine").removesuffix(".engine")
    candidate = options.engine.with_name(f"{stem}.onnx")
    return candidate if candidate.exists() else options.onnx


def class_settings(options: argparse.Namespace) -> tuple[str, str, str]:
    """(nombre de classes, liste des noms, réglages par classe) pour le fichier nvinfer."""
    if not is_person_model(options):
        labels = "UAV\n"  # une seule classe: le drone
        per_class = f"""[class-attrs-all]
pre-cluster-threshold={options.conf}
nms-iou-threshold={options.nms_iou}
topk=20
"""
        return "1", labels, per_class

    # Modèle COCO : on garde uniquement les personnes. Les 79 autres classes (tasse, ordinateur...)
    # sont retirées deux fois : seuil 1.0 (jamais atteint) et filter-out-class-ids.
    labels = "person\n" + "".join(f"coco_{i}\n" for i in range(1, COCO_CLASS_COUNT))
    per_class = f"""[class-attrs-all]
pre-cluster-threshold=1.0
nms-iou-threshold={options.nms_iou}
topk=20

[class-attrs-{COCO_PERSON_CLASS_ID}]
pre-cluster-threshold={options.conf}
nms-iou-threshold={options.nms_iou}
topk=20
"""
    return str(COCO_CLASS_COUNT), labels, per_class


def write_nvinfer_config(options: argparse.Namespace) -> Path:
    class_count, labels, per_class = class_settings(options)
    CLASS_LABELS_PATH.write_text(labels)

    other_classes = ";".join(str(i) for i in range(int(class_count)) if i != COCO_PERSON_CLASS_ID)
    filter_line = f"filter-out-class-ids={other_classes}\n" if is_person_model(options) else ""
    onnx_path = onnx_matching_engine(options) if is_person_model(options) else options.onnx

    NVINFER_CONFIG_PATH.write_text(
        f"""[property]
gpu-id=0
# pixels 0..255 -> 0..1 (comme à l'entraînement)
net-scale-factor=0.00392156862745098
# 0 = RGB (format utilisé par Ultralytics à l'entraînement)
model-color-format=0
onnx-file={onnx_path}
model-engine-file={options.engine}
labelfile-path={CLASS_LABELS_PATH}
batch-size=1
# 0 = FP32, 2 = FP16 (2x plus rapide, précision identique ici)
network-mode={0 if options.fp32 else 2}
network-type=0
num-detected-classes={class_count}
{filter_line}gie-unique-id=1
process-mode=1
interval=0
# "letterbox" comme Ultralytics: on garde les proportions et on ajoute des bandes noires symétriques
maintain-aspect-ratio=1
symmetric-padding=1
scaling-filter=1
# Notre décodeur C++ ne fait que lire les boîtes. La fusion des doublons (NMS) est faite par nvinfer (2 = NMS)
cluster-mode=2
parse-bbox-func-name=NvDsInferParseYolo11
custom-lib-path={YOLO_DECODER_LIB}
disable-output-host-copy=0

{per_class}"""
    )
    return NVINFER_CONFIG_PATH
