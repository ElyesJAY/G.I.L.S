#!/usr/bin/env bash
# ÉTAPE 1 (sur le Mac) : convertit models/best.pt (PyTorch) en models/best.onnx.
# Le moteur TensorRT est construit ensuite SUR la Jetson (scripts/build_tensorrt_engine.sh).
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PY="${PY:-$HOME/Documents/hackaton-uav/yolo-env/bin/python}"

cd "$ROOT"
"$PY" - <<'EOF'
from ultralytics import YOLO

out = YOLO("models/best.pt").export(
    format="onnx", imgsz=640, batch=1, dynamic=False, simplify=True, opset=17, device="cpu"
)
print("ONNX:", out)
EOF
