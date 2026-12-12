#!/usr/bin/env bash
# ÉTAPE 3 (sur la Jetson) : construit le moteur TensorRT FP16 depuis models/best.onnx.
# Utilise trtexec (fourni avec JetPack) : pas besoin de PyTorch sur la Jetson. Dure 4 à 8 min.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
ONNX="${ROOT}/models/best.onnx"
ENGINE="${ROOT}/models/best_b1_fp16.engine"
WORKSPACE_MB="${WORKSPACE_MB:-2048}"

if [[ "$(uname -s)" == "Darwin" ]]; then
  echo "Lance ce script SUR la Jetson (TensorRT de l'Orin), pas sur le Mac." >&2
  exit 1
fi

if [[ ! -f "$ONNX" ]]; then
  echo "Fichier manquant: $ONNX" >&2
  echo "Sur le Mac: bash scripts/export_model_to_onnx.sh puis recopie models/ sur la Jetson." >&2
  exit 1
fi

TRTEXEC="$(command -v trtexec || true)"
[[ -z "$TRTEXEC" && -x /usr/src/tensorrt/bin/trtexec ]] && TRTEXEC=/usr/src/tensorrt/bin/trtexec
if [[ -z "$TRTEXEC" ]]; then
  echo "trtexec introuvable. Cherche: find /usr -name trtexec 2>/dev/null" >&2
  exit 1
fi

echo "trtexec: $TRTEXEC"
echo "ONNX   : $ONNX"
echo "Engine : $ENGINE (FP16, batch 1, workspace ${WORKSPACE_MB} MiB)"

"$TRTEXEC" \
  --onnx="$ONNX" \
  --saveEngine="$ENGINE" \
  --fp16 \
  --memPoolSize=workspace:"${WORKSPACE_MB}" \
  --warmUp=500 --iterations=200 --avgRuns=100 --useSpinWait

echo
echo "OK -> $ENGINE"
echo "Regarde 'GPU Compute Time' ci-dessus: c'est la latence pure du modele."
