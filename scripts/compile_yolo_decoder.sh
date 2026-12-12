#!/usr/bin/env bash
# ÉTAPE 2 (sur la Jetson) : compile le décodeur YOLO11 (detection/yolo11_decoder.cpp)
# en librairie detection/libyolo11_decoder.so, utilisée par DeepStream.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DS="${DS_ROOT:-/opt/nvidia/deepstream/deepstream}"
CUDA="${CUDA_HOME:-/usr/local/cuda}"

# DeepStream 9.x : headers dans <DS>/includes ; versions plus anciennes : <DS>/sources/includes
INC=""
for d in "${DS}/includes" "${DS}/sources/includes"; do
  if [[ -f "${d}/nvdsinfer_custom_impl.h" ]]; then INC="$d"; break; fi
done
if [[ -z "${INC}" ]]; then
  echo "Headers DeepStream introuvables sous ${DS}" >&2
  echo "Teste: ls /opt/nvidia/deepstream/ ; export DS_ROOT=/opt/nvidia/deepstream/deepstream-9.2" >&2
  exit 1
fi

g++ -std=c++17 -O3 -shared -fPIC \
  -I"${INC}" -I"${CUDA}/include" \
  "${ROOT}/detection/yolo11_decoder.cpp" \
  -o "${ROOT}/detection/libyolo11_decoder.so"

echo "OK -> ${ROOT}/detection/libyolo11_decoder.so"
