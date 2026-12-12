#!/usr/bin/env bash
# Au démarrage de la Jetson : allume le hotspot, puis l'interface web.
# Le service systemd scripts/g2-system.service appelle ce fichier.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
HOTSPOT_NAME="${HOTSPOT_NAME:-Hotspot}"
PYTHON="${PYTHON:-/usr/bin/python3}"

if [[ "$(id -u)" -eq 0 ]]; then
  nm() { nmcli -c no "$@"; }
else
  nm() { sudo -n nmcli -c no "$@"; }
fi

echo "Attente de NetworkManager..."
network_manager_ready=0
for _ in $(seq 1 30); do
  if nmcli -c no general status >/dev/null 2>&1; then
    network_manager_ready=1
    break
  fi
  sleep 1
done
if [[ "$network_manager_ready" -ne 1 ]]; then
  echo "NetworkManager ne répond pas." >&2
  exit 1
fi

echo "Démarrage du hotspot ${HOTSPOT_NAME}..."
hotspot_is_up=0
for _ in $(seq 1 15); do
  if nm -t -f NAME connection show --active | grep -qx "$HOTSPOT_NAME"; then
    hotspot_is_up=1
    break
  fi
  if nm connection up "$HOTSPOT_NAME"; then
    hotspot_is_up=1
    break
  fi
  sleep 2
done
if [[ "$hotspot_is_up" -ne 1 ]]; then
  echo "Le hotspot ${HOTSPOT_NAME} n'a pas démarré." >&2
  exit 1
fi

hostname -I || true
echo "Interface web : http://10.42.0.1:8000"
cd "$ROOT"
exec "$PYTHON" web_ui/run_web_ui.py --host 0.0.0.0 --port 8000
