#!/usr/bin/env python3
"""POINT D'ENTRÉE de l'interface web. N'utilise que la bibliothèque standard de Python
(rien à installer avec pip, important car la Jetson n'a pas forcément Internet).

    Navigateur  <--HTTP-->  web_ui/run_web_ui.py  --lance-->  detection/run_detection.py
                                 ^  UDP 127.0.0.1:5005   résultats de détection (un JSON par image)
                                 ^  TCP 127.0.0.1:5600   images annotées (JPEG)
                                 ^  TCP 127.0.0.1:5601   aperçu caméra brute (JPEG)

Sur la Jetson (avec le python3 système, celui qui a pyservicemaker) :
    python3 web_ui/run_web_ui.py              # puis ouvrir http://<ip-de-la-jetson>:8000

Tester l'interface sans Jetson (fausse caméra + faux drone, nécessite opencv et numpy) :
    python3 web_ui/run_web_ui.py --demo

Rôle de chaque fichier de web_ui/ :
    settings.py            ports et chemins
    request_validation.py  contrôle des données reçues du navigateur
    available_options.py   modèles, caméras et résolutions détectés
    detection_manager.py   démarre/arrête la détection, garde l'état et les logs
    process_control.py     arrêt propre des programmes lancés
    frame_hub.py           dernière image à afficher
    jpeg_stream_reader.py  reçoit les images JPEG de GStreamer
    http_handlers.py       les pages du serveur (API, vidéo, fichiers statiques)
    demo_simulator.py      mode démo
    turret_controller.py   pilote la tourelle (port série de l'ESP32) : modes, suivi auto, arrêt d'urgence
    tracking_status.py     état du suivi : VERROUILLÉ / PERDU / RECHERCHE
    static/                la page web (HTML, CSS, JavaScript)

Tourelle : le serveur cherche l'ESP32 tout seul (/dev/ttyUSB*, /dev/ttyACM*) et réessaie toutes les 2 s.
    python3 web_ui/run_web_ui.py --turret-port /dev/ttyUSB0   # port imposé
    python3 web_ui/run_web_ui.py --turret-port sim            # fausse tourelle (défaut en --demo)
    python3 web_ui/run_web_ui.py --turret-port off            # sans tourelle
"""

import argparse
import threading
from http.server import ThreadingHTTPServer

from detection_manager import DetectionManager
from frame_hub import FrameHub
from http_handlers import WebRequestHandler, listen_for_telemetry
from jpeg_stream_reader import JpegStreamReader
from settings import ANNOTATED_VIDEO_PORT, RAW_CAMERA_PORT
from turret_controller import TurretController


def main() -> int:
    parser = argparse.ArgumentParser(description="Interface web anti-UAV")
    parser.add_argument("--host", default="0.0.0.0", help="0.0.0.0 = accessible depuis les autres appareils du réseau")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--demo", action="store_true", help="fausse caméra + faux drone (sans Jetson)")
    parser.add_argument(
        "--turret-port",
        help="port série de l'ESP32 : auto (défaut), sim (fausse tourelle, défaut en --demo), off, ou /dev/...",
    )
    args = parser.parse_args()

    hub = FrameHub()
    manager = DetectionManager(hub, demo_mode=args.demo)
    turret = TurretController(args.turret_port or ("sim" if args.demo else "auto"), manager.log)
    manager.turret = turret
    turret.start()

    # Deux lecteurs permanents: images annotées (détection) et caméra brute (aperçu)
    JpegStreamReader("run", ANNOTATED_VIDEO_PORT, hub).start()
    JpegStreamReader("preview", RAW_CAMERA_PORT, hub).start()
    if not args.demo:
        threading.Thread(target=listen_for_telemetry, args=(manager,), daemon=True).start()

    WebRequestHandler.manager, WebRequestHandler.hub, WebRequestHandler.turret = manager, hub, turret
    server = ThreadingHTTPServer((args.host, args.port), WebRequestHandler)
    server.daemon_threads = True
    print(f"Interface: http://{args.host}:{args.port}   (demo={args.demo})", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        turret.shutdown()  # arrête les moteurs avant de fermer
        manager.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
