"""Mode démo : fausse caméra + faux drone, pour tester l'interface sans Jetson ni caméra.

Lancement :   python3 web_ui/run_web_ui.py --demo      (nécessite opencv et numpy)
"""

import json
import math
import time


def run_demo_simulation(manager, generation: int, raw_camera_only: bool) -> None:
    """Boucle qui dessine un drone qui se déplace et publie images + télémétrie.

    S'arrête quand `manager.demo_generation` change (c'est ainsi qu'on l'arrête depuis l'interface).
    `raw_camera_only=True` simule l'aperçu de la caméra brute (sans boîtes ni télémétrie).
    """
    import cv2
    import numpy as np

    width, height = 960, 540
    background = _make_sky_background(width, height, cv2, np)
    random = np.random.default_rng(1)
    started_at, frame_number = time.time(), 0

    while manager.demo_generation == generation:
        elapsed = time.time() - started_at
        frame = background.copy()
        noise = random.integers(0, 10, (height, width, 1), dtype=np.uint8)
        frame = cv2.add(frame, np.repeat(noise, 3, axis=2))

        drone_x = width / 2 + math.sin(elapsed * 0.7) * width * 0.32
        drone_y = height / 2 + math.sin(elapsed * 1.1 + 1) * height * 0.24
        drone_visible = (int(elapsed) % 9) < 7  # disparaît 2 secondes sur 9

        if raw_camera_only:
            cv2.putText(frame, "CAMERA BRUTE (demo)", (24, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (210, 210, 210), 2)
        if drone_visible:
            _draw_drone(frame, drone_x, drone_y, draw_box=not raw_camera_only, cv2=cv2)

        ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            manager.hub.publish("preview" if raw_camera_only else "run", jpeg.tobytes())

        if not raw_camera_only:
            target = _make_fake_target(elapsed, drone_x, drone_y, width, height) if drone_visible else None
            packet = {"seq": frame_number, "w": 1920, "h": 1080, "n": 1 if drone_visible else 0, "target": target}
            manager.handle_telemetry_packet(json.dumps(packet).encode())
            if frame_number % 60 == 0:
                manager.log(f" 30.0 fps | {1.0 if drone_visible else 0.0:4.2f} det/f | probe 0.08 ms")

        frame_number += 1
        time.sleep(max(0.0, 1 / 30 - (time.time() - elapsed - started_at)))  # ~30 images/s


def _make_sky_background(width, height, cv2, np):
    rows, _ = np.mgrid[0:height, 0:width]
    sky = np.clip(40 + 55 * (1 - rows / height), 0, 255).astype(np.uint8)
    background = np.zeros((height, width, 3), np.uint8)
    background[..., 0], background[..., 1], background[..., 2] = sky, (sky * 0.8).astype(np.uint8), (sky * 0.6).astype(np.uint8)
    for x in range(0, width, 80):
        cv2.line(background, (x, 0), (x, height), (60, 52, 44), 1)
    for y in range(0, height, 80):
        cv2.line(background, (0, y), (width, y), (60, 52, 44), 1)
    return background


def _draw_drone(frame, x: float, y: float, draw_box: bool, cv2) -> None:
    cx, cy = int(x), int(y)
    cv2.circle(frame, (cx, cy), 9, (20, 20, 20), -1)
    cv2.line(frame, (cx - 22, cy), (cx + 22, cy), (25, 25, 25), 3)
    cv2.line(frame, (cx, cy - 22), (cx, cy + 22), (25, 25, 25), 3)
    if draw_box:
        x1, y1, x2, y2 = cx - 34, cy - 24, cx + 34, cy + 24
        cv2.rectangle(frame, (x1, y1), (x2, y2), (80, 230, 120), 2)
        cv2.putText(frame, "UAV 0.87", (x1, y1 - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (80, 230, 120), 1)


def _make_fake_target(elapsed: float, x: float, y: float, width: int, height: int) -> dict:
    return {
        "id": None,
        "conf": round(0.8 + 0.1 * math.sin(elapsed * 2), 3),
        "cx": round(x * 2, 1),
        "cy": round(y * 2, 1),
        "w": 136.0,
        "h": 96.0,
        "ex": round((x - width / 2) / (width / 2), 4),
        "ey": round((y - height / 2) / (height / 2), 4),
    }
