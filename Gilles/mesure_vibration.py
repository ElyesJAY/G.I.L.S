"""Mesure de la vibration de la tourelle à l'arrêt, avec l'image de la caméra.

À chaque fin de mouvement, la tourelle oscille de gauche à droite : l'image de la caméra
oscille avec elle. On mesure le décalage de chaque image par rapport à l'image une fois
immobile (corrélation de phase, au dixième de pixel), converti en degrés, puis :
  - la fréquence de l'oscillation (Hz) ;
  - l'amortissement (ζ, taux d'amortissement : 0 = ne s'arrête jamais, 1 = pas d'oscillation) ;
  - l'amplitude maximale (°) et le temps pour retomber sous le bruit de mesure.
Une oscillation qui ne s'amortit pas (ζ ≈ 0) vient plutôt de la boucle fermée des MKS qui
« cherche » sa position (jeu des engrenages) ; une oscillation qui s'amortit vient d'une
résonance mécanique (contrepoids, roulements, souplesse).

Trois façons de l'utiliser (interface web et détection ARRÊTÉES, elles occupent le port série
et la caméra) :

  1. Mouvements faits par l'outil (le plus simple) :
       python3 Gilles/mesure_vibration.py --axe pan
     La tourelle fait --mouvements allers-retours (touche maintenue --appui-ms à la demi-période
     --demi-periode-us, comme les flèches de l'interface), puis reste immobile --attente-s.
  2. Caméra seule, mouvements faits à la main depuis l'interface web (détection coupée) :
       python3 Gilles/mesure_vibration.py --sans-tourelle --duree-s 30
  3. Vidéo enregistrée, par exemple un ralenti filmé au téléphone (240 images/s : voit des
     fréquences jusqu'à ~100 Hz, contre ~12 Hz pour la C920 à 30 images/s) :
       python3 Gilles/mesure_vibration.py --video ralenti.mp4 --ips 240 --champ-diagonal 0
     (--champ-diagonal 0 : résultats en pixels, le champ du téléphone n'étant pas connu)

Résultats affichés, et enregistrés dans --sortie (un CSV par mouvement, graphique si
matplotlib est installé). À refaire après chaque changement (réglage des MKS, rampes du
firmware) pour comparer.
"""

import argparse
import csv
import glob
import math
import os
import re
import sys
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

import camera_to_esp32 as esp32

PORT_PATTERNS = ["/dev/ttyUSB*", "/dev/ttyACM*", "/dev/cu.usbserial*", "/dev/cu.SLAB_USBtoUART*", "/dev/cu.wchusbserial*"]
HEARTBEAT_S = 0.05  # l'ESP32 s'arrête après 0,25 s sans trame
CONNECT_TIMEOUT_S = 3.0
POSITION_LINE = re.compile(rb"P (-?\d+) (-?\d+) ([DITCR]) ")
KEYS = {"pan": (esp32.KEY_RIGHT, esp32.KEY_LEFT), "tilt": (esp32.KEY_UP, esp32.KEY_DOWN)}
MOVE_DEG = 3.0  # sans tourelle : déplacement minimal en MOVE_SPAN_S pour reconnaître un mouvement
MOVE_SPAN_S = 0.15
REST_S = 0.8  # début de l'enregistrement, tourelle immobile : sert à mesurer le bruit


# ---------------------------------------------------------------------- images
@dataclass
class Footage:
    times: list = field(default_factory=list)  # s (horloge monotone, ou image / ips pour une vidéo)
    frames: list = field(default_factory=list)  # gris, uint8, réduites


def prepare(frame: np.ndarray, width: int) -> np.ndarray:
    height = round(frame.shape[0] * width / frame.shape[1])
    small = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(small, cv2.COLOR_BGR2GRAY) if small.ndim == 3 else small


class LiveCamera(threading.Thread):
    """Lit toutes les images de la caméra, horodatées à leur arrivée."""

    def __init__(self, device: str, width: int, height: int, fps: int, work_width: int):
        super().__init__(daemon=True)
        index = int(device[len("/dev/video"):]) if device.startswith("/dev/video") else device
        self.capture = cv2.VideoCapture(index, cv2.CAP_V4L2) if isinstance(index, int) else cv2.VideoCapture(index)
        if not self.capture.isOpened():
            raise SystemExit(f"caméra {device} introuvable ou occupée (détection ou interface web lancée ?)")
        self.capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.capture.set(cv2.CAP_PROP_FPS, fps)
        self.work_width = work_width
        self.footage = Footage()
        self.lock = threading.Lock()
        self.running = True

    def run(self) -> None:
        while self.running:
            ok, frame = self.capture.read()
            now = time.monotonic()
            if not ok:
                time.sleep(0.005)
                continue
            gray = prepare(frame, self.work_width)
            with self.lock:
                self.footage.times.append(now)
                self.footage.frames.append(gray)

    def stop(self) -> Footage:
        self.running = False
        self.join(timeout=2.0)
        self.capture.release()
        return self.footage


def read_video(path: str, fps: Optional[float], work_width: int) -> Footage:
    capture = cv2.VideoCapture(path)
    if not capture.isOpened():
        raise SystemExit(f"vidéo {path} illisible")
    rate = fps or capture.get(cv2.CAP_PROP_FPS) or 30.0
    footage = Footage()
    while True:
        ok, frame = capture.read()
        if not ok:
            break
        footage.times.append(len(footage.frames) / rate)
        footage.frames.append(prepare(frame, work_width))
    capture.release()
    return footage


class Shifts:
    """Décalage (x, y) d'une image par rapport à une autre, en pixels, au dixième près."""

    def __init__(self, shape):
        self.window = cv2.createHanningWindow((shape[1], shape[0]), cv2.CV_32F)

    def between(self, reference: np.ndarray, frame: np.ndarray) -> tuple[float, float]:
        (dx, dy), _ = cv2.phaseCorrelate(reference.astype(np.float32), frame.astype(np.float32), self.window)
        return dx, dy


def degrees_per_pixel(shape, diagonal_fov_deg: float) -> float:
    """Angle d'un pixel au centre de l'image réduite ; 0 pour rester en pixels."""
    if diagonal_fov_deg <= 0:
        return 0.0
    focal = math.hypot(shape[0], shape[1]) / 2 / math.tan(math.radians(diagonal_fov_deg) / 2)
    return math.degrees(math.atan(1.0 / focal))


# ---------------------------------------------------------------------- analyse
@dataclass
class Result:
    label: str
    frequency_hz: float = float("nan")
    zeta: float = float("nan")
    amplitude: float = 0.0
    settle_s: float = float("nan")  # temps pour retomber sous 10 % de l'amplitude maximale
    noise: float = 0.0
    sustained: bool = False
    warning: str = ""


def analyse(label: str, t: np.ndarray, x: np.ndarray, fps: float, noise: float) -> Result:
    """t : s depuis la fin du mouvement ; x : écart à la position de repos finale ;
    noise : bruit de mesure (3 écarts-types, tourelle immobile)."""
    result = Result(label)
    if len(t) < 16:
        result.warning = "trop peu d'images"
        return result
    dt = float(np.median(np.diff(t)))
    tu = np.arange(t[0], t[-1], dt)
    xu = np.interp(tu, t, x)
    tail = xu[-max(8, int(0.5 / dt)):]
    xu = xu - float(np.mean(tail))
    result.noise = max(noise, 1e-9)
    result.amplitude = float(np.max(np.abs(xu)))
    above = np.nonzero(np.abs(xu) > max(result.noise, 0.1 * result.amplitude))[0]
    result.settle_s = float(tu[above[-1]]) if len(above) else 0.0
    if result.amplitude < 2 * result.noise:
        result.warning = "pas d'oscillation visible au-dessus du bruit"
        return result

    # Fréquence : pic du spectre (zéro-padding), au-dessus de 0,5 Hz, sur la partie qui oscille
    # seulement (une vibration vite amortie serait noyée dans l'immobilité qui suit).
    n = len(xu)
    moving = xu[:min(n, max(32, int(np.searchsorted(tu, result.settle_s + 0.3))))]
    spectrum = np.abs(np.fft.rfft(moving, n=16 * max(len(moving), 64)))
    freqs = np.fft.rfftfreq(16 * max(len(moving), 64), dt)
    valid = freqs >= 0.5
    result.frequency_hz = float(freqs[valid][np.argmax(spectrum[valid])])

    # Amortissement : amplitude de chaque demi-oscillation (entre deux passages par zéro),
    # décrément logarithmique des demi-oscillations nettement au-dessus du bruit.
    signs = np.sign(xu)
    crossings = np.nonzero(np.diff(signs) != 0)[0]
    bounds = [0, *(crossings + 1), n]
    peaks = [float(np.max(np.abs(xu[a:b]))) for a, b in zip(bounds[:-1], bounds[1:]) if b > a]
    peaks = [p for p in peaks if p > 2 * result.noise]
    if len(peaks) >= 3:
        start = int(np.argmax(peaks))
        series = peaks[start:]
        if len(series) >= 3:
            ratios = [math.log(a / b) for a, b in zip(series[:-1], series[1:]) if b > 0]
            delta = 2.0 * float(np.mean(ratios))  # par période entière
            result.zeta = max(0.0, delta / math.sqrt(4 * math.pi ** 2 + delta ** 2))
    end = xu[-max(8, int(1.0 / dt)):]
    result.sustained = float(np.max(np.abs(end))) > 0.5 * result.amplitude and result.amplitude > 4 * result.noise
    if result.frequency_hz > 0.4 * fps:
        result.warning = (f"fréquence proche de la moitié des images/s ({fps:.0f} ips) : peut-être faussée "
                          "(repliement) ; confirmer avec un ralenti au téléphone")
    return result


def window(footage: Footage, shifts: Shifts, start_t: float, duration_s: float, axis: int, scale: float):
    """Écarts (temps depuis start_t, position) sur la fenêtre, par rapport à l'image finale."""
    times = np.asarray(footage.times)
    chosen = np.nonzero((times >= start_t) & (times <= start_t + duration_s))[0]
    if len(chosen) < 16:
        return np.array([]), np.array([]), np.array([])
    rest = footage.frames[chosen[-1]]
    offsets = np.array([shifts.between(rest, footage.frames[i]) for i in chosen])
    factor = scale if scale > 0 else 1.0
    return times[chosen] - start_t, offsets[:, axis] * factor, offsets * factor


def measurement_noise(footage: Footage, shifts: Shifts, scale: float, first_move_t: float) -> float:
    """Bruit de mesure (3 écarts-types) sur le début, tourelle encore immobile ; nan si trop court."""
    t0 = footage.times[0]
    chosen = [i for i, t in enumerate(footage.times) if t - t0 <= REST_S and t < first_move_t - 0.1]
    if len(chosen) < 8:
        return float("nan")
    offsets = np.array([shifts.between(footage.frames[chosen[0]], footage.frames[i]) for i in chosen])
    return 3.0 * float(np.max(np.std(offsets, axis=0))) * (scale if scale > 0 else 1.0)


def detect_move_ends(footage: Footage, shifts: Shifts, scale: float) -> list[tuple[float, int]]:
    """Sans tourelle : fins de mouvement vues dans l'image. Un mouvement : au moins MOVE_DEG
    parcourus dans un même sens en MOVE_SPAN_S (une vibration change de sens bien plus souvent)."""
    steps = np.array([shifts.between(a, b) for a, b in zip(footage.frames[:-1], footage.frames[1:])])
    if len(steps) < 10:
        return []
    threshold_px = MOVE_DEG / scale if scale > 0 else MOVE_DEG / 0.12  # ~0,12°/px pour 480 px de large
    fps = (len(footage.times) - 1) / (footage.times[-1] - footage.times[0])
    span = max(5, round(MOVE_SPAN_S * fps))
    moving = np.zeros(len(steps), dtype=bool)
    for i in range(len(steps) - span + 1):
        if np.max(np.abs(steps[i:i + span].sum(axis=0))) >= threshold_px:
            moving[i:i + span] = True
    ends, i = [], 0
    times = footage.times
    while i < len(steps):
        if not moving[i]:
            i += 1
            continue
        first = last = i
        while i < len(steps) and (moving[i] or (i + 1 < len(steps) and times[i + 1] - times[last + 1] < 0.3)):
            if moving[i]:
                last = i
            i += 1
        total = steps[first:last + 1].sum(axis=0)
        ends.append((times[last + 1], int(np.argmax(np.abs(total)))))
    return ends


# ---------------------------------------------------------------------- tourelle
class Turret:
    def __init__(self, port: Optional[str]):
        if port is None:
            ports = [p for pattern in PORT_PATTERNS for p in sorted(glob.glob(pattern))]
            if not ports:
                raise SystemExit("aucun ESP32 trouvé (port série) ; préciser --port")
            port = ports[0]
        self.port = port
        self.fd = esp32.open_esp32_serial_port(port)
        self.buffer = b""
        self.position: Optional[tuple[int, int]] = None

    def send(self, keys: int, half_period_us: int) -> None:
        frame = esp32.build_auto_tracking_frame(False) + esp32.build_speed_command_frame(keys, half_period_us)
        os.write(self.fd, frame)
        try:
            data = os.read(self.fd, 4096)
        except BlockingIOError:
            data = b""
        *lines, self.buffer = (self.buffer + data).split(b"\n")
        self.buffer = self.buffer[-128:]
        for line in lines:
            match = POSITION_LINE.match(line.strip())
            if match:
                self.position = (int(match.group(1)), int(match.group(2)))

    def hold(self, keys: int, half_period_us: int, seconds: float) -> None:
        """Envoie la commande toutes les 50 ms pendant seconds (battement de l'ESP32)."""
        end = time.monotonic() + seconds
        while True:
            self.send(keys, half_period_us)
            remaining = end - time.monotonic()
            if remaining <= 0:
                return
            time.sleep(min(HEARTBEAT_S, remaining))

    def connect(self) -> None:
        end = time.monotonic() + CONNECT_TIMEOUT_S
        while self.position is None and time.monotonic() < end:
            self.hold(0, esp32.SLOWEST_STEP_DELAY_US, HEARTBEAT_S)
        if self.position is None:
            raise SystemExit(f"{self.port} : pas de réponse du firmware de la tourelle")

    def close(self) -> None:
        try:
            self.send(0, esp32.SLOWEST_STEP_DELAY_US)
        finally:
            os.close(self.fd)


# ---------------------------------------------------------------------- programme
def report(results: list[Result], unit: str) -> None:
    print()
    print(f"{'mouvement':<14}{'fréquence':>11}{'ζ':>7}{'amplitude':>12}{'sous 10 %':>11}  remarque")
    for r in results:
        frequency = f"{r.frequency_hz:.2f} Hz" if not math.isnan(r.frequency_hz) else "-"
        zeta = f"{r.zeta:.3f}" if not math.isnan(r.zeta) else "-"
        settle = f"{r.settle_s:.2f} s" if not math.isnan(r.settle_s) else "-"
        note = r.warning or ("NE S'AMORTIT PAS (entretenue)" if r.sustained else "")
        print(f"{r.label:<14}{frequency:>11}{zeta:>7}{r.amplitude:>9.3f} {unit:<2}{settle:>11}  {note}")
    good = [r for r in results if not math.isnan(r.frequency_hz) and not r.warning]
    if good:
        f = float(np.median([r.frequency_hz for r in good]))
        zetas = [r.zeta for r in good if not math.isnan(r.zeta)]
        print()
        print(f"Fréquence propre : {f:.2f} Hz (période {1000 / f:.0f} ms), médiane de {len(good)} mouvement(s)")
        if zetas:
            print(f"Amortissement ζ : {float(np.median(zetas)):.3f}")
        if any(r.sustained for r in good):
            print("Oscillation entretenue : la boucle fermée des MKS « cherche » sa position (jeu, gains) ;")
            print("essayer le mode CR_OPEN des MKS pour comparer.")


def save(out: Path, label: str, t: np.ndarray, offsets: np.ndarray, unit: str) -> None:
    with open(out / f"{label}.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["t_s", f"x_{unit}", f"y_{unit}"])
        for ti, (dx, dy) in zip(t, offsets):
            writer.writerow([f"{ti:.4f}", f"{dx:.4f}", f"{dy:.4f}"])


def plot(out: Path, curves: list[tuple[str, np.ndarray, np.ndarray]], unit: str) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(figsize=(10, 5))
    for label, t, x in curves:
        ax.plot(t, x, label=label, linewidth=1)
    ax.set_xlabel("temps depuis la fin du mouvement (s)")
    ax.set_ylabel(f"écart à la position de repos ({unit})")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "vibration.png", dpi=120)
    print(f"Graphique : {out / 'vibration.png'}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--axe", choices=("pan", "tilt"), default="pan", help="axe à faire bouger (défaut : pan)")
    parser.add_argument("--mouvements", type=int, default=4, help="nombre de mouvements (alternés aller / retour)")
    parser.add_argument("--appui-ms", type=int, default=300, help="durée de chaque mouvement (touche maintenue)")
    parser.add_argument("--demi-periode-us", type=int, default=500,
                        help="vitesse comme dans l'interface : demi-période du signal de pas (petit = rapide)")
    parser.add_argument("--attente-s", type=float, default=4.0, help="immobilité mesurée après chaque mouvement")
    parser.add_argument("--port", help="port série de l'ESP32 (défaut : le premier trouvé)")
    parser.add_argument("--camera", default="/dev/video0")
    parser.add_argument("--largeur", type=int, default=1280, help="résolution demandée à la caméra")
    parser.add_argument("--hauteur", type=int, default=720)
    parser.add_argument("--ips", type=float, default=None, help="images/s (caméra : 30 ; vidéo : celui du fichier)")
    parser.add_argument("--champ-diagonal", type=float, default=78.0,
                        help="champ diagonal de la caméra en degrés (C920 : 78) ; 0 = résultats en pixels")
    parser.add_argument("--largeur-calcul", type=int, default=480, help="largeur des images réduites pour le calcul")
    parser.add_argument("--sans-tourelle", action="store_true", help="caméra seule, mouvements faits à la main")
    parser.add_argument("--duree-s", type=float, default=30.0, help="sans tourelle : durée de l'enregistrement")
    parser.add_argument("--video", help="analyser une vidéo enregistrée au lieu de la caméra")
    parser.add_argument("--sortie", default=None, help="dossier des résultats (défaut : vibration_<date>)")
    args = parser.parse_args()

    out = Path(args.sortie or f"vibration_{datetime.now():%Y%m%d_%H%M%S}")
    out.mkdir(parents=True, exist_ok=True)
    ends: list[tuple[float, int]] = []  # (instant de fin de mouvement, axe de l'image 0 = x, 1 = y)

    if args.video:
        footage = read_video(args.video, args.ips, args.largeur_calcul)
    else:
        camera = LiveCamera(args.camera, args.largeur, args.hauteur, int(args.ips or 30), args.largeur_calcul)
        turret = None if args.sans_tourelle else Turret(args.port)
        camera.start()
        try:
            if turret is None:
                print(f"Enregistrement {args.duree_s:.0f} s : faire des mouvements depuis l'interface web…")
                time.sleep(args.duree_s)
            else:
                turret.connect()
                print(f"Tourelle sur {turret.port}, position {turret.position}. Mesure : {args.mouvements} mouvement(s) "
                      f"de {args.appui_ms} ms en {args.axe}, demi-période {args.demi_periode_us} µs.")
                turret.hold(0, args.demi_periode_us, 1.5)  # caméra lancée, tourelle immobile
                forward, backward = KEYS[args.axe]
                for k in range(args.mouvements):
                    turret.hold(forward if k % 2 == 0 else backward, args.demi_periode_us, args.appui_ms / 1000)
                    ends.append((time.monotonic(), 0 if args.axe == "pan" else 1))
                    turret.hold(0, args.demi_periode_us, args.attente_s)
                    print(f"  mouvement {k + 1}/{args.mouvements} fait")
        finally:
            if turret is not None:
                turret.close()
            footage = camera.stop()

    if len(footage.frames) < 30:
        raise SystemExit("trop peu d'images enregistrées")
    duration = footage.times[-1] - footage.times[0]
    fps = (len(footage.times) - 1) / duration if duration > 0 else 30.0
    shape = footage.frames[0].shape
    scale = degrees_per_pixel(shape, args.champ_diagonal)
    unit = "°" if scale > 0 else "px"
    print(f"{len(footage.frames)} images, {fps:.1f} images/s mesurées"
          + (f", 1 pixel = {scale:.3f}°" if scale > 0 else ""))
    if not args.video and fps < 25:
        print("  ATTENTION : moins de 25 images/s, éclairer davantage (la caméra allonge sa pose dans le noir).")

    shifts = Shifts(shape)
    if not ends:
        ends = detect_move_ends(footage, shifts, scale)
        print(f"{len(ends)} fin(s) de mouvement trouvée(s) dans l'image")
    first_move_t = ends[0][0] - (args.appui_ms / 1000 if not args.video and not args.sans_tourelle else 0.5) if ends else 1e9
    noise = measurement_noise(footage, shifts, scale, first_move_t)
    if math.isnan(noise):
        noise = 0.05 if scale > 0 else 0.3
        print(f"  Pas d'image immobile au début pour mesurer le bruit : {noise} {unit} supposé "
              "(commencer l'enregistrement tourelle immobile).")
    else:
        print(f"Bruit de mesure (tourelle immobile) : {noise:.3f} {unit}")
    results, curves = [], []
    for k, (end_t, axis) in enumerate(ends):
        following = [e for e, _ in ends if e > end_t]
        span = min(args.attente_s, (following[0] - end_t - 0.2) if following else args.attente_s)
        t, x, offsets = window(footage, shifts, end_t, span, axis, scale)
        label = f"{k + 1:02d}_{'pan' if axis == 0 else 'tilt'}"
        if len(t) == 0:
            results.append(Result(label, warning="fenêtre trop courte"))
            continue
        save(out, label, t, offsets, unit)
        curves.append((label, t, x))
        results.append(analyse(label, t, x, fps, noise))
    report(results, unit)
    plot(out, curves, unit)
    print(f"Données : {out}/")


if __name__ == "__main__":
    sys.exit(main())
