# Anti-UAV: real-time drone detection on Jetson

*Version française : [README.md](README.md)*

A system that watches a USB camera, **detects drones** in the image in real time with an AI model (YOLO11),
**tracks** the target, and shows everything in a **web interface**. It all runs on a **Jetson Orin Nano**.

## What this repository contains

**Detection**, the **web interface** and the **turret firmware** (ESP32).

**Included**

- `detection/` — camera, YOLO11, tracking, target messages
- `web_ui/` — server and page (start, video, settings, turret panel)
- `Gilles/` — turret ESP32 firmware (motors, auto tracking) and serial protocol
- `scripts/` — ONNX export, C++ decoder, TensorRT engine, Jetson startup
- `media/`, `reports/`, `research_notes/` — clips, write-ups and notes

**Left out on purpose**

- **weights** (`*.pt`, `*.onnx`, `*.engine`): put them in `models/` on the machine, see [models/README.md](models/README.md)
- annotated **image datasets** (`datasets/`)
- secrets, keys and `.env` files

The ESP32 plugs into the Jetson over USB; the interface finds it on its own and drives the motors from the turret panel.

---

## Table of contents

1. [30-second summary](#1-30-second-summary)
2. [Measured performance](#2-measured-performance)
3. [Tech stack](#3-tech-stack)
4. [Overall architecture](#4-overall-architecture)
5. [The journey of an image, step by step](#5-the-journey-of-an-image-step-by-step)
6. [The AI model](#6-the-ai-model)
7. [Tracking (following the target)](#7-tracking-following-the-target)
8. [The web interface](#8-the-web-interface)
9. [Code organization](#9-code-organization)
10. [Installation and launch](#10-installation-and-launch)
11. [All options](#11-all-options)
12. [Problems encountered and solutions](#12-problems-encountered-and-solutions)
13. [Known limitations and next steps](#13-known-limitations-and-next-steps)

---

## 1. 30-second summary

```
USB camera ──> Jetson (GPU): decoding + YOLO11 AI + tracking ──> Web interface (browser)
                    │
                    └──> per-frame result: "where is the drone?" (position, confidence, ID)
```

- **Input**: a USB camera that sends JPEG (Innomaker U20CAM 1080p or Logitech C920, your choice).
- **Processing**: everything happens on the Jetson's **GPU**; the image almost never goes back to the CPU.
- **Output**: the video with boxes drawn on it, and for every frame the position of the target
  (in pixels and relative to the image center).
- **Control**: a web page (start, stop, choose the camera, adjust the confidence threshold...).

---

## 2. Measured performance

Measured on the Jetson Orin Nano 8 GB with the real cameras.

| Measurement | Value | How it is measured |
|---|---|---|
| AI model time alone (TensorRT FP16, 640×640) | **≈ 5.05 ms** per frame (≈ 200 frames/s possible) | `trtexec`, "GPU Compute Time" |
| End-to-end frame rate, 1920×1080 camera | **≈ 28 – 30 frames/s** | statistics printed by the detection |
| End-to-end frame rate, 1280×720 camera | **≈ 29.5 – 30 frames/s** | same |
| Frame rate with tracker enabled, 1280×720 | **≈ 30 frames/s** | same |
| Python code cost per frame | **≈ 0.4 – 0.8 ms** | "probe" in the statistics |

**Why 30 and not more?** Both cameras (Innomaker and C920) offer **no more than 30 frames/s**
in any mode (checked with `v4l2-ctl --list-formats-ext`). The camera is the limit, not the Jetson:
the model could process more than 150 frames/s. To go beyond 30 frames/s you need a different camera
(for example 720p at 60 frames/s, or a "global shutter" camera at 120 frames/s).

> Not measured yet: the **total latency** (from light hitting the camera to the result).
> DeepStream can measure it: run `detection/run_detection.py --latency`.

---

## 3. Tech stack

### Hardware

| Item | Role |
|---|---|
| **NVIDIA Jetson Orin Nano 8 GB** | Compute: video decoding, AI, tracking |
| **USB cameras** Innomaker U20CAM-1080p and Logitech C920 | Video source (MJPEG, 30 frames/s max) |
| **Mac** | Development, model training, export to ONNX |

### Software on the Jetson

| Component | Version | What it is for |
|---|---|---|
| **JetPack / L4T** | 7.2 / R39.2.1 | System + NVIDIA drivers |
| **CUDA** | 13.2 | GPU computing |
| **TensorRT** | 10.16 | Runs the AI model as fast as possible on the GPU |
| **DeepStream** | 9.2 | Assembles the video + AI pipeline on the GPU (built on GStreamer) |
| **pyservicemaker** | shipped with DeepStream 9.2 | DeepStream's Python API (replaces the old `pyds`) |
| **GStreamer** | 1.x | Multimedia pipeline engine that DeepStream is built on |
| **Python** | 3.12 | Language of all the code (except the C++ decoder) |
| **C++** (g++) | C++17 | A small decoder for the model output (`yolo11_decoder.cpp`) |

### AI model

| Item | Detail |
|---|---|
| Network | **YOLO11n** (Ultralytics), the smallest version: fast, a single "UAV" class |
| Training | On a Mac (Apple MPS acceleration), on the DUT-Anti-UAV dataset + indoor Roboflow datasets |
| Accuracy obtained (best "indoor" weights) | mAP50 = 0.865; mAP50-95 = 0.513 |
| Deployment format | ONNX (interchange) then TensorRT FP16 engine |

### Web interface

| Item | Detail |
|---|---|
| Server | Python, **standard library only** (no `pip install`: the Jetson may not have Internet access) |
| Page | HTML + CSS + JavaScript (ES modules), no external library |
| Video in the browser | **MJPEG** (a sequence of JPEG images) |
| Live status | **Server-Sent Events** (the server pushes the status ~10 times per second) |

---

## 4. Overall architecture

Two **programs** work together on the Jetson:

```
┌──────────────────────────────────────────────────────────────────────────────┐
│                               JETSON ORIN NANO                               │
│                                                                              │
│  ┌─────────────────────────────────┐        ┌─────────────────────────────┐  │
│  │ detection/run_detection.py      │        │ web_ui/run_web_ui.py        │  │
│  │ (the brain: video + AI)         │        │ (the web server)            │  │
│  │                                 │  UDP   │                             │  │
│  │  Camera → decode → AI →         │───────>│  receives the results       │  │
│  │  tracking → Python analysis     │ :5005  │  (target, fps, detections)  │  │
│  │                │                │        │                             │  │
│  │                ▼                │  TCP   │                             │  │
│  │      annotated images (JPEG) ───│───────>│  receives the images        │  │
│  │                                 │ :5600  │                             │  │
│  └──────────────▲──────────────────┘        └──────┬───────────▲──────────┘  │
│                 │ starts / stops                    │ HTTP :8000│             │
│                 └───────────────────────────────────┘           │             │
└─────────────────────────────────────────────────────────────────┼─────────────┘
                                                                  ▼
                                                    Browser (Mac, phone...)
                                                    http://<jetson-ip>:8000
```

- **`detection/`** does all the heavy lifting. It can be run on its own, without the interface, from a terminal.
- **`web_ui/`** is just a remote control: it launches `detection/run_detection.py` when you click *Start*,
  shows the video and the numbers, and stops it when you click *Stop*.
- The two talk **only locally** (`127.0.0.1`), through small UDP messages (results)
  and a TCP stream (images). If the interface crashes, the detection is not affected, and vice versa.

---

## 5. The journey of an image, step by step

The pipeline is built in `detection/pipeline_builder.py`. Here is what happens to **every frame**:

```
 1. v4l2src            USB camera: sends a compressed JPEG image
 2. capsfilter         Enforces the format: JPEG, width × height, frames/s
 3. nvv4l2decoder      Decodes the JPEG with the NVDEC hardware block   (not the CPU!)
 4. nvvideoconvert     Converts the pixels to NV12 format, in GPU memory
 5. nvstreammux        Puts the image in a "batch" of 1 image
 6. nvinfer            The AI: TensorRT FP16 + YOLO11n  → list of boxes
 7. nvtracker          (optional) Links boxes from one frame to the next → IDs
 8. Python probe       Picks the target, sends the result over UDP, counts statistics
 9. Output             One of:
                         • annotated images: queue → draw the boxes (nvdsosd)
                           → JPEG (nvjpegenc) → TCP to the web interface
                         • or nothing ("headless" mode, the fastest)
```

### Why these choices (for speed and low latency)

| Choice | Reason |
|---|---|
| Camera in **JPEG** (MJPEG) | The USB 2.0 bus cannot carry uncompressed 1080p at 30 frames/s. JPEG is much lighter. |
| **Hardware** decoding (NVDEC) | The Jetson's CPU stays free. Software decoding (`--decoder sw`) exists as a fallback but is slower. |
| Image **always in GPU memory** | Avoids GPU ↔ CPU copies, which are very expensive. Python only receives the list of boxes (a few numbers). |
| `nvstreammux` with batches of **1** + `live-source` | A single camera: we never wait for other sources. |
| `batched-push-timeout` = 2 ms | Maximum wait for the batch, so no delay is added. |
| **TensorRT FP16** | Faster than FP32 on this GPU, with equivalent accuracy in practice. |
| **"Leaky"** queue before the display | If the display is slow, old frames are **dropped**: the AI is never slowed down. |
| Auto-exposure **locked** | Without it, the camera drops from 30 to 15 frames/s when it is dark (see `camera_tuning.py`). |

### The "letterbox" (resizing for the AI)

The model expects a **640×640** image. A 1920×1080 image is not square: we shrink it while keeping
its proportions and add symmetric black bars (`maintain-aspect-ratio=1`, `symmetric-padding=1`).
This is exactly what Ultralytics does during training, which avoids degrading the results.

---

## 6. The AI model

### From training to the Jetson

```
Mac:      models/best.pt  ──(export_model_to_onnx.sh)──>  models/best.onnx
                                                              │  (copy to the Jetson)
Jetson:                     (build_tensorrt_engine.sh)  <──────┘
                                    │
                                    ▼
                        models/best_b1_fp16.engine   ← used by DeepStream
```

1. **`best.pt`**: the trained model (PyTorch format, ~5 MB).
2. **`best.onnx`**: the same model in a universal interchange format (fixed 640×640 input size, batch 1).
3. **`best_b1_fp16.engine`**: the model **compiled for this exact GPU** by TensorRT, in FP16 (8.8 MB).
   It is specific to the Jetson (it does not work on another GPU or after a TensorRT update).
   Compilation takes ~4 to 8 minutes, once.

Why not build the engine on the Mac? A TensorRT engine is only valid on the hardware that created it.
Why not export with PyTorch on the Jetson? It would require installing PyTorch with CUDA: heavy and unnecessary.
`trtexec` (shipped with JetPack) is enough.

### The C++ decoder (`detection/yolo11_decoder.cpp`)

DeepStream can run the model but **cannot read its output**, which is an array of numbers of shape
`[1, 5, 8400]`: for each of the 8400 "anchors" (possible positions), 4 box numbers
(`cx, cy, w, h`) + 1 confidence score (a single class: drone).

The C++ decoder does three simple things, for each anchor:
1. reads the score; if it is **below the confidence threshold**, it is ignored;
2. converts `(cx, cy, w, h)` (center + size) to `(left, top, width, height)`;
3. clamps the box inside the image.

It does **not** merge duplicates (NMS): `nvinfer` takes care of that (`cluster-mode=2`).
It is written in C++ because DeepStream loads this code directly into its pipeline (a Python decoder would be too slow).
Its results were compared with Ultralytics on 6 images: the boxes are identical.

### The two adjustable thresholds

| Setting | Role | Effect |
|---|---|---|
| **Confidence threshold** (`--conf`, default 0.35) | Minimum score to keep a detection | Higher = fewer false alarms, but a distant or blurry drone may be missed |
| **NMS IoU** (`--nms-iou`, default 0.45) | Overlap above which two boxes are considered the same object | Lower = merges more aggressively |

---

## 7. Tracking (following the target)

Tracking answers the question: **"among everything detected, which one is THE target, and where is it?"**
There are two levels, in two different files.

### Level 1: choosing the target (`detection/target_selection.py`)

For each frame, the AI returns a list of boxes. The code picks **only one**:

- **Without tracking**: the detection with the **highest confidence**.
- **With tracking**: the target's ID is "locked" and the target is kept **as long as it is visible**,
  even if another detection becomes more confident. This avoids jumping from one object to another.
  If the target disappears, we go back to the best detection.

This is pure logic (no DeepStream), tested separately on the "best confidence" case,
exact centering, the "nothing in the image" case, and locking / unlocking.

### Level 2: the DeepStream NvDCF tracker (`--track` option, "Tracker" menu in the interface)

`nvtracker` (**NvDCF** algorithm) links boxes **from one frame to the next** and gives each object a
**stable ID** (`id`). Without it, the AI detects frame by frame with no memory: the same drone has no
identity from one frame to the next. The tracker runs on the GPU: the frame rate stays at ≈ 30 frames/s at 1280×720
(measured), and it also starts at 1920×1080.

> The tracker needs the system library `libmosquitto1` (`sudo apt install libmosquitto1`).
> The message "Failed to open PVA device node" is normal on the Orin Nano (no PVA chip) and harmless.

### The target position

For the chosen target, we compute (`compute_normalized_offset`):

- its position in **pixels**: box center (`cx`, `cy`) and size (`w`, `h`);
- its **normalized offset from the image center**: `ex` and `ey`, between **−1 and +1**.

```
              ey = -1  (top)
                 │
 ex = -1 ────────┼──────── ex = +1
 (left)          │         (right)
              ey = +1  (bottom)    0,0 = exactly at the image center
```

Example: `ex = 0.5` means "the target is halfway between the center and the right edge".
This value does not depend on the camera resolution, which is its advantage.

### The message produced for each frame

Sent over UDP (`detection/udp_target_sender.py`), read by the interface:

```json
{
  "seq": 1042,                  // frame number
  "pts_ns": 34733000000,        // video timestamp
  "t": 1795217894.5,            // system time
  "w": 1280, "h": 720,          // image size
  "n": 1,                       // number of detections in the frame
  "target": {                   // null if there is nothing
    "id": null,                 // tracking ID (null if the tracker is disabled)
    "conf": 0.87,               // AI confidence, 0..1
    "cx": 640.0, "cy": 360.0,   // box center, in pixels
    "w": 120.0,  "h": 80.0,     // box size, in pixels
    "ex": 0.0,   "ey": 0.0      // normalized offset from the center, -1..+1
  }
}
```

---

## 8. The web interface

### What you see

- **Left column**: choice of model, camera, resolution, decoder, tracker,
  thresholds; buttons *Visualiser flux* (raw camera, no AI), *Start*, *Stop*.
- **Center**: the live video with the boxes drawn and a reticle in the middle.
- **Right column**: pipeline status (RUN), performance numbers (FLUX: frames/s,
  interval, detections, frame count) with a chart, and the live logs.

Cameras plugged in while the page is open appear in the menu by themselves (checked every 3 s).
Settings are remembered by the browser.

### The TURRET panel

The web server opens the ESP32 serial port itself (`web_ui/turret_controller.py`). It looks in
`/dev/ttyUSB*` / `/dev/ttyACM*` and retries every 2 s. The serial protocol is in `Gilles/camera_to_esp32.py`,
the firmware in `Gilles/src/main.cpp`.

Opening a port is not enough: controls become available after a `P ... G1 <identifier>` report confirms
that tracking is disabled (`D`). The identifier changes whenever the ESP32 boots; a change returns the
interface to STOP. If confirmation takes more than 2 s, or position reports stop for 1 s after connection,
the server requests a stop, closes the port and retries. **Update the firmware and server together**:
older firmware without `G1` is not accepted for turret control.

After 250 ms without a valid command, the firmware requests a stop, including USB tracking,
with braking and holding torque. Target measurements alone do not keep movement authorized.
At startup and after a link failure, STOP (`E0`) is required before resuming; the interface waits for
confirmation and lets the user choose MANUAL or AUTO again. Losing the target while commands still arrive
keeps prediction and return to rest (500 ms since the last detection).

- **EMERGENCY STOP** (red button or `Esc`, in every mode).
- **Modes**: `STOP` (at startup and after every reconnect), `MANUAL` (keyboard arrows or buttons,
  held down; released automatically if the page closes), `AUTO TRACK` (follows the detected target).
  In auto track, the latest available target goes to the ESP32, which tracks it itself: target direction from the
  turret's position when the frame was taken (latency compensated), then **velocity centering**: each axis turns
  at the target's speed (Kalman filter), plus a correction proportional to the remaining error.
  Target lost: it follows the prediction for a short while, then stops where it is.
  Motor steps are generated alone on one ESP32 core, USB and computations on the other.
  Settings in `Gilles/src/main.cpp`, block 6 ter (`CENTER_…`) and `VIRTUAL_TARGET_LATENCY_MS`;
  if the turret oscillates around a moving target, increase `VIRTUAL_TARGET_LATENCY_MS`,
  or set `CENTER_FEEDFORWARD` to 0 to go back to plain proportional centering.
- **Compass** (top view): 0° = position at startup (or after `Zero here`), cone = camera field of view, dot = target.
- **Angles** horizontal / vertical read from the ESP32, target angle relative to the camera axis, command sent.
- **Invert H / V** if a motor spins the wrong way in manual (auto track follows the direction set in the firmware).
- **Above the video**: `LOCKED` (duration, ID if the tracker is on), `LOST` (for how long), `SEARCH`;
  a line from the center to the target (the error the turret corrects); in auto track, in amber, the target as the
  ESP32 sees it (dot) and the direction it aims at, prediction included (dashed "visée" ring, and a line on the compass).

Manual speeds and motor travel: `web_ui/settings.py` (`MANUAL_SPEEDS_US`, `PAN_STEPS_PER_TURN`, `TILT_MAX_STEPS`).
Auto-track settings: block 6 of `Gilles/src/main.cpp`.
Options: `--turret-port /dev/ttyUSB0` (forced port), `--turret-port sim` (fake turret, default with `--demo`),
`--turret-port off`. The user who starts the server must be in the `dialout` group.
Without a turret, `Gilles/simulateur.sh` runs the real firmware on the computer behind a virtual serial port
(it prints e.g. `/dev/pts/3`, to pass to `--turret-port`).
The built-in `sim` mode tests the interface; it does not simulate the Kalman filter or return to rest.

### How it works

```
Browser ──GET /api/events──> live status stream (Server-Sent Events, ~10×/s)
        ──GET /stream.mjpg─> video (a scrolling sequence of JPEG images)
        ──POST /api/start──> launches detection/run_detection.py with the right settings
        ──POST /api/stop───> stops the detection (clean Ctrl-C, then forced stop after 6 s)
```

- **Video**: the detection sends JPEGs over local TCP; `jpeg_stream_reader.py` splits them
  (a JPEG starts with the bytes `FF D8` and ends with `FF D9`) and puts them in the `FrameHub`.
  The `FrameHub` keeps only the **latest** image: if the browser is slow, it skips frames instead of
  building up lag. Several browsers can watch at the same time.
- **Status**: on every UDP message from the detection, `detection_manager.py` updates the numbers
  (the frame rate is computed over the last 30 messages) and keeps the last 500 log lines.
- **Security**: the *Start* button launches a program on the Jetson. Every value received from the
  browser is therefore checked (`request_validation.py`): the device must look like `/dev/videoN`,
  the model must be a `.engine` or `.onnx` file in the `models/` folder, numbers have bounds.
- **Demo mode**: `python3 web_ui/run_web_ui.py --demo` simulates a camera and a drone to test the interface
  without a Jetson (requires `opencv` and `numpy`).

---

## 9. Code organization

```
HACKATON/
├── README.md                      ← French version
├── README.en.md                   ← this file
├── .gitignore                     weights, datasets and secrets excluded
│
├── models/
│   └── README.md                  where to put the weights (the files are not versioned)
│
├── scripts/
│   ├── export_model_to_onnx.sh    STEP 1 (Mac)    .pt  →  .onnx
│   ├── compile_yolo_decoder.sh    STEP 2 (Jetson) compiles the C++ decoder
│   ├── build_tensorrt_engine.sh   STEP 3 (Jetson) .onnx → .engine
│   ├── start_jetson.sh            hotspot, then the web interface
│   └── g2-system.service          systemd unit
│
├── media/                         demo videos
├── reports/                       write-ups
├── research_notes/                notes (detection, tracking, control law)
│
├── Gilles/                        THE TURRET: ESP32 firmware + serial protocol
│   ├── src/main.cpp               firmware: motors, differential mixing, auto tracking (Kalman)
│   ├── include/                   differential.h (mixing), tracking.h (tracking)
│   ├── camera_to_esp32.py         serial protocol, used by web_ui/turret_controller.py
│   ├── platformio.ini             build and upload (pio run -t upload)
│   └── tester_hote.sh, simulateur.sh, test/host/   PC tests and simulator
│
├── detection/                     THE BRAIN: video + AI + tracking (runs on the Jetson)
│   ├── run_detection.py           ★ entry point: chains the steps below
│   ├── command_line_options.py    reads the options (--device, --conf, --track...)
│   ├── startup_checks.py          checks that everything is ready before starting
│   ├── camera_tuning.py           tunes the camera (keeps the 30 frames/s)
│   ├── pipeline_builder.py        builds the DeepStream pipeline (the journey of an image)
│   ├── inference_config.py        writes the AI block (nvinfer) configuration
│   ├── yolo11_decoder.cpp         C++ decoder for the YOLO11 output
│   ├── frame_analyzer.py          analyzes each frame after the AI (DeepStream probe)
│   ├── target_selection.py        picks THE target + computes its position
│   ├── udp_target_sender.py       sends each frame's result over UDP
│   ├── performance_stats.py       computes and prints frames/s, detections/frame
│   └── settings.py                paths and constants
│
└── web_ui/                        THE WEB INTERFACE
    ├── run_web_ui.py              ★ server entry point
    ├── settings.py                ports and paths
    ├── request_validation.py      checks the data received from the browser
    ├── available_options.py       detects models, cameras and resolutions
    ├── detection_manager.py       starts / stops the detection, keeps the state and logs
    ├── process_control.py         clean shutdown of launched programs
    ├── frame_hub.py               keeps the latest image to display
    ├── jpeg_stream_reader.py      receives the JPEG images from GStreamer
    ├── http_handlers.py           the server's "pages" (API, video, files)
    ├── demo_simulator.py          demo mode (fake camera)
    ├── turret_controller.py       turret modes, auto track, emergency stop (ESP32 serial port)
    ├── tracking_status.py         track state: LOCKED / LOST / SEARCH
    └── static/                    the web page
        ├── index.html             page structure
        ├── style.css              appearance
        ├── fonts/                 fonts (Manrope, JetBrains Mono)
        └── js/
            ├── main.js            ★ page entry point
            ├── dom_elements.js    page elements
            ├── state.js           shared state
            ├── api_client.js      calls to the server
            ├── saved_settings.js  remembered settings
            ├── form_options.js    form (models, cameras, resolutions)
            ├── user_actions.js    buttons and form
            ├── live_events.js     live status stream + logs
            ├── panels_render.js   display updates
            ├── canvas_drawing.js  reticle, turret compass, FPS chart
            ├── turret_panel.js    TURRET panel (modes, emergency stop, manual command)
            └── formatting.js      times and durations
```

**How to read the code if you are new to programming**: start with the files marked ★ (`run_detection.py`,
`run_web_ui.py`, `main.js`). Each one is short and calls the others in order, with a header comment
explaining the role of each file. Each file does only **one** thing, and its name says which.

---

## 10. Installation and launch

### Prerequisites on the Jetson

JetPack 7.2 with DeepStream 9.2 (already installed). In addition, for the tracker:

```bash
sudo apt install libmosquitto1
```

### Step 0: copy the project to the Jetson

From the Mac (adjust the IP address):

```bash
rsync -avz --progress ~/Documents/HACKATON/ flash@<jetson-ip>:~/HACKATON/
```

### Step 1: export the model (on the Mac, once)

Weights are not in the repository. Put `models/best.pt` in place (see `models/README.md`), then:

```bash
bash scripts/export_model_to_onnx.sh      # produces models/best.onnx
```

Then copy `models/` to the Jetson. Weight files stay ignored by git.

### Step 2: compile the YOLO decoder (on the Jetson, once)

```bash
bash scripts/compile_yolo_decoder.sh      # produces detection/libyolo11_decoder.so
```

### Step 3: build the TensorRT engine (on the Jetson, once, ~4-8 min)

```bash
bash scripts/build_tensorrt_engine.sh     # produces models/best_b1_fp16.engine
```

The engine must be rebuilt if you change the model or update JetPack / TensorRT.

### Step 4: upload the ESP32 firmware (once, then after every change to `Gilles/src/main.cpp`)

ESP32 plugged in over USB, with PlatformIO 6 (VS Code extension or `pio`, not the `apt` package), web interface closed:

```bash
cd Gilles
./tester_hote.sh                          # firmware tests on the computer, no ESP32 needed
pio run -t upload                         # builds and uploads
cd ..
```

Settings (steps per turn, speeds, tracking, camera) are in the "À MODIFIER" blocks at the top of
`Gilles/src/main.cpp`. After changing block 1 or the camera, copy the values into `web_ui/settings.py`.

Run the controller regression tests (partial writes, shutdown, reconnection, reboot and input validation)
from the project root, using only the Python standard library:

```bash
python3 -B -m unittest discover -s web_ui/tests -v
```

Before receiving this version on another machine for the first time, back up any existing local `Gilles/`
folder outside the repository: it used to be ignored by Git and could be overwritten during the update.

### Launch with the web interface (recommended)

```bash
python3 web_ui/run_web_ui.py
```

Then open `http://<jetson-ip>:8000` in a browser, choose the camera, and click **Start**.

### Launch without the interface (terminal only)

```bash
python3 detection/run_detection.py --device /dev/video0 --width 1920 --height 1080 --conf 0.5 --track
```

Every 60 frames it prints a statistics line: `29.5 fps | 0.20 det/f | probe 0.70 ms`
(frames/s, detections per frame, Python time per frame). Press `Ctrl-C` to stop.

> Use the Jetson's **system** `python3` (`/usr/bin/python3`), because it is the one that has `pyservicemaker`.
> Do not use a virtual environment without reinstalling the package.

---

## 11. All options

Options of `detection/run_detection.py` (all have a default value):

| Option | Default | Role |
|---|---|---|
| `--device` | `/dev/video0` | Camera (list: `ls /dev/video*`). Each camera exposes 2 nodes; the image is on the first one (here `video0` and `video2`). |
| `--width` / `--height` | 1920 / 1080 | Resolution requested from the camera |
| `--fps` | 30 | Frames per second requested from the camera |
| `--decoder` | `nvv4l2` | `nvv4l2` (hardware, fastest), `nvjpeg`, `sw` (CPU, fallback) |
| `--auto-fps` | off | Lets the camera lower its frame rate when it is dark |
| `--exposure N` | 0 (auto) | Manual exposure (units of 100 µs). Short = less motion blur, darker image |
| `--engine` / `--onnx` | `models/best_b1_fp16.engine` / `models/best.onnx` | Model to use |
| `--conf` | 0.35 | Confidence threshold |
| `--nms-iou` | 0.45 | Box merging threshold |
| `--fp32` | off | FP32 instead of FP16 (only if the engine is rebuilt) |
| `--track` | off | Enables NvDCF tracking (stable IDs) |
| `--udp HOST:PORT` | none | Sends each frame's JSON message over UDP |
| `--preview-tcp PORT` | none | Annotated JPEG images on `127.0.0.1:PORT` (used by the web interface) |
| `--preview HOST:PORT` | none | Annotated images as RTP/JPEG to another machine |
| `--stats-every N` | 60 | Prints statistics every N frames (0 = never) |
| `--latency` | off | Enables DeepStream's built-in latency measurement |

---

## 12. Problems encountered and solutions

| Problem | Cause | Solution |
|---|---|---|
| Only **15 frames/s** instead of 30 | The camera's auto-exposure lengthens the exposure time when it is dark | `camera_tuning.py` disables `exposure_dynamic_framerate` at every launch |
| `Element creation failed` with the annotated image | `nvosdbin` no longer exists in DeepStream 9.x | Replaced by `nvvideoconvert` (RGBA) → `nvdsosd` |
| `Headers DeepStream introuvables` (DeepStream headers not found) at compile time | In DeepStream 9.x the headers are in `includes/`, not `sources/includes/` | `compile_yolo_decoder.sh` tries both locations |
| The tracker does not start (`libmosquitto.so.1`) | System library missing | `sudo apt install libmosquitto1` |
| `Could not read from resource` while running | The camera disconnected from the USB bus (check with `sudo dmesg`) | Check the cable and the port; avoid an unpowered USB hub |
| Both cameras at the same time do not work well | They share the same USB 2.0 hub (same bandwidth) | Use only one camera at a time (the interface only launches one) |
| Very long first launch with an `.onnx` | TensorRT builds the engine at that moment (2-5 min, no message) | Run `build_tensorrt_engine.sh` once beforehand |

---

## 13. Known limitations and next steps

- **30 frames/s maximum**: limit of the cameras used (see section 2).
- **A single class** ("drone") and a single model: trained mostly on indoor scenes and the DUT-Anti-UAV dataset.
  Accuracy on distant or outdoor drones has not been measured on the hardware.
- **Total latency not measured**: we know the model time (≈ 5 ms) and the frame rate, but not yet the full
  sensor → result delay (to be measured with `--latency`).
- **Tracker tested without a real target**: the pipeline with tracking runs at the right frame rate, but the
  stability of the IDs has not yet been verified with a real drone in the image.
- **Only one target followed at a time**: the code picks one target among the detections; it does not output several
  drones in parallel (the tracker itself follows all objects).
- **No automatic recovery**: if the camera disconnects, the pipeline stops and you have to click *Start*.
- **The web server does not restart by itself** after a Jetson reboot: relaunch it with
  `python3 web_ui/run_web_ui.py` (or set it up as a `systemd` service).
- **Ideas for improvement**: a 60 or 120 frames/s camera, training with more outdoor data,
  end-to-end latency measurement, video recording, automatic launch at boot.
