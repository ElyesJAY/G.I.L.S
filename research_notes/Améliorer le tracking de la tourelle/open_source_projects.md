# Open-source camera-based pan-tilt tracking turrets & gimbals: what an anti-drone hackathon team can borrow

Context of our system (for the "borrow" notes): Jetson Orin Nano + DeepStream/TensorRT YOLO11n at 30 fps from a USB webcam. A stdlib Python web server serves a browser UI with MJPEG video, STOP/MANUAL/AUTO modes, an e-stop, a compass and a LOCKED/LOST/SEARCHING banner. An ESP32 drives two open-loop steppers (pan endless, tilt 0–90°) over serial. Control is bang-bang direction with speed proportional to pixel error, plus a dead zone.

Caveat on popularity: most anti-drone repos found are very small student or hackathon projects (0–7 stars). Stars are given only where the page showed them. Projects are listed because their READMEs document transferable design decisions, not because they are popular.

## Q1. Anti-drone / counter-UAS turrets and drone-tracking camera rigs (with code)

### Takeaway
The best-documented drone turrets share the same stack: YOLO, then a multi-object tracker (ByteTrack/OC-SORT/Kalman), then target selection, then MCU actuators. The details that set them apart are robustness features: a min-hits confirmation before lock, coasting through dropouts, explicit latency/delay modelling with prediction, a non-blocking serial thread, and link watchdogs. RAVAN 2.0 and AmirSa7's open-loop stepper rig match our setup most closely.

### Cited Findings

**RAVAN (SGowthamsurya/RAVAN-aerial-tracking): low-cost counter-drone vision turret.** https://github.com/SGowthamsurya/RAVAN-aerial-tracking (0 stars, 8 commits; built Oct–Nov 2026)
- Hardware. v1.0: Raspberry Pi 5 (CPU), custom YOLO exported to NCNN (<80 ms inference), PWM trigger on Pi GPIO. v2.0: USB camera at 30 fps, laptop CUDA GPU, ATmega328P driving servos plus a trigger servo for a foam launcher. — [RAVAN README](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Detection. v2.0 uses RF-DETR-Small at 512 px, FP16, as a static-shape CUDA graph. Against a YOLO11n baseline: held-out-scene mAP@0.5 0.979 vs 0.445, recall 0.94 vs 0.37, frames missed under motion 12% vs 64%. Detector latency 6.05 ms vs 1.5 ms. — [RAVAN README](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Tracking and state machine. OC-SORT plus a constant-velocity Kalman filter, deterministic target selection, and a six-state machine: SAFE_IDLE → SEARCHING → ACQUIRING → TRACKING → TARGET_LOST → REACQUIRING. v1.0 had an idle sweep when no target was present. — [RAVAN README](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Control. Pixel error is converted to world angles with a pinhole model, because the camera rides on the tilting plate. The loop is proportional plus gated feed-forward. The 0.19 s transport delay is modelled explicitly, path prediction runs at +100/200/300 ms, and there is ballistic aiming with range calibration. — [RAVAN README](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Results. A 20° step settles in 0.6–0.9 s with zero overshoot, and a stationary target is held to 1–1.6 px. Before tuning there was a ±20° limit cycle at 0.9 Hz. Capture-to-servo-command time is 7–8.5 ms. — [RAVAN README](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Architecture. A serial thread polls the latest command at 1 kHz, so a slow or disconnected MCU cannot stall detection. Other pieces: browser HUD and telemetry dashboard, power-up self-check, watchdogs, and 346 tests. — [RAVAN README](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Safety. Motion is opt-in and the trigger is disabled by default. It fires only when armed, the target is locked and centred, the link is healthy and no "Friendly" is in view. It disarms after every shot and on any fault. — [RAVAN README](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Pitfalls the authors report from their audit of 18 v1.0 defects:
  - The box-centre formula had an operator-precedence bug, `ymin+ymax/2`.
  - Serial waits had no timeout.
  - A gain tuned at ~5 FPS oscillated at 30 FPS.
  - A 5 s blocking trigger sequence froze tracking.
  - Blocking serial round-trips capped the loop at about 5 FPS.
  - Validation leakage: 0.803 mAP on a random split dropped to 0.445 on new scenes.
  - Small targets are still missed 27% of the time.
  - On Pi 5 CPU the v2 weights ran at about 0.9 FPS.
  - Source: [RAVAN README](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- **Borrow:**
  - Copy the six-state machine and map it onto our banner (SEARCHING / ACQUIRING / LOCKED / LOST / REACQUIRING).
  - Use a "latest-command-wins" serial writer thread instead of a request/response loop.
  - Express gains per second, not per frame, so they survive FPS changes.
  - Model the delay and predict the target forward by the measured latency.
  - Split validation by scene when fine-tuning a drone model.
  - Their numbers suggest YOLO11n has weak recall on small drones and on drones under motion. A fine-tuned or higher-resolution model may matter more than control tweaks.

**AmirSa7/Drone-Tracking-Gimbal-Control: open-loop stepper pan/tilt drone tracker (closest to our hardware).** https://github.com/AmirSa7/Drone-Tracking-Gimbal-Control (4 stars, 9 commits)
- A telephoto camera on an open-loop stepper pan & tilt unit, with an Arduino Nano and A4988 drivers. YOLOv5 (modified `detect.py`) gives the drone's pixel coordinates. — [repo README](https://github.com/AmirSa7/Drone-Tracking-Gimbal-Control)
- The loop uses a Kalman filter, a PID controller and a predictor. The authors simulated "various configurations of these elements" in Simulink, accounting for detection noise and hardware/software delays, then tuned the constants and validated with real experiments. — [repo README](https://github.com/AmirSa7/Drone-Tracking-Gimbal-Control)
- Split of work: the PID runs in Python on a Jetson, and a two-axis speed controller runs in C++ on the Arduino. That is the same split we have (host computes speed, MCU generates steps). — [repo README](https://github.com/AmirSa7/Drone-Tracking-Gimbal-Control)
- The repo has `Report`, `Simulation`, `Code`, `Data Sheets` and `Articles` folders. The README alone does not give the gains, the Kalman design or the protocol. — [repo README](https://github.com/AmirSa7/Drone-Tracking-Gimbal-Control)
- **Borrow:**
  - Their architecture validates ours: host-side PID outputs a speed, and the MCU runs a speed controller for the steppers.
  - Their `Simulation` folder (Simulink model of the delayed, discrete, open-loop stepper loop) and `Report` are worth reading before tuning.
  - Adding a Kalman predictor in front of the PID is their answer to detection noise plus delay.

**xbow (KarthikGovindan320/xbow): hackathon anti-drone turret, PC + ESP32.** https://github.com/KarthikGovindan320/xbow (1 star, 7 commits)
- Hardware and detection. YOLOv8 drone model (falls back to `yolov8n.pt` COCO) on a PC. Commands go over UDP at up to 60 Hz (`{yaw, pitch, dist}`, port 5005) to a MicroPython ESP32 driving servos, lasers, a buzzer, an LCD, a joystick and an AUTO/MANUAL button. — [xbow README](https://github.com/KarthikGovindan320/xbow)
- Tracking. Nearest-neighbour association with TTL expiry, up to 8 tracks, and a constant-velocity Kalman filter per track. The predicted lead point (horizon `PREDICT_SECS`) is drawn as a cyan cross on the HUD. — [xbow README](https://github.com/KarthikGovindan320/xbow)
- Range and threat scoring:
  - Distance comes from bbox width, using `DRONE_REAL_WIDTH_M` and `HFOV_DEG`.
  - A threat priority queue scores approach speed, distance, direction and stability.
  - Behaviour classes: AGGRESSIVE / APPROACHING / HOVERING / LEAVING.
  - Source: [xbow README](https://github.com/KarthikGovindan320/xbow)
- Safety:
  - Detecting a person ceases fire and parks the servo at 0°.
  - An HSV "friendly sticker" check latches cease-fire until the operator acknowledges.
  - A physical joystick override exists.
  - Auto-fire needs N stable frames, a distance window and a cooldown.
  - Source: [xbow README](https://github.com/KarthikGovindan320/xbow)
- Operations. A TCP JSON alert stream (~1 Hz) carries lock state and the target list. Event recordings save `track_*.mp4` from acquisition to loss, and `fire_*.mp4` with a 3 s pre-event buffer. Logs rotate. — [xbow README](https://github.com/KarthikGovindan320/xbow)
- Testing. Decision logic (`targeting.py`) is unit-tested without hardware, and CI runs it. — [xbow README](https://github.com/KarthikGovindan320/xbow)
- **Borrow:**
  - Pinhole range estimate: `range ≈ real_width * f_px / bbox_width_px`. Show it in the UI.
  - Show a Kalman lead-point overlay on the MJPEG HUD.
  - A threat list panel.
  - An automatic clip recorder triggered by LOCK, as demo evidence.
  - Keep the targeting logic in a pure-Python module so it can be tested.

**SkyLock (abdelrhman695/SkyLock): YOLO + ByteTrack + ESP32 servo turret.** https://github.com/abdelrhman695/SkyLock (0 stars, 2 commits)
- Hardware and detection. Custom YOLOv8/11 weights with ByteTrack (BoT-SORT optional). The ESP32 drives a 360° continuous pan servo and a 180° tilt servo, and the camera rides on tilt. — [SkyLock README](https://github.com/abdelrhman695/SkyLock)
- Lock validation:
  - A track must persist `--min-hits` (default 3) consecutive frames before lock.
  - The box area and aspect ratio must fall within bounds.
  - A lock survives occlusion or blur until `--max-missing-frames` (default 90 ≈ 3 s at 30 fps).
  - Source: [SkyLock README](https://github.com/abdelrhman695/SkyLock)
- Control:
  - Pan is a speed-controlled PD loop. It hard-stops when nothing is detected.
  - Tilt is positional with capped per-loop steps.
  - Incoming coordinates are smoothed with an EMA.
  - A dead zone sits around the centre.
  - Source: [SkyLock README](https://github.com/abdelrhman695/SkyLock)
- Protocol. ASCII `x,y,detected\n` at 115200 baud, capped at 20 Hz. `0,0,0` means no target. A firmware 1 s link timeout stops pan, and there are boot self-test and serial test commands (`T`, `B`, `S`). — [SkyLock README](https://github.com/abdelrhman695/SkyLock)
- Calibration pain points: pan creeps at rest (`BASE_STOP_TRIM`), a minimum speed is needed to overcome deadband (`BASE_MIN_SPEED`), and tilt direction may need inverting. Frame geometry (640×480) is hard-coded. — [SkyLock README](https://github.com/abdelrhman695/SkyLock)
- **Borrow:**
  - Min-hits before LOCKED and max-missing-frames before LOST are direct banner semantics.
  - An ESP32-side link-timeout stop.
  - A speed-controlled pan axis, which fits our endless stepper.
  - A minimum-speed floor so small errors still move the axis. The stepper analogue is the start speed vs. the dead-zone edge.

**cire21st/uav-vision-tracker: YOLO + ByteTrack, Arduino + MCP2515 CAN motors.** https://github.com/cire21st/uav-vision-tracker (0 stars, 5 forks, 84 commits)
- YOLO uses a community drone model (TomSmail/drone-yolo-v1, CC BY 4.0) with classes quadcopter and fixed-wing, plus ByteTrack. The vision side sends `A,dx,dy,flag` per frame. A pygame PC controller has keyboard (F1), gamepad (F2) and vision (F3) modes. — [repo README](https://github.com/cire21st/uav-vision-tracker)
- Lesson: the vision program has no per-stage timestamps, so the latency CSV covers only PC→motor time. The authors flag that unit tests do not prove real tracking performance. — [repo README](https://github.com/cire21st/uav-vision-tracker)
- **Borrow:**
  - Add per-stage timestamps (capture, inference, command, serial ack) from the start, so the end-to-end delay we compensate for is measured.
  - A ready-made public drone YOLO model/dataset can be the starting point for fine-tuning.

**Other anti-drone repos found (less detail verified):**
- jeongyoonwoo/antidrone — 24 GHz FMCW radar + camera (YOLOv8/ByteTrack) fusion, pan/tilt pointing on a PYNQ-Z2 FPGA with CORDIC, a Kalman filter and stepper drive in the FPGA. — [repo](https://github.com/jeongyoonwoo/antidrone)
- AhmedYasser06/Multi-Layer-Anti-Drone-Defense-System — RGB + thermal YOLOv8 with DeepSORT, Kalman/IoU tracking, PID visual servoing, radar sweep and priority targeting (laptop + Arduino). — [repo](https://github.com/AhmedYasser06/Multi-Layer-Anti-Drone-Defense-System)
- ModularTurretSystems/autonomous-vision-tracking-system — 3D-printed pan-tilt, Arduino, YOLO, camera calibration, depth estimation. — [repo](https://github.com/ModularTurretSystems/autonomous-vision-tracking-system)
- ioeftedal/kalman-cpp — C++ Kalman prediction step for a drone-tracking pipeline that compensates pan/tilt camera motion using encoder angles (default 40 Hz). — [repo](https://github.com/ioeftedal/kalman-cpp)

**Research datasets and benchmarks for drone tracking (for fine-tuning and evaluation):**
- Anti-UAV benchmark (RGB + thermal IR drone tracking). The 1st challenge had 160 sequences; the 2nd had 280 full-HD IR sequences. — [ZhaoJ9014/Anti-UAV](https://github.com/ZhaoJ9014/Anti-UAV), [arXiv 2101.08466](https://arxiv.org/pdf/2101.08466), [2nd challenge paper](https://arxiv.org/pdf/2108.09909v3.pdf)
- DUT Anti-UAV — [repo](https://github.com/wangdongdut/DUT-Anti-UAV)
- CST Anti-UAV (thermal tiny-UAV benchmark) — [arXiv 2507.23473](https://arxiv.org/html/2507.23473v1), [repo](https://github.com/PCwenyue/CST-Anti-UAV)

### Inferences
- Our hardware split (Jetson computes the command, ESP32 generates steps) matches AmirSa7 and RAVAN. What they add on top is (a) a Kalman/constant-velocity predictor that compensates the measured end-to-end delay, (b) a speed controller with acceleration limits on the MCU, and (c) gains expressed in physical units (deg, deg/s) via a pinhole model rather than raw pixels.
- Confirmation and coast logic (min-hits 3, coast ~1–3 s) is the cheapest stability upgrade for LOCKED/LOST, and it can be done in Python alone.
- Bang-bang direction with proportional speed is a P-on-velocity controller. RAVAN's "P + gated feed-forward" adds a term from the target's estimated angular velocity, which is the natural next step for an endless stepper pan.

### Gaps
- Most of these repos have 0–7 stars and little evidence of independent reproduction, so reported performance numbers are self-reported.
- AmirSa7's gains, Kalman matrices and serial protocol are in the repo subfolders and the PDF report, which were not read.
- No open-source anti-drone turret with stepper speed control and a measured latency budget was found, other than RAVAN (servos) and AmirSa7 (steppers, details unread).

## Q2. Nerf / airsoft / water / laser "sentry turret" projects with CV tracking

### Takeaway
Hobby sentry turrets add operational features more than control sophistication. Common ones: start disarmed and idle, a heartbeat or watchdog in firmware that centres and disarms on link loss, a patrol mode, friend/foe gating, a web dashboard with MJPEG + WebSocket status, and graceful degradation when FPS drops. NERF_OPENCV_turret is the closest feature match to our web UI.

### Cited Findings

**NERF_OPENCV_turret (dhairyamishra): PC/RPi + Arduino servo Nerf turret with web dashboard.** https://github.com/dhairyamishra/NERF_OPENCV_turret (7 stars, 4 commits)
- Detection and tracking:
  - Dual YOLO (YOLO11n "high" / YOLOv8n "lite") switchable at runtime, with ROI detection and temporal confidence smoothing.
  - Hungarian assignment with an IoU + centroid hybrid cost.
  - A 6-state Kalman filter (position, velocity, acceleration), track maturity, and appearance re-ID.
  - Source: [README](https://github.com/dhairyamishra/NERF_OPENCV_turret)
- Control:
  - Adaptive PID (`adaptive_pid: true` auto-scales gains) with a dead zone.
  - Ballistic lead compensation.
  - Trapezoidal (default) or exponential motion profiles, with acceleration limits in the firmware.
  - Rate-limited serial commands of the form `P090T045F0`.
  - Source: [README](https://github.com/dhairyamishra/NERF_OPENCV_turret)
- Firmware safety. v3.0 has a 2 s watchdog that centres and disarms without commands, a 500 ms heartbeat `HB:<pan>,<tilt>,<armed>`, and center offsets and servo limits stored in EEPROM. — [README](https://github.com/dhairyamishra/NERF_OPENCV_turret)
- Modes: tracking / patrol / manual / idle, cycled with T. — [README](https://github.com/dhairyamishra/NERF_OPENCV_turret)
- Web UI:
  - FastAPI with an MJPEG stream and HUD overlay.
  - WebSocket status at about 10 Hz with a latency indicator.
  - A D-pad with hold-to-move and a sensitivity slider (1–15).
  - A pan/tilt arc visualisation and a virtual joystick on small screens.
  - A target radar, an activity log, toasts and keyboard shortcuts.
  - Source: [README](https://github.com/dhairyamishra/NERF_OPENCV_turret)
- Safety:
  - Starts disarmed and idle. Remote fire is off by default.
  - Auto-fire only at HOSTILE-classified targets.
  - An open-palm gesture acts as an e-stop.
  - It warns about default credentials.
  - Source: [README](https://github.com/dhairyamishra/NERF_OPENCV_turret)
- Architecture and degradation. Camera thread → queue → detection thread → main loop (tracker, targeting) → HUD/MJPEG. Each stage is timed and the metrics are exposed by the API. When FPS drops it sheds subsystems in priority order. — [README](https://github.com/dhairyamishra/NERF_OPENCV_turret)
- **Borrow:**
  - A heartbeat from the ESP32 (current step position + mode) shown in the UI. This gives a "link OK / stale" indicator and the real turret angle for the compass.
  - A firmware watchdog that stops the steppers when commands stop.
  - Hold-to-move D-pad (send on press, stop on release) for MANUAL mode.
  - A pan/tilt arc widget next to the compass.
  - A per-stage timing panel.
  - A latency indicator on the status channel.

**Project Sentry Gun (Rudolph Labs, ~2011–2012): the classic webcam sentry.**
- The software is written in Processing and runs on a laptop that talks to an Arduino. The webcam scans the scene for motion and the PC drives the turret. Image processing is "fairly basic but with tweaking it seems to be effective". — [i-programmer](https://www.i-programmer.info/news/91-hardware/4005-project-sentry-gun.html), [Arduino forum thread](https://forum.arduino.cc/t/project-sentry-gun/61538)
- Build tips from the derived Instructables guide: mount the webcam solidly to the base and keep the barrel out of the camera's view. — [Instructables: Autonomous Paintball Sentry Gun](https://www.instructables.com/Autonomous-Paintball-Sentry-Gun)
- **Borrow:** rigid camera mounting. A camera that wobbles relative to the axes injects noise that no controller can remove.

**HackerShack Tracking-Turret (Raspberry Pi motion-tracking stepper turret).** https://github.com/HackerShackOfficial/Tracking-Turret (221 stars, 78 forks)
- Raspberry Pi with an Adafruit Motor HAT (steppers) and OpenCV 3 + imutils motion detection. Config includes `MOTOR_X_REVERSED`, `MOTOR_Y_REVERSED`, `MAX_STEPS_X = 30`, `MAX_STEPS_Y = 15` and `RELAY_PIN = 22` for firing. Python 2.7 era. — [repo](https://github.com/HackerShackOfficial/Tracking-Turret), [Hackster write-up](https://www.hackster.io/hackershack/raspberry-pi-motion-tracking-gun-turret-77fb0b)
- **Borrow:** per-axis reverse flags and per-update step caps as config constants. Our tilt 0–90° should likewise have soft limits in steps, enforced on the ESP32.

**Other sentry repos found:**
- Iain-S/sentry-bot — autonomous Nerf turret on a Raspberry Pi with PiCamera/OpenCV, using the pigpio daemon for motors. — [repo](https://github.com/Iain-S/sentry-bot)
- chendrix4/talos — autonomous Nerf sentry, Python/OpenCV on a Raspberry Pi. — [repo](https://github.com/chendrix4/talos)
- KevyVo/3D-Printed-AI-Nerf-Sentry-Turret — 3D-printed pan/tilt with OpenCV face tracking (tags: stepper motor, Raspberry Pi). — [repo](https://github.com/KevyVo/3D-Printed-AI-Nerf-Sentry-Turret)
- decentropy/SentryTurret and its fork matt-desmarais/SentryTurret — RPi2 with OpenCV + dlib tracking, servos, and a relay for firing. — [decentropy](https://github.com/decentropy/SentryTurret), [matt-desmarais](https://github.com/matt-desmarais/SentryTurret/)
- Water-gun sentry turret (ECE434, BeagleBone). — [eLinux](https://elinux.org/ECE434_Project_-_Water_Gun_Sentry_Turret)

**Laser / galvo trackers (mosquito lasers): fast-pointing ideas.**
- Ildaron/Laser_control — Raspberry Pi/Jetson with a galvanometer-aimed laser, OpenCV/YOLO and triangulation. The README warns strongly about laser safety. — [Hackaday.io project](https://hackaday.io/project/185652-laser-device-for-neutralizing-mosquitoes), [arXiv 2105.14190](https://arxiv.org/abs/2105.14190)
- retomerz/mosquito — design notes with a latency budget: the tracking loop should run in about 10 ms or less to keep up with a flying mosquito. — [repo](https://github.com/retomerz/mosquito)
- A Scientific Reports paper uses a stereo coarse tracker feeding a fine tracker on a fast steering mirror, with PID on the residual error. — [Springer s41598-020-71824-y](https://link.springer.com/10.1038/s41598-020-71824-y)
- **Borrow:** coarse/fine split. The motors do coarse pointing, while the "fine" aim point (crosshair or lead marker) is computed in software. In our case, keep the camera roughly on target and compute the precise aim offset in the image.

### Inferences
- These hobby turrets almost never quantify latency or tuning. The ones that list operational safety features (watchdog, start-disarmed, heartbeat) are the useful templates for a demo, where an unattended runaway axis is the worst outcome.
- "Patrol" in these projects is usually a scripted sweep with no published pattern details, so we will need to design our own SEARCHING scan.

### Gaps
- NERF_OPENCV_turret does not publish patrol pattern specifics, PID gains or dead-zone values.
- Project Sentry Gun's original site and code were not fetched (sources are news and forum posts only).
- The HackerShack control law (pixel → steps) is in `turret.py`, which was not read.

## Q3. OpenCV / PyImageSearch / OpenMV pan-tilt tracking with PID

### Takeaway
The canonical hobby pattern is PyImageSearch's 2019 Pi tutorial and its descendants (bitsy-ai rpi-deep-pantilt). It uses one process per concern, one PID per axis with error = frame centre − object centre, output clamped to the servo range, and manual Ziegler-Nichols-style tuning of one axis at a time. Its own pitfalls (power brown-outs, detector false positives chasing the PID, single-target assumption) still apply.

### Cited Findings

**PyImageSearch, "Pan/tilt face tracking with a Raspberry Pi and OpenCV" (Adrian Rosebrock, 2019).** https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/
- Architecture. Four `multiprocessing` processes (detector, pan PID, tilt PID, servo writer) share state through a `Manager`. Each process has a SIGINT handler that disables the servos on exit. — [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/)
- PID class:
  - `cP = error`, `cI += error*dt`, `cD = dError/dt`; output = kP·cP + kI·cI + kD·cD.
  - `update()` sleeps 0.2 s by default "to keep updates from outrunning the servos".
  - Gains: pan P=0.09, I=0.08, D=0.002; tilt P=0.11, I=0.10, D=0.002. Servo range is clamped to (−90, 90).
  - Source: [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/)
- When no face is found, the detector returns the frame centre, so the error is 0 and the servos hold position. — [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/)
- Tuning procedure:
  1. Set kI = kD = 0.
  2. Raise kP until the output oscillates, then halve it.
  3. Raise kI until offsets correct quickly without instability.
  4. Raise kD until the output settles quickly.
  - Tune tilt first with pan disabled, then pan. "Make small changes while tuning."
  - Source: [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/)
- Pitfalls from the author:
  - Less than 2.5 A supply can reset the Pi because the servos share the supply.
  - Haar false positives in reflective areas make the PID "chase bad data".
  - The code assumes one target (`rects[0]`). Suggested fixes: pick the largest box, the highest confidence, or the closest to centre.
  - X11 forwarding is too slow for tuning video.
  - Source: [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/)
- Possible code issue (seen while reading the posted code, unverified against the download): `self.prevtime` vs `prevTime` naming would corrupt dt for the I and D terms. A reminder to unit-test the PID's dt handling. — [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/)

**bitsy-ai/rpi-object-tracking (rpi-deep-pantilt, Leigh Johnson).** https://github.com/bitsy-ai/rpi-object-tracking (189 stars, 65 forks, MIT)
- Pi 4 + Pi Camera v2 + Pimoroni Pan-Tilt HAT (I2C), optional Coral Edge TPU. SSD-MobileNetV3 runs at about 6 FPS on the Pi 4 CPU, and the Edge TPU SSDLite at 24+ FPS. The PID scheme is credited to the PyImageSearch tutorial. A `test pantilt` CLI command exercises the HAT without the camera. — [repo](https://github.com/bitsy-ai/rpi-object-tracking)
- A fork exists at timayy/rpi-deep-pantilt. — [fork](https://github.com/timayy/rpi-deep-pantilt)
- Issue #48 discusses porting: the same PID gains often do not transfer across servo or motor types. — [issue #48](https://github.com/bitsy-ai/rpi-object-tracking/issues/48) (via search snippet)
- **Borrow:** a hardware self-test command (`test pantilt`) separate from tracking. For us, a UI button for "sweep pan ±X°, tilt 0→90→0".

**OpenMV.**
- The Pan and Tilt Shield exposes three servo channels driven directly by the OpenMV Cam's PWM, with an NCP1117 5 V regulator powering camera and servos from a 6.5–18 V input. — [OpenMV docs](https://docs.openmv.io/openmvcam/shields/pan-tilt-shield.html)
- There is no official pan-tilt PID example. Forum users are pointed to the Board Control → Servo examples. — [OpenMV forum 1328](https://forums.openmv.io/t/project-idea-automatically-point-camera-at-target/1328), [forum 1316](https://forums.openmv.io/t/pan-and-tilt-module/1316)
- DigiKey/Shawn Hymel's OpenMV face-tracking pan-tilt tutorial (2022) uses a Pololu Micro Maestro and sets pulse limits plus speed and acceleration limits on the servo controller. — [DigiKey Maker.io](https://www.digikey.com/en/maker/projects/how-to-build-a-face-tracking-pan-tilt-camera-with-openmv/91ef4610324847d38f33e3e9ded7e747)

**Other Kalman + PID pan-tilt student repos:**
- maxboels/TrackingPanTiltCam — YOLOv8 people tracking with Kalman filtering on a servo pan-tilt. — [repo](https://github.com/maxboels/TrackingPanTiltCam)
- aksran31/PDE4446-Vision-Based-Pan-Tilt-Object-Tracking — OpenCV + Kalman + PD controller. — [repo](https://github.com/aksran31/PDE4446-Vision-Based-Pan-Tilt-Object-Tracking)

**Jetson pan-tilt tutorials (Paul McWhorter / toptechboy):**
- A Jetson Nano OpenCV servo pan-tilt lesson uses simple proportional control. The pixel error is divided by 75 and applied only outside a 15-pixel band. — [toptechboy](https://toptechboy.com/tag/pan-tilt/?amp), [Class Central lesson 32](https://classcentral.com/course/youtube-ai-on-the-jetson-nano-lesson-32-tracking-an-object-with-servos-in-opencv-129654)

### Inferences
- PyImageSearch's gains and its 0.2 s sleep are tuned for position-commanded hobby servos at low FPS. They do not transfer to a 30 fps, stepper-speed-commanded system (consistent with RAVAN's "per-frame gain oscillates at higher FPS" finding).
- With a speed-commanded stepper, the "P" term on pixel error already acts like an integrator on position. Adding an I term on top risks windup and oscillation. A P (+D or feed-forward) controller on speed is the usual choice. This is an inference from control basics and was not cited from a project.

### Gaps
- No official OpenMV pan-tilt PID example was found.
- The PyImageSearch bug note comes from the article's code listing, not from the downloadable source.

## Q4. Gimbal tracking (ArduPilot / PX4 / MAVLink) and high-precision pointing (satellite rotators)

### Takeaway
The drone-autopilot world standardises a click-to-track protocol (MAVLink camera tracking commands with image/geo status streams). It also separates angle vs. rate targeting and earth-frame "lock" vs. body-frame "follow". ArduPilot's companion-computer image-tracking work (GSoC 2024) uses CSRT, rate commands and a last-known-position coast. Satellite rotators contribute homing/endstops and the AccelStepper acceleration-limited motion that open-loop steppers need.

### Cited Findings

**MAVLink Camera Protocol, tracking section.** https://mavlink.io/en/services/camera.html
- Commands:
  - `MAV_CMD_CAMERA_TRACK_POINT` (needs `CAMERA_CAP_FLAGS_HAS_TRACKING_POINT`).
  - `MAV_CMD_CAMERA_TRACK_RECTANGLE` (needs `..._HAS_TRACKING_RECTANGLE`).
  - `MAV_CMD_CAMERA_STOP_TRACKING`.
  - Source: [MAVLink camera protocol](https://mavlink.io/en/services/camera.html)
- Status streams. `CAMERA_TRACKING_IMAGE_STATUS` (point or rectangle in the image) and `CAMERA_TRACKING_GEO_STATUS` (physical location) are both streamed at a rate set by `MAV_CMD_SET_MESSAGE_INTERVAL`. To stop, send STOP_TRACKING and set both intervals to 0. — [MAVLink camera protocol](https://mavlink.io/en/services/camera.html)
- **Borrow:** click-to-track UI semantics. A click on the MJPEG sends `track_point(x,y)`; a drag sends `track_rect(x,y,w,h)`; a stop button ends tracking. Our server streams a periodic tracking-status message (state, bbox, confidence) to the UI. A "status heartbeat" lets the UI detect a stalled tracker.

**ArduPilot GSoC 2024 "Visual Follow-Me" (companion-computer image tracking).** https://discuss.ardupilot.org/t/gsoc-2024-wrapping-up-visual-follow-me/123232
- A companion computer (Jetson planned) runs the tracker and sends track-point/rectangle requests over MAVLink. New params `CAMx_TRK_ENABLE`, `CAMx_TRK_SYSID` and `CAMx_TRK_COMPID` make the firmware ignore tracking commands from any other sender. — [ArduPilot forum](https://discuss.ardupilot.org/t/gsoc-2024-wrapping-up-visual-follow-me/123232)
- Tracker choice. YOLO was tried first and dropped because it only detects trained classes and needed heavy NumPy processing. KCF lost targets in fast manoeuvres, so CSRT was chosen: slower but robust. The gimbal is driven with pitch/yaw rate commands. — [ArduPilot forum](https://discuss.ardupilot.org/t/gsoc-2024-wrapping-up-visual-follow-me/123232)
- Lost-target policy in the proposal: if the target leaves the frame, the last object coordinates keep moving the gimbal for a limited time, and tracking resumes if the object reappears. — [GSoC24 proposal thread](https://discuss.ardupilot.org/t/gsoc24-visual-follow-me-using-ai/119527)
- Status. PR #27773 "AP_Camera: Add Camera Tracking functionality" is not merged (back to WIP Sep 2024). The author pointed to PR #30941 as the newer version in Aug 2025. — [PR #27773](https://github.com/ArduPilot/ardupilot/pull/27773)
- Reviewer requirements: heartbeats at about 1 Hz, `CAMERA_TRACKING_IMAGE_STATUS` at regular intervals "so the autopilot knows when tracking is lost", and support for `MAV_CMD_CAMERA_STOP_TRACKING`. Stock pip OpenCV lacks GStreamer support. — [PR #27773](https://github.com/ArduPilot/ardupilot/pull/27773)
- **Borrow:**
  - Hybrid tracking: when YOLO misses a frame, a CSRT/KCF tracker initialised from the last YOLO box can bridge gaps. A click-to-track on a non-drone object would use CSRT only.
  - Command-source filtering: only one UI client may control the turret (others are view-only).
  - Lost-target coast: keep moving at the last angular velocity for N ms, then SEARCHING.

**ArduPilot mount control modes (gimbal UX vocabulary).** https://ardupilot.org/copter/docs/common-mount-targeting.html
- Modes: Retract, Neutral, MAVLink Targeting, RC Targeting, GPS Point (ROI), SysID Target (follow another vehicle), Home. `MNT1_DEFLT_MODE` sets the startup mode. — [ArduPilot mount docs](https://ardupilot.org/copter/docs/common-mount-targeting.html)
- RC input is angle by default. `MNT1_RC_RATE` ≠ 0 switches to rate control (deg/s). In 4.5+, moving the RC stick automatically overrides to RC Targeting, so manual input pre-empts automation. — [ArduPilot mount docs](https://ardupilot.org/copter/docs/common-mount-targeting.html)
- Frames. Yaw can be "lock" (earth frame) or "follow" (body frame). Pitch/roll lock options are HORIZON, PITCH and FPV. — [ArduPilot mount docs](https://ardupilot.org/copter/docs/common-mount-targeting.html)
- Warning. In SysID mode ArduPilot does not track message age, so the mount can point at a stale position indefinitely. A successful ACK does not mean tracking works. The configured min/max limits must match the real gimbal limits. — [ArduPilot mount docs](https://ardupilot.org/copter/docs/common-mount-targeting.html)
- Siyi field reports: the A8 loses yaw control after 8–10 s when driven by a third-party AI tracker, and the gimbal flips between Lock and Follow modes. — [ArduPilot forum: Siyi A8 thread](https://discuss.ardupilot.org/t/siyi-a8-mini-4k-ai-mini-zoom-gimbal-camera-ai-identify-tracking-4k-1-1-7-inch-8mp-sony-sensor-6x-zoom/92133?page=27), [Siyi AI tracking module thread](https://discuss.ardupilot.org/t/siyi-ai-tracking-module-4t-computing-power-human-vehicle-multi-target-recognition-anti-lost/106855/9)
- **Borrow:**
  - Manual input pre-empts AUTO (a joystick/D-pad touch switches to MANUAL).
  - Add NEUTRAL/HOME (park) as a mode or button.
  - Time-stamp every target and invalidate stale ones (ArduPilot's documented weakness).
  - Hard soft-limits that match the mechanics.

**SatNOGS rotator firmware (satellite antenna az/el).**
- Two firmware builds exist (DC motor and stepper). The stepper build uses AccelStepper, easycomm and endstop libraries. Automatic homing was considered crucial for unattended operation, with a fixed homing deceleration delay (`HOME_DELAY` 12000 ms). An AS5601 encoder is optional. UART or RS485 links use the same firmware. — [SatNOGS Rotator Controller wiki](https://wiki.satnogs.org/SatNOGS_Rotator_Controller), [stepper firmware docs](https://satnogs-rotator-firmware-knegge-aa961ddb684214370854d6e653cfe93.gitlab.io/stepper__motor__controller_8ino.html), [SatNOGS axis homing tests](https://satnogs.org/2014/09/axis-homing-tests/), [Arduino/CNC shield variant](https://wiki.satnogs.org/SatNOGS_Arduino_Uno/CNC_Shield_Based_Rotator_Controller)
- A 2026 v3 firmware thread reports a "meridian flip" fix (handling wrap-around of the azimuth axis). — [Libre Space community](https://community.libre.space/t/satnogs-rotator-v-3-firmware-meridian-flip-fixed-2026/14440)
- Related open trackers: Orbitrakr (ESP32 + two steppers for az/el), Traxat (open-hardware tabletop satellite tracker), Lukas0025/SatteliteRotator (Hamlib/Gpredict). — [Orbitrakr](https://mdkendall.github.io/Orbitrakr), [Traxat](https://github.com/quubspace/traxat), [SatteliteRotator](https://www.github.com/Lukas0025/SatteliteRotator)
- **Borrow:**
  - Homing at boot (tilt endstop at 0°, pan index/magnet + optional AS5601 magnetic encoder) to fix the open-loop drift problem and give the compass a true reference.
  - AccelStepper-style acceleration ramps on the ESP32, to avoid step loss on direction reversals, which bang-bang control causes frequently.
  - Wrap-around handling for the endless pan axis (shortest-path angle math, unwrapped step counter).

### Inferences
- For an endless-pan stepper, the satellite-rotator ideas (homing, encoder option, ramped AccelStepper motion, wrap handling) fix the main open-loop weakness: the compass/heading silently drifts after missed steps.
- Rate-mode gimbal control (ArduPilot RC_RATE, GSoC rate commands) is the same concept as our speed-command scheme. The gimbal community pairs it with earth-frame stabilisation, which we do not need on a fixed base.

### Gaps
- PX4 gimbal/tracking docs, STorM32/SimpleBGC object tracking and OnStep were not researched within the tool budget. Use them only if verified separately.
- Exact field definitions of `CAMERA_TRACKING_IMAGE_STATUS` (e.g., normalised 0..1 coordinates) were not confirmed, because the protocol page defers to `common.xml`.
- Whether PR #30941 was merged is unknown.

## Q5. Jetson / DeepStream-based pan-tilt trackers

### Takeaway
No official NVIDIA DeepStream or jetson-inference pan-tilt/PTZ tracking sample was found. Jetson turret projects glue a detector (jetson-inference detectNet, YOLO/TensorRT) to a separate control loop that talks to an MCU or PWM driver. Our architecture is already the community norm.

### Cited Findings
- No dedicated DeepStream PTZ auto-tracking repo was found. NVIDIA forum threads on PTZ and gimbal integration show users building their own glue. — [NVIDIA forum: PTZ camera integration](https://forums.developer.nvidia.com/t/ptz-camera-integration/173019), [NVIDIA forum: jetson-inference object tracking & following](https://forums.developer.nvidia.com/t/using-jetson-inference-repo-for-object-tracking-and-following/183787), [NVIDIA forum: servos/steppers in jetson-inference](https://forums.developer.nvidia.com/t/using-servos-stepper-motors-in-jetson-inference/183566)
- Jetson Platform Services publishes a DeepStream 7.1 perception service (detection + tracking, YOLOv8s init scripts) in the jetson-platform-services repo. It has no actuator control. — [NVIDIA JPS docs](https://docs.nvidia.com/jetson/jps/deepstream/deepstream.html)
- NVIDIA community projects: CameraBot (auto-cameraman robot that follows the user) and a Jetson Nano detection-and-tracking showcase. — [CameraBot](https://developer.nvidia.com/embedded/community/jetson-projects/camerabot), [Detection & Tracking](https://developer.nvidia.com/embedded/community/jetson-projects/detection_tracking)
- AmirSa7's drone tracker runs its Python PID on a Jetson with the Arduino as a speed controller (see Q1). — [repo](https://github.com/AmirSa7/Drone-Tracking-Gimbal-Control)
- A search snippet describes a Jetson Nano dev log: CenterNet/TensorRT with an Arduino Nano PWM generator, PID with an adaptive dead zone and variable step sizes. The page returned 404 on fetch, so it is unverified. — [dev log (404 at fetch time)](https://dudududukim.github.io/projects/jetson_nano_dev_log)
- Hardware routes on Jetson: a PCA9685 I2C PWM driver (JetsonHacks), the Waveshare Pan-Tilt HAT. SunFounder's AI-lab-kit has a YOLO pan-tilt tutorial. — [JetsonHacks I2C](https://jetsonhacks.com/2019/07/22/jetson-nano-using-i2c/amp/), [SunFounder YOLO pan-tilt](https://docs.sunfounder.com/projects/ai-lab-kit/en/latest/yolo/yolo_pan_tilt.html)

### Inferences
- DeepStream already ships the nvtracker plugin (NvDCF/IOU/DeepSORT configs). Using its persistent object IDs for min-hits / coast logic is likely cheaper than adding a Python tracker. This is an inference from general DeepStream knowledge and was not verified in this session.

### Gaps
- No verified DeepStream + pan-tilt open-source example. Isaac ROS tracking examples were not researched.
- The adaptive-dead-zone Jetson dev log could not be fetched (404).

## Q6. Recurring patterns across projects and common pitfalls (synthesis)

### Takeaway
Six design patterns recur across these projects (A–F below), and the pitfalls the authors report are listed after them. Most items are cheap to add to our existing stack in a hackathon.

### Cited Findings

**A. Architecture patterns**
- Separate camera, detection, control and actuator-I/O into threads or processes. The actuator writer sends the latest command and never blocks the vision loop. — [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking), [NERF_OPENCV_turret](https://github.com/dhairyamishra/NERF_OPENCV_turret), [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/)
- The host computes the command and the MCU executes speed or position with acceleration limits. — [AmirSa7](https://github.com/AmirSa7/Drone-Tracking-Gimbal-Control), [NERF_OPENCV_turret](https://github.com/dhairyamishra/NERF_OPENCV_turret), [SatNOGS (AccelStepper)](https://satnogs-rotator-firmware-knegge-aa961ddb684214370854d6e653cfe93.gitlab.io/stepper__motor__controller_8ino.html)
- Simple ASCII line protocols (`x,y,flag`, `P090T045F0`, `A,dx,dy,flag`), rate-capped at 20–60 Hz. — [SkyLock](https://github.com/abdelrhman695/SkyLock), [NERF_OPENCV_turret](https://github.com/dhairyamishra/NERF_OPENCV_turret), [cire21st](https://github.com/cire21st/uav-vision-tracker), [xbow](https://github.com/KarthikGovindan320/xbow)
- Per-stage timing exposed in the UI/API, and graceful degradation when FPS drops. — [NERF_OPENCV_turret](https://github.com/dhairyamishra/NERF_OPENCV_turret); the cost of lacking it is noted in [cire21st](https://github.com/cire21st/uav-vision-tracker)

**B. Tracking and lock logic**
- Tracker between detector and controller (ByteTrack / OC-SORT / Hungarian+Kalman / nearest-neighbour+TTL). — [SkyLock](https://github.com/abdelrhman695/SkyLock), [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking), [NERF_OPENCV_turret](https://github.com/dhairyamishra/NERF_OPENCV_turret), [xbow](https://github.com/KarthikGovindan320/xbow)
- Lock hysteresis: min-hits 3 to lock, coast up to 90 frames (~3 s) before drop. — [SkyLock](https://github.com/abdelrhman695/SkyLock)
- Explicit state machine (IDLE→SEARCHING→ACQUIRING→TRACKING→LOST→REACQUIRING). — [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Deterministic target selection or threat scoring (largest/closest/most centred, approach speed). — [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking), [xbow](https://github.com/KarthikGovindan320/xbow), [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/)
- A classical tracker (CSRT) as a fallback or for click-to-track on arbitrary objects. KCF fails on fast motion. — [ArduPilot GSoC 2024](https://discuss.ardupilot.org/t/gsoc-2024-wrapping-up-visual-follow-me/123232)

**C. Control loops**
- P / PD / PID per axis on pixel error with a dead zone, the default everywhere. — [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/), [SkyLock](https://github.com/abdelrhman695/SkyLock), [toptechboy](https://toptechboy.com/tag/pan-tilt/?amp)
- Better builds add: pixel→angle conversion (pinhole/FOV), feed-forward from target velocity, explicit delay modelling (0.19 s) with prediction at +100–300 ms, and EMA smoothing of the measurement. — [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking), [SkyLock](https://github.com/abdelrhman695/SkyLock), [AmirSa7](https://github.com/AmirSa7/Drone-Tracking-Gimbal-Control)
- Motion profiles (trapezoidal / exponential) and acceleration limits in firmware. — [NERF_OPENCV_turret](https://github.com/dhairyamishra/NERF_OPENCV_turret), [DigiKey OpenMV tutorial](https://www.digikey.com/en/maker/projects/how-to-build-a-face-tracking-pan-tilt-camera-with-openmv/91ef4610324847d38f33e3e9ded7e747)
- Model the loop (delay + noise) in simulation before tuning. — [AmirSa7 (Simulink)](https://github.com/AmirSa7/Drone-Tracking-Gimbal-Control)

**D. Safety features**
- Start disarmed/idle. Motion and firing are opt-in. — [NERF_OPENCV_turret](https://github.com/dhairyamishra/NERF_OPENCV_turret), [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Firmware link watchdog: stop (or centre and disarm) after 1–2 s without commands. — [SkyLock (1 s)](https://github.com/abdelrhman695/SkyLock), [NERF_OPENCV_turret (2 s)](https://github.com/dhairyamishra/NERF_OPENCV_turret)
- MCU heartbeat with current position and armed state (500 ms). — [NERF_OPENCV_turret](https://github.com/dhairyamishra/NERF_OPENCV_turret)
- Friend/person interlocks (person in view → cease and park; friendly marker → latch until acknowledged). — [xbow](https://github.com/KarthikGovindan320/xbow), [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Soft limits stored in MCU EEPROM, plus step caps per update. — [NERF_OPENCV_turret](https://github.com/dhairyamishra/NERF_OPENCV_turret), [HackerShack](https://github.com/HackerShackOfficial/Tracking-Turret)
- Single authorised command source. — [ArduPilot CAMx_TRK_SYSID/COMPID](https://discuss.ardupilot.org/t/gsoc-2024-wrapping-up-visual-follow-me/123232)
- Boot self-test or sweep. — [SkyLock](https://github.com/abdelrhman695/SkyLock), [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking), [bitsy-ai test pantilt](https://github.com/bitsy-ai/rpi-object-tracking)
- Homing / endstops for unattended open-loop steppers. — [SatNOGS](https://satnogs.org/2014/09/axis-homing-tests/)

**E. UI features**
- MJPEG + HUD overlay, and a WebSocket status channel at ~10 Hz with a latency indicator. — [NERF_OPENCV_turret](https://github.com/dhairyamishra/NERF_OPENCV_turret)
- Hold-to-move D-pad, sensitivity slider, pan/tilt arc widget, radar, activity log. — [NERF_OPENCV_turret](https://github.com/dhairyamishra/NERF_OPENCV_turret)
- Lead-point crosshair, radar with velocity arrows, range readout, threat list. — [xbow](https://github.com/KarthikGovindan320/xbow)
- Auto-recording of track and engagement clips with a pre-event buffer. Structured logs. — [xbow](https://github.com/KarthikGovindan320/xbow)
- Click-to-track (point/rectangle) with streamed tracking status and an explicit stop-tracking command. — [MAVLink camera protocol](https://mavlink.io/en/services/camera.html)
- Manual input pre-empts automation. A neutral/park/home position. — [ArduPilot mount docs](https://ardupilot.org/copter/docs/common-mount-targeting.html)

**F. Pitfalls reported by authors**
- Gains tuned at one FPS oscillate at another. Express gains per second. — [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Blocking serial or trigger calls freeze tracking (v1.0 capped at ~5 FPS, a 5 s trigger blocked the loop). Serial waits without timeouts. — [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Untuned loops produce limit cycles (±20° at 0.9 Hz before tuning). — [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Box-centre arithmetic bugs (`ymin+ymax/2`). — [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Validation leakage inflates detector metrics (0.803 → 0.445). Small drones are frequently missed. — [RAVAN](https://github.com/SGowthamsurya/RAVAN-aerial-tracking)
- Detector false positives make the controller "chase bad data". Single-target assumptions. — [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/)
- Power brown-outs from motors sharing the compute supply. Power servos from an external supply with a shared ground. — [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/), [SkyLock](https://github.com/abdelrhman695/SkyLock)
- Actuator calibration issues: creep at rest, a minimum speed needed to overcome deadband, inverted axes, hard-coded frame size. — [SkyLock](https://github.com/abdelrhman695/SkyLock)
- The serial port is held by another program (e.g., the Arduino serial monitor). — [SkyLock](https://github.com/abdelrhman695/SkyLock)
- PID gains do not transfer across motor types. — [bitsy-ai issue #48](https://github.com/bitsy-ai/rpi-object-tracking/issues/48)
- KCF loses fast targets. YOLO-only tracking cannot follow untrained objects. — [ArduPilot GSoC 2024](https://discuss.ardupilot.org/t/gsoc-2024-wrapping-up-visual-follow-me/123232)
- Stale target data keeps the mount pointing at an old position. An ACK does not mean tracking works. — [ArduPilot mount docs](https://ardupilot.org/copter/docs/common-mount-targeting.html)
- Without per-stage timestamps the real latency cannot be measured. — [cire21st](https://github.com/cire21st/uav-vision-tracker)
- Mount the camera rigidly and keep the barrel out of view. — [Instructables Paintball Sentry](https://www.instructables.com/Autonomous-Paintball-Sentry-Gun)

### Inferences
Concrete borrow list for our stack. Each item maps to the sources above; this is a priority judgement, not a cited fact.
1. **Lock hysteresis plus a state machine.** LOCKED after 3 consecutive hits, coast up to ~1–3 s before LOST, then SEARCHING (SkyLock/RAVAN). Use DeepStream tracker IDs.
2. **Non-blocking serial writer thread.** Latest-command-wins with timeouts, plus an ESP32 watchdog that stops the steppers after ~0.5–1 s without commands (RAVAN/SkyLock/NERF).
3. **ESP32 heartbeat.** Step counters converted to degrees, mode, fault flags. Drive the compass from it, and show "link stale" in the UI (NERF).
4. **Pixel→degrees via HFOV and gains in deg/s.** Speed command = Kp·angle_error + Kff·estimated target angular rate (feed-forward), with the target position predicted forward by the measured end-to-end latency (RAVAN/AmirSa7/xbow).
5. **Acceleration ramps on the ESP32 (AccelStepper-like).** Bang-bang direction flips risk step loss on open-loop steppers (SatNOGS, NERF motion profiles).
6. **Homing.** A tilt endstop at 0° and a pan index (hall/magnet) or AS5601 encoder to re-zero the compass (SatNOGS).
7. **SEARCHING patrol.** Scripted pan sweep plus tilt raster when LOST beyond the timeout (RAVAN 1.0 idle sweep, NERF patrol).
8. **UI extras.** Click-to-track (MAVLink-style point/rect + stop), lead-point crosshair, bbox-width range estimate, per-stage latency panel, hold-to-move D-pad, auto-recorded lock clips, single-controller lock (MAVLink/ArduPilot, xbow, NERF).
9. **CSRT fallback.** Bridge YOLO misses on small or fast drones (ArduPilot GSoC).

### Gaps
- The pitfalls come mostly from READMEs. Issue trackers of the small repos were not mined, and most have no issues.
- No source quantifies step loss on open-loop steppers under bang-bang control. The recommendation for ramps and homing is inferred from SatNOGS practice and general stepper behaviour.
- Projects with high stars (>1k) specifically for drone-tracking turrets were not found. The most-starred relevant repos found were HackerShack Tracking-Turret (221) and bitsy-ai rpi-object-tracking (189).
