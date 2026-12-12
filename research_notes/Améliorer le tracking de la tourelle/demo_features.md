# Demo features, calibration and measurement for a camera-based anti-drone tracking turret

Stack assumed throughout: Jetson Orin Nano, DeepStream/TensorRT YOLO11n at 30 fps, USB webcam (~65 deg HFOV, uncalibrated), optional NvDCF IDs; stdlib Python web server (MJPEG + canvas overlay, SSE at 10 Hz, STOP/MANUAL/AUTO, e-stop, compass, LOCKED/LOST/SEARCHING banner); ESP32 open-loop steppers: pan 1680 steps/rev (relative zero), tilt 0-165 steps = 0-90 deg; absolute GOTO; positions at 10 Hz. Indoor tent demo with people around.

Derived constants used below (arithmetic, not sourced):
- Pan: 1680/360 = 4.667 steps/deg, i.e. 0.214 deg/step. Tilt: 165/90 = 1.833 steps/deg, i.e. 0.545 deg/step (tilt is ~2.5x coarser than pan).
- Focal length from HFOV: fx = (W/2)/tan(HFOV/2). With HFOV 65 deg: fx ~ 502 px at W=640, ~1005 px at W=1280. Angular resolution ~0.10 deg/px at 640 px (0.05 at 1280). One tilt step ~ 5 px at 640x480, one pan step ~ 2 px. A deadband smaller than ~1 step (5 px tilt) will make tilt hunt.

---

## 1. What real counter-UAS operator interfaces show, and hackathon equivalents

### Takeaway
Commercial C-UAS C2 software (Dedrone, DroneShield, Hensoldt Elysion, Anduril Lattice) converges on: a map-based common operating picture with sensor/camera bearings, an alert list with verified/unverified state and friend/foe marking, a risk/threat score driven by zones and flight behaviour, camera "Track" vs "Scan" modes, replay of alerts, exportable logs, a system-health panel, and an effector panel where a single operator confirms engagement. Every one of these has a cheap browser equivalent in our stack.

### Cited Findings
- DedroneTracker.AI 6.0: alerts auto-grouped into "Groups" or manually into "Events"; groupable by risk level or alert type; a "Verified/Unverified alert list in UI"; operators can mark targets "Friend, Foe" and "Verified" — [Dedrone blog, DedroneTracker.AI 6.0](https://dedrone.com/blog/the-release-of-dedronetracker-ai-6-0)
- Dedrone 6.0 computes a risk score "based on flight patterns around points of interest, zones, and alert rules"; the score drives "Risk-based PTZ assignment logic"; PTZ cameras have two behaviours, "Track" and "Scan" — [Dedrone 6.0](https://dedrone.com/blog/the-release-of-dedronetracker-ai-6-0)
- Dedrone 6.0 redesigned alert replay: replay a single alert or all alerts in a group/event — [Dedrone 6.0](https://dedrone.com/blog/the-release-of-dedronetracker-ai-6-0)
- Dedrone map shows Map Overlay, RF Bearing, PTZ Bearing, and target tags with 4 verbosity levels (Off / flight details / + sensor count / + sensor list) — [Dedrone 6.0](https://dedrone.com/blog/the-release-of-dedronetracker-ai-6-0)
- Dedrone "Defeat Manager" lets operators engage an integrated jammer directly from the UI — [Dedrone 6.0](https://dedrone.com/blog/the-release-of-dedronetracker-ai-6-0)
- Dedrone 3.5 "Tactical overlay" shows the distance between a detected drone and a pre-defined point of interest (set in a Map editor) — [Dedrone 3.5 blog](https://dedrone.com/blog/introducing-the-tactical-overlay-dedronetracker-3-5)
- Dedrone 5.1 allowed custom map overlays (tactical maps, building plans) for online/offline maps — [Dedrone 5.1 blog](https://dedrone.com/blog/the-release-of-dedronetracker-5-1)
- DroneShield DroneSentry-C2 v10.0 added "ThreatAI", a threat rating from all sensor data plus user input; stripped-back menus for faster navigation; desktop and tablet; browser or standalone app — [Soldier Systems, DroneSentry-C2 v10.0](https://soldiersystems.net/2024/05/13/2q24-dronesentry-c2-next-gen-v10-0-release/); [Unmanned Airspace](https://unmannedairspace.info/?p=27823)
- DroneShield: detection statistics and logs shown as summaries and exportable (vendor, location, duration, MAC) — [DroneShield software page](https://www.droneshield.com/products-software)
- DroneShield added threat ranking in a Q2 software update — [SecurityBrief UK](https://securitybrief.co.uk/story/droneshield-adds-threat-ranking-in-q2-software-update)
- Hensoldt Elysion Mission Core: map-based operating picture for real-time target and device visualisation, integrated video stream, command panel, system health dashboard; PC and tablet versions; sensor and effector control — [Hensoldt Elysion Mission Core](https://hensoldt.net/products/elysion-mission-core-best-in-class-counter-uas-software)
- Elysion offers "suitable options for action" as decision support (suggesting countermeasures) and the shelterised variant needs only one operator for the whole defence process — [Hensoldt Elysion Mission Core](https://hensoldt.net/products/elysion-mission-core-best-in-class-counter-uas-software); [Hensoldt shelterised](https://www.hensoldt.net/products/elysion-c-uxs-shelterised-asset-protection)
- Anduril Lattice: automatically detects, identifies and defeats sUAS; operators can task sensors/response assets from one interface; one operator manages multiple threats — [Military Embedded Systems](https://militaryembedded.com/news/counter-uas-system-announced-by-anduril-industries/); [DefenseScoop](https://defensescoop.com/2025/11/11/army-ibcs-maneuver-anduril-lattice-counter-uas/)
- Anduril (2019): a human operator could verify targets and launch interceptors (human verification before engagement) — [PR Newswire](https://prnewswire.com/news-releases/anduril-industries-announces-release-of-counter-drone-system-300930475.html)
- Industry framing: the human in the loop is becoming the most constrained resource in C-UAS; systems evolve to reduce operator burden — [Shephard](https://shephardmedia.com/news/landwarfareintl/in-convo-creating-a-decision-advantage-how-c-uas-is-evolving-to-reduce-the-operator-burden/)
- Robin Radar IRIS: 3D radar that detects, tracks and classifies drones; micro-Doppler confirms rotor blades; AI/DNN classification — [Robin Radar](https://www.robinradar.com/drone-detection-radar); [EDR Magazine](https://www.edrmagazine.eu/dsei-2025-robin-radar-systems-deploys-the-lrm-module-for-iris-radar)

### Inferences (hackathon translation, our stack)
- Track table (right panel, from SSE): ID (NvDCF), class, confidence, bearing az/el in deg (turret pos + pixel offset), estimated range (section 4), TTC, age, state (NEW/TRACKED/COASTING/LOST), threat colour. ~1-2 h.
- Threat score (Dedrone/ThreatAI analogue): simple additive rule, e.g. score = w1*conf + w2*(1/range) + w3*approaching(TTC<5 s) + w4*in_protected_zone; map to GREEN/AMBER/RED badge and banner colour. ~1 h.
- Friend/Foe marking: click a track in the table → mark FRIEND (excluded from auto-engage, blue box) or FOE (priority). Mirrors Dedrone verify/friend/foe. ~1 h.
- "Track vs Scan" camera behaviour maps directly onto existing AUTO mode: LOCKED = Track, SEARCHING = Scan (section 2).
- PPI/"radar" view: extend the top-down compass into a polar plot: turret at centre, range rings (1/2/4 m), each track a dot at (bearing, est. range) with a short trail; draw the camera FOV wedge and red no-go sectors. ~2 h.
- Tactical overlay: define a "protected asset" bearing/distance and show distance drone→asset. Optional, ~0.5 h after PPI.
- Alerts: banner + audible beep (WebAudio) on NEW track, ENTER ZONE, LOCK, LOST; append to an event log panel with timestamps. ~1 h.
- Engagement workflow (human-in-the-loop, simulated): DETECT → TRACK → IDENTIFY (FOE) → operator presses "AUTHORIZE" → "ENGAGE (SIM)" only fires while locked and not in no-engage sector → result HIT/MISS logged. Strong storytelling, ~2 h.
- System health panel (Elysion analogue): fps, inference ms, end-to-end latency, ESP32 link age, motor state, CPU/GPU temp (tegrastats). ~1 h.
- Replay: log every SSE state as JSONL; a replay page reads the file and re-plays the canvas/PPI/track table at 1x/4x. ~2-3 h (flag: medium).

### Gaps
- No public screenshots/manuals were found detailing Robin Radar or Fortem operator screens; Fortem not researched (time budget). No source gives exact Lattice UI layouts or default human-in/on-the-loop mode.

---

## 2. Search / patrol scanning for re-acquisition

### Takeaway
Commercial PTZ auto-trackers use a "lost timeout" (typically 6-10 s) during which they stay on / scan the lost region, then return to a home preset. Detection quality drops while the camera is moving, so a step-and-stare pattern beats continuous sweeping.

### Cited Findings
- Frigate autotracking: after tracking is lost, it scans the lost object's region for `timeout` seconds (default 10); if an object of the same type appears it tracks it; then returns to `return_preset` — [Frigate docs](https://docs.frigate.video/configuration/autotracking)
- Frigate: detection pauses briefly during camera moves because the whole frame changes, resuming once stabilised; motion blur breaks the motion estimator (raise shutter speed) — [Frigate docs](https://docs.frigate.video/configuration/autotracking)
- Frigate `required_zones`: object must enter a zone before autotracking starts; tracking continues after it leaves — [Frigate docs](https://docs.frigate.video/configuration/autotracking)
- PTZOptics: target-loss = target timeout + target-loss preset; alternatives are stay at last-seen location or return to acquisition location — [PTZOptics target loss](https://docs.ptzoptics.com/articles/cameras/move-se/target-loss)
- PTZOptics: a timeout of ~6 s prevents the camera snapping away during brief occlusions — [PTZOptics Horizon automation](https://docs.ptzoptics.com/apps/horizon/automation)
- Milesight: running a preset patrol alongside auto-tracking can leave the camera in the wrong place when tracking stops — [Milesight support](https://support.milesight.com/support/solutions/articles/69000860475--ipc-event-ptz-auto-tracking)

### Inferences (recommended state machine for our stack)
- LOCKED → (no detection) → COAST 0-0.7 s: keep driving toward Kalman-predicted position (velocity extrapolation), banner "LOST (coasting)".
- HOLD 0.7-2 s: stop at last-known position (LKP); a drone briefly occluded or missed by YOLO usually reappears here.
- LOCAL SEARCH 2-8 s: step-stare around LKP biased in the direction of last velocity: offsets of ±0.5 FOV then ±1 FOV in pan (≈ ±30 deg, ±60 deg), tilt ±10 deg; each step GOTO then dwell ≥ 0.3-0.4 s (≥ 10 frames at 30 fps) before moving on, because detection is unreliable during motion (Frigate).
- PATROL after ~8-10 s (matches 6-10 s PTZ defaults): sector sweep inside the allowed geofence only, step = FOV minus ~20% overlap (≈ 50 deg pan steps for 65 deg HFOV), dwell 0.5 s; return to "home" bearing if operator prefers.
- Re-acquire rule: any drone detection with conf > threshold in SEARCHING immediately switches to LOCKED; optionally prefer the detection closest to the predicted position.
- Spiral search is not worth it with a 65 deg FOV: 3-4 stares cover the whole sector. Implementation: Python generator yielding (pan_deg, tilt_deg, dwell_s) waypoints sent as ESP32 absolute GOTO. ~2 h.

### Gaps
- No source found with quantitative re-acquisition benchmarks for small drones; dwell times above are reasoned from 30 fps and Frigate's "pause during move" note, not measured.

---

## 3. Click-to-lock, click-to-point, and multi-target prioritisation

### Takeaway
Pixel → angle is a one-line pinhole formula once fx/fy/cx/cy are known; the browser canvas just sends (u,v) normalised. Prioritisation should be a deterministic rule set with operator override (click-to-lock wins, then FOE, then threat score).

### Cited Findings
- OpenCV camera model: camera matrix contains fx, fy (focal lengths in pixels) and cx, cy (principal point); calibrateCamera returns camera matrix and distortion coefficients — [OpenCV Python calibration tutorial](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html)
- Dedrone uses a risk score to prioritise targets and assign PTZ cameras ("Risk-based PTZ assignment logic") — [Dedrone 6.0](https://dedrone.com/blog/the-release-of-dedronetracker-ai-6-0)
- Hobby turrets typically convert target pixel position into error signals processed by PID controllers per axis — [Automated Tracking Turret (D. Hammond)](https://dylanhammond-11.github.io/projects/auto-nerf-turret/index/); [Cornell ECE5725 AutoTurret](https://courses.ece.cornell.edu/ece5990/ECE5725_Spring2018_Projects/fy57_xz522_AutoTurret/index.html)

### Inferences
- Click-to-point: canvas click (u,v) in image px → d_pan = atan((u−cx)/fx), d_tilt = −atan((v−cy)/fy) (deg) → target_pan_steps = current_pan + d_pan·4.667, target_tilt_steps = clamp(current_tilt + d_tilt·1.833, 0, 165) → ESP32 GOTO. Must use the turret position *at the frame's capture time* (interpolate the 10 Hz position reports by timestamp), otherwise latency causes overshoot. Without calibration, linear approx d_pan ≈ (u−cx)·HFOV/W is within ~3-5% for a 65 deg lens near centre (tan nonlinearity grows at edges). ~1 h.
- Click-to-lock: on click, pick the detection whose bbox contains (u,v) (else nearest centre within 50 px) and store its tracker ID as `locked_id`; AUTO then only follows that ID; if ID lost > coast time, fall back to "nearest to last position" re-association. Show "LOCKED #ID (operator)" in banner. ~1-1.5 h. Without NvDCF IDs, use IoU/centroid association between frames (simple SORT-like nearest neighbour).
- Default priority when no operator lock (apply in order): (1) operator-locked ID, (2) FOE-marked, (3) highest threat score, ties broken by (4) approaching (box growth rate > 0 / TTC smallest), (5) largest box (closest), (6) closest to image centre (minimises slew, reduces target switching), (7) highest confidence. Add hysteresis: only switch target if the new one's score exceeds current by >20% for >0.5 s — prevents flapping between drone and false positives (people!).
- Class filter: never auto-lock "person" class in a crowd demo; if the model is single-class "drone", add min-confidence and min-track-age (e.g., 5 frames) before LOCK.

### Gaps
- No primary source found for a canonical C-UAS multi-target prioritisation rule; the order above is an engineering proposal.

---

## 4. Range estimation from box size, approach speed / time-to-contact, accuracy

### Takeaway
Pinhole model: Z = fx·W_real / w_px. With a known drone span and calibrated fx it gives usable indoor range (roughly ±10-20%), but is dominated by bbox jitter and drone yaw/aspect. Time-to-contact needs no known size: TTC = w / (dw/dt), the classical "tau" — great for an "APPROACHING – TTC 3.2 s" display.

### Cited Findings
- Time-to-contact tau = Z/Ż; under a pinhole model it equals the ratio of an object's image size to its time derivative; scale ratio between adjacent frames gives simple effective TTC baselines — [TSTTC paper, arXiv 2309.01539](https://ar5iv.arxiv.org/html/2309.01539)
- Box-scale TTC is sensitive to bbox accuracy (coarse detector downsampling makes boxes insufficiently accurate) and breaks for off-axis motion (object not moving directly toward the camera) — [TSTTC paper](https://ar5iv.arxiv.org/html/2309.01539); [Badki et al., arXiv 2101.04777](https://arxiv.org/pdf/2101.04777.pdf)
- TTC can be posed as a binary "temporal geofence": flag objects expected to make contact within a threshold time — [Badki et al., Binary TTC](https://arxiv.org/pdf/2101.04777.pdf)
- Scale-change TTC from contours is error-prone when segmentation is wrong — [USPTO 9734586](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9734586)
- fx is a camera-matrix parameter recovered by calibration — [OpenCV calibration tutorial](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html)

### Inferences (worked numbers, our stack)
- fx (uncalibrated, 65 deg, W=640) ≈ 502 px. A drone with 0.30 m span (measure yours, props included): w=50 px → Z ≈ 3.0 m; w=100 px → 1.5 m; w=25 px → 6 m.
- Error budget: dZ/Z = dw/w + dW/W + dfx/fx. YOLO box jitter of ±2-3 px on a 50 px box → ±5%; drone yaw changes apparent width (a quad is ~square from above but its side profile height is ~1/4 of span) → use max(w,h) not w, ±10-20%; HFOV uncertainty (65 deg "estimated") → fx error ±5-10% until calibrated. Overall ±15-25% realistic; display "~3.0 m" with one decimal, never cm.
- Smooth w with an EMA or a Kalman on log(w); range then = fx·W/w_smooth.
- Approach speed: Ż = −dZ/dt from a linear fit of Z over the last 0.5-1 s (15-30 frames). TTC = w/(dw/dt) via linear regression of w over 0.5 s; show only if dw/dt > 0 significantly (e.g., > 3x noise), else "—". Gate with a TTC threshold (e.g., <3 s → RED "INBOUND") — a temporal geofence per Badki et al.
- Validation procedure: place the drone at taped marks 1, 2, 3, 4 m on the tent floor, record median w at each, fit W_eff = Z·w/fx; reports range error per mark on a slide. ~1 h including UI. Also 3D position: with bearing (az, el) + range you get (x,y,z) for the PPI plot.

### Gaps
- No source quantifying YOLO bbox jitter for small drones specifically; values above are estimates to be measured on our own logs.

---

## 5. Trajectory trail, prediction and uncertainty ellipse

### Takeaway
A constant-velocity Kalman filter on (u,v) or better on (az, el) gives smoothed trails, a 0.5-1 s predicted path, lead compensation for latency, and a 95% ellipse drawn from the 2x2 position covariance with chi-square 5.991.

### Cited Findings
- Error ellipse: eigenvalues of the 2x2 position covariance give axis variances, eigenvectors the orientation; for 95% in 2D, semi-axes = sqrt(5.991·λi) (chi-square, 2 dof) — [PolyU AAE Kalman virtual lab](https://www.polyu.edu.hk/aae/AAEVirtualLab/modules/kalman-fusion/outage.html); [How to draw a covariance error ellipse (Utah CS4640)](https://users.cs.utah.edu/~tch/CS4640/resources/How%20to%20draw%20a%20covariance%20error%20ellipse.pdf)
- A "2-sigma" ellipse in 2D is ~86.5%, not 95%; use the chi-square value — [thekalmanfilter.com covariance explained](https://thekalmanfilter.com/covariance-matrix-explained/)
- Example implementation pattern (eigendecomposition sorted, scaled axes, rotation) — [pytcl filter uncertainty visualization](https://pytcl.readthedocs.io/en/stable/examples/filtering/filter_uncertainty_visualization.html)
- Frigate notes the PTZ tracker must estimate camera motion so tracked objects persist during camera moves — [Frigate docs](https://docs.frigate.video/configuration/autotracking)

### Inferences
- Filter in turret-absolute angles: az = pan_deg(at frame time) + atan((u−cx)/fx), el likewise. This decouples target motion from turret motion (pixel-space Kalman gets corrupted every time the turret moves — same issue Frigate solves with a motion estimator).
- State [az, el, vaz, vel], dt = 1/30, Q tuned for drone accel (~1-3 m/s² → in deg at 3 m), R ≈ (0.1-0.2 deg)². numpy only, ~40 lines; 1.5-2 h incl. UI.
- Canvas: trail = last 60 filtered positions (2 s) projected back to pixels with current turret pose, fading alpha; prediction = dotted line for t+0.25..1.0 s; ellipse from P[0:2,0:2] at the predicted point (grows when coasting → visually explains LOST/COASTING). Send to browser via existing SSE (10 Hz is enough; interpolate client-side).
- Use the prediction for latency lead: aim at x(t + L) where L is the measured end-to-end latency (section 8). This is the most visible tracking improvement for a moving drone.

### Gaps
- No drone-specific Q/R values found; must be tuned from logs.

---

## 6. Recording, event log, dataset capture

### Takeaway
Log everything as JSONL (cheap, replayable), save snapshots on events, and add a "capture dataset" button writing auto-labelled frames in YOLO txt format — turns the demo into a data flywheel story.

### Cited Findings
- YOLO label format: one .txt per image (none needed if no objects); each row `class x_center y_center width height`, normalised 0-1 (divide by image width/height); class IDs start at 0 — [Ultralytics dataset docs](https://docs.ultralytics.com/datasets/detect/)
- Dataset YAML: `path`, `train`, `val` (relative to path; dir, file, list or txt of paths), optional `test`, `names` map — [Ultralytics dataset docs](https://docs.ultralytics.com/datasets/detect/)
- DroneShield exports detection logs (vendor, location, duration); Dedrone offers alert replay and scheduled reports — [DroneShield software](https://www.droneshield.com/products-software); [Dedrone 6.0](https://dedrone.com/blog/the-release-of-dedronetracker-ai-6-0); [Dedrone 4.2](https://blog.dedrone.com/en/dronetracker-4-2-now-available)

### Inferences
- Event log: `events.jsonl` lines {t, type: NEW/LOCK/LOST/ZONE/ENGAGE_SIM/ESTOP, id, az, el, range, conf}; tail shown in UI; downloadable via `/log`. ~0.5-1 h.
- Telemetry log: per-frame {t_capture, t_infer_done, u, v, w, h, conf, id, pan_steps, tilt_steps, ex, ey} as JSONL/CSV → feeds RMS plots and replay. ~0.5 h.
- Snapshots: on LOCK and ENGAGE_SIM save annotated JPEG (the MJPEG frame already encoded with overlay or re-draw with cv2) to `captures/`; show thumbnails strip in UI. ~1 h.
- Clips: ring buffer of last 5 s of JPEG frames in RAM (150 frames ≈ 5-10 MB at 640x480) and dump as MJPEG/AVI via cv2.VideoWriter on event. ~1.5 h. On DeepStream, simpler to tap frames already sent to MJPEG.
- Dataset capture button: saves raw (un-annotated!) frame + `.txt` with current detections converted to normalised xywh; also save frames with zero detections when the operator clicks "negative sample" (people, lights → reduces false positives). Throttle to 2 fps to avoid near-duplicates. ~1 h. Human review later in CVAT/Label Studio.

### Gaps
- None critical.

---

## 7. Safety: e-stop, geofence, watchdogs, effector simulation, lasers

### Takeaway
Implement layered safety visible in the UI: hardware/firmware e-stop, firmware-enforced pan/tilt soft limits (no-go sectors toward the audience), heartbeat watchdog on the ESP32, and a simulated effector (LED/buzzer/on-screen) gated by zones and operator authorisation. Do not use a laser in a tent with people; if one is used anyway it must be ≤ Class 2 (≤1 mW visible) and never enter the audience sector.

### Cited Findings
- Class 2: visible only (400-700 nm), CW ≤ 1 mW, protection relies on the ~0.25 s blink reflex; deliberately staring can still cause injury — [OSU laser classification](https://hedp.osu.edu/classes/laser-training/classification)
- Class 2M unsafe when viewed through optical instruments; Class 3R (≤5 mW visible) can exceed the MPE — [OSU laser classification](https://hedp.osu.edu/classes/laser-training/classification); [LBNL laser classification](https://ehs.lbl.gov/resource/documents/radiation-protection/laser-safety/laser-classification-explan)
- IEC 60825-1 scheme has 8 classes (1, 1M, 2, 2M, 3R, 3B, 4...); UK guidance: consumer pointers should be no higher than Class 2 — [UK gov laser radiation safety advice](https://www.gov.uk/government/publications/laser-radiation-safety-advice/laser-radiation-safety-advice)
- US Class IIIa ≈ IEC 3R; FDA cites IEC 60825-1 — [FDA laser pointer info](https://www.fda.gov/radiation-emitting-products/laser-products-and-instruments/important-information-laser-pointer-manufacturers)
- Green pointers are commonly 3R and a defective IR filter can emit hazardous invisible IR — [UVic laser pointer guidelines](https://www.uvic.ca/ohse/assets/docs/radiation/uvic-laser-pointer-guidelines.pdf)
- Real C-UAS keeps a human verifying targets before launch/engagement and an effector panel in the UI — [PR Newswire / Anduril](https://prnewswire.com/news-releases/anduril-industries-announces-release-of-counter-drone-system-300930475.html); [Dedrone 6.0 Defeat Manager](https://dedrone.com/blog/the-release-of-dedronetracker-ai-6-0)

### Inferences
- Geofence (most important for a crowd): define allowed pan window [pmin, pmax] steps relative to "zero here" and tilt min (e.g., tilt ≥ 10 deg so it never points level at faces). Enforce in ESP32 firmware (clamp every GOTO/step target) AND in Python; draw allowed sector green and forbidden red on the compass/PPI; banner "GEOFENCE LIMIT" when clamped. Because zero is relative to power-on, require an explicit "zero here" before AUTO is enabled (interlock). ~1.5 h.
- No-engage zone vs no-go zone: no-go = turret physically can't point there; no-engage = can track but effector sim disabled (e.g., when drone is above the audience).
- Watchdog: ESP32 stops motors (and disables drivers / EN pin) if no heartbeat/command from Jetson for 300-500 ms; Jetson drops to STOP if ESP32 position reports age > 0.5 s or fps < 5; browser shows "LINK LOST". Also a dead-man on MANUAL (keys/joystick must be held). ~1 h.
- E-stop: UI button already exists; add keyboard SPACE binding and a physical button wired to ESP32 GPIO interrupt that latches STOP until UI reset. ~0.5-1 h.
- Rate limits: cap max slew speed/accel in firmware (people put hands near the turret).
- Effector simulation (safe): bright LED ring/strobe on the turret + piezo buzzer, triggered only when LOCKED + FOE + AUTHORIZED + not in no-engage zone + aim error < reticle radius for N frames; on-screen "ENGAGE (SIM)" + HIT/MISS scoring based on aim error. Alternative: "virtual laser" drawn on the video only. Avoid any laser; if organisers insist, ≤ Class 2 (≤1 mW red), pointed only within the geofence, ideally at a target board not the drone — inference from the class rules above.

### Gaps
- Did not retrieve the IEC 60825-1 text itself (paywalled); class limits quoted from university/government summaries.

---

## 8. Calibration and measurement procedures

### Takeaway
Three calibrations give most of the gain in 2-3 hours: (1) intrinsics via OpenCV chessboard (or the turret-rotation method), (2) steps-per-degree/steps-per-rev verification using image phase correlation, (3) end-to-end latency via an LED loop test. Then measure tracking error RMS and lock time and display them live.

### Cited Findings
- OpenCV calibration: at least 10 test patterns; findChessboardCorners → cornerSubPix → calibrateCamera returns camera matrix, distortion coefficients, rvecs/tvecs — [OpenCV 5.x Python calibration tutorial](https://docs.opencv.org/5.x/dc/dbb/tutorial_py_calibration.html); [OpenCV 4.x tutorial](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html)
- Reprojection error computed with projectPoints vs detected corners, averaged; gives "a good estimation of just how exact the found parameters are" — [OpenCV 3.2 Python calibration](https://docs.opencv.org/3.2.0/dc/dbb/tutorial_py_calibration.html)
- Rule of thumb: mean reprojection error ~0.1-0.2 px for a good calibration — [UiO TEK5030 lecture](https://uio.no/studier/emner/matnat/its/TEK5030/v23/lectures/camera-calibration/camera_calibration.pdf)
- OpenCV interactive calibration tool supports chessboard, circles, ChArUco, collecting views incrementally — [OpenCV interactive calibration](https://docs.opencv.org/3.4.20/d7/d21/tutorial_interactive_calibration.html)
- Frigate's PTZ `calibrate_on_startup` moves the PTZ in small and large increments and times each movement to learn motor speed, storing `movement_weights` used to predict how far to move to keep a target centred (~2 min) — [Frigate docs](https://docs.frigate.video/configuration/autotracking)
- Latency: LED triggered by the computer, camera detects the pulse, compare frame timestamps vs trigger times; elements outside the measured path add inaccuracy — [Springer, J. Fusion Energy 2024](https://link.springer.com/content/pdf/10.1007/s10894-024-00411-0.pdf)
- NVIDIA Holoscan latency tool: LED + photodetector, latency = PD_T − LED_T; shutter type matters — [NVIDIA Holoscan E2E latency tool](https://docs.nvidia.com/holoscan/sensor-bridge-e2e-latency-tool/latest/getting_started.html)
- Glass-to-glass optical LED/phototransistor methods reach millisecond precision — [arXiv 1510.01134](https://ar5iv.labs.arxiv.org/html/1510.01134)
- Photographing a stopwatch on a screen is imprecise due to screen refresh rate — [vay.io](https://vay.io/?p=1384)
- Motor-only: a fast tracking motor started ~100 µs after command, ~1.5 ms to settle a 1 deg step (shows motor latency is usually negligible vs camera/inference) — [Millisecond insect tracking, arXiv 2002.12100](https://arxiv.org/pdf/2002.12100)

### Inferences (procedures for our stack)
1. Intrinsics, OpenCV (≈1 h): print a 9x6 chessboard (or ChArUco) on A4, glue to cardboard, measure square size; capture 15-25 views at the demo resolution covering corners/tilts (add a "calib capture" button to the web UI); run calibrateCamera; accept if RMS < ~0.5 px (webcam) — store fx, fy, cx, cy, dist in `camera.json`. Report HFOV = 2·atan(W/(2fx)) on a slide ("we measured 63.8 deg, not the 65 deg we guessed"). Autofocus/auto-zoom webcams: lock focus (v4l2-ctl `focus_auto=0`) or the calibration is invalid.
2. Turret-rotation FOV method (≈0.5-1 h, also validates the motor): point at a textured static scene; grab frame A; command pan +N steps (e.g., 47 steps ≈ 10 deg); wait to settle; grab frame B; measure shift Δu with cv2.phaseCorrelate (or an ArUco marker centre). deg/px = (N/4.667)/Δu; fx ≈ Δu/tan(N/4.667 deg) if the feature starts at centre. Repeat for tilt. Repeat ±N several times; disagreement between "+N" and "−N" reveals backlash / missed steps.
3. Steps/rev and missed-step check (≈0.5 h): note a feature at image centre, command +1680 steps (one turn) at demo speed, then measure residual shift with phaseCorrelate: residual/(px per step ≈ 2 px) = missed steps. Also run 20 back-and-forth tracking moves and return to 0 → drift test. Tilt: command 0 → 165 and check with a phone inclinometer (90 deg).
4. Homing: without an endstop, "zero here" is relative; options (a) hall sensor + magnet on pan (≈1-2 h incl. firmware), (b) visual homing: an ArUco marker on the tent pole at a known bearing; "HOME" routine pans until marker centred and sets zero (≈1.5 h), (c) at minimum, mechanical alignment mark + "zero here" at startup as an interlock before AUTO.
5. Latency, loop test (≈1 h, no extra hardware beyond an LED): Jetson sends "LED ON" over serial at t0 (monotonic clock); ESP32 lights an LED placed in the camera view; vision loop detects brightness jump in an ROI at t1 (use frame capture timestamp and processing-done timestamp separately). t1 − t0 ≈ serial + capture + pipeline latency (serial ≈ 1 ms, so ≈ glass-to-algorithm). Repeat 50x, report median and p95. Turn the LED on at random phases relative to frame clock to average out the 33 ms frame quantisation.
6. Latency, full loop including motors (≈0.5 h): Jetson commands a pan step at t0 and measures when phaseCorrelate first sees image motion (t2). t2 − t0 = command + motor + glass-to-algorithm. Alternative: phone slow-motion (240 fps = 4.2 ms resolution) filming both a moving target (e.g., a dot on a monitor toggled by the Jetson, or the drone) and the turret: count frames between target motion onset and turret motion onset.
7. Tracking error: per frame ex = u − cx, ey = v − cy (px) → convert to deg with fx/fy; while LOCKED compute rolling RMS over 3 s and overall; also % frames within a "hit circle" (e.g., < 1 deg). Plot live sparkline (canvas, last 10 s) and a post-run matplotlib plot (error vs time, with LOCK/LOST events). ≈1-1.5 h.
8. Lock time: t(first detection of a track) → t(|e| < 1 deg sustained for 10 frames). Show per-engagement in event log; report median over 10 trials. ≈0.5 h once error logging exists.
9. Per-stage timing overlay (free with DeepStream metadata): capture→inference→tracker→command→ESP32 ack; show "E2E 95 ms | infer 12 ms | 30.0 fps" in the HUD (latency numbers here are examples to be measured, not sourced).

### Gaps
- No source found describing exactly the "LED-on-serial-command" latency method for a camera→ESP32 loop; it is an adaptation of the LED-trigger/photodiode methods cited. Typical USB webcam capture latency was not found in a reliable source — must be measured.

---

## 9. Demo storytelling and what defense-hackathon judges value

### Takeaway
Evidence on explicit judging criteria is thin. What is visible: counter-drone detection/tracking projects win (EDTH Paris 1st place was UAV/Shahed detection & tracking in difficult lighting), events are framed around real end-user problems with military mentors, and industry stresses reducing operator burden with human verification. The strongest demo story is "measured, safe, human-in-the-loop kill-chain on a $500 stack", with live numbers on screen.

### Cited Findings
- EDTH Paris (Dec 2024): 1st place = automated system for detecting and tracking UAVs and Shahed drones in difficult lighting; 170+ participants, 34 projects; challenges were "real-world problems gathered from our partners"; mentors incl. Brave1, Helsing — [DroneXL](https://dronexl.co/2024/12/03/europes-largest-defense-tech-hackathon-drone-detection)
- EDTH Kyiv (Nov 2025): Ukrainian armed forces representatives selected winners; focus on counter-drone; a winner was an anti-drone radar "that costs less than a laptop" — [Euromaidan Press](https://euromaidanpress.com/?p=374873)
- EUDIS Hackathon 2025 spring: Harlequin Defence building an autonomous modular counter-FPV system that detects, tracks and shoots down FPV drones — [EU DEFIS](https://defence-industry-space.ec.europa.eu/bringing-bold-ideas-frontline-eudis-hackathon-spring-edition-winners-announced-2025-07-15_en)
- Industry: "the human in the loop is becoming the most constrained resource" — reduce operator burden — [Shephard](https://shephardmedia.com/news/landwarfareintl/in-convo-creating-a-decision-advantage-how-c-uas-is-evolving-to-reduce-the-operator-burden/)

### Inferences
- Metrics to show on screen (HUD strip + a final "scorecard" slide): FPS; inference ms; measured end-to-end latency (median/p95); lock time (median); tracking error RMS (deg) and % on-target; max angular rate tracked (deg/s); range estimate error at 1/2/3 m; false-lock count during the demo (people walking by); cost of BOM ("costs less than a laptop" resonated in Kyiv).
- Narrative: 1) threat appears → NEW alert + beep, 2) auto LOCK, trail and predicted path, range/TTC, threat goes AMBER→RED as it approaches, 3) operator marks FOE and presses AUTHORIZE, simulated engage (LED/buzzer) with HIT logged, 4) drone hides behind tent pole → LOST → coasting ellipse grows → local search → re-acquired, 5) demonstrate safety: drone flies over the audience sector → turret stops at geofence and says "NO-ENGAGE ZONE", e-stop press, 6) show scorecard and replay of the run, and the auto-labelled dataset captured during the demo ("every engagement makes the model better").
- Cost-cutting framing: commercial systems are radar + RF + EO; we show the EO/IR leg with calibrated metrics; future = cueing from cheap acoustic/RF sensors.

### Gaps
- No published EDTH judging rubric found; did not fetch tech.eu EDTH history piece ([tech.eu](https://tech.eu/2026/06/29/the-hackathon-that-become-europe-s-defence-startup-ecosystem/)) — could contain criteria.

---

## 10. Prioritised feature list for the hackathon demo (effort + implementation in our stack)

### Takeaway
Do safety + calibration + measurement first (they make everything else credible and are cheap), then visible tracking upgrades (Kalman lead, trails, search), then C-UAS "look" (track table, threat, PPI, engagement workflow). Total for tiers P0+P1 ≈ 16-20 h.

### Cited Findings
- Feature list derives from sections 1-9; see sources cited there (e.g., [Dedrone 6.0](https://dedrone.com/blog/the-release-of-dedronetracker-ai-6-0), [Frigate](https://docs.frigate.video/configuration/autotracking), [OpenCV](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html), [Ultralytics](https://docs.ultralytics.com/datasets/detect/), [OSU laser classes](https://hedp.osu.edu/classes/laser-training/classification)).

### Inferences (effort estimates are engineering judgement, not sourced)

| # | Priority | Feature | Effort (h) | Implementation in our stack |
|---|---|---|---|---|
| 1 | P0 | Geofence / soft limits + "zero-here before AUTO" interlock | 1.5 | Clamp targets in ESP32 firmware and Python; red/green sectors on compass; banner on clamp; tilt min ~10 deg |
| 2 | P0 | ESP32 heartbeat watchdog + link-lost UI + physical e-stop | 1.5 | ESP32 stops/disables drivers if no cmd > 0.5 s; GPIO e-stop latch; SPACE = e-stop in browser |
| 3 | P0 | Camera calibration (chessboard) → fx, fy, cx, cy | 1 | "Calib capture" button saves frames; offline calibrateCamera; camera.json loaded by server; lock webcam autofocus |
| 4 | P0 | Turret-rotation check (deg/px, steps/deg, missed steps) | 1 | Script: GOTO ±N steps, cv2.phaseCorrelate, print deg/px and residuals |
| 5 | P0 | Telemetry + event JSONL logging | 1 | Per-frame and per-event lines with capture timestamps; `/log` download |
| 6 | P0 | Latency measurement (LED loop) + HUD (fps, infer ms, E2E ms) | 1.5 | ESP32 LED on serial cmd, ROI brightness detect, median/p95; SSE fields |
| 7 | P0 | Tracking error RMS + lock time + live sparkline | 1.5 | ex/ey in deg from telemetry; rolling 3 s RMS; canvas sparkline; lock-time in event log |
| 8 | P1 | Kalman (az/el) with latency lead, trail, predicted path, 95% ellipse | 2.5 | numpy CV filter on absolute angles; aim at x(t+L); canvas overlay; ellipse sqrt(5.991·λ) |
| 9 | P1 | LOST → coast → hold → local step-stare → patrol state machine | 2 | Python generator of GOTO waypoints, dwell ≥ 0.3 s, timeout 8-10 s, re-acquire on detection |
| 10 | P1 | Click-to-lock (ID) + click-to-point | 1.5 | Canvas click → (u,v) → nearest bbox ID or atan pixel→angle → GOTO with time-aligned turret pose |
| 11 | P1 | Track table + threat score + friend/foe marking | 2 | SSE track list; additive score (conf, range, TTC, zone); click row to mark FRIEND/FOE |
| 12 | P1 | Range from bbox + TTC ("INBOUND 2.8 s") | 1.5 | Z = fx·W/max(w,h), EMA; TTC = w/(dw/dt) regression 0.5 s; validate at taped 1-4 m marks |
| 13 | P1 | Simulated effector + human-in-the-loop AUTHORIZE workflow | 2 | LED ring/buzzer on ESP32 GPIO; gated by LOCKED+FOE+AUTHORIZED+zone+error<threshold; HIT/MISS logged. No laser |
| 14 | P1 | Alerts with sound + event log panel | 1 | WebAudio beep, banner, scrolling log from SSE events |
| 15 | P2 | PPI "radar" view with range rings, FOV wedge, trails, zones | 2 | Extend compass canvas; polar plot of (bearing, range) per track |
| 16 | P2 | Snapshots on LOCK/ENGAGE + thumbnail strip | 1 | Save annotated JPEG; list via `/captures` |
| 17 | P2 | Dataset capture button (YOLO txt auto-labels + negatives) | 1 | Raw frame + normalised `class xc yc w h`; 2 fps throttle; data.yaml |
| 18 | P2 | System health panel (temps, link age, motor state) | 1 | tegrastats parse + ESP32 status in SSE |
| 19 | P2 | Clip recording (5 s pre-event ring buffer) | 1.5 | In-RAM JPEG deque → cv2.VideoWriter on event |
| 20 | P3 (longer) | Replay page from JSONL | 3 | Browser replays logged states on canvas/PPI/table; no video unless clips saved |
| 21 | P3 (longer) | Visual homing (ArUco) or hall-sensor homing | 1.5-3 | Marker-centring routine sets zero; or magnet + hall on ESP32 |
| 22 | P3 (longer, flag) | Fine-tune YOLO on captured tent data | 4-8+ | Ultralytics train on Jetson/laptop, re-export TensorRT; risky during the event |

Notes:
- Tilt resolution (0.545 deg/step ≈ 5 px) bounds achievable tilt error; set tilt deadband ≥ 1 step and consider microstepping if the driver allows (firmware change, not researched here).
- Items 1-7 alone (~9 h) give a "measured and safe" story; items 8-14 (~12.5 h) give the "real C-UAS" look.

### Gaps
- Effort figures are estimates for a developer familiar with the codebase; not validated against any source.
