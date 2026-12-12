# Control law for camera-based pan-tilt turret tracking (visual servoing under ~100–150 ms latency)

Scope: how to turn the per-frame normalized image error (ex, ey) into stepper commands that follow a moving target smoothly, without overshoot or oscillation, given 100–150 ms from light hitting the camera to the motor moving. The last section applies this to our system: Jetson Orin Nano, YOLO11n at 30 fps, UVC MJPEG webcam with HFOV about 65°, Python `web_ui/turret_controller.py`, ESP32 driving open-loop steppers (pan 0.214°/step endless, tilt 0.545°/step over 0–90°).

How to read the labels:
- "Cited Findings" are taken from sources.
- "Inferences" are my own engineering derivations (mostly standard control math) applied to our numbers. Treat them as reasoned starting points, not measured facts.
- Where I could only see a search snippet and not the full text, the finding says so.

---

## 1. Image-based (IBVS) vs position-based (PBVS) servoing: which works better under latency, and what do real gimbal trackers do?

### Takeaway
The classic visual-servo law is a velocity command proportional to image error (IBVS: v = −λ·L⁺·e). It is simple and robust, but its gain is capped by the camera-to-motor delay, and on a moving target it always lags. High-performance trackers keep a proportional image or angle loop and add target-velocity feedforward plus latency-compensated prediction. On our pan-tilt rig the most effective version is a "PBVS-lite" law:
- Convert the image error into an absolute target bearing, using the turret position at frame-capture time.
- Filter and predict that bearing forward in time.
- Close the loop on predicted target bearing minus current turret position (taken from the step counter), plus velocity feedforward.

### Cited Findings
- Chaumette and Hutchinson ("Visual servo control, Part I: Basic approaches", IEEE RAM 13(4):82–90, 2006) define the task as driving e(t) = s(m(t), a) − s\* to zero. The basic law used by most visual servo controllers is the velocity command v_c = −λ·L̂_e⁺·e. — [HAL inria-00350283](https://hal.archives-ouvertes.fr/inria-00350283); [scispace PDF](https://scispace.com/pdf/visual-servo-control-i-basic-approaches-5a9m45mupc.pdf)
- IBVS uses features read directly from the image. PBVS uses 3-D parameters estimated from image measurements. That tutorial assumes a motionless target, so s\* is constant. It therefore does not address moving-target lag. — [HAL inria-00350283](https://hal.archives-ouvertes.fr/inria-00350283)
- Under a proportional law ė = −λe, the error decays exponentially with rate λ. — Hutchinson-group paper, via search snippet: [GanHutCor03](https://faculty.cc.gatech.edu/~seth/ResPages/pdfs/GanHutCor03.pdf)
- Known weaknesses (6-DOF context): IBVS has trouble with very large rotations ("camera retreat"). In PBVS, image features can leave the field of view because nothing controls the image plane. — [Wikipedia: Visual servoing](https://en.wikipedia.org/wiki/Visual_servoing)
- Corke & Good, "Dynamic effects in visual closed-loop systems" (IEEE T-RA 1996, DOI 10.1109/70.538973):
  - Vision feedback has a low sample rate, latency and coarse quantization, and these limit performance.
  - The limits of pure visual feedback control led the authors to target-velocity feedforward combined with axis velocity control, which gives robust, high-performance tracking.
  - They measure performance as peak-to-peak or RMS image-plane error under sinusoidal target motion, which exposes phase error caused by latency.
  - Source: [U. Melbourne record](https://findanexpert.unimelb.edu.au/scholarlywork/837328-dynamic-effects-in-visual-closed-loop-systems) (abstract only; full text not read)
- Same research line, via search snippet: the classical fixes for tracking error are to raise loop gain, raise system "type" (add integrators), or feed forward the signal being tracked. — [Controller Design for High Performance Visual Servoing (academia.edu)](https://www.academia.edu/20045890/Controller_Design_for_High_Performance_Visual_Servoing) (page returned 403; snippet only)
- NIST report: a larger closed-loop phase or a longer visual-processing delay always increases tracking error. — [NIST IR 5513](https://nvlpubs.nist.gov/nistpubs/Legacy/IR/nistir5513.pdf)
- Real gimbal ecosystems take angular-rate commands:
  - ArduPilot and MAVLink Gimbal Protocol v2 accept pitch/yaw rate control (MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW) as well as angle and ROI targets. — [ArduPilot: Control a Gimbal](https://ardupilot.org/dev/docs/mavlink-gimbal-mount.html); [MAVLink Gimbal v2](https://mavlink.io/en/services/gimbal_v2.html)
  - Image-point tracking (CAMERA_TRACK_POINT, normalized x and y in 0–1) is delegated to cameras that advertise a tracking capability, so the tracker loop runs inside the camera or gimbal. — [mavros GimbalManagerCameraTrack](https://docs.ros.org/en/iron/p/mavros_msgs/interfaces/srv/GimbalManagerCameraTrack.html)
- Hobby pan/tilt trackers are typically pure IBVS PID. The PyImageSearch tutorial:
  - Runs one PID per axis on pixel error (frame center minus object center).
  - Uses gains pan kP=0.09, kI=0.08, kD=0.002 and tilt kP=0.11, kI=0.10, kD=0.002.
  - Treats the PID output as an absolute servo angle clamped to ±90°.
  - Tunes by raising kP until oscillation and then halving it, then adding kI, then kD.
  - Source: [PyImageSearch pan/tilt tutorial](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/)
- A derivative (rpi-object-tracking) used those hard-coded gains and oscillated when the face came close to the camera, because the gain depends on geometry. — [bitsy-ai/rpi-object-tracking#48](https://github.com/bitsy-ai/rpi-object-tracking/issues/48); [rpi-deep-pantilt](https://pypi.python.org/project/rpi-deep-pantilt/1.1.0/)
- A TU Delft BSc thesis on pan-tilt visual tracking used a PD controller on predicted target positions from an Extended Kalman Filter. The goal was to offset about 100 ms of actuation latency plus processing delay. — [TU Delft repository](https://repository.tudelft.nl/file/File_d3cbb5c5-a2b2-4fde-82c3-0a89177bcaae) (search snippet; the PDF was too large to fetch, so no gains or results were extracted)

### Inferences
- For a pan-tilt head with one camera, "PBVS" just means converting each axis's image error to an angle (θ_img = atan(e·tan(FOV/2))) and adding the turret angle at capture time. No 3-D pose is needed, and the field-of-view risk does not arise because we keep centring the target.
- Pure IBVS (ω = K·θ_img) puts the whole camera latency inside the feedback loop. The turret's own motion during the 100–150 ms delay looks like target motion, so the gain has to stay low (see §2).
- PBVS-lite with timestamp-matched turret position removes the turret's own motion from the measurement. The loop that remains (command, then turret position from the step counter) has only serial plus firmware delay (tens of ms). This is effectively a Smith predictor (see §4), and it works well here because an open-loop stepper is a near-perfect, known integrator.
- With PBVS-lite the camera latency affects only how stale the target estimate is. Prediction (v̂·latency) fixes that, rather than lowering the gain.
- Risk of PBVS-lite: if the latency or FOV calibration is wrong, the turret's own slewing leaks into the target estimate as fake target motion. Calibrate as described in §4.

### Gaps
- I did not obtain the Corke & Good full text or the TU Delft thesis numbers (gains, measured improvements).
- I found no open-source code from commercial gimbal trackers (SIYI, ViewPro, and so on) showing their internal tracking law.

---

## 2. Per-axis PID/PD in velocity mode: gains from latency, anti-windup, derivative filtering, deadband

### Takeaway
In velocity mode the plant is an integrator plus delay: θ̇ = ω_cmd, delayed by T. With proportional gain K (deg/s per deg of error), crossover is ω_c ≈ K and phase margin ≈ 90° − K·T (in degrees). For T = 0.15 s that gives K ≈ 3–3.5 s⁻¹ for about 60° of phase margin, and instability near K ≈ 10 s⁻¹.
- The integrator plant already gives zero steady-state error on a stationary target, so I is optional. If used, keep it small and clamped.
- D on image error mostly amplifies detector jitter. Get the "velocity" information from a tracking filter as feedforward instead.
- Replace hard bang-bang deadbands with a continuous deadzone.

### Cited Findings
- Recommended phase margin is typically 30–60°. Servo tuning guides add a gain margin of 10–30 dB. — [Motion Control Tips: crossover frequencies in servo tuning](https://www.motioncontroltips.com/faq-crossover-frequencies-used-servo-motor-tuning/)
- Rough design relations:
  - Damping ratio ≈ PM/100.
  - Settling time is inversely proportional to crossover frequency.
  - Dead time limits how high crossover can go.
  - Source: [Toronto Metropolitan Univ. control systems text, ch. 13](https://pressbooks.library.torontomu.ca/controlsystems/chapter/13-1-basic-rules-summary/) (via search snippet)
- Published PI/PD/PID tuning formulas exist for integrating-plus-dead-time processes with a specified gain and phase margin. — [Gain/phase margin tables (Xiao, NTU)](https://personal.ntu.edu.sg/egxxiao/GPM_Tables.pdf); [PD + disturbance observer for integrating processes with dead time (arXiv 1711.11250)](https://arxiv.org/pdf/1711.11250)
- PyImageSearch's PID:
  - Computes the I term as Σe·dt and the D term as Δe/dt with no filtering or output clamping.
  - Has a bug: `prevtime` vs `prevTime`, so dt grows without bound.
  - Throttles updates with a `sleep` chosen "experimentally".
  - Has no anti-windup.
  - Source: [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/)
  - A cautionary example of a typical hobby implementation.

### Inferences
**Phase-margin design for integrator plus delay, with P gain K.** These are standard derivations; I did not find a single citable source that states them.
- Loop transfer: L(jω) = K·e^{−jωT}/(jω). |L| = 1 at ω_c = K. Phase = −90° − ω_c·T (radians × 57.3).
- PM = 90° − 57.3·K·T, so K = (90° − PM)/(57.3·T).

| Loop delay T | K for PM 60° | K for PM 45° | K at instability (PM 0°) |
|---|---|---|---|
| 0.10 s | 5.2 s⁻¹ | 7.9 s⁻¹ | 15.7 s⁻¹ |
| 0.15 s | 3.5 s⁻¹ | 5.2 s⁻¹ | 10.5 s⁻¹ |
| 0.20 s | 2.6 s⁻¹ | 3.9 s⁻¹ | 7.9 s⁻¹ |

- T must include more than the camera delay:
  - camera exposure and transfer
  - MJPEG decode and YOLO
  - Python
  - serial
  - firmware ramp
  - about half a frame (17 ms) of zero-order hold at 30 Hz
- The rule "crossover below 1/(2π·T) Hz", i.e. ω_c < 1/T rad/s, corresponds to K·T < 1 rad, or PM > 33°. That is the edge, not a comfortable design point. Use K·T ≈ 0.4–0.5 rad.
- Units matter. Express K in (deg/s) per deg, i.e. convert ex and ey to angles first. Gains in "speed per normalized error" change with FOV and aspect ratio, and they differ between pan and tilt because the step sizes differ.
- **I term.** With a velocity-mode integrator plant, P alone gives zero error on a static target and a constant lag of v_target/K on a moving one.
  - Adding I (PI, type-2 loop) removes ramp lag but costs phase.
  - Place the integral zero at least 4× below crossover: Ki ≤ Kp·ω_c/4 ≈ Kp²/4 (≈ 2 s⁻² for Kp = 3). That costs about 14° of phase.
  - Anti-windup:
    - clamp the integrator, e.g. to ±20°/s of contribution
    - freeze it while the output is saturated or rate-limited
    - zero it when the target is lost or re-acquired, or when the error exceeds a large threshold
  - Prefer target-velocity feedforward (§3) over I. It removes lag without adding phase lag.
- **D term.** In velocity mode, D on image error behaves like an acceleration term and is noisy at 30 Hz with YOLO box jitter. If used, low-pass it (first order, τ ≈ 50–100 ms) and take it on the measurement, not the setpoint. Usually it is better to drop D and use the α-β velocity estimate as feedforward.
- **Deadband.**
  - A hard deadband with bang-bang speed produces a limit cycle when the minimum speed × delay exceeds the deadband width.
  - Use a continuous deadzone instead, either e' = sign(e)·max(0, |e| − d) or the smooth form e' = e·e²/(e² + d²).
  - Make d about 0.5–1 step of angle (pan ≈ 0.1–0.2°, tilt ≈ 0.3–0.5°), or about 1σ of detection jitter, whichever is larger.

### Gaps
- I found no published "pan-tilt tracker gain" values expressed in physical units (deg/s per deg) for webcam and YOLO latencies. The values above are derived, not taken from a source.

---

## 3. Feedforward of target angular velocity: estimation (α-β, α-β-γ, constant-velocity Kalman), noise settings at 30 Hz, and how much it helps

### Takeaway
Estimate the target's absolute bearing θ_t = θ_turret(t_capture) + θ_img per axis and run a 2-state α-β filter, or an equivalent constant-velocity Kalman filter. Use v̂ as velocity feedforward: ω_cmd = k_ff·v̂ + K·err. α-β gains come in closed form from the tracking index λ. With the 30 Hz numbers below, α ≈ 0.3–0.6 and β ≈ 0.06–0.25. Feedforward turns the P-only lag of v/K (e.g. 10° at 30°/s with K = 3) into a residual set by velocity-estimate error.

### Cited Findings
- α-β filter, from [Wikipedia: Alpha beta filter](https://en.wikipedia.org/wiki/Alpha_beta_filter):
  - Predict: x̂ ← x̂ + ΔT·v̂, with v̂ unchanged.
  - Residual: r = z − x̂.
  - Correct: x̂ ← x̂ + α·r and v̂ ← v̂ + (β/ΔT)·r.
  - Stable for 0 < α < 1 and 0 < β ≤ 2. Noise is suppressed only if 0 < β < 1.
  - Larger gains track transients faster but pass more noise.
- Steady-state Kalman-optimal gains, from the same article:
  - Tracking index λ = σ_w·T²/σ_v, where σ_w is the process (acceleration) noise std and σ_v the measurement noise std.
  - r = (4 + λ − √(8λ + λ²))/4.
  - α = 1 − r² and β = 2(2 − α) − 4√(1 − α).
  - With these gains the α-β filter equals the steady-state Kalman filter.
- α-β-γ adds acceleration: â ← â + (2γ/ΔT²)·r. — [Wikipedia: Alpha beta filter](https://en.wikipedia.org/wiki/Alpha_beta_filter)
- Kalata (1984) introduced the tracking index as the ratio of position uncertainty from target maneuvering to position uncertainty from measurement noise. It yields closed-form gains for α-β and α-β-γ. — [Kalata, IEEE T-AES 20(2):174–182 (Drexel record)](https://researchdiscovery.drexel.edu/esploro/outputs/journalArticle/The-Tracking-Index-A-Generalized-Parameter/991019173672304721)
- Visual-servo practice is to use a Kalman filter to reconstruct target angle and velocity per pan and tilt axis from noisy position measurements, and to predict ahead to counter vision delay. — search snippet attributed to [Controller Design for High Performance Visual Servoing](https://www.academia.edu/20045890/Controller_Design_for_High_Performance_Visual_Servoing) (full text not accessible)
- Corke & Good conclude that target-velocity feedforward plus axis velocity control gives robust, high-performance visual tracking. — [U. Melbourne record](https://findanexpert.unimelb.edu.au/scholarlywork/837328-dynamic-effects-in-visual-closed-loop-systems)
- Gimbal literature examples (search snippets only):
  - A CCD gimbal tracker estimates target velocity with a Singer-acceleration-model Kalman filter and feeds it forward alongside position and velocity loops. — [Sensors/PMC 4970020](https://pmc.ncbi.nlm.nih.gov/articles/PMC4970020)
  - A 2025 UAV paper uses a "feedforward-proportional velocity gimbal controller" with a Kalman target estimate and a damped Jacobian. — [J. Beijing Inst. Technol. 2025](https://journal.hep.com.cn/jbit/EN/PDF/10.15918/j.jbit1004-0579.2025.046)
  - I matched these two papers to these URLs from snippets, so treat the attribution as probable rather than verified.
- Patent US9681065, "Gimbal positioning with target velocity compensation": estimate target velocity and integrate it over time to predict subsequent target positions. — [Google Patents US9681065](https://patents.google.com/patent/US9681065)

### Inferences
**Worked α-β gains for T = 1/30 s**, from the formulas above. I assume σ_v ≈ 0.3° of bearing noise; this is not sourced, so measure it.

| σ_w (target accel std) | λ | α | β |
|---|---|---|---|
| 20 °/s² (slow walker, far) | 0.074 | 0.32 | 0.06 |
| 50 °/s² (person walking ~3 m away) | 0.185 | 0.45 | 0.14 |
| 100 °/s² (agile / close target) | 0.37 | 0.57 | 0.24 |

**Angular-rate reference:** ω = v/d rad/s. A person at 1.5 m/s is 28.6°/s at 3 m and 86°/s at 1 m.

**Equivalent constant-velocity Kalman filter** (textbook form, not sourced here):
- State [θ, θ̇]; F = [[1, T], [0, 1]].
- Q = q·[[T³/3, T²/2], [T²/2, T]] with q ≈ σ_a²·T (σ_a ≈ 30–100 °/s²).
- R = σ_v² ≈ (0.2–0.5°)².
- A KF also handles variable dt and dropouts naturally: run predict only, P grows, and the gate widens.

**Measuring σ_v:** keep the target static, keep the turret static, and log θ_img for 10 s. Use 1.5× that std to allow for motion blur.

**Size of the benefit:**
- Without feedforward, constant-velocity lag is e_ss = v/K: 30°/s → 10° at K = 3 (ex ≈ 0.3), and 60°/s → 20° (target near the edge).
- With k_ff ≈ 1, steady-state lag ≈ (v − v̂)/K. α-β has zero steady-state velocity error for a constant-velocity target, so the residual is only the transient after the target changes speed, plus noise.
- Start k_ff = 0.8 and raise it toward 1.0 once v̂ is clean.

**Do not differentiate the raw image error to get velocity.** v̂ must come from the absolute bearing θ_turret + θ_img. Otherwise the turret's own motion enters the estimate. When the turret tracks perfectly, ex ≈ 0 while the target moves fast.

**α-β-γ is unnecessary for people or vehicles at 30 Hz.** The acceleration estimate is very noisy at this rate.

### Gaps
- I found no published YOLO-box-center jitter statistics for a webcam at 30 fps. σ_v must be measured.
- I found no quantitative "feedforward reduced error by X%" figure accessible in full text. Corke & Good report it qualitatively in the abstract.

---

## 4. Latency compensation: timestamps, matching to motor positions, Smith predictor, predicting ahead, measuring latency

### Takeaway
Compensating latency needs four things:
1. A capture timestamp for each frame.
2. A turret-position history with timestamps, so you can look up where the turret was when the frame was taken.
3. A target prediction to the moment the command takes effect.
4. A measured latency.

The PBVS-lite law of §1 is a Smith predictor whose internal model is the step counter. Smith predictors are known to be sensitive to model mismatch, but an open-loop stepper with known step size has almost none, apart from missed steps.

### Cited Findings
- V4L2 buffer timestamps record when the first data byte was captured, using a clock and a point in the frame (e.g. start of exposure) chosen by the driver and indicated by the V4L2_BUF_FLAG_TIMESTAMP_MASK / TSTAMP_SRC flags. It is typically CLOCK_MONOTONIC. — [Linux kernel docs: V4L2 buffers](https://docs.kernel.org/6.8/userspace-api/media/v4l/buffer.html)
- Start-of-exposure timestamps on CLOCK_MONOTONIC are available on Jetson pipelines. That thread concerns CSI sensors, not UVC. — [NVIDIA forum: synchronizing frame capture with IMU](https://forums.developer.nvidia.com/t/syncronizing-frame-capture-with-imu-sensors/237887)
- OpenCV's CAP_PROP_POS_MSEC behaviour differs by backend:
  - With the GStreamer backend it reportedly gives software receive time, which differs substantially from V4L2. — [NVIDIA forum](https://forums.developer.nvidia.com/t/syncronizing-frame-capture-with-imu-sensors/237887)
  - One user saw it normalized to the host monotonic clock. — [OpenCV forum](https://forum.opencv.org/t/cap-prop-pos-msec-of-a-live-camera-stream/17810)
  - Both are anecdotal.
- Smith predictor, per [MathWorks: Control of processes with long dead time](https://www.mathworks.com/help/control/ug/control-of-processes-with-long-dead-time-the-smith-predictor.html):
  - It works well with constant dead time and an accurate model, but it is sensitive to model mismatch.
  - Check inner- and outer-loop stability margins to reduce that sensitivity.
- The classical Smith predictor has limited applicability to integrating or unstable processes, and modified schemes exist. — [Archives of Control Sciences (PAN)](https://wydawnictwo.pan.pl/index.php/acs/article/download/1542/1214/5697); [Enhanced PID Smith predictor for integrating dead-time processes (NTU)](https://scholars.lib.ntu.edu.tw/bitstream/123456789/67330/1/48.pdf)
- A Smith predictor is the usual compensation for visual-measurement lag in electro-optical tracking systems. — search snippet from a patent among [USPTO results](https://patents.google.com/patent/US11838636) (attribution uncertain)
- Glass-to-glass latency measurement:
  - Pulse an LED over serial in front of the camera.
  - Timestamp the command.
  - Detect the first frame whose integrated intensity crosses a threshold.
  - Subtract the command-to-light delay.
  - Source: [Bachhuber & Steinbach, glass-to-glass delay system (arXiv 1510.01134)](https://ar5iv.labs.arxiv.org/html/1510.01134); tool: [cbachhuber/G2GDelay](https://github.com/cbachhuber/G2GDelay)
- LigerBots (FRC) measured camera latency with LED plus photoresistor hardware references. — [LigerBots camera latency whitepaper](https://ligerbots.org/docs/whitepapers/LigerBots_Camera_Latency_Whitepaper.pdf)
- A round-trip (screen → camera → app) tool with an OpenCV backend exists. — [mstoeckl/latencytool](https://github.com/mstoeckl/latencytool)
- Caveat: OpenCV timing is quantized by the frame interval. — [comicfans blog (2026)](https://comicfans.github.io/2026/02/09/journal-on-camera-latency-measure.html)

### Inferences
**Practical timestamping on our stack.** Grab frames in a dedicated thread and record time.monotonic() right after `read()` or `grab()` returns. Always process only the newest frame; a stale queue silently adds latency. Then t_capture ≈ t_read − τ_cam, where τ_cam is calibrated below.
- With GStreamer (v4l2src ! jpegdec ! appsink), buffer PTS plus the pipeline base_time gives the pipeline clock at capture. That is more consistent than read() time but still relative to when the driver stamped the frame.
- I did not verify whether the Linux UVC driver stamps start of exposure or end of frame (gap). Calibrate τ_cam empirically either way.

**Turret position history.**
- 10 Hz ESP32 reports are too coarse. A 70°/s slew moves 7° in 100 ms.
- Option A (cheap): keep a server-side copy of the firmware ramp model. Integrate each sent velocity command through the same acceleration limit at 1 kHz, or analytically per command. Record (t, θ_pan, θ_tilt). Correct it with the ESP32 position reports. Open-loop steppers make this model exact unless steps are missed.
- Option B: have the ESP32 send position plus micros() at 50–100 Hz, with a clock offset estimated by ping (take the min-RTT sample, offset = t_esp − (t_send + RTT/2)).
- Interpolate the history at t_capture.

**Measurement and command.**
- z = θ_turret(t_capture) + atan(e·tan(FOV/2)).
- Predict the target to t_effect = t_now + τ_act, where τ_act is serial plus firmware response, roughly 20–50 ms: θ̂_t(t_effect) = x̂ + v̂·(t_effect − t_x).
- Compare with the turret predicted at t_effect from the model.

**Calibrating latency and FOV together (recommended; derived, not sourced).**
1. Put a static target (e.g. a printed person or chair) in view.
2. Command the pan axis in a slow sinusoid, ±10° at 0.3–0.5 Hz, with tracking off.
3. Log (t_read, ex) and the turret history.
4. For candidate τ_cam from 0 to 250 ms in 5 ms steps, and FOV scale s from 0.9 to 1.1, compute z(t) = θ_turret(t_read − τ_cam) + s·atan(ex·tan(32.5°)).
5. Choose the (τ_cam, s) that minimizes std(z). A static target must give a constant z.
6. Repeat for tilt.

This directly measures the quantity the controller needs.

**Total loop latency check.** With the turret static and centred on a target, send a step velocity command and timestamp it. The first frame whose ex changes gives command → motor → camera → detection latency, which is the T for §2 if you use pure IBVS.

**If latency is wrong by Δτ**, every turret slew at ω produces a fake target motion of ω·Δτ. That is 3.5° at 70°/s with Δτ = 50 ms. You will see it as overshoot or "hunting" after fast slews, which is the signature for recalibrating.

### Gaps
- UVC-specific timestamp semantics on Jetson (L4T) kernels were not confirmed.
- There are no published latency figures for the specific webcam. It must be measured.

---

## 5. Detection dropouts, re-acquisition, and slew-rate limiting

### Takeaway
On a missed detection, coast on the filter prediction for about 0.3–0.5 s (10–15 frames at 30 fps) while decaying the velocity feedforward. Then stop smoothly, never abruptly. Gate new detections against the prediction to reject jumps to a different object. Re-initialize the filter on re-acquisition after a long loss. Limit both commanded velocity and the change in velocity per update.

### Cited Findings
- PyImageSearch returns the frame centre when no face is found, so the error is zero and the servos simply stop. False positives from the Haar detector "send the control loop off course". — [PyImageSearch](https://pyimagesearch.com/2019/04/01/pan-tilt-face-tracking-with-a-raspberry-pi-and-opencv/)
- A Kalman filter's predict step gives a principled estimate between or without measurements, and the innovation variance (s = σ_v²/(1 − α²) for α-β) quantifies the expected residual size, which can be used for gating. — [Wikipedia: Alpha beta filter](https://en.wikipedia.org/wiki/Alpha_beta_filter)

### Inferences
**Coasting.** For each missed frame, run predict only and set v̂ ← 0.85·v̂, so feedforward fades with a time constant of about 0.2 s. Keep commanding toward the predicted bearing.
- After N_coast = 12 frames (0.4 s), command ω → 0 through the acceleration limiter and enter a "lost" state.
- Optionally, after about 2 s, run a slow search sweep (e.g. ±20° pan at 15°/s) around the last bearing.

**Gating.** Accept a detection if |z − x̂_pred| < max(3·√s, 2° + |v̂|·Δt_since_last).
- If the selected track ID switches, or the gate fails for 3 consecutive frames while a confident detection is present elsewhere, treat it as a new target: reset x̂ = z, v̂ = 0, the integrator to 0, and the feedforward ramp to 0.
- If our tracker (e.g. ByteTrack or BoT-SORT in Ultralytics) gives IDs, gate on ID first.

**Velocity and slew limits.**
- Pan: |ω| ≤ 70°/s, which is our firmware max.
- Acceleration limit on the command: |ω_k − ω_{k−1}| ≤ a_max·Δt with a_max ≈ 400–600°/s² (pan 0.214°/step × 4000 steps/s² = 857°/s²). Keeping the server limit below the firmware limit means the firmware ramp never introduces unmodelled lag.
- Tilt soft limits: cap the velocity toward a limit at √(2·a_max·distance_to_limit) so it can always stop before 0° or 90°.
- Pan is endless, so wrap angle errors to (−180°, 180°].

### Gaps
- I found no published empirical guidance on coast duration for person tracking at 30 fps. The 0.3–0.5 s value is a design choice.

---

## 6. Stepper-specific: continuous velocity updates, not start/stop; acceleration limits inside the loop

### Takeaway
Drive the steppers in velocity mode: a signed target speed updated every frame. The firmware ramps the current speed toward the target at a fixed acceleration, crosses through zero to reverse, and never "stops and restarts from zero" between commands. Our current stop/restart pattern adds up to about 80 ms of ramp lag every time and makes the response nonlinear. FastAccelStepper on ESP32 supports continuous running and speed changes while running. A hand-written timer ISR with a phase accumulator is equally simple.

### Cited Findings
- FastAccelStepper: from [FastAccelStepper 1.4.0 README (Espressif registry)](https://components.espressif.com/components/gin66/fastaccelstepper/versions/1.4.0/readme)
  - Supports acceleration and deceleration ramps with per-stepper max speed and acceleration.
  - "speed/acceleration can be varied while stepper is running".
  - Continuous running until `stopMove()`.
  - A constant-acceleration mode in which acceleration 0 keeps the current speed.
  - ESP32 step rates up to 200 kSteps/s with the MCPWM/PCNT or RMT drivers.
- New speed or acceleration values apply on the next motion command: move, moveTo, runForward, runBackward, applySpeedAcceleration, moveByAcceleration. They do not apply on stopMove(). `moveByAcceleration(int32_t acceleration, bool allow_reverse = true)` exists. — [DeepWiki FastAccelStepper API reference](https://deepwiki.com/gin66/FastAccelStepper/5-api-reference)
  - So the pattern is `setSpeedInHz(|v|)`, then `runForward()`/`runBackward()` or `applySpeedAcceleration()`, on each command.
- A wrapper example implements `setSpeed(percent)` by choosing `runForward()`/`runBackward()` by sign and calling `setSpeedInHz`. — [TinyRobotics StepperMotor.h](https://pschatzmann.github.io/TinyRobotics/StepperMotor_8h_source.html)

### Inferences
**Firmware velocity mode.** I recommend this hand-written version: it is deterministic, reversal is trivial, and the server can model it exactly.

```cpp
// ESP32 Arduino. Two axes. Signed speeds in steps/s.
volatile float v_tgt[2] = {0,0}, v_cur[2] = {0,0};
volatile int32_t pos[2] = {0,0};
float phase[2] = {0,0};
const float A_MAX[2] = {3000, 3000};   // steps/s^2 (pan 642°/s², tilt 1636°/s²)
const float V_MAX[2] = {333, 200};     // steps/s (pan 71°/s, tilt 109°/s)
uint32_t last_cmd_ms = 0;

// 20 kHz timer ISR (50 µs). Phase accumulator => exact average rate, no restart.
void IRAM_ATTR onTimer() {
  for (int i = 0; i < 2; i++) {
    float v = v_cur[i];
    if (v == 0) continue;
    phase[i] += fabsf(v) * 50e-6f;
    if (phase[i] >= 1.0f) {
      phase[i] -= 1.0f;
      digitalWrite(DIR_PIN[i], v > 0);     // ideally only when sign changes
      pulseStep(i);                        // ≥ 2–5 µs high, driver-dependent
      pos[i] += (v > 0) ? 1 : -1;
    }
  }
}

// 1 kHz control task: ramp toward target, watchdog, soft limits.
void controlTick() {
  if (millis() - last_cmd_ms > 250) { v_tgt[0] = v_tgt[1] = 0; } // lost link -> decel to 0
  // tilt soft limits (0..165 steps): limit speed toward limit so it can stop in time
  float d_up = 165 - pos[1], d_dn = pos[1];
  if (v_tgt[1] > 0) v_tgt[1] = fminf(v_tgt[1], sqrtf(2*A_MAX[1]*fmaxf(d_up,0)));
  if (v_tgt[1] < 0) v_tgt[1] = fmaxf(v_tgt[1], -sqrtf(2*A_MAX[1]*fmaxf(d_dn,0)));
  for (int i = 0; i < 2; i++) {
    float dv = constrain(v_tgt[i] - v_cur[i], -A_MAX[i]*1e-3f, A_MAX[i]*1e-3f);
    v_cur[i] = constrain(v_cur[i] + dv, -V_MAX[i], V_MAX[i]);
  }
}
// Serial: "V <pan_sps> <tilt_sps> <seq>\n" -> v_tgt, last_cmd_ms = millis()
// Report at 50–100 Hz: "P <micros> <pos0> <pos1> <v_cur0> <v_cur1>\n"
```

**Why this matters for our current law.**
- The pan acceleration of 4000 steps/s² (857°/s²) reaches 70°/s in 83 ms and covers about 3° while doing so.
- Restarting from zero after every stop adds up to 83 ms of unmodelled lag, on top of the 100–150 ms camera latency.
- Continuous updates remove this. Acceleration is then a bounded, predictable constraint, which the server can mirror exactly in its turret model.

**Low-speed smoothness.** At 0.214°/step, 5°/s is 23 steps/s, i.e. a step every 43 ms, which is visibly jerky. Microstepping (e.g. 1/4 or 1/8) improves both smoothness and tilt resolution (0.545°/step is coarse), provided step rates stay within limits.

### Gaps
- I did not verify FastAccelStepper's exact behaviour when `runForward()` is called while running backward (zero-crossing ramp). Test it on hardware or use the custom ISR above.

---

## 7. Rules of thumb and formulas: max trackable rate vs FOV and latency, update rate, and similar

### Takeaway
Latency, not frame rate, is the binding constraint. With pure IBVS and P-only control at K ≈ 0.5/T, a target is lost when v/K exceeds the usable half-FOV. With feedforward plus prediction, the limit becomes the turret's maximum speed and acceleration.

### Cited Findings
- Vision feedback is limited by low sample rate, latency and quantization. Sinusoidal target tests reveal latency-induced phase error. — [Corke & Good (abstract)](https://findanexpert.unimelb.edu.au/scholarlywork/837328-dynamic-effects-in-visual-closed-loop-systems)
- More delay always increases tracking error. — [NIST IR 5513](https://nvlpubs.nist.gov/nistpubs/Legacy/IR/nistir5513.pdf)
- Settling time ∝ 1/ω_c, and PM of 30–60° is typical. — [Toronto Metropolitan text](https://pressbooks.library.torontomu.ca/controlsystems/chapter/13-1-basic-rules-summary/); [Motion Control Tips](https://www.motioncontroltips.com/faq-crossover-frequencies-used-servo-motor-tuning/)

### Inferences
These are derived formulas; plug in measured values.

1. **Image error to angle (pinhole):** θ = atan(e·tan(HFOV/2)). For HFOV = 65°, tan(32.5°) = 0.637, so ex = 0.1 → 3.6°, 0.5 → 17.7°, 1 → 32.5°.
   - Vertical uses tan(VFOV/2) = tan(HFOV/2)·H/W: 0.478 at 4:3 (VFOV ≈ 51°), 0.358 at 16:9 (VFOV ≈ 39°).
   - Check the camera resolution and aspect ratio, and whether the "65°" is horizontal or diagonal.
2. **Maximum gain for pure IBVS with delay T:** K_max ≈ (90° − PM)/(57.3·T). Practical value: K ≈ 0.5/T.
3. **Steady-state lag, P only:** e_ss = v_target/K. Loss of target when e_ss > ~0.8·HFOV/2, i.e. v_max ≈ 0.8·(HFOV/2)·K.
   - T = 0.15 s, K = 3.3: v_max ≈ 86°/s, but jitter-free tracking needs e_ss well below that.
   - At 30°/s the target sits about 9° (ex ≈ 0.28) off-centre.
4. **With feedforward plus prediction:**
   - Steady-state lag ≈ 0 for constant velocity.
   - Transient error after a target velocity change Δv ≈ Δv·(T + filter settling ~ 3·ΔT/β ≈ 0.7 s for β = 0.14). That is crude.
   - The hard limit becomes ω_turret,max (pan 70°/s, ≈ 1/(1 m)·1.2 m/s person) and a_max.
5. **Distance the target drifts during latency:** v·T, e.g. 30°/s × 0.15 s = 4.5°. This is the prediction offset needed to centre the "now" target.
6. **Update rate:** the common digital-control rule (not sourced) is a sample rate 10–20× the closed-loop bandwidth. ω_c = 3.3 rad/s is 0.53 Hz, so 30 Hz is ample. Higher camera fps helps mainly by cutting latency (sensor readout and buffering), not by adding samples.
7. **Bang-bang limit-cycle condition:** oscillation is guaranteed when v_min·T > deadband. Current tilt: about 45°/s × 0.15 s = 6.8° vs a deadband of about 2–2.7°. See §8.

### Gaps
- I found no single authoritative source stating a "max trackable angular rate vs FOV and latency" formula. The above follows from the linear analysis.

---

## 8. Concrete recommendations for our system: diagnosis, parameters, pseudo-code

### Takeaway
The current law (bang-bang direction with deadzone 0.1, one shared speed set by max(|ex|,|ey|), stop/restart from zero) has three structural causes of oscillation:
1. The effective gain near centre is far above the delay-stability limit, especially on tilt.
2. Coupling through a shared speed drives the small-error axis at the large-error axis's speed.
3. Restart-from-zero ramps add unmodelled lag.

Replace it with per-axis continuous velocity control in physical units. Step 1 is P-only in deg/s per deg, K ≈ 3. Step 2 adds timestamped bearing estimation with α-β velocity feedforward and prediction (PBVS-lite / Smith-style). Firmware moves to signed speed commands with continuous ramping.

### Cited Findings
- Velocity feedforward plus axis velocity control is the recommended high-performance structure for visual tracking. — [Corke & Good (abstract)](https://findanexpert.unimelb.edu.au/scholarlywork/837328-dynamic-effects-in-visual-closed-loop-systems)
- Kalman or EKF prediction to offset about 100 ms of latency in a pan-tilt PD tracker. — [TU Delft thesis (snippet)](https://repository.tudelft.nl/file/File_d3cbb5c5-a2b2-4fde-82c3-0a89177bcaae)
- α-β optimal gain formulas. — [Wikipedia: Alpha beta filter](https://en.wikipedia.org/wiki/Alpha_beta_filter)
- Continuous running with speed changes while running on ESP32. — [FastAccelStepper README](https://components.espressif.com/components/gin66/fastaccelstepper/versions/1.4.0/readme); [DeepWiki API](https://deepwiki.com/gin66/FastAccelStepper/5-api-reference)
- Smith predictor sensitivity to model mismatch, which does not apply strongly to an open-loop stepper model. — [MathWorks](https://www.mathworks.com/help/control/ug/control-of-processes-with-long-dead-time-the-smith-predictor.html)

### Inferences

#### 8.1 Diagnosis of the current law (numbers derived from the stated parameters)

**Speeds.** These assume step period = 2 × half-period:
- Pan: 333 steps/s → 71°/s at a 1500 µs half-period; 83 steps/s → 18°/s at 6000 µs.
- Tilt: 0.545°/step at the same step rates → 182°/s max and 45°/s min.
- Because speed is shared in steps/s, tilt moves 2.5× faster in degrees than pan for the same error.

**Effective gain just outside the deadzone (e = 0.1):**
- Pan: 18°/s for 3.6° of error → K ≈ 5 s⁻¹ (K·T ≈ 0.75 rad at T = 0.15 s, PM ≈ 47°, marginal).
- Tilt: 45°/s for about 2.7° (4:3) or 2.0° (16:9) of error → K ≈ 17–22 s⁻¹, about 2× beyond the stability limit (10.5 s⁻¹). Tilt must oscillate.

**Bang-bang limit cycle.** During 150 ms of latency, pan travels about 2.7° and tilt about 6.8° before the camera "sees" the correction. Both are comparable to or larger than the deadzone (pan 3.6°, tilt 2–2.7°), so the turret overshoots, stops, restarts from zero speed (up to 83 ms more lag), and hunts.

**Gain shape.** The gain shape is inverted: highest near centre (fast minimum speed over a small error) and lowest at the edge (70°/s over 32.5°, ≈ 2.2 s⁻¹). You want the opposite: proportional near centre, saturating at the edge.

**Shared speed.** With max(|ex|,|ey|), an axis with a small error is driven at the speed of the axis with a large error, which overshoots it.

#### 8.2 Step 1: quick fix (≈ 2–4 h; server plus a minimal firmware change)

1. Per axis, convert to angle: θx = atan(ex·0.637) in degrees; θy = atan(ey·tan(VFOV/2)).
2. Apply a smooth deadzone: d_pan = 0.3°, d_tilt = 0.4°.
3. ω = K·θ_dz with **K = 3.0 s⁻¹ for both axes** (deg/s per deg). Clamp pan to ±70°/s and tilt to ±60°/s.
4. Rate-limit ω changes to 500°/s² × Δt.
5. Convert to signed steps/s per axis: pan_sps = ω_pan/0.2143, tilt_sps = ω_tilt/0.5455. Send every frame (30 Hz), including zero, so speed decays smoothly instead of stopping abruptly.
6. Firmware: accept a signed speed per axis and ramp continuously (§6 code). Never reset to zero between commands. Add a 250 ms watchdog.
7. Tuning:
   - Raise K in steps of 0.5 until slight overshoot appears on a step (move the target quickly to a new spot), then back off 30%.
   - Expect the final K in the 2.5–4.5 range for T = 0.10–0.15 s.
   - If tilt oscillates but pan does not, lower K_tilt only.

#### 8.3 Step 2: latency-compensated PBVS-lite with velocity feedforward (≈ 0.5–1 day)

**Parameters (starting points):**

| Parameter | Start value | Range / notes |
|---|---|---|
| HFOV / VFOV | 65° / from aspect ratio | Refine with the calibration in §4 (scale s) |
| τ_cam (frame timestamp → actual capture) | 80 ms | Calibrate 0–250 ms via the sinusoid method |
| τ_act (command → motion) | 40 ms | 20–60 ms; includes serial and the ramp |
| α, β (α-β per axis) | 0.45, 0.14 | Use 0.32/0.06 if jittery, 0.57/0.24 if laggy (table §3) |
| Kp (on predicted bearing error) | 4 s⁻¹ | 3–6 (inner delay is only τ_act + frame hold) |
| k_ff | 0.8 | Increase to 1.0 once v̂ is clean |
| Ki | 0 | Optionally ≤ 1 s⁻², clamped to ±10°/s; reset on loss |
| Deadzone d | pan 0.3°, tilt 0.4° | ≈ max(1σ jitter, 0.5 step) |
| ω_max | pan 70°/s, tilt 60°/s | Firmware V_MAX |
| a_max (server) | 500°/s² | Keep below firmware (pan 642°/s² at 3000 steps/s²) |
| N_coast | 12 frames (0.4 s) | v̂ decays by 0.85 per missed frame |
| Gate | max(3√s, 2° + abs(v̂)·Δt) | Reset filter on 3 consecutive gate fails or ID change |
| ESP32 report rate | 50–100 Hz with micros() | Or server-side ramp model (Option A, §4) |

**Server pseudo-code** (Python, one instance per axis; pan uses angle wrapping):

```python
import math, time
from collections import deque

DEG_PER_STEP = {"pan": 360/1680, "tilt": 90/165}
TAN_HALF = {"pan": math.tan(math.radians(65/2)),
            "tilt": math.tan(math.radians(65/2)) * (H/W)}   # check aspect ratio
TAU_CAM, TAU_ACT = 0.080, 0.040
KP, KFF, DZ = 4.0, 0.8, {"pan": 0.3, "tilt": 0.4}
WMAX, AMAX = {"pan": 70.0, "tilt": 60.0}, 500.0
ALPHA, BETA, N_COAST, VDECAY = 0.45, 0.14, 12, 0.85

def wrap(a): return (a + 180.0) % 360.0 - 180.0

class TurretModel:
    """Mirror of firmware ramp; history for timestamp lookup. Corrected by ESP32 reports."""
    def __init__(s): s.pos = {"pan":0.0,"tilt":0.0}; s.vel = {"pan":0.0,"tilt":0.0}
    # s.hist = deque of (t, pan_deg, tilt_deg); interp(t) returns linear interpolation
    def advance(s, t, v_cmd):     # integrate with accel limit AMAX_FW, same as firmware
        ...
    def at(s, t): ...             # interpolated (pan, tilt) at time t
    def predict(s, axis, dt):     # position after dt given current vel and v_cmd ramp
        ...

class AlphaBeta:
    def __init__(s): s.x=None; s.v=0.0; s.t=None; s.miss=0
    def predict_to(s, t): return s.x + s.v*(t - s.t)
    def update(s, z, t, axis):
        if s.x is None: s.x, s.v, s.t = z, 0.0, t; return
        dt = max(t - s.t, 1e-3)
        xp = s.x + s.v*dt
        r = wrap(z - xp) if axis=="pan" else z - xp
        s.x = xp + ALPHA*r
        s.v = s.v + (BETA/dt)*r
        s.t = t; s.miss = 0
    def coast(s):
        s.miss += 1; s.v *= VDECAY

def smooth_dz(e, d): return e*e*e/(e*e + d*d)

w_prev = {"pan":0.0, "tilt":0.0}
filters = {"pan": AlphaBeta(), "tilt": AlphaBeta()}

def on_frame(t_read, det):        # det = (ex, ey) or None, from newest frame only
    t_cap = t_read - TAU_CAM
    pan_cap, tilt_cap = turret.at(t_cap)
    now = time.monotonic(); t_eff = now + TAU_ACT
    cmds = {}
    for axis, e, base in (("pan", det and det[0], pan_cap), ("tilt", det and det[1], tilt_cap)):
        f = filters[axis]
        if det is not None:
            z = base + math.degrees(math.atan(e*TAN_HALF[axis]))   # sign: match mechanics
            if f.x is None or abs(wrap(z - f.predict_to(t_cap))) < gate(f): f.update(z, t_cap, axis)
            else: f.coast()                       # reject outlier (count for re-acq reset)
        elif f.x is not None: f.coast()
        if f.x is None or f.miss > N_COAST:
            w_des = 0.0                           # lost: decelerate to stop (optionally search)
        else:
            tgt = f.predict_to(t_eff)
            cur = turret.predict(axis, TAU_ACT)
            err = wrap(tgt - cur) if axis=="pan" else tgt - cur
            w_des = KFF*f.v + KP*smooth_dz(err, DZ[axis])
        w_des = max(-WMAX[axis], min(WMAX[axis], w_des))
        dw = max(-AMAX/30, min(AMAX/30, w_des - w_prev[axis]))   # 30 Hz update
        w_prev[axis] += dw
        cmds[axis] = round(w_prev[axis] / DEG_PER_STEP[axis])     # signed steps/s
    if tilt_near_limit(...): ...                  # also enforced in firmware
    serial_send(f"V {cmds['pan']} {cmds['tilt']} {seq}\n")
    turret.advance(now, cmds)
```

**Notes on the pseudo-code:**
- With this structure the camera latency only delays target information, and prediction offsets that. The control loop on turret position uses the model or step counter with only τ_act of delay. That is why Kp can be about 4–6 instead of about 3.
- If τ_cam or the FOV is miscalibrated, symptoms appear only during fast turret slews (overshoot or hunting after a big move). Recalibrate with the sinusoid method in §4.
- Fallback: if timestamp plumbing is not done in time, use Step 1 plus a crude feedforward, v̂ from an α-β filter on (turret_pos_now + θ_img). That is less accurate because of the latency mismatch, but it still cuts lag. Use KP ≤ 3 in that case.

#### 8.4 Measurement and test checklist (hackathon order)

1. **Jitter.** Static target, static turret. Log θ_img for 10 s → σ_v. Set the deadzone to about σ_v and revisit α/β.
2. **Total loop latency (for Step 1).** Send a velocity step toward a static target and measure the time to the first change in ex. Expect 100–150 ms; set K ≈ 0.5/T.
3. **τ_cam and FOV scale (for Step 2).** Sinusoidal pan sweep ±10° at 0.4 Hz with a static target. Grid-search τ_cam and s to minimize std of the reconstructed bearing.
4. **Step response.** Jump the target 15° (point at a new person or object). Expect about 1 small overshoot (< 10%) and settling in about 1 s at K = 3–4.
5. **Ramp test.** Walk across at a steady pace. Log ex.
   - Step 1 shows a constant lag ≈ v/K.
   - Step 2 should hold |ex| < 0.1 after about 0.5 s.
   - If ex leads the target (overshoot in the direction of motion), reduce k_ff or τ_act. If it lags, increase k_ff toward 1.
6. **Dropout test.** Briefly occlude the target. The turret should coast in the same direction for about 0.4 s and re-acquire without a jerk.

### Gaps
- Actual camera latency, detection jitter, aspect ratio and VFOV of our webcam are unknown. All starting values must be validated with the measurements above.
- The interpretation of "half-period 6000→1500 µs" (step period = 2 × half-period) and the exact speed mapping between those bounds were assumed from the task description.
- I did not verify whether the tilt driver uses microstepping. Tilt resolution of 0.545°/step limits final pointing accuracy to about ±0.3° regardless of the control law.
