# ESP32 stepper control for a fast, smooth, low-latency pan-tilt tracking turret

Context: these notes are written for `Gilles/src/main.cpp`. It targets an esp32doit-devkit-v1 with the Arduino framework under PlatformIO, and `platform = espressif32` is not pinned. It drives two STEP/DIR drivers with ENABLE active LOW, and the driver type is unknown. Step pulses are generated in software with `digitalWrite` and `micros()` inside `loop()`. The axes are:
- pan: 1680 steps/rev, endless, counter wraps at ±1680;
- tilt: 0–165 steps for 0–90°.

Other current behaviour:
- Motion uses a trapezoid at 4000 steps/s² and restarts from 250 steps/s after every stop.
- One half-period is shared by both axes.
- GOTO moves the axes one after the other.
- Serial runs at 115200 baud with a 250 ms watchdog and a 10 Hz `P pitch yaw` report.
- The host script `Gilles/camera_to_esp32.py` uses 115200 baud and a loop with `time.sleep(0.01)` (≈100 Hz).

---

## 1. FastAccelStepper on ESP32: drivers, max rates, continuous velocity mode, on-the-fly speed updates, position/speed readback, pitfalls (vs AccelStepper and raw RMT/LEDC/ISR)

### Takeaway
FastAccelStepper (FAS) is the right tool for this hackathon. On a classic ESP32 it generates steps in hardware (MCPWM+PCNT, or RMT) at up to 200 kSteps/s with no per-step CPU work in `loop()`. It provides an acceleration-limited continuous mode (`setSpeedInHz()` + `runForward()`/`runBackward()`/`applySpeedAcceleration()`) that you can retarget at 30–100 Hz.

There is one main latency cost: by default the queue is planned 20 ms ahead and the planning task runs every ~4 ms. Both can be reduced. The main API pitfalls:
- `setSpeed*` is only a setter.
- `setSpeedInHz(0)` is invalid.
- A `moveTo()` that would reverse direction is silently ignored.
- `getCurrentPosition()` leads the physical pin by the queued steps.

### Cited Findings
**Capabilities / platform**
- On ESP32, FAS supports the MCPWM/PCNT, RMT and I2S drivers. "200 kSteps/s applies to the MCPWM/PCNT and RMT drivers"; I2S Mux is limited to 40 kSteps/s. A classic ESP32 supports 14 steppers (6 MCPWM/PCNT + 8 RMT), and the command queue depth is 32. — [FastAccelStepper README](https://github.com/gin66/FastAccelStepper); [esp32.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/platforms/esp32.md)
- The library is "fully interrupt/task driven", with no periodic function for the application to call. Enable pins are auto-asserted before motion and released after, with configurable delays. A direction-change delay is configurable. Minimum speed is about 260 s per step. — [README](https://github.com/gin66/FastAccelStepper)
- Current library version: 2.0.2 in `library.properties`. — [library.properties](https://github.com/gin66/FastAccelStepper/blob/master/library.properties)
- Driver selection API: `engine.stepperConnectToPin(step_pin, DRIVER_MCPWM_PCNT | DRIVER_RMT | DRIVER_DONT_CARE)`. It "may return NULL", so check the result. On ESP32 "every output capable GPIO can be used" for STEP. `engine.init(uint8_t cpu_core = 255)` can pin the stepper task to core 0 or 1. — [FastAccelStepperEngine.h](https://github.com/gin66/FastAccelStepper/blob/master/src/FastAccelStepperEngine.h)
- Stepper task: the default loop delay is 4 ms, adjustable with `engine.task_rate(delay_ms)`. That function is "intended for advanced users". If the delay exceeds the forward planning time, the queue runs dry and the motor stops suddenly. — [FastAccelStepperEngine.h](https://github.com/gin66/FastAccelStepper/blob/master/src/FastAccelStepperEngine.h); [CHANGELOG](https://github.com/gin66/FastAccelStepper/blob/master/CHANGELOG.md) ("esp32: add `engine->task_rate(uint8_t delay_ms)` … e.g. 1ms (see #288)")
- ESP32 timing constants: TICKS_PER_S = 16,000,000; MIN_CMD_TICKS = 3200 (200 µs); MIN_DIR_DELAY_US = 200; MAX_DIR_DELAY_US = 4095. — [FastAccelStepper.h](https://github.com/gin66/FastAccelStepper/blob/master/src/FastAccelStepper.h)

**Arduino-core / ESP-IDF compatibility (important because `platformio.ini` is unpinned)**
- "Arduino core v3.0.x uses esp-idf v5.0 up to v5.1 and FastAccelStepper will fail to compile." Arduino core 3.1.0+ (IDF 5.3) is supported. — [README](https://github.com/gin66/FastAccelStepper); [esp32.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/platforms/esp32.md)
- The FAS PlatformIO cross-reference maps platform-espressif32 versions to Arduino cores:
  - 6.x–7.1.x → Arduino core 2.0.17 (IDF 4.4.7);
  - 8.0.0 → Arduino 3.3.12 (IDF 5.5.5);
  - 9.0.0 → Arduino 4.0.0 (IDF 6.1.1).
  — [platformio-espressif-versions.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/platformio-espressif-versions.md)
- Recent changelog fixes for the IDF 5/6 paths:
  - "Fix the MCPWM/PCNT driver on ESP-IDF 5/6 running away with more than one stepper: every stepper after the first emitted continuously and never stopped".
  - "Fix the RMT direction change on ESP-IDF 5/6 landing before the previous segment finished stepping".
  - "Fix a sporadic extra step on the ESP-IDF 5/6 RMT driver".

  The IDF 4.x MCPWM/PCNT path is the older, mature one. — [CHANGELOG](https://github.com/gin66/FastAccelStepper/blob/master/CHANGELOG.md)
- Known MCPWM quirk: "as soon as the mcpwm timer is running, on every cycle an interrupt is serviced … If several steppers are running at high step rate, the interrupt load … could be quite high". — [troubleshooting.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/troubleshooting.md)
- The esp32.md doc warns that MCPWM/PCNT and any application use of PCNT "must not be mixed" on IDF 5+. One application `pcnt_new_unit()` call before connecting steppers shifts the unit mapping and causes runaway motion. — [esp32.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/platforms/esp32.md)

**Continuous / velocity mode API (verbatim semantics)**
- `setSpeedInHz/Us/Ticks/MilliHz`: "The new value will be used only after call of these functions: move(), moveTo(), runForward(), runBackward(), applySpeedAcceleration(), moveByAcceleration(). Note: no update on stopMove()". They return -1 if the value is "faster than MaxSpeed or slower than ~250 Mio ticks/step". — [FastAccelStepper_API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- `setAcceleration(step_s_s)`: the new value applies on the same calls, and `stopMove()` does not pick it up. Values ≤0 are invalid. — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- `applySpeedAcceleration()`: "applies new values for speed/acceleration. This is convenient especially, if the stepper is set to continuous running." — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- `runForward()/runBackward()`: "just let the motor run continuously in one direction. If the motor is running in the opposite direction, it will reverse". The reversal is decelerated by the ramp. — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- `moveByAcceleration(acc, allow_reverse=true)` gives speed control through acceleration. acc>0 accelerates toward +maxSpeed, acc=0 holds the current speed, and acc<0 heads toward −maxSpeed (or stops if `allow_reverse=false`). — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- `move()/moveTo()` while running: the move is "relative to the target position of any ongoing move! If the new move/moveTo for an ongoing command would reverse the direction, then the command is silently ignored." — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- `keepRunning()`: "if the motor is currently decelerating towards reversed direction, then keepRunning() will speed up again and not finish direction reversal first." — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- `stopMove()` decelerates normally and "only sets a flag and can be called from an interrupt". `forceStop()` stops abruptly and is "expected to stop within approx. 20ms". `forceStopAndNewPosition(p)` discards the queue, so the real position is lost. — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- `stepsToStop()`: when running positive, the stop position is `getCurrentPosition() + stepsToStop()`. "Primary use is to forecast possible stop position." — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- `setLinearAcceleration(steps)` gives a jerk-limited start (cubic speed) over N steps; the handover speed is `v_h = sqrt(1.5·a·s_h)`. `setJumpStart(step)` starts from a non-zero ramp step, `v = sqrt(2·a·jump_step)`. — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)

**Readback**
- `getCurrentSpeedInMilliHz(bool realtime=true)` is signed: 0 when stopped, >0 counting up, <0 counting down. `getSpeedInMilliHz()` returns the *set* speed, which "is NOT the actual speed" during ramps. `getCurrentAcceleration()` is also available. — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- `getCurrentPosition()`: "While a move is running, this value leads the step pin". For pulses that have actually left the pin, use `attachToPulseCounter()` / `readPulseCounter()`. — [FastAccelStepper.h](https://github.com/gin66/FastAccelStepper/blob/master/src/FastAccelStepper.h)
- Pulse counter: with `attachToPulseCounter(unit, -3200, 3200)` on a 3200-steps/rev motor, "the momentary angle of the stepper (at exact this moment) can be retrieved just by reading the pulse counter". It is an int16 that resets to 0 at the low/high values. On IDF 4, "Pulse counter 6 and 7 are not used by the stepper library". On IDF 5+ the unit argument is ignored. — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- `setCurrentPosition()` works "either in standstill or while moving", but on ESP32 the header recommends using it only at standstill. — [FastAccelStepper.h](https://github.com/gin66/FastAccelStepper/blob/master/src/FastAccelStepper.h)

**Latency of speed changes**
- "The stepper task adds commands to the stepper queue until either at least two commands are planned, or the commands cover sufficient time into the future. Default value for that time is 20ms. The stepper task is cyclically executed every ~4ms … The drawback of the 20ms is, that any change in speed/acceleration are added after those 20ms and for an application, requiring fast reaction times, this may impact the expected performance." — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- `setForwardPlanningTimeInMs()`: "Only change the forward planning time, if the stepper is not running". The value must exceed the driver's in-flight time: MCPWM/PCNT holds about one command, and RMT on IDF5/6 holds ≤1 ms. — [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- Maintainer guidance in issue #288: "on esp32 5ms could still work. It must be for sure larger than 4ms stepper task cycle time". With a 1 ms task cycle, a forward planning time of "e.g. 2ms … should be quite performant", and "ensure, that wifi and stepper are running on different cores". The forward planning time must be set after *all* steppers are connected, because connecting a new stepper resets it. — [Issue #288](https://github.com/gin66/FastAccelStepper/issues/288)

**Known bugs / pitfalls from issues**
- `setSpeedInHz(0)` returns -1 and does not stop the motor. Use `stopMove()` for zero velocity. — [Issue #231](https://github.com/gin66/FastAccelStepper/issues/231)
- "Motor does not stop sometimes when changing speed" with `setSpeedInHz()` + `applySpeedAcceleration()` at 10 Hz + `stopMove()`. Fixed in 0.31.1. — [Issue #280](https://github.com/gin66/FastAccelStepper/issues/280)
- A "Reducing speed while running continuously doesn't respect acceleration (ESP32)" bug was fixed in 0.30.4. — [Issue #178](https://github.com/gin66/FastAccelStepper/issues/178), [#183](https://github.com/gin66/FastAccelStepper/issues/183)
- An unexpected stop at low speed after `setSpeedInHz(81)` + `moveTo()` on ESP32 / IDF 5.5 was fixed in 0.33.14. — [Issue #348](https://github.com/gin66/FastAccelStepper/issues/348)
- `getCurrentSpeedInMilliHz()` could return garbage near standstill. The maintainer recommends `isRunning()` to test for stopped. — [Issue #262](https://github.com/gin66/FastAccelStepper/issues/262)
- A two-axis joystick rig had a `runForward()` failure on both axes that turned out to be a missing ground between MCU and drivers. The maintainer advises filtering inputs and notes `setSpeedInHz()` "does not change the actual speed" until the next run call. — [Issue #276](https://github.com/gin66/FastAccelStepper/issues/276)
- An A4988 at full step showed erratic forward/back motion at a specific low speed. "No issue with 16 microstep." Wrong positions on negative moves were traced to ground/power wiring. — [troubleshooting.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/troubleshooting.md)

**AccelStepper comparison**
- "The fastest motor speed that can be reliably supported is about 4000 steps per second" on a 16 MHz Arduino; "faster processors can support faster stepping speeds". `run()` "must be called as frequently as possible, but at least once per minimum step time interval" and "will make at most one step". For `setSpeed`, "Jitter depends on how frequently you call the runSpeed() function" and "Speeds of more than 1000 steps per second are unreliable". "Calling setAcceleration() is expensive, since it requires a square root". `runToPosition()` blocks. — [AccelStepper class reference](https://www.airspayce.com/mikem/arduino/AccelStepper/classAccelStepper.html)

**Raw ESP-IDF RMT**
- The ESP-IDF `rmt/stepper_motor` example chains a `curve_encoder` (accel/decel, smoothstep curve) and a `uniform_encoder` on one RMT channel, with a log of "6000 steps: 500 accel + 5000 uniform + 500 decel". It uses a DRV8825. Its listed targets are ESP32-C5/C6/H2/H21/H4/P4/S3/S31; the classic ESP32 is not listed. — [ESP-IDF stepper_motor example](https://github.com/espressif/esp-idf/tree/master/examples/peripherals/rmt/stepper_motor)

### Inferences
- Our current software stepper runs from `loop()` with `digitalWrite`, float `sqrtf` per step, serial parsing and `snprintf`. Any work in `loop()` therefore adds step jitter, which is exactly AccelStepper's documented weakness. FAS removes this, because pulses come from MCPWM/RMT hardware and the queue is refilled by a FreeRTOS task.
- The current max is a 100 µs half-period, i.e. 5000 steps/s. FAS's 200 kSteps/s leaves 40× headroom, which is what you need if you raise microstepping (section 3).
- The ESP-IDF RMT example does not list the classic ESP32 and is one-shot/profile oriented, not velocity-streaming. Writing your own RMT/LEDC/timer-ISR generator is not worth it in a 1–2 day hackathon. FAS already wraps MCPWM/RMT with a streaming ramp generator.
- Latency budget after a new velocity command, with default FAS settings: up to ~4 ms task wait + up to ~20 ms of already-queued commands + the acceleration ramp. Setting `setForwardPlanningTimeInMs(8–10)` with the default 4 ms task (or `task_rate(1)` plus ~3–5 ms planning) should cut the fixed part to ≲10 ms. These are starting points, to be validated on the bench for queue underruns, which show up as sudden stops.
- On the unpinned `platform = espressif32`: the newest PlatformIO releases bundle Arduino 3.3.x or 4.x (IDF 5.5/6.1), where the FAS MCPWM/RMT drivers received significant recent fixes. Pinning `platform = espressif32 @ 6.13.0` (Arduino 2.0.17 / IDF 4.4.7) is the low-risk choice for the hackathon. If you stay on Arduino 3.x, use FAS ≥ 2.0.x.

### Gaps
- No independent measurement of end-to-end FAS command latency on ESP32 (command → change on the step pin) was found. The 20 ms/4 ms figures come from the docs, not from scope traces.
- It could not be confirmed which driver `DRIVER_DONT_CARE` picks first on a classic ESP32 (likely MCPWM/PCNT for the first 6, then RMT, based on the IDF4 implementation description in [esp32.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/platforms/esp32.md)). Check with `stepper->driverTypeString()` (API listed in the [CHANGELOG](https://github.com/gin66/FastAccelStepper/blob/master/CHANGELOG.md)).
- The PlatformIO platform version actually installed on the team's machines could not be checked: no `~/.platformio` exists on this Mac.

---

## 2. Velocity-mode vs position-mode-with-retargeting for tracking; how gimbal/turret firmwares accept setpoints and handle the watchdog

### Takeaway
For camera tracking, send a signed per-axis velocity (optionally with a position or feed-forward term) at a fixed rate. Let the MCU enforce acceleration limits, soft limits and a short watchdog that decelerates to zero.

With FAS, pure position retargeting via `moveTo()` has a trap: a retarget that requires reversing is silently ignored. Velocity mode, or an MCU-side P-loop that outputs velocity, avoids it. Commercial gimbal protocols expose both speed and angle setpoints.

### Cited Findings
- SimpleBGC's serial "C"/CMD_CONTROL command carries a CONTROL_MODE byte plus signed 2-byte SPEED and ANGLE fields per axis (roll/pitch/yaw); CMD_CONTROL is command 67. Its RC modes include RC_MODE_ANGLE = 0 and RC_MODE_SPEED = 1. — [SimpleBGC 2.3 Serial Protocol](https://cn.basecamelectronics.com/files/v10/SimpleBGC_2_3_Serial_Protocol_Specification.pdf); [SimpleBGC 2.5 spec](https://basecamelectronics.com/files/SimpleBGC_2_5_Serial_Protocol_Specification.pdf)
- STorM32 framing:
  - Frame layout: start byte `0xFA` (incoming) / `0xFB` (outgoing), a length byte, a command byte, the payload, and "x25 16-bit crc … as used by MAVLink". Every command gets a `CMD_ACK` with status codes, including 151 for a CRC error.
  - `CMD_SETANGLES_UNRESTRICTED (#28)` carries 3 angle floats plus 3 rate floats, "the desired pitch rate, roll rate, and yaw rate in degrees per second".
  - The page documents no keep-alive or setpoint timeout.

  — [STorM32 Serial Communication](https://www.olliw.eu/storm32bgc-v2-wiki/Serial_Communication)
- FAS: `moveTo()` that would reverse an ongoing move "is silently ignored". `runForward()/runBackward()` reverse with deceleration. `stepsToStop()` forecasts the stop position. `stopMove()` is ISR-safe. — [FAS API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)
- In issue #348, a user streams `setSpeedInHz` + `moveTo` commands from a Raspberry Pi with ACKs at sub-ms round-trip. The maintainer suggests `moveTimed()` as an alternative when commands arrive at <1 ms intervals. — [Issue #348](https://github.com/gin66/FastAccelStepper/issues/348)
- In issue #288 (a delta robot fed 15–20 ms trajectory points), the advice was to shrink the forward planning time. The maintainer also notes the ramp generator "will always ensure the limits for maximum acceleration and maximum speed". — [Issue #288](https://github.com/gin66/FastAccelStepper/issues/288)

### Inferences
- **Recommended control split:**
  - The host runs the vision PID or alpha-beta loop on pixel error and outputs per-axis angular velocity in steps/s. Use the 30–100 Hz camera rate and send a velocity every frame.
  - The ESP32 runs `setSpeedInHz(|v|)` + `runForward()`/`runBackward()` (or `stopMove()` when |v| < deadband) with a fixed acceleration. That acceleration acts as a jerk filter and absorbs frame-to-frame noise.
- **Better v2 option (robust to lost frames):** the host sends an absolute target angle and a feed-forward velocity with a timestamp. The ESP32 runs its own 200–500 Hz P-loop, `v_cmd = v_ff + Kp·(target + v_ff·(t_now−t_cmd) − pos_actual)`, and feeds `v_cmd` into the same velocity API. This mirrors the angle+rate setpoint of STorM32 `#28` and SimpleBGC.
- **Watchdog:**
  - Keep the 250 ms timeout, but call `stopMove()` (ramped) instead of an instant stop.
  - Use a much shorter "hold-last-velocity" window (e.g. 2–3 frame periods ≈ 50–100 ms at 30–50 Hz), after which the velocity decays to 0.
  - On a hard fault, use `forceStop()`. It keeps the position, whereas `forceStopAndNewPosition` loses it.
  - Note that `stopMove()` does not apply a new acceleration ([API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)). A harder emergency deceleration therefore needs `setAcceleration(high)` + `applySpeedAcceleration()` before `stopMove()`. That sequence is an inference and has not been verified on hardware.
- **Limited tilt axis in velocity mode:** run continuously, but every `loop()` check `pos + sign·stepsToStop()` against the limit. When it reaches the limit, issue `moveTo(limit)` in the same direction, which is accepted, so the ramp brakes and lands exactly on the limit. A reversal is just `runForward()`/`runBackward()`.
- The current GOTO, which moves the axes one after the other, should be replaced by simultaneous motion. Even a position GOTO can be expressed as two concurrent `moveTo()` calls when no reversal is involved.

### Gaps
- The SimpleBGC/STorM32 docs fetched do not state a setpoint timeout or fail-safe behaviour, so no "industry standard" watchdog value was found. The 250 ms value stays an engineering choice.
- No open-source "sentry turret" firmware with a documented velocity-setpoint protocol was located in this session.

---

## 3. Microstepping trade-offs and what 1680 steps/rev implies

### Takeaway
1680 steps/rev pan and 660 steps/rev-equivalent tilt (165 steps per 90°) are coarse: 0.214°/step on pan and 0.545°/step on tilt. A tracking camera will see visible stair-stepping, especially on tilt.

Raising microstepping to 1/16 (or using a TMC2209 with 256× interpolation) makes motion smoother. The holding torque *per microstep increment* drops (sin(90°/N)), but running torque does not. The needed step rates (tens of kHz) are trivial for FAS and impossible for the current software loop.

### Cited Findings
- Incremental torque per microstep = full-step holding torque × sin(90°/N). A 1/8 step gives about 20%, a 1/16 step 9.8%, a 1/32 step about 5%, and 1/256 about 0.6%. "When the motor is rotating, the effects of reduced incremental torque will not be seen." Detent torque is typically 5–20% of holding torque. — [Monolithic Power – Why Microstepping Isn't as Good as You Think](https://www.monolithicpower.com/en/learning/resources/why-microstepping-isnt-as-good-as-you-think); [TI SLOA293A](https://www.ti.com/document-viewer/lit/html/SLOA293A/GUID-C4F56B40-2C78-4DD1-AD59-88087D4731A7); [Machine Design – Microstepping myths](https://www.machinedesign.com/archive/microstepping-myths)
- If high holding torque is needed, the user should "try to stop the motor on full-step or half-step positions". — [Analog Dialogue – Understanding Microstepping](https://www.analog.com/en/resources/analog-dialogue/articles/mastering-precision-understanding-microstepping.html) (via search summary)
- An A4988 at full step showed erratic behaviour at a specific low speed, with "No issue with 16 microstep". — [FAS troubleshooting.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/troubleshooting.md)
- Microstepping only works if the driver's current limit is set low enough that current regulation engages; otherwise "the motor skips microsteps" (DRV8825). — [Pololu DRV8825](https://www.pololu.com/product/2133)
- DRV8825 resolutions: full, 1/2, 1/4, 1/8, 1/16, 1/32. MODE pins have 100 kΩ pull-downs, so leaving them unconnected gives full step. — [Pololu DRV8825](https://www.pololu.com/product/2133)
- TMC2209: 1–256 microsteps, "256 microsteps by MicroPlyer interpolation". Interpolation "smooths low microstep settings to 256 microsteps". — [ESPHome TMC2209](https://esphome.io/components/stepper/tmc2209/); [Analog Devices TMC2209 page](https://www.analog.com/en/products/tmc2209.html) (via search)
- Klipper on interpolation: it reduces noise, but it adds a systematic position error of nearly half a configured microstep. "For accuracy, use spreadCycle with interpolate: False and raise microstep to 64 or 128". — [Klipper TMC drivers](https://www.klipper3d.org/TMC_Drivers.html)

### Inferences (arithmetic on our numbers; verify on the rig)
- **Resolution today:**
  - pan 360/1680 = 0.214°/step;
  - tilt 90/165 = 0.545°/step (equivalent to 660 steps/rev).
  - Example: a 640-px-wide camera with 60° HFOV has ≈10.7 px/°. One pan step ≈ 2.3 px and one tilt step ≈ 5.8 px of image jump. A centered target will visibly dither ±1 step.
- **Speed today:**
  - 5000 steps/s max (100 µs half-period): pan ≈ 1071°/s, tilt ≈ 2727°/s.
  - Default 1000 µs half-period (500 steps/s): pan ≈ 107°/s, tilt ≈ 273°/s.
  - 4000 steps/s² acceleration: pan ≈ 857°/s², tilt ≈ 2182°/s².
- **What 1680 implies:**
  - On a 200 full-step/rev (1.8°) motor, the ratio is 1680/200 = 8.4, i.e. full step with 8.4:1 gearing, 1/2 step with 4.2:1, 1/4 with 2.1:1, or 1/8 with 1.05:1 (implausible).
  - Tilt: 660/200 = 3.3.
  - On a 0.9° (400 steps) motor, the ratios halve.
  - Both numbers were "measured on the rig" per the code comment, so they may be approximate, e.g. 1/8 step at 1600 steps/rev measured as 1680. To settle it, check the MS1–MS3 jumpers / DIP switches and count the belt or gear teeth.
  - Pan and tilt likely use different reductions or microstep settings.
- **Recommendation:** go to 1/16 microstepping on both axes if the driver allows it (A4988 max 1/16, DRV8825 max 1/32, TB6600 via DIP switches, TMC2209 1/16 with interpolation).
  - If the axes are currently at full step, this gives pan ≈ 26,880 steps/rev (0.013°/step) and tilt ≈ 2640 steps/90°.
  - Keeping today's 1071°/s pan max would require ~80 kHz, which is within FAS's 200 kHz. In practice cap the speed lower (e.g. 180–360°/s) because of torque, so you need ~13–27 kHz.
  - Update the firmware and host constants, which are scaled by the microstep factor.
- Microstepping does not make the *position* more accurate under load (incremental torque drops), but it greatly reduces vibration and image jitter, which is the goal for a camera.

### Gaps
- The actual driver model, microstep jumper setting, motor step angle and gear/belt ratio of the rig are unknown. These must be read off the hardware.
- No source was found that quantifies image jitter vs microstep setting for camera gimbals.

---

## 4. Driver choice: TMC2209 vs TMC2208 vs DRV8825 vs A4988 (noise, smoothness, speed, resonance, current)

### Takeaway
For a camera turret, a TMC2209 (UART-configured) is the best drop-in: same STEP/DIR/EN pinout as the StepStick-format A4988/DRV8825, 256× interpolation, near-silent StealthChop, SpreadCycle for torque at speed, and StallGuard4 for sensorless homing. It is new hardware, though cheap and in a pin-compatible module format.

With existing A4988/DRV8825 drivers, set the current limit correctly and use 1/16 microstepping. That gets most of the smoothness gain without new hardware.

### Cited Findings
- **TMC2209 specs:** "up to 2.8A coil current (peak), 2A RMS". 256 microsteps by MicroPlyer interpolation. StealthChop2 "silent motor operation" and SpreadCycle "highly dynamic motor control chopper". Supply voltage figures conflict across sources: the ADI product page says 5–29 V, while a datasheet package listing says 4.75–28 V. — [TMC2209 datasheet rev1.08](https://wcm-cce.cldnet.analog.com/media/en/technical-documentation/data-sheets/TMC2209_datasheet_rev1.08.pdf) (via search snippets; direct fetch timed out); [ADI TMC2209 page](https://www.analog.com/en/products/tmc2209.html); [Mouser TMC2209](https://www.mouser.in/new/analog-devices/trinamic-tmc2209-la-motor-driver-ic/)
- **TMC2209 UART:**
  - Single-wire UART on PDN_UART: MCU RX connects directly, and TX goes through a 1 kΩ resistor. The driver echoes TX.
  - Baud rate 9600–500000, auto-detected.
  - Address 0–3 is set by MS1/MS2, and up to 4 drivers can share the bus.
  - Setting microsteps over UART makes the driver ignore MS1/MS2.
  - `TPWMTHRS` sets the speed above which StealthChop switches to SpreadCycle (0 disables the switch).
  - The driver steps on both STEP edges only if configured (dedge), "STEP/DIR mode: the driver steps on both edges" in ESPHome's implementation.

  — [ESPHome TMC2209](https://esphome.io/components/stepper/tmc2209/)
- **StallGuard / CoolStep on TMC2209:**
  - StallGuard works only in StealthChop and only within the speed window set by `TCOOLTHRS`/`TPWMTHRS`. `TCOOLTHRS` is 0 at power-up, which disables stall reports.
  - `SGTHRS` ranges 0–255, and a stall is reported when `SG_RESULT` < 2×SGTHRS. `SG_RESULT` ranges 0–510. The DIAG pin goes high on a stall.
  - Speed conversion: TSTEP = f_clk × microsteps / (256 × speed). At 12 MHz and 16 microsteps, `TCOOLTHRS` = 1000 ≈ 750 steps/s.
  - CoolStep: `semin` 0–15 (0 = off); the current rises when SG_RESULT < semin×32.

  — [ESPHome TMC2209](https://esphome.io/components/stepper/tmc2209/)
- **StealthChop vs SpreadCycle (Klipper):**
  - SpreadCycle "gives greater torque and positional accuracy", while StealthChop "may produce significantly lower audible noise". In one test, StealthChop added "about 75% of a full step of positional lag during constant-velocity moves".
  - "Pick one mode and stick with it. Mode changes at non-zero velocity often give poor results."
  - On current: prefer higher current as long as the motor and driver don't get too hot; an overheating driver disables itself. Hold current reduction can cause motion from detent/external loads, which matters for the gravity-loaded tilt.

  — [Klipper TMC drivers](https://www.klipper3d.org/TMC_Drivers.html)
- **TMCStepper library** (MIT; supports TMC2130/2160/2208/2209/2224/2660/5130/5160/5161):
  - Last push July 2024, with 170 open issues, so it is in maintenance mode.
  - Its TMC2209 example: `TMC2209Stepper driver(&SERIAL_PORT, R_SENSE, DRIVER_ADDRESS)` with `R_SENSE 0.11f` ("SilentStepStick series use 0.11"), then `driver.begin(); driver.toff(4); driver.blank_time(24); driver.rms_current(400) /*mA*/; driver.microsteps(16); driver.TCOOLTHRS(0xFFFFF); driver.semin(5); driver.semax(2); driver.sedn(0b01); driver.SGTHRS(STALL_VALUE);` and it reads `driver.SG_RESULT()`.

  — [TMCStepper repo](https://github.com/teemuatlut/TMCStepper); [StallGuard_TMC2209.ino](https://github.com/teemuatlut/TMCStepper/blob/master/examples/StallGuard_TMC2209/StallGuard_TMC2209.ino); repo metadata via `gh api repos/teemuatlut/TMCStepper`
- **DRV8825:**
  - 8.2–45 V; about 1.5 A/phase without cooling, 2.2 A with extra cooling; full step to 1/32.
  - STEP high and low pulses must each be ≥1.9 µs (A4988: 1 µs).
  - Current Limit = VREF × 2 (0.1 Ω sense resistors), so 1 A needs VREF = 0.5 V. In full step, the coil current is ≈0.7× the limit.
  - SLEEP and RESET must be high (both pulled low by default). ENBL defaults to enabled via a pull-down, so low = enabled.
  - Microstepping requires the current limit to engage, or "the motor skips microsteps".

  — [Pololu DRV8825](https://www.pololu.com/product/2133)

### Inferences
- **Driver ranking for this turret:**
  1. TMC2209 in StealthChop for pan/tilt at tracking speeds: quiet, and smooth thanks to interpolation. If you see lag or missed steps on fast slews, use SpreadCycle on pan and accept the noise, rather than switching modes mid-motion.
  2. DRV8825 at 1/16–1/32.
  3. A4988 at 1/16.

  TB6600-class boards are bulkier and opto-isolated, and fine if already installed.
- StealthChop's ~0.75 full-step lag at constant velocity is a *constant* lag during tracking. The host's velocity loop absorbs it, so it is acceptable for a camera. SpreadCycle is better if you rely on open-loop position for absolute pointing.
- **Current starting points:** set the run current to ~70–80% of the motor's rated phase current, keeping the driver below ~1.5 A without heatsink for DRV8825 or below ~1.2–1.4 A RMS for StepStick-format TMC2209. Do not use reduced hold current on the gravity-loaded tilt. These are typical-practice starting values, not from a single source; verify motor and driver temperatures.
- A TMC2209 can be wired with only PDN_UART (1 kΩ) to an ESP32 UART2 (e.g. GPIO16/17) without touching the existing STEP/DIR/EN pins, keeping FAS for step generation.

### Gaps
- The TMC2209 datasheet PDF itself could not be fetched (timeout), so register-level facts come from ESPHome/Klipper/TMCStepper. Verify against [datasheet rev 1.08](https://wcm-cce.cldnet.analog.com/media/en/technical-documentation/data-sheets/TMC2209_datasheet_rev1.08.pdf).
- No primary-source max-step-frequency figure was found for A4988/DRV8825. Pulse-width minima imply ≥250 kHz, but that was not verified.
- No TMC2208 vs TMC2209 comparison was fetched. Generally, the TMC2208 lacks StallGuard/CoolStep (not verified in this session).

---

## 5. Homing / absolute reference / lost-step detection

### Takeaway
Our firmware has no endstops and assumes the power-on position is zero, so any lost step stays forever. Two hackathon-feasible options:
- (a) A hall-effect or optical switch per axis, homed at boot with a slow FAS move. Needs about €2 of parts.
- (b) TMC2209 StallGuard sensorless homing against a hard stop. Best for tilt, which has a natural 0° or 90° stop; pan has no stop. It needs the TMC2209 and its DIAG wire.

For lost-step detection and absolute angle at boot, an AS5600 magnetic encoder (12-bit, 0.088°/count) on the output shaft is the standard cheap add-on.

### Cited Findings
- Klipper sensorless homing:
  - Requirements: a StallGuard-capable driver (tmc2130, tmc2209, tmc2660, tmc5160), UART/SPI wiring, and DIAG wired to the MCU.
  - "Sensorless homing works best at medium motor speeds": below about 10 RPM the back EMF is too weak, and at very high speed stalls cannot be detected. Suggested starting homing speed: one rotation every two seconds.
  - Tuning procedure: find the max and min sensitivity, then set `min + (max−min)/3`. A range under about 5 means unstable homing. Re-tune after any change to current or speed.
  - Pause ~2 s before homing to clear stale stall flags. Hold current must be unset. Detection depends on load, current and temperature.

  — [Klipper TMC drivers](https://www.klipper3d.org/TMC_Drivers.html)
- A TMC2209 needs `TCOOLTHRS` > 0, because 0 at power-up disables stall output. The stall triggers when `SG_RESULT < 2×SGTHRS`, and DIAG goes high on a stall. — [ESPHome TMC2209](https://esphome.io/components/stepper/tmc2209/)
- "Stall detection only tells the application whether the motor is moving; it fails to report how many steps have been effectively lost … it is worthwhile to explore closing the loop on the rotor position using sensing technology." — [MPS – No More Missed Steps](https://www.monolithicpower.com/en/learning/resources/no-more-missed-steps-unlocking-precision-with-closed-loop-stepper-control)
- AS5600:
  - 12-bit resolution (4096 counts/rev, ≈0.088°) in an ESP32 + TMC2209 + AS5600 project.
  - At 400 kHz I2C, a FOC loop can run above 1 kHz.
  - Reported issues: noisy velocity from the AS5600, ESP32 freezes when I2C is blocked, and detecting a disconnected sensor in firmware.

  — search results summarising [SimpleFOC community: AS5600 noisy output](https://community.simplefoc.com/t/as5600-noisy-output-unstable-velocity/1325), [SimpleFOC: detecting a disconnected sensor](https://community.simplefoc.com/t/detecting-a-disconnected-or-non-responsive-sensor-in-firmware/6922), [simple_step (ESP32+TMC2209+AS5600)](https://github.com/ZivLow/simple_step)
- The FAS pulse counter gives the actual emitted step count (`readPulseCounter()`), and the PCNT high/low limits can wrap at ±steps/rev to read the angle directly. — [FAS API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)

### Inferences
- **Pan (endless):** a hall sensor (e.g. A3144/KY-003-style digital hall) plus a small magnet on the rotating stage gives one index per revolution. Home at boot with `runForward()` at low speed (e.g. ~30°/s). On the falling edge (GPIO interrupt) call `stopMove()`, back off, re-approach slowly, then `setCurrentPosition(PAN_HOME_OFFSET)` at standstill.
  - Afterwards, every pass over the magnet during normal operation can be used to *check* for drift: compare the expected `pos mod steps_per_rev` with the index.
- **Tilt (0–90°):** an endstop microswitch or hall at 0° (horizon) is the easiest. Without new hardware, a common open-loop trick is to drive slowly toward the hard stop at reduced speed for slightly more than full travel, then zero. The stepper "skips" harmlessly against the stop at low current. This is acceptable for a short 90° axis, but it is noisy and mechanically stressful. With a TMC2209, StallGuard replaces the switch, but low-speed homing on a geared axis may fall under the "<10 RPM motor speed" limit (Klipper). Home at motor speed ≥ ~30–60 RPM.
- **AS5600 on each output shaft:** gives an absolute angle at boot (no homing) plus lost-step detection. Compare `encoder_angle` with `pulse_counter_angle` at 50–100 Hz, and if the error exceeds ~2–3 full steps, flag it and re-sync with `setCurrentPosition()` at standstill.
  - Caveat, not verified this session: the AS5600 has a fixed I2C address, so two sensors need the ESP32's two I2C buses, an I2C mux, or the AS5600 analog/PWM output.
  - Mount the diametric magnet on the *output* side so that gear backlash is measured too.
- For the hackathon, the minimum viable safety set is:
  - software soft limits on tilt, which already exist and are enforced with `stepsToStop()`;
  - the watchdog → `stopMove()`;
  - a "zero here" command, which already exists;
  - one hall switch on pan if time permits.

### Gaps
- No measured reliability data for StallGuard homing on small geared pan-tilt axes was found.
- AS5600 primary datasheet facts (address, PWM/analog output modes, max I2C speed) were not fetched in this session.

---

## 6. Serial protocol improvements and USB-serial latency

### Takeaway
At 100 Hz, a 12–16-byte binary frame uses only ~10–15% of 115200 baud, so baud rate is not the bottleneck. The bottlenecks are:
- USB-UART bridge and OS buffering (FTDI: 16 ms default latency timer; set `low_latency`/1 ms);
- the ESP32 UART RX timeout/FIFO threshold;
- FAS's 20 ms planning horizon.

Add per-axis signed velocity, a sequence number and an MCU timestamp in the reports. Report at 50–100 Hz. Raising the baud to 460800/921600 is cheap but secondary.

### Cited Findings
- arduino-esp32 `HardwareSerial`:
  - `onReceive()` acts like an RX interrupt callback, tunable via `setRxFIFOFull()` and `setRxTimeout()`.
  - The timeout is counted in UART symbol periods and defaults to 10 symbols. For example, 3 symbols at 9600 8N1 = 3.125 ms.
  - `setRxFIFOFull(1)` "will push every single byte from FIFO directly to the Arduino RX Buffer".
  - A user observation (core 3.0.x) says the timeout max is ~101 symbols.

  — [arduino-esp32 PR #6397](https://github.com/espressif/arduino-esp32/pull/6397); [arduino-esp32 issue #10420](https://github.com/espressif/arduino-esp32/issues/10420); [arduino-esp32 PR #6930](https://github.com/espressif/arduino-esp32/pull/6930); [Serial (UART) docs](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/serial.html)
- FTDI on Linux:
  - The chip completes a bulk read only after a latency timer, "by default 16ms". The fix is to set it to the 1 ms minimum via `/sys/bus/usb-serial/devices/ttyUSBx/latency_timer` (a udev rule can write 1 on plug).
  - `setserial /dev/ttyUSB0 low_latency` (ASYNC_LOW_LATENCY) forces the minimum.
  - A 2017 kernel fix stopped applying low_latency to every port by default.

  — [ChromiumOS hdctools ftdiuart change](https://chromium.googlesource.com/chromiumos/third_party/hdctools/+/refs/heads/stabilize-5784.0.B); [udev gist](https://gist.github.com/dpkoch/8bb68f7632812599582fd74d28afb3a1); [LKML: ftdi_sio fix extreme low-latency setting](https://lore.kernel.org/all/20170125150647.GB16839@kroah.com/T/); [anyserial Linux tuning](https://graysonbellamy.github.io/anyserial/linux-tuning/) (search snippet; page 404 on fetch)
- A forum user claims "CP2102 caps at 500K baud rate, CH340 can go easily up to 1 million". This is an unverified user claim. — [Arduino forum CP2102 vs CH340](https://forum.arduino.cc/t/cp2102-v-s-ch340/679736)
- An old measurement of a Teensy 2.0 1-byte round trip on Linux gave ≈4.28 ms average (not CP2102/CH340). — [Arduino forum: Reduce serial latency](https://forum.arduino.cc/t/reduce-serial-latency/59748/13)
- STorM32 uses a start byte + length + command + payload + CRC-16 (X.25/MAVLink), with an ACK carrying a status code. This is a proven pattern for small binary control frames. — [STorM32 Serial Communication](https://www.olliw.eu/storm32bgc-v2-wiki/Serial_Communication)

### Inferences
- **Byte math:** at 115200 8N1, one byte takes 86.8 µs. A 12-byte velocity frame takes ≈1.04 ms, and at 100 Hz that is ≈1.2 kB/s of 11.5 kB/s capacity. At 921600 the same frame takes ≈0.13 ms. The ESP32 RX timeout default (10 symbols) adds ≈0.87 ms at 115200, or ≈0.11 ms at 921600.
- **Host side (Linux):**
  - Run `setserial /dev/ttyUSB0 low_latency` for CP210x/CH34x.
  - For FTDI, run `echo 1 > /sys/bus/usb-serial/devices/ttyUSB0/latency_timer`.
  - Write each frame with a single `write()` and avoid `flush()` loops.
  - On macOS (the team machine is a Mac), these knobs don't exist. Measure the round trip with a ping/echo frame.
- **Firmware side:** `Serial.setRxBufferSize(512)` must come before `begin()`. Optionally add `Serial.setRxTimeout(2)` and/or `Serial.setRxFIFOFull(1)`, if available in the installed core; they were added during the 2.0.x series per the PRs above. Parse frames from `loop()`, which is no longer timing-critical once FAS generates the steps.
- **Minimal-change protocol extension (keeps the existing 0xFF + 7-bit-payload scheme and the `decodePosition()` 21-bit signed helper):**
  - New header `0xE0` = VELOCITY with 7 payload bytes: `[pan_v: 3×7 bit signed 21-bit][tilt_v: 3×7 bit][seq: 7 bit]`. The unit is steps/s, and ±1,048,575 covers 200 kHz.
  - It refreshes the watchdog and sets `gotoActive=false`.
  - Optional header `0xE1` = TARGET+FF: pan/tilt absolute target (21-bit each) plus pan/tilt feed-forward velocity (21-bit each), seq and host timestamp (ms mod 2^14), for the ESP32-side P-loop of section 2.
- **Report frame** at 50–100 Hz (binary, or ASCII if easier to debug), e.g. `R <seq_echo> <t_us> <pan_pos> <tilt_pos> <pan_v_sps> <tilt_v_sps> <flags>\n`:
  - Positions come from `readPulseCounter()` (actual pin) or `getCurrentPosition()`, which leads the pin by ≤ the forward planning time.
  - Speeds come from `getCurrentSpeedInMilliHz()/1000`.
  - Flags: limit hit, watchdog-stopped, homed, driver fault.
  - At 100 Hz and ~40 ASCII bytes that is 4 kB/s, which fits in 115200 but is tight with commands. Prefer 460800+ if using ASCII at 100 Hz.
  - The host aligns the reports with camera frame timestamps (offset estimated from the echoed `seq`) for latency compensation.
- Keep an ACK-free, stream-oriented design: velocity frames are idempotent, so losing one is harmless thanks to the watchdog hold window. Add a CRC-8 or XOR checksum byte if noise is a concern; long stepper wires near USB are a classic source of noise.

### Gaps
- No measured USB→ESP32 latency for the CP2102/CH340 bridges on DevKit v1 boards was found. The team should measure it: send a seq, the ESP32 echoes it immediately, and the host computes RTT/2.
- It is unclear whether CP210x/CH341 Linux drivers have a latency timer equivalent to FTDI's. The sources only discuss FTDI explicitly.
- Exact `setRxTimeout`/`setRxFIFOFull` availability depends on the arduino-esp32 version installed, which is unknown.

---

## 7. Mechanical tips: backlash, gear reduction, inertia, resonance

### Takeaway
Reduction (belt/gear) multiplies resolution and torque and reduces reflected inertia, at the cost of top speed and possible backlash. For tracking, backlash shows up as a dead-band on every reversal, which a velocity loop will hunt around.

Resonance at low step rates is the classic stepper problem. Microstepping, correct current, and a fast enough minimum speed (jump start) mitigate it. Sources on this were thin in this session.

### Cited Findings
- The full-step/low-speed erratic behaviour on an A4988 vanished at 1/16 microstep, which is a resonance/low-speed symptom. — [FAS troubleshooting.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/troubleshooting.md)
- Incremental torque per microstep falls as sin(90°/N), so a load or friction torque larger than that increment produces a positional dead-band. Detent torque is 5–20% of holding torque. — [Monolithic Power](https://www.monolithicpower.com/en/learning/resources/why-microstepping-isnt-as-good-as-you-think); [Machine Design](https://www.machinedesign.com/archive/microstepping-myths)
- StealthChop introduces ~0.75 full-step lag at constant velocity, and mode changes at non-zero speed "often give poor results". — [Klipper TMC drivers](https://www.klipper3d.org/TMC_Drivers.html)
- FAS `setJumpStart()` lets motion start above zero speed, and `setLinearAcceleration()` adds a jerk-limited start. These can be used to move quickly through low-speed resonance bands or to soften starts. — [FAS API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md)

### Inferences
- Use GT2 belts with a 3:1–5:1 pulley reduction rather than printed spur gears when possible. Belts have near-zero backlash if tensioned.
- If gears are used, preload them (spring or offset), or always approach the final position from the same direction in GOTO moves. In velocity tracking, add a small host-side deadband (≈±1 step) to stop hunting.
- Balance the tilt payload (camera center of mass on the tilt axis) so that holding torque is not spent against gravity. That allows lower current, less heat and better microstep linearity.
- Avoid dwelling at low step rates in the motor's mid-band resonance. Start with `setJumpStart()` equivalent to ~100–250 steps/s *motor full-steps* scaled by microsteps. The current firmware already does this with 250 steps/s. Then tune by ear and by video.
- Mount the motors with rubber dampers, or use TMC StealthChop, to reduce vibration transmitted to the camera.

### Gaps
- No primary source with measured backlash or resonance data for hobby pan-tilt mechanisms was retrieved. The inferences above are general engineering practice and should be validated on the rig.

---

## 8. Concrete recommendations for OUR firmware (Gilles/src/main.cpp)

### Takeaway
Replace the software stepping loop with FastAccelStepper on the same pins. Switch the host→ESP32 interface to per-axis signed velocity at the camera frame rate. Keep tilt soft limits (enforced with `stepsToStop()`/`moveTo(limit)`) and the watchdog (→ `stopMove()`). Report positions with timestamps at 50–100 Hz.

Then, hardware permitting, raise microstepping to 1/16, add a hall homing switch, or move to TMC2209. The first three steps are firmware-only and feasible in ~half a day.

### Cited Findings
- All API semantics used below come from [FAS API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md), [FastAccelStepper.h](https://github.com/gin66/FastAccelStepper/blob/master/src/FastAccelStepper.h) and [FastAccelStepperEngine.h](https://github.com/gin66/FastAccelStepper/blob/master/src/FastAccelStepperEngine.h).
- Planning, task-rate and pulse-counter facts come from [Issue #288](https://github.com/gin66/FastAccelStepper/issues/288) and [API.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/FastAccelStepper_API.md).
- PlatformIO/core compatibility comes from [platformio-espressif-versions.md](https://github.com/gin66/FastAccelStepper/blob/master/extras/doc/platformio-espressif-versions.md) and [README](https://github.com/gin66/FastAccelStepper).

### Inferences (implementation plan, pseudo-code and starting parameters; all numbers are bench-tuning starting points)

**Step 0: platformio.ini**
```ini
[env:esp32doit-devkit-v1]
platform = espressif32 @ 6.13.0      ; Arduino core 2.0.17 / IDF 4.4.7 -> mature FAS MCPWM/PCNT path
board = esp32doit-devkit-v1
framework = arduino
monitor_speed = 921600               ; or keep 115200 at first
lib_deps = gin66/FastAccelStepper @ ^2.0.2
```

**Step 1: setup (same pins as today: tilt STEP25/DIR26/EN23, pan STEP27/DIR14/EN22)**
```cpp
#include <FastAccelStepper.h>
FastAccelStepperEngine engine;
FastAccelStepper *tilt, *pan;

constexpr int32_t MICRO = 1;                 // set to 16 if you change the jumpers (scale everything)
constexpr int32_t PAN_STEPS_REV = 1680 * MICRO;
constexpr int32_t TILT_MIN = 0, TILT_MAX = 165 * MICRO;
constexpr uint32_t PAN_VMAX  = 3000 * MICRO;   // steps/s  (~640°/s at 1680/rev) - tune
constexpr uint32_t TILT_VMAX = 1500 * MICRO;   // steps/s  (~820°/s)
constexpr uint32_t PAN_ACC   = 20000 * MICRO;  // steps/s² (~4300°/s²) - start 10k, raise until steps are lost, back off 30%
constexpr uint32_t TILT_ACC  = 10000 * MICRO;

void setup() {
  Serial.setRxBufferSize(512);
  Serial.begin(115200);                     // later 460800/921600 on both sides
  engine.init();                            // or engine.init(0) to keep stepper task off loop()'s core 1
  tilt = engine.stepperConnectToPin(25);    // check != nullptr; print tilt->driverTypeString() if available
  pan  = engine.stepperConnectToPin(27);
  tilt->setDirectionPin(26, /*dirHighCountsUp=*/true);   // flip to match old clockwiseHigh semantics
  pan ->setDirectionPin(14, true);
  tilt->setEnablePin(23, /*low_active=*/true);
  pan ->setEnablePin(22, true);
  tilt->enableOutputs();                    // holdTorque axis: always enabled
  pan ->setAutoEnable(true); pan->setDelayToDisable(1000);   // mimic IDLE_DISABLE_MS (or keep enabled to avoid drift)
  for (auto* s : {tilt, pan}) { s->setLinearAcceleration(0); /* or ~20*MICRO for softer starts */ }
  tilt->setAcceleration(TILT_ACC); pan->setAcceleration(PAN_ACC);
  // AFTER all steppers are connected (connecting resets it):
  tilt->setForwardPlanningTimeInMs(10); pan->setForwardPlanningTimeInMs(10);   // default 20; keep > 4 ms task period
  // Optional true-pin position for pan angle (IDF4: PCNT units 6/7 are free):
  // pan->attachToPulseCounter(7, -PAN_STEPS_REV, PAN_STEPS_REV);
}
```

**Step 2: velocity command → motion (called on each VELOCITY frame, 30–100 Hz)**
```cpp
constexpr int32_t V_DEADBAND = 5 * MICRO;     // steps/s; setSpeedInHz(0) is INVALID (issue #231)

void commandVelocity(FastAccelStepper* s, int32_t v, bool limited, int32_t lo, int32_t hi, uint32_t vmax) {
  if (abs(v) < V_DEADBAND) { s->stopMove(); return; }
  s->setSpeedInHz(min<uint32_t>(abs(v), vmax));       // setter only - applied by the next call below
  if (limited) {
    int32_t target = v > 0 ? hi : lo;
    if (s->getCurrentPosition() == target) { s->stopMove(); return; }
    int32_t cur = s->getCurrentSpeedInMilliHz();
    bool reversing = (cur > 0 && v < 0) || (cur < 0 && v > 0);
    if (reversing) { v > 0 ? s->runForward() : s->runBackward(); }  // moveTo would be silently ignored
    else           { s->moveTo(target); }   // same direction: ramp lands exactly on the limit
  } else {
    v > 0 ? s->runForward() : s->runBackward();       // also applies the new speed; reverses with decel
  }
}
// in loop(): guard limited axis while running continuously after a reversal
void guardLimits(FastAccelStepper* s, int32_t lo, int32_t hi) {
  if (!s->isRunningContinuously()) return;
  int32_t cur = s->getCurrentSpeedInMilliHz();
  int32_t stopAt = s->getCurrentPosition() + (cur >= 0 ? (int32_t)s->stepsToStop() : -(int32_t)s->stepsToStop());
  if (cur > 0 && stopAt >= hi - 1) s->moveTo(hi);
  if (cur < 0 && stopAt <= lo + 1) s->moveTo(lo);
}
```

**Step 3: watchdog and stop**
```cpp
// last valid VELOCITY frame time: lastCmdMs
if (millis() - lastCmdMs > 100)  { /* hold window expired */ commandVelocity(pan, 0, ...); commandVelocity(tilt, 0, ...); }
if (millis() - lastCmdMs > 250)  { pan->stopMove(); tilt->stopMove(); }   // keep the existing 250 ms contract
// Emergency (e.g. 'E' frame): pan->forceStop(); tilt->forceStop();  // keeps position, stops within ~20 ms
```

**Step 4: pan wrap**
- Do not reset the counter at ±1680 any more: FAS positions are int32, and `setCurrentPosition` should only be used at standstill on ESP32.
- Report `pan_angle_steps = ((pos % PAN_STEPS_REV) + PAN_STEPS_REV) % PAN_STEPS_REV`.
- Alternatively, read the PCNT, which wraps at ±PAN_STEPS_REV by itself.
- For GOTO on pan, compute the shortest signed delta in firmware (`delta = wrap(target − pos)` into [−N/2, N/2)) and call `moveTo(pos + delta)` on both axes simultaneously. If the delta reverses the current motion, call `stopMove()` first and issue the `moveTo` when `!isRunning()`.
- The existing `stopPositionFor()` logic becomes unnecessary.

**Step 5: report @ 50–100 Hz**
```cpp
// every 10–20 ms:
Serial.printf("R %u %lu %ld %ld %ld %ld %u\n", lastSeq, (unsigned long)micros(),
              (long)tilt->getCurrentPosition(), (long)pan->getCurrentPosition(),
              (long)(tilt->getCurrentSpeedInMilliHz()/1000), (long)(pan->getCurrentSpeedInMilliHz()/1000), flags);
```
Keep the old `P pitch yaw` line during the transition if the host/web UI parses it.

**Step 6: protocol**
- Add `0xE0` VELOCITY: 7-bit payload with 2×21-bit signed steps/s + 7-bit seq, decoded by reusing `decodePosition()`.
- Keep the 0xA0/0xB0 key frames for manual driving by mapping them to `commandVelocity(±halfPeriodToSpeed)`. This removes the "one shared half-period for both axes" limitation.
- Host: send one VELOCITY frame per processed camera frame, compute velocity with a P(I)D on pixel error × (steps/px), and clamp it. On Linux, set the `low_latency` flag.

**Step 7 (hardware, optional, in priority order)**
1. Set the drivers to 1/16 microstepping and set MICRO=16. Only jumpers are needed, plus a correct VREF current limit.
2. Add a hall switch + magnet on pan for boot homing, and an endstop at tilt 0°.
3. Swap to TMC2209 modules with UART on GPIO16/17 (1 kΩ on TX) and use TMCStepper: `rms_current(~0.7×I_rated)`, `microsteps(16)`, `en_spreadCycle(false)` (StealthChop), `pwm_autoscale(true)`, `TPWMTHRS(0)`, which means never switching modes mid-motion.
   - For sensorless tilt homing, set `TCOOLTHRS(0xFFFFF)` and `SGTHRS` tuned per the Klipper procedure, and wire DIAG to a free GPIO.
4. Fit an AS5600 on the tilt output shaft for absolute tilt at boot and lost-step detection.

**Parameter starting points summary (current resolution, MICRO=1; multiply step-based values by MICRO):**
| Parameter | Pan | Tilt | Note |
|---|---|---|---|
| Max speed | 3000 steps/s (~640°/s) | 1500 steps/s (~820°/s) | Above ~180°/s is rarely useful for tracking; cap on the host |
| Acceleration | 10k→20k steps/s² | 5k→10k steps/s² | Today 4000 steps/s²; increase until loss of steps, back off 30% |
| Forward planning | 10 ms | 10 ms | Default 20 ms; must stay > 4 ms task period |
| Velocity deadband | 5 steps/s | 5 steps/s | `setSpeedInHz(0)` invalid → `stopMove()` |
| Watchdog | hold 100 ms, stop 250 ms | same | `stopMove()` = ramped |
| Report rate | 50–100 Hz | – | Include `micros()` and the echoed seq |
| Baud | 115200 → 460800/921600 | – | Verify the bridge chip supports it |

### Gaps
- The pseudo-code has not been compiled or tested on the rig.
- The exact FAS signatures should be checked against the installed 2.0.x headers, in particular the `setDirectionPin` third argument (`dir_change_delay_us`), `setEnablePin(pin, low_active)` and `isRunningContinuously()`.
- The acceleration and speed limits depend on the unknown motors, drivers, gear ratio and payload inertia, and must be found empirically.
