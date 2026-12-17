# POLARIS

POLARIS is a 4WD rover hackathon project for detecting drivetrain disturbances and testing autonomous heading recovery. The MPU6050 is the sole sensor. The repository includes standalone diagnostics and an integrated heading-hold experiment.

## Hardware and prior work

The project uses an Arduino Uno R3, an HW-130 L293D V1 shield, four TT DC motors, and an MPU6050 over I²C. Wheel encoders are unavailable and outside the MVP. The diagnostics use USB serial.

The hardware platform and Adafruit AFMotor V1 library predate this work. The GitHub repository contained no firmware at initialization. The project owner confirmed existing rover operation. Codex AI assistance was used for this README and the sketches.

All three sketches compiled for Arduino Uno (`arduino:avr:uno`) with Arduino CLI 1.6.0 and Arduino AVR Boards 1.8.8. Warnings came from the AVR core and AFMotor library.

| Sketch | Flash | Static SRAM |
| --- | ---: | ---: |
| Motor diagnostic | 3,150 B | 199 B |
| IMU diagnostic | 7,566 B | 466 B |
| Integrated POLARIS | 12,590 B | 697 B |

A temporary, source-derived JavaScript harness passed 334 simulated logic assertions with mocked serial, motor, and time interfaces. Checks covered PID limits, matched baseline PWM, delayed fault onset across timer rollover, and shutdown logic. The harness did not execute the AVR binary. Physical validation of the new firmware remains pending.

## Motor diagnostic

Install the Arduino AVR Boards core and the [Adafruit Motor Shield V1 library](https://learn.adafruit.com/adafruit-motor-shield/library-install). The sketch is `motor_diagnostic/motor_diagnostic.ino`. Compile for Arduino Uno with `arduino-cli compile --fqbn arduino:avr:uno motor_diagnostic`.

With the rover secured and its wheels off the ground, open the serial monitor at 115200 baud and send lowercase `t`. The sketch runs once per reset and commands one motor at a time in shield order. It pulses each direction for 800 ms at PWM 160/255, with a 750 ms coast after each pulse.

| Shield output | Wheel |
| --- | --- |
| M1 | Front-left |
| M2 | Rear-left |
| M3 | Rear-right |
| M4 | Front-right |

Watch for only the reported wheel to turn and for it to reverse on the second pulse. The direction labels describe shield commands. The wheel's physical direction depends on motor wiring. The sketch leaves all motors released at the end and reports commands only.

## IMU diagnostic

With power off, wire SDA to Uno A4, SCL to A5, and connect grounds. Tie AD0 low for address `0x68`. Follow your breakout's supply and logic ratings. Use I²C level shifting if the breakout lacks 5 V-compatible I/O. Mount the IMU with its Z axis vertical.

Compile with `arduino-cli compile --fqbn arduino:avr:uno imu_diagnostic`. Open the serial monitor at 115200 baud. After reset, keep the rover stationary until `status` becomes `ok`. Calibration averages the Z bias over 200 consecutive samples, about two seconds. It checks all three gyro axes for motion, but slow, steady rotation can pass the check.

The gyro runs at ±250 °/s with a 42 Hz low-pass filter. The MPU6050 updates at 200 Hz. The Uno polls near 100 Hz and reports CSV near 10 Hz as `ms,status,z_dps,yaw_deg,dropped`. Blank fields indicate unavailable values. `dropped` counts rejected polls, including I²C failures, missing data, saturation, and gaps over 30 ms. Yaw holds across these intervals and integration resumes from a fresh sample, so any rotation during a gap is lost. Reset after an initialization error, an IMU power interruption, or to recalibrate and re-zero yaw.

Yaw is relative to startup and drifts over time. The IMU measures chassis rotation and cannot identify which individual motor failed. The IMU diagnostic does not actuate the motors.

## Integrated experiment

Compile with `arduino-cli compile --fqbn arduino:avr:uno polaris`. Use the same motor mapping and IMU wiring above. Keep the rover stationary through calibration and use a 115200 baud serial monitor. Select a mode, then send `g` to start. Send `x` to stop and release the motors. Select a mode again before each run.

| Command | Experiment |
| --- | --- |
| `1` | Healthy open-loop |
| `2` | Degraded open-loop |
| `3` | Healthy closed-loop |
| `4` | Degraded closed-loop |

Each run captures its starting heading. Closed-loop modes continuously apply bounded, slew-limited PID correction while driving forward. The downstream fault emulator reduces one motor's mixed PWM in degraded modes. The same controller runs in both closed-loop modes and receives no fault settings. The disturbance flag uses yaw rate and, during a run, heading deviation in every mode.

The sketch starts disarmed and rejects starts without a fresh, calibrated gyro reading or while the rover is turning. All modes use the same base PWM ramp and safety limits. Defaults are provisional and physically untuned. Runs stop after 4 s, on a rejected or stale sample, or at 35° heading deviation. In degraded modes the fault emulator begins at the first applicable control update at or after 1.5 s and retains 55% of M1's commanded PWM. Configure the onset in `polaris/polaris.ino`.

CSV reports at about 10 Hz, with angles, rates, and corrections in tenths as marked by `_x10`. Commanded PWM is from the mixer. Applied PWM is the post-emulation value sent to AFMotor. `run_ms` is elapsed time since start. `fault_at_ms` logs the first reduced output in run-relative milliseconds and stays at `-1` until reduction occurs. Both fields retain their final values after a stop until the next mode selection. Use the sensor status to judge whether yaw and rate are current. Gyro yaw drifts, and PWM emulation cannot diagnose or isolate physical motor failures.

For the first bench run, secure the rover with its wheels off the ground and keep a physical motor-power cutoff within reach. Use mode `1` to verify that all wheels drive forward and that `x` and the timeout release them. In mode `3`, use low PWM and rotate the chassis gently by hand while keeping clear of the wheels. With Z pointing up, positive yaw should command the left wheels faster than the right. Verify `DRIVE_DIRECTION` and `CORRECTION_SIGN` before floor tests. Tune proportional gain first, then damping and integral gain, and compare all four modes on the same surface.
