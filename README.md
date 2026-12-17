# POLARIS

POLARIS is a 4WD rover hackathon project. The MVP targets drivetrain disturbance detection from unexpected yaw and autonomous heading recovery, using the MPU6050 as its sole sensor. This milestone provides manual motor checks and IMU telemetry. Detection and recovery are planned.

## Hardware and prior work

The project uses an Arduino Uno R3, an HW-130 L293D V1 shield, four TT DC motors, and an MPU6050 over I²C. Wheel encoders are unavailable and outside the MVP. The diagnostics use USB serial.

The hardware platform and Adafruit AFMotor V1 library predate this work. The GitHub repository contained no firmware at initialization. The project owner confirmed existing rover operation. Codex AI assistance was used for this README and the diagnostic sketches. Both sketches compile for Arduino Uno. Physical validation of the new sketches is pending.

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
