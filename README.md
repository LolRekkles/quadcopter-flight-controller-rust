# Quadcopter Flight Controller in Rust

Real-time embedded control system for a quadrotor drone, written in Rust for
the TU Delft Embedded Systems Lab. The drone runs bare-metal `no_std` firmware on
an nRF51 (Cortex-M0, 8 KB RAM). A PC-side program reads a joystick and keyboard,
sends commands over a radio dongle, and shows live telemetry.

## Features

- **Mode state machine** with safety-checked transitions: Safe, Panic, Manual,
  Calibration, Yaw control, Full control, Raw-sensor full control, Height control
  ([`common-lib/src/mode_fsm.rs`](common-lib/src/mode_fsm.rs))
- **Attitude control:** PID control of yaw, pitch and roll with motor mixing,
  tunable live from the PC
  ([`dronecode/src/control.rs`](dronecode/src/control.rs))
- **Sensor fusion:** attitude from the MPU-6050 DMP, or from raw gyro and
  accelerometer data through a Kalman filter
  ([`dronecode/src/yaw_pitch_roll.rs`](dronecode/src/yaw_pitch_roll.rs))
- **Height hold** using the barometer
- **Custom binary protocol** with Hamming SECDED encoding (corrects 1-bit,
  detects 2-bit errors) between PC and drone
  ([`common-lib/src/encoding.rs`](common-lib/src/encoding.rs))
- **Safety:** panic mode that brings the drone down safely, and heartbeat
  monitoring that triggers it if the link to the PC is lost
- **Terminal dashboard** (ratatui) with live telemetry and joystick input (gilrs)
  ([`runner/src/dashboard.rs`](runner/src/dashboard.rs))
- **Loop profiling:** per-stage timing of the control loop
  ([`profile_timings.csv`](profile_timings.csv))

## Layout

| Crate | Target | Role |
|---|---|---|
| `dronecode` | `thumbv6m-none-eabi` | Firmware running on the drone |
| `dongle-board` | `thumbv6m-none-eabi` | Radio relay between PC and drone |
| `runner` | `x86_64-unknown-linux-gnu` | Uploads firmware, reads joystick, shows dashboard |
| `common-lib` | both | Shared message encoding and mode state machine |
| `tudelft-quadrupel` | `thumbv6m-none-eabi` | Hardware support library provided by the course |

## Build and run

Needs a Rust nightly toolchain (pinned in `rust-toolchain.toml`) with the
`thumbv6m-none-eabi` target.

```bash
cargo run --release
```

This builds the drone firmware and the dongle firmware, then starts the runner,
which flashes both and opens the dashboard (see `run.sh`).

## Team

Group 40: Carmen Chezan, Vladimir Pechi, Sathya Murthy Muthuraj, Soukarya Ghosh.

The `tudelft-quadrupel` hardware library and the original project template
([docs/COURSE_TEMPLATE.md](docs/COURSE_TEMPLATE.md)) were provided by the TU
Delft course staff.
