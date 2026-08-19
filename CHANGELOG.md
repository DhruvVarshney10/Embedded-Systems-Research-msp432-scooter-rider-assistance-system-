# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/) and the project uses
[Semantic Versioning](https://semver.org/).

## [1.1.0] - 2025

### Added
- Forward-camera ADAS subsystem: a `vision` driver parsing framed, CRC-protected
  detection messages (vehicles, lane geometry, crosswalks, pedestrians) from an
  off-MCU vision co-processor over a dedicated UART (eUSCI_A1), consolidated into
  one `ras_vision_t` snapshot with staleness handling.
- Four new hazard detectors wired into the state machine: forward-vehicle
  collision (distance/TTC), lane departure (WARNING-capped, with an advisory
  `steer_assist` output), crosswalk / stop-line, and pedestrian (autonomous
  braking when in-path). Priority order updated so a pedestrian outranks all but
  crash and sensor faults, and lane departure never suppresses a braking hazard.
- `test_vision` suite (frame CRC/resync, per-message decode, nearest-in-path,
  staleness, and each detector) and vision scenarios in the SIL harness.
- `docs/VISION_PROTOCOL.md` documenting the camera co-processor wire format.

## [1.0.0] - 2025

### Added
- Hardware abstraction layer for the MSP432P401R with a register-level target
  back-end (I2C, SPI, UART, ADC14, Timer_A PWM/capture, WDT, DIO) and a host
  simulation back-end for tests and SIL.
- Generic Joseph-form Kalman filter core with innovation (NIS) gating, plus the
  attitude, navigation, and range estimators built on it.
- MPU-6050 IMU driver with bias calibration and mounting-aware axis remap.
- Streaming NMEA-0183 GPS parser (RMC + GGA) with checksum validation.
- Ultrasonic rangefinder driver with median pre-filtering; PWM/GPIO motor and
  brake output stage with a command watchdog.
- Hazard-classification state machine: sharp-turn, hard-stop, road-impact,
  obstacle, crash, and sensor-fault detectors with debounce, latching, and
  priority arbitration into a single action vector.
- Closed-loop PI brake controller with anti-windup and slew limiting; automatic
  emergency braking with hardware interlocks.
- 1 kHz cooperative rate-group scheduler with overrun accounting.
- POST/CBIT health monitoring, CRC-16 binary telemetry, and an in-RAM event log.
- Unit, integration, and software-in-the-loop test suites; CI building host
  tests, the SIL harness, and the cross-compiled firmware image.

### Fixed
- Attitude-filter divergence and innovation-gate lockout during sustained
  cornering (centripetal acceleration mistaken for gravity tilt): tightened the
  accel-trust band, clamped the gyro-bias state, and added covariance-inflation
  recovery.
