# MSP432 Rider Assistance System (RAS)

Real-time, safety-critical firmware for a two-wheeler **rider-assistance system**
built on the **TI MSP432P401R** (ARM Cortex-M4F @ 48 MHz). It fuses a six-axis
IMU, GPS, obstacle sensors, and a forward ADAS camera through Kalman filters for live localization and
ranging, classifies road hazards with a deterministic state machine, and closes
the loop to the motor and brakes — the full **perception → decision → actuation**
path on a single microcontroller.

> The entire decision path is hardware-independent and builds/runs on a
> workstation, so the perception, fusion, hazard logic, and actuation arbitration
> are all exercised end-to-end in CI with **zero hardware** via a
> software-in-the-loop (SIL) harness and a behavioural sensor model.

---

## Highlights

- **Multi-sensor fusion over I2C / SPI / UART / ADC.** A six-axis IMU (I2C), a
  UART GPS (streaming NMEA parser), and an ultrasonic/IR rangefinder are fused by
  three purpose-built Kalman filters sharing one generic, Joseph-form,
  innovation-gated KF core:
  - **Attitude filter** — gyro-driven prediction with accelerometer correction
    and on-line gyro-bias estimation, hardened against the classic
    divergence/gate-lockout failure mode during sustained cornering.
  - **Navigation filter** — constant-acceleration model in a local tangent
    plane; IMU dead-reckons between GPS fixes, GPS updates are HDOP-weighted and
    outlier-gated, with an explicit dead-reckoning flag when the fix goes stale.
  - **Range filter** — distance + closing-rate estimation yielding a
    time-to-collision (TTC) used by the obstacle detector.
- **Forward-camera ADAS.** A vision co-processor (OpenMV / Pixy-class camera)
  streams framed, CRC-protected detections over UART; the firmware fuses
  **vehicle detection, lane detection, crosswalk / stop-line detection, and
  pedestrian detection** into the same hazard pipeline — forward-collision
  warning and pedestrian braking, lane-departure warning with an advisory steer
  nudge, and crosswalk slow-downs.
- **Hazard-classification state machine.** Independent detectors for **sharp
  turns, hard stops, road impacts, forward obstacles, forward vehicles, lane
  departures, crosswalks, and pedestrians** (plus crash and sensor-fault
  monitors), each debounced and latched, then arbitrated by a strict priority
  order into a single system mode and a concrete action vector.
- **Closed-loop actuation with automatic emergency braking.** PWM motor drive
  and a PI brake controller with anti-windup and slew limiting, wrapped in
  hardware-side interlocks: drive is cut and the brake solenoid engaged on
  E-brake, and a command watchdog fails the output stage to *braked* if the
  control loop goes quiet.
- **Deterministic real-time scheduler.** A 1 kHz tick drives rate groups
  (IMU 200 Hz, control 50 Hz, ranging 20 Hz, nav 10 Hz, telemetry 5 Hz,
  health 1 Hz) with per-task overrun accounting.
- **Safety plumbing.** Power-on self-test (POST) that refuses to arm while the
  vehicle is moving, continuous built-in test (CBIT), watchdog, CRC-16 binary
  telemetry, and an in-RAM event black box.

---

## Repository layout

```
firmware/
  include/            Public headers, mirrored by module
    ras_config.h      Every tunable constant (thresholds, gains, rates)
    ras_types.h       Shared POD types across the whole pipeline
    hal/              Hardware-abstraction facade + sim hooks
    drivers/          mpu6050, gps_nmea, ultrasonic, vision, motor
    fusion/           matrix, kalman, attitude_kf, nav_kf, range_kf
    app/              perception, hazard_fsm, scheduler, health, telemetry, ...
    util/             ring_buffer, filters, mathutil, crc, log
    sim/              behavioural IMU register model (host only)
  src/                Implementations, same tree
  board/              MSP432P401R register defs + startup + vector table
  ld/                 Linker script (256 KB flash / 64 KB RAM)
tools/
  sil_main.c          Software-in-the-loop scenario harness
tests/                Unit + integration tests (no external deps)
docs/                 Architecture, hardware, safety, telemetry
.github/workflows/    CI: host tests + SIL + cross-compiled image
```

## Building and running

The host tooling (unit tests + SIL) uses the native `gcc`; the firmware image
uses the ARM bare-metal toolchain. They are independent — you can run the full
test suite without the cross-compiler.

```bash
make test        # build and run every unit/integration test
make run-sil     # run the software-in-the-loop scenario
make firmware    # cross-compile the MSP432 image (needs arm-none-eabi-gcc)
make size        # report flash/RAM footprint of the image
```

Toolchains used in CI: `gcc` (host, `-Wall -Wextra -Werror -Wconversion`) and
`gcc-arm-none-eabi` for `-mcpu=cortex-m4 -mfloat-abi=hard -mfpu=fpv4-sp-d16`.
Current footprint: **~24 KB flash, ~7 KB RAM** — a small fraction of the part.

### What the SIL harness shows

`make run-sil` drives the real firmware (same scheduler, drivers, fusion, FSM,
and actuation) against a scripted ride — cruise, a sharp left, a rough road, a
close obstacle, a hard stop, and recovery — printing every mode transition and
the arbitrated braking/throttle output. It is the same path CI asserts on.

## How a decision is made (one control cycle)

1. **Perception** folds the latest IMU sample through the attitude filter,
   derives gravity-compensated longitudinal / lateral / vertical acceleration
   and vertical jerk, dead-reckons the navigation filter, and reads the fused
   obstacle estimate (distance, closing rate, TTC).
2. **Detectors** each map the snapshot to an instantaneous severity
   (`NONE → ADVISORY → WARNING → CRITICAL`). They are pure functions and are
   unit-tested in isolation.
3. **Debounce + latch** turn noisy per-cycle severities into stable hazard
   states: escalation is immediate, de-escalation respects a minimum dwell and
   per-hazard latch (road impacts and crashes latch for seconds).
4. **Arbitration** picks the dominant hazard by priority
   (`crash > sensor fault > obstacle > road impact > hard stop > sharp turn`),
   resolves the system mode, and builds the action vector — throttle ceiling,
   closed-loop brake demand, emergency-brake / drive-cut flags, reroute request,
   and rider-alert pattern.
5. **Actuation** applies the action through the motor/brake driver under
   hardware interlocks, and mode edges are written to the event log + telemetry.

See [`docs/SAFETY.md`](docs/SAFETY.md) for the detector thresholds and the full
mode/action truth table, [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) for the
data-flow and module contracts, [`docs/HARDWARE.md`](docs/HARDWARE.md) for the
pin map and bus assignments, and [`docs/TELEMETRY.md`](docs/TELEMETRY.md) for the
wire format.

## Testing

- **Unit** — matrix ops and KF (convergence + outlier gating), signal filters,
  CRC/ring buffer, NMEA checksum/parse, and every hazard detector.
- **Integration** — attitude leveling and roll estimation, gravity removal,
  GPS-tracking and dead-reckoning, range/TTC estimation.
- **System (SIL)** — POST arms the assembled firmware through the real IMU
  driver + behavioural register model, and a 0.3 m obstacle drives the whole
  chain to emergency braking (drive PWM zero, brake PWM high, solenoid engaged).

```bash
make test   # → ALL TESTS PASSED
```

## Design notes worth calling out

- **One KF core, three estimators.** `kalman.c` is dimension-generic
  (`n ≤ 4`, `m ≤ 4`), uses the Joseph-form covariance update to stay
  positive-semidefinite under wildly different measurement rates (200 Hz IMU vs
  ~1 Hz GPS), and gates measurements on the normalised innovation squared (NIS).
  A singular innovation covariance makes the update a no-op rather than
  poisoning the state with NaNs.
- **Attitude robustness.** A sustained corner's centripetal acceleration is
  rejected by a tight accel-trust band, the gyro-bias state is clamped to a
  physically plausible range, and a gate-lockout recovery inflates the angle
  covariance if good measurements are being rejected for too long — the specific
  failure that a naïve complementary/KF attitude estimator falls into.
- **Fail-safe actuation.** The output stage never trusts the control loop
  blindly: a command timeout latches the brake on, and E-brake cuts drive before
  it commands braking.

## License

MIT — see [LICENSE](LICENSE).

## Disclaimer

This is a portfolio/reference implementation of a safety-critical control
architecture. It has not been through the certification, hardware validation, or
road testing that a production rider-assistance system requires. Do not deploy it
on a real vehicle without that work.
