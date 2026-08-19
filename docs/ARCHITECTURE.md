# Architecture

The firmware is a layered, single-core, hard-real-time control system. Every
layer depends only on the layer below it and on the shared value types in
`ras_types.h`; nothing in the decision path depends on a concrete peripheral,
which is what lets the whole thing build and run on a host.

```
                       +-------------------------------------------+
   sensors  --->  HAL  |  I2C / SPI / UART / ADC / PWM / GPIO / TA  |
                       +---------------------+---------------------+
                                             |
                       +---------------------v---------------------+
   drivers             |  mpu6050  gps_nmea  ultrasonic  vision  motor |
                       +---------------------+---------------------+
                                             |  raw samples / measurements
                       +---------------------v---------------------+
   fusion              |  attitude_kf   nav_kf   range_kf  (kalman) |
                       +---------------------+---------------------+
                                             |  ras_perception_t snapshot
                       +---------------------v---------------------+
   decision            |            hazard_fsm (detectors +         |
                       |            debounce/latch + arbitration)   |
                       +---------------------+---------------------+
                                             |  ras_action_t
                       +---------------------v---------------------+
   actuation           |  motor driver  +  indicators  +  interlocks|
                       +-------------------------------------------+

   orchestration: scheduler (1 kHz) · health (POST/CBIT) · telemetry · log
```

## Data flow, one full loop

`perception.c` is the fusion coordinator. It owns the three Kalman filters and
turns driver output into the single `ras_perception_t` snapshot the decision
layer consumes:

- `perception_on_imu()` runs at 200 Hz: attitude predict/update, gravity
  removal to linear acceleration, vertical-jerk estimation, and a navigation
  prediction step driven by heading-rotated horizontal acceleration.
- `perception_on_gps()` runs when a fix completes: an HDOP-weighted,
  outlier-gated navigation update plus slow yaw course-aiding.
- `perception_on_range()` runs at 20 Hz: a range predict + measurement update.
- `perception_on_vision_byte()` feeds the camera co-processor stream into the
  framed parser; completed frames update the consolidated vision snapshot
  (vehicles, lane geometry, crosswalk, pedestrians).
- `perception_snapshot()` assembles nav state, obstacle estimate, best-available
  speed, battery, and a sensor-health flag at the 50 Hz control rate.

`hazard_fsm.c` consumes that snapshot and produces one `ras_action_t`. The FSM
is the safety core and is documented in [SAFETY.md](SAFETY.md).

## Scheduling

A single 1 kHz SysTick advances a tick counter; `scheduler_run()` dispatches any
due rate-group task cooperatively (run-to-completion, no preemption). Cooperative
scheduling is deliberate: for a tight control loop, deterministic ordering and
the absence of context-switch jitter matter more than the ability to preempt, and
every task is bounded and short. Each task carries a soft microsecond budget;
overruns are counted and surfaced by the health task.

| Task       | Rate    | Purpose                                             |
|------------|---------|-----------------------------------------------------|
| imu        | 200 Hz  | IMU read → attitude filter → nav prediction         |
| control    | 50 Hz   | snapshot → hazard FSM → actuation                   |
| range      | 20 Hz   | ultrasonic ping/echo → range filter                 |
| nav        | 10 Hz   | drain GPS UART → NMEA parse → nav update            |
| vision     | 20 Hz   | drain camera UART → framed ADAS parse              |
| telemetry  | 5 Hz    | build + emit the CRC-protected frame                |
| health     | 1 Hz    | CBIT, motor command watchdog                        |

## The Kalman core

`kalman.c` implements one dimension-generic linear KF (`n ≤ 4`, `m ≤ 4`) with:

- **Joseph-form** covariance update — costs one extra `n×n` multiply but keeps
  `P` symmetric positive-semidefinite when updates arrive at very different
  rates (200 Hz IMU vs ~1 Hz GPS).
- **NIS gating** — `y'S⁻¹y` is compared to a chi-square threshold; an update
  above the gate is rejected so multipath GPS or a pothole spike cannot corrupt
  the state.
- **Sequential scalar updates** (`kf_update_scalar`) for sensors that arrive at
  different instants (e.g. ultrasonic vs IR into the range filter).
- **Graceful singularity** — if the innovation covariance is singular the update
  is skipped rather than producing NaNs.

`matrix.c` provides the dense primitives (multiply, transpose-multiply, add/sub,
Gauss-Jordan inverse with partial pivoting, symmetrisation) on caller-supplied
storage. **There is no dynamic allocation anywhere in the firmware.**

## Portability seam

`hal/hal.h` is the only interface the drivers use. Two back-ends implement it:

- `hal_msp432.c` (`RAS_TARGET`) — register-level bring-up of the MCU.
- `hal_host.c` (`RAS_HOST`) — deterministic simulation with injection hooks
  (`hal_sim.h`) used by the tests and the SIL harness, plus a behavioural
  MPU-6050 register model (`sim/imu_model.c`) so the *real* driver is exercised.

This is why CI can assert on the true perception→actuation behaviour without any
hardware in the loop.
