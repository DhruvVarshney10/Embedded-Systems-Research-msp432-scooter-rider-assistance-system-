# Safety Model

The hazard state machine (`app/hazard_fsm.c`) is the safety core. This document
specifies its detectors, the debounce/latch behaviour, the arbitration order,
and the resulting mode → action truth table. All numbers are the defaults in
`ras_config.h`; they are the single place tuning lives.

## Severity ladder

Every detector emits one of `NONE → ADVISORY → WARNING → CRITICAL` per cycle.
Severities are debounced into stable hazard states and arbitrated into a system
mode.

## Detectors

Each detector is a pure function of one `ras_perception_t` snapshot and is
unit-tested in isolation (`tests/test_hazard.c`).

### Sharp turn
Guarded by a minimum speed (`RAS_TURN_MIN_SPEED`, 1.5 m/s) so a stationary
handlebar movement is never a hazard.

| Condition                                             | Severity |
|-------------------------------------------------------|----------|
| yaw ≥ 1.20 rad/s **or** lat ≥ 6.0 m/s² **or** roll ≥ 0.61 rad | CRITICAL |
| yaw ≥ 0.60 rad/s **or** lat ≥ 3.5 m/s²                | WARNING  |

### Hard stop
On longitudinal deceleration (`−long_accel`).

| Condition            | Severity |
|----------------------|----------|
| decel ≥ 5.5 m/s²     | CRITICAL |
| decel ≥ 3.0 m/s²     | WARNING  |

### Road impact
On gravity-compensated vertical excursion and jerk; jerk catches a sharp pothole
edge before the peak.

| Condition                                  | Severity |
|--------------------------------------------|----------|
| \|vert\| ≥ 12 m/s² **or** \|jerk\| ≥ 350 m/s³ | CRITICAL |
| \|vert\| ≥ 6 m/s²                            | WARNING  |

### Forward obstacle
Distance and time-to-collision are OR-combined: a wall right in front is critical
even at zero closing speed, and a fast approach is critical even a metre out.

| Condition                              | Severity |
|----------------------------------------|----------|
| dist ≤ 0.45 m **or** TTC ≤ 0.90 s      | CRITICAL |
| dist ≤ 1.20 m **or** TTC ≤ 2.00 s      | WARNING  |

### Forward vehicle (camera-fused)
Uses the nearest in-path, sufficiently-confident vehicle from the vision stream.
Longer horizon than the ultrasonic obstacle detector because the camera sees
much further.

| Condition                              | Severity |
|----------------------------------------|----------|
| dist ≤ 2.5 m **or** TTC ≤ 1.4 s        | CRITICAL |
| dist ≤ 6.0 m **or** TTC ≤ 2.6 s        | WARNING  |

### Lane departure
Guarded by a minimum speed (4 m/s) and lane confidence. Tops out at **WARNING**:
a two-wheeler correction is a steering nudge + alert, never autonomous braking.

| Condition                                                   | Severity |
|-------------------------------------------------------------|----------|
| centre dev ≥ 0.85 m, crossing a line, or ≤ 0.20 m from one  | WARNING  |
| centre dev ≥ 0.55 m **or** heading error ≥ 0.14 rad         | ADVISORY |

The action carries an advisory `steer_assist` (−1 left … +1 right) proportional
to and opposing the lateral deviation, for an optional steering-assist actuator.

### Crosswalk / stop line
Guarded by a minimum speed (1.5 m/s) and confidence.

| Condition            | Severity |
|----------------------|----------|
| dist ≤ 3.0 m         | WARNING  (assisted slow-down) |
| dist ≤ 8.0 m         | ADVISORY (caution + throttle cap) |

### Pedestrian
A pedestrian in the path close ahead is the strongest vision hazard and triggers
autonomous braking.

| Condition                                | Severity |
|------------------------------------------|----------|
| in path **and** dist ≤ 3.5 m             | CRITICAL |
| dist ≤ 7.0 m                             | WARNING  |

### Crash (latching monitor)
Total specific-force magnitude ≥ 30 m/s² **or** roll ≥ 1.30 rad. Latches for
10 s.

### Sensor fault
Asserted directly from the perception health flag (IMU silent past
`RAS_SENSOR_TIMEOUT_MS`, or the I2C bus exceeding the consecutive-error limit).

## Debounce and latch

- **Escalation is immediate** once the per-severity debounce count is met
  (`RAS_DEBOUNCE_CRIT_CYCLES = 2`, `RAS_DEBOUNCE_WARN_CYCLES = 3` control
  cycles). A single noisy sample cannot trip a hazard.
- **De-escalation** requires both a minimum dwell (`RAS_HAZARD_MIN_DWELL_MS =
  300 ms`) and expiry of any per-hazard latch. Road impacts latch 2 s, crashes
  10 s. This prevents a hazard from prematurely clearing between samples.

## Arbitration

The dominant hazard is chosen by strict priority:

```
crash > sensor fault > pedestrian > forward vehicle > obstacle > crosswalk
      > road impact > hard stop > lane departure > sharp turn
```

A pedestrian in the path outranks every other hazard except a detected crash or a
sensor fault. Lane departure sits low because it never brakes — it only advises a
steering nudge — so it must never suppress a braking hazard.

The dominant hazard's severity sets the mode; braking demands from lower-priority
hazards are still merged (max) so an obstacle brake is never weakened by a
simultaneous advisory.

## Mode → action truth table

| Mode      | Trigger                          | Throttle ceiling | Brake                         | Drive | Alert    |
|-----------|----------------------------------|------------------|-------------------------------|-------|----------|
| INIT      | POST not yet passed              | 0                | off                           | cut   | INFO     |
| NOMINAL   | no hazard                        | 1.0 (full)       | off                           | on    | off      |
| CAUTION   | advisory / post-event cool-down  | 0.60             | off                           | on    | INFO     |
| WARNING   | any WARNING hazard               | 0.30             | closed-loop PI to 2.5 m/s²    | on    | WARN     |
| EMERGENCY | any CRITICAL hazard              | 0 (snap)         | closed-loop to 6.5 m/s², floored to full | cut | CRITICAL |
| FAULT     | sensor/system fault              | 0                | off (no braking we can't trust)| cut  | FAULT    |

Notes:
- **Throttle is snapped, not slewed, downward** — reducing authority is a safety
  action and is immediate. Only returning authority (a rising ceiling) is
  rate-limited for comfort.
- **Emergency braking is never slew-limited** — the brake command is applied at
  once, and drive is cut before braking is commanded.
- **FAULT deliberately does not brake autonomously**: with a sensor we cannot
  trust, the safe action is to cut drive and alert, not to command braking on
  bad data.
- On an obstacle-driven WARNING/EMERGENCY the action also raises
  `reroute_request` for the navigation layer.

## Recovery

Leaving EMERGENCY starts a cool-down (`RAS_RECOVERY_MS = 1.5 s`) during which the
system holds CAUTION rather than snapping straight back to full authority.

## Independent hardware interlocks

Beyond the FSM, the output stage enforces interlocks that hold regardless of what
the decision layer asks:

- drive PWM is forced to zero whenever drive is cut or E-brake is active;
- the brake solenoid engages on E-brake even if PWM were to fail;
- a command watchdog (`MOTOR_COMMAND_TIMEOUT_MS = 150 ms`) latches the brake on
  if the control loop stops issuing commands.
