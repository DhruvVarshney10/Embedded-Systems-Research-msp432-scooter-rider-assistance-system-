# Telemetry & Event Log

## Binary frame

Telemetry is emitted over the telemetry UART at `RAS_TASK_TELEMETRY_HZ` (5 Hz)
as a fixed-layout, little-endian, CRC-16/CCITT-protected frame
(`telemetry_frame_t` in `include/app/telemetry.h`). Fixed layout + a documented
CRC makes a host decoder trivial and lets a receiver resynchronise on the magic
word.

| Field         | Type   | Units / meaning                              |
|---------------|--------|----------------------------------------------|
| magic         | u16    | `0x5241` ("RA")                              |
| version       | u8     | frame version (2)                            |
| mode          | u8     | `ras_mode_t`                                 |
| t_ms          | u32    | monotonic milliseconds                       |
| roll/pitch/yaw| i16×3  | centi-degrees                                |
| long/lat/vert | i16×3  | linear acceleration, milli-g                 |
| speed_cms     | u16    | speed, cm/s                                  |
| obstacle_cm   | u16    | fused obstacle distance, cm                  |
| ttc_cs        | i16    | time-to-collision, centi-seconds (−1 = ∞)    |
| active_mask   | u16    | bitmask of latched hazards (`RAS_HZ_BIT`)    |
| dominant      | u8     | dominant `ras_hazard_id_t`                   |
| brake_pct     | u8     | brake command, 0–100                         |
| throttle_pct  | u8     | throttle ceiling, 0–100                      |
| flags         | u8     | bit0 estop · bit1 dead-reckoning · bit2 fault · bit3 reroute |
| battery_mv    | u16    | pack voltage, mV                             |
| crc           | u16    | CRC-16/CCITT-FALSE over all preceding bytes  |

The CRC covers every byte up to (not including) the `crc` field. Verify with
`crc16_ccitt(frame, sizeof(frame) - 2)`.

## Event black box

`event_log_t` is a bounded RAM ring (`RAS_EVENT_LOG_DEPTH = 32`) of the most
recent mode transitions and hazard latches — timestamp, mode, dominant hazard,
severity, and the metric that fired it, each with a monotonic sequence number.
`event_log_dump()` returns the newest records first. It exists so a post-incident
read-out is possible with no SD card; it can be streamed out over telemetry or
read via a debugger.

## Text log

`util/log.c` provides a severity-filtered `printf`-style logger with a pluggable
byte sink (the telemetry UART on target, `stdout` under host tests) and a
freestanding float/int formatter, so no logic module link-depends on a
peripheral and the full newlib `printf` float machinery is never pulled in.
