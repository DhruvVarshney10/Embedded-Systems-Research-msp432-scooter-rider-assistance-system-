# Vision Co-Processor Protocol

Vehicle, lane, crosswalk, and pedestrian detection run on a forward camera
module (an OpenMV / Pixy-class board, or any smart camera running the detector
network) — not on the MSP432. That module streams compact, framed, CRC-protected
detection messages to the MCU over UART at 115200 baud; `drivers/vision.c`
reassembles them one byte at a time and merges them into a single
`ras_vision_t` snapshot that the hazard state machine consumes.

Keeping perception vision off-MCU is the realistic architecture: the Cortex-M4F
runs the deterministic safety loop, while the heavy pixel work lives on a
purpose-built vision device. The firmware treats the camera as just another
sensor on a UART.

## Frame format

All multi-byte fields are little-endian.

```
+------+------+------+------+------------------+---------+---------+
| 0xAF | 0x5A | type | len  |  payload[len]    | crc_lo  | crc_hi  |
+------+------+------+------+------------------+---------+---------+
```

- `type` — message type (below).
- `len` — payload length in bytes (≤ 96).
- `crc` — CRC-16/CCITT-FALSE over `{type, len, payload}` (same routine as the
  telemetry CRC). A frame with a bad CRC is dropped and the parser resynchronises
  on the next sync word — one corrupt frame never desynchronises the stream.

## Message types and payloads

### `0x01` LANES
| Field            | Type | Units                         |
|------------------|------|-------------------------------|
| left_offset      | i16  | mm to left lane line          |
| right_offset     | i16  | mm to right lane line         |
| center_offset    | i16  | mm lateral deviation (+right) |
| heading_error    | i16  | mrad vs lane (+right)         |
| curvature        | i16  | µrad/m (1/radius, +left)      |
| departure        | u8   | 0 none · 1 left · 2 right      |
| confidence       | u8   | 0–100                         |
| valid            | u8   | 0/1                           |

### `0x02` VEHICLES
| Field       | Type | Units                    |
|-------------|------|--------------------------|
| count       | u8   | number of vehicles (≤ 6) |
| _per vehicle:_ |   |                          |
| id          | u8   | tracker id               |
| bearing     | i16  | mrad (+right)            |
| distance    | u16  | cm                       |
| closing     | i16  | cm/s (+approaching)      |
| lateral     | i16  | cm (+right of path)      |
| confidence  | u8   | 0–100                    |
| in_path     | u8   | 0/1                      |

The firmware computes each vehicle's TTC and selects the nearest in-path,
sufficiently-confident vehicle for the forward-collision detector.

### `0x03` CROSSWALK
| Field      | Type | Units      |
|------------|------|------------|
| present    | u8   | 0/1        |
| distance   | u16  | cm         |
| confidence | u8   | 0–100      |

### `0x04` PEDESTRIAN
| Field      | Type | Units          |
|------------|------|----------------|
| count      | u8   | pedestrians    |
| nearest    | u16  | cm             |
| bearing    | i16  | mrad (+right)  |
| in_path    | u8   | 0/1            |
| confidence | u8   | 0–100          |

## Liveness

Each accepted frame stamps the snapshot time. If no frame arrives within
`RAS_VISION_STALE_MS` (300 ms) the whole vision snapshot is marked invalid and
every vision-based detector stands down — the vehicle keeps running on IMU, GPS,
and ultrasonic sensing. A dead camera degrades capability; it does not fault the
system.
