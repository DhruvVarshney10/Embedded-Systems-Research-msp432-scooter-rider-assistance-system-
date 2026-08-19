# Hardware Interface

Target: **TI MSP432P401R** (ARM Cortex-M4F, 48 MHz, 256 KB flash, 64 KB SRAM),
e.g. the MSP-EXP432P401R LaunchPad. All peripheral assignments live in
`src/hal/hal_msp432.c` and the register map in `board/msp432p401r.h`; this
document is the human-readable summary.

> Pin choices below are a reference wiring, not a fixed PCB. They are grouped by
> the module that owns them and are easy to relocate in the HAL back-end.

## Buses and sensors

| Function            | Peripheral   | Pins                | Notes                                  |
|---------------------|--------------|---------------------|----------------------------------------|
| IMU (MPU-6050)      | eUSCI_B0 I2C | P1.6 SDA, P1.7 SCL  | 400 kHz, addr 0x68                     |
| GPS                 | eUSCI_A2 UART| P3.2 RXD, P3.3 TXD  | 9600 baud, NMEA; RX interrupt-driven   |
| Telemetry / log     | eUSCI_A0 UART| P1.2 RXD, P1.3 TXD  | 115200 baud, binary frames + text log  |
| Vision co-processor | eUSCI_A1 UART| P2.2 RXD, P2.3 TXD  | 115200 baud, framed ADAS detections    |
| Secondary SPI (SD / aux IMU) | eUSCI_B1 SPI | P5.x + CS on P5.0/5.1 | 1 MHz                          |

## Forward camera (ADAS co-processor)

Vehicle / lane / crosswalk / pedestrian detection runs on an external smart
camera (OpenMV / Pixy-class) that streams framed, CRC-protected detections over
eUSCI_A1. The MSP432 does not run the vision pipeline; it consumes the results.
See [VISION_PROTOCOL.md](VISION_PROTOCOL.md).

## Analog inputs (ADC14, 14-bit)

| Channel        | Signal            | Scaling                                    |
|----------------|-------------------|--------------------------------------------|
| HAL_ADC_BATTERY| pack voltage      | 3:1 divider → `volts × 3` in firmware      |
| HAL_ADC_IR_RANGE| analog IR range  | optional secondary rangefinder             |
| HAL_ADC_THROTTLE| rider throttle pot| 0–3.3 V mapped to 0–1 demand               |

## Ultrasonic rangefinder (HC-SR04 class)

| Signal  | Pin   | Mechanism                                        |
|---------|-------|--------------------------------------------------|
| TRIG    | P6.6  | 10 µs pulse issued by the range task             |
| ECHO    | P5.6  | Timer_A2 CCR1 both-edge capture → width → distance|

Speed of sound is temperature-compensated (`331.3 + 0.606·T` m/s). Echoes are
median-filtered before entering the range Kalman filter; out-of-band echoes
(< 3 cm or > 4 m) are discarded.

## Actuation

| Function        | Peripheral        | Pin   | Notes                              |
|-----------------|-------------------|-------|------------------------------------|
| Motor drive PWM | Timer_A0 CCR1     | P2.4  | 20 kHz, above the audible band     |
| Brake PWM       | Timer_A0 CCR2     | P2.5  | 20 kHz                             |
| Motor enable    | GPIO              | P2.6  | drive interlock                    |
| Motor direction | GPIO              | P2.7  | forward/reverse                    |
| Brake solenoid  | GPIO              | P3.0  | engaged on emergency brake         |

## Indicators

| Function     | Pin   | Behaviour                                       |
|--------------|-------|-------------------------------------------------|
| Status LED   | P1.0  | solid = nominal heartbeat                       |
| Hazard LED   | P2.0  | slow blink (info) / fast (warn) / solid (crit)  |
| Buzzer       | P3.5  | short beep (warn) / continuous (critical/fault) |

## System peripherals

- **SysTick** — 1 kHz scheduler tick from the 48 MHz core clock.
- **WDT_A** — watchdog fed each main-loop iteration; a hung loop resets the MCU.
- **RSTCTL** — reset-cause read on boot; software reset available.

## Clocking

`hal_clock_init()` selects a 48 MHz DCO for MCLK and a 12 MHz SMCLK. On silicon
the switch to 48 MHz also requires raising the core voltage (PCM) and setting
flash wait states (FLCTL); that sequence belongs in `SystemInit()` in the
startup file (provided as a weak hook) or in TI DriverLib if you swap the HAL
back-end for a DriverLib-based one.

## Building for the target

```bash
make firmware   # → build/firmware.{elf,bin,hex}
make size       # section sizes
```

Flash `build/firmware.hex` with UniFlash, OpenOCD, or the LaunchPad's XDS110.
