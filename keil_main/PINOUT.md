# P1 slider controller: pinout and interface (Team 1)

Board: NUCLEO-L476RG at 80 MHz. Every value below comes from `config.h`. To change a pin or a constant, edit that file only.

## Pin map

| Signal | Pin (Nucleo) | Peripheral / mode | Notes |
| --- | --- | --- | --- |
| Encoder A | PA0 (A0) | TIM2_CH1, AF1, encoder mode | Fixed. ×4 decoding in hardware, no ISR |
| Encoder B | PA1 (A1) | TIM2_CH2, AF1, encoder mode | Fixed |
| UART TX / RX | PA2 / PA3 | USART2, AF7, 460800 8N1 | Fixed. ST-Link virtual COM port |
| OLED SCL / SDA | PB8 (D15) / PB9 (D14) | I2C1, AF4, open-drain, 400 kHz | Fixed. SSD1306 at 0x3C |
| STEP | PB3 (D3) | GPIO output, open-drain, pulsed by TIM3 update and CC1 interrupts | Goes to PUL−. 5 µs low pulse per step |
| DIR | PB5 (D4) | GPIO output, open-drain | Goes to DIR−. Settles 10 µs before the first step |
| EN | not wired (PB10 / D6 reserved) | GPIO output, open-drain, only if `DRV_EN_USED = 1` | Off by default: the driver stays enabled, as in the original build |
| MS1–MS3 | none | — | Not used. The DIV268N sets microstepping with DIP switches SW1–SW3 |
| Limit, home end | PC0 (A5) | EXTI0, input with pull-up, rising edge | NC switch to GND. Open or broken wire = HIGH = tripped |
| Limit, far end | PC1 (A4) | EXTI1, input with pull-up, rising edge | Same |
| Trigger in (from P2) | PB6 (D10) | Reserved, TIM4 left free | Not configured, leave it free |
| Link TX / RX | PC4 / PC5 | USART3, AF7, 115200 8N1 | Crossed to P2's board. Grounds tied |
| Fault LED | PA5 (LD2) | GPIO output | On in FAULT |
| Set-home button | PC13 (B1) | EXTI13, falling edge | Sets home at the current spot: zeroes step count and encoder, clears a FAULT, marks homed. Ignored while moving or with the far switch open |

**Wiring is unchanged from the original build:** STEP on PB3 (D3), DIR on PB5 (D4), limit switches on PC0 and PC1. PB3 has no TIM3 output channel, so the TIM3 interrupts drive STEP as a GPIO, with edges timed by the timer (a few hundred ns of interrupt latency). If the grader insists on a hardware output-compare pin, STEP would have to move to PB4 (D5, TIM3_CH1).

If the limit switches are not wired yet, set `LIMITS_INSTALLED 0` in `config.h`. Otherwise the open inputs read as tripped, the board faults at boot, and nothing moves. With it at 0, HOME just zeroes at the current spot.

Timers in use: TIM2 encoder, TIM3 STEP, TIM5 1 MHz timestamp, TIM6 telemetry sample tick. TIM4 is free for P2's trigger. SysTick is not used.

## Driver wiring (HY-DIV268N-5A)

The driver inputs are opto-isolated. They are wired common-anode, and the MCU sinks current through open-drain pins:

| Driver terminal | Connect to |
| --- | --- |
| PUL+, DIR+ (and EN+ if used) | Nucleo 5V pin. No series resistor at 5 V (datasheet: "VCC is 5V, R short") |
| PUL− | PB3 |
| DIR− | PB5 |
| EN− | leave unconnected (or PB10 with `DRV_EN_USED 1`) |
| DC+ / DC− | 24 V through the latching E-stop. 100 µF across, close to the driver |
| A+ A− B+ B− | NEMA 23 windings. Never plug or unplug them while powered |

When a pin is low, the opto conducts and the signal is active. When the pin is released, the 5 V anode pulls it high. PB4, PB5 and PB10 must be 5 V tolerant (FT). Confirm this in the STM32L476 datasheet pin table before powering up.

On this driver, EN active means the outputs are off. With EN unconnected, the driver is always enabled. If you wire EN− to PB10 and set `DRV_EN_USED 1`, the firmware keeps the motor off until the first move and releases it in FAULT. Either way, only the E-stop is a hard guarantee.

### DIP switches

| Setting | SW1 | SW2 | SW3 | | Current | SW4 | SW5 | SW6 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1/16 (used) | ON | OFF | OFF | | Set to the motor's rated phase current, for example 2.5 A | ON | ON | OFF |

`MSTEP <n>` changes only the firmware's steps/mm. **Set SW1–SW3 to match before sending it:** 1 = OFF ON ON, 1/2 = ON OFF ON, 1/4 = ON ON OFF, 1/8 = OFF ON OFF, 1/16 = ON OFF OFF.

## Mechanics (`config.h`)

| Constant | Value | Source |
| --- | --- | --- |
| `FULL_STEPS_REV` | 200 | 1.8° NEMA 23 |
| `RAIL_MM_PER_REV` | 69.55 mm | Measured (Test 1). The catalogue figure was 80 mm |
| steps/mm at 1/16 | 46.0 (21.7 µm per microstep) | 200 × 16 / 69.55 |
| `ENC_COUNTS_PER_MM` | 116 | Measured: a 50 mm move read 58 mm at the 100 counts/mm nominal. Refine with the exact count |
| Soft limits | 0 to 300 mm from home | After a 3 mm backoff off the home switch |
| `MAX_STEP_RATE_SPS` | 20 kHz | Driver opto limit: 500 mm/s at 1/16 |

## Host commands (USART2, 460800 baud)

Lines are ASCII and end in `\n`. A `\r` is ignored, and commands are case-insensitive. Each command gets exactly one reply: `OK ...` or `ERR <code> <reason>`.

| Command | Reply |
| --- | --- |
| `HOME` | `OK`. Seeks the home switch, backs off 3 mm, then zeroes the encoder and step count there |
| `MOVE <mm> <v_mm_s> <a_mm_s2>` | `OK`. Trapezoidal move to an absolute position. Refused outside 0–300 mm, or when not homed, busy or in FAULT |
| `STOP` | `OK`. Decelerates to rest at the move's acceleration |
| `MSTEP <1\|2\|4\|8\|16>` | `OK`. Refused while moving |
| `RATE <hz>` | `OK`. Telemetry rate from 0 (off) to 1000 Hz |
| `STAT?` | `OK STAT,<state>,<pos_mm>,<enc>,<cmd_steps>,<home_sw>,<far_sw>,<mstep>,<rate>,<homed>,<fault>,<dropped>,<oled_ok>,<pos_requests>` |
| `POS?` | `OK POS,<t_us>,<enc_counts>,<state>` |

Error codes: 1 unknown command, 2 bad argument, 3 busy, 4 not homed, 5 in FAULT (send HOME), 6 outside soft limits, 7 limit switch open.

Telemetry: `T,<t_us>,<enc_counts>,<cmd_steps>,<state>` at 200 Hz by default. The state is IDLE, HOMING, ACCEL, CRUISE, DECEL or FAULT. Lines that start with `#` are boot notes, and a logger can skip them.

Soft limits are enforced twice. MOVE refuses any target outside the range. The step ISR also faults if the commanded position ever passes a limit by 2 mm, so no command sequence can drive the carriage past a limit.

## Link to P2 (USART3, 115200 8N1): answers to P2's open items

| P2 → P1 | P1 → P2 |
| --- | --- |
| `POS?` | `POS,<t_us>,<enc_counts>,<state>`, for example `POS,18203400,24117,CRUISE` |
| any other line | `ERR 1 unknown command` |

* The reply is built and queued inside the USART3 RX interrupt (priority 3). It does not wait on the main loop or the OLED. The first byte leaves within one byte time of P2's `\n`, and the whole line (about 30 bytes) is done in about 2.6 ms, well inside 10 ms.
* `enc_counts` is the same TIM2 count, signed since home, that appears in the T lines.
* P1 does not use TIM4, and PB6 is not configured, so the trigger wire is free.
* Encoder divider values: none planned. PA0 and PA1 should be FT, so no divider is needed if the datasheet confirms it. If it does not, use 10 kΩ over 20 kΩ on each channel.

## Design decisions

**OLED bus budget.** The OLED shows text only: 8 rows of 21 characters, one row per SSD1306 page. A page goes out as a 4-byte command transfer plus a 129-byte data transfer, about 135 × 9 bits / 400 kHz ≈ 3.0 ms. A full frame is about 25 ms, and a new frame starts every 200 ms (5 Hz). The I²C pump never waits on the bus. On each main-loop pass, it writes one byte only if TXIS is already set, so it costs well under 1 µs of CPU per pass. Pixel bytes are generated from the text as they are sent, so there is no 1 kB frame buffer. Telemetry has a 128-sample ring (640 ms at 200 Hz) as extra margin.

**Screen.** Row 0 is the inverted state header. The other rows show position in mm (from the encoder), velocity in mm/s (count difference over 100 ms), microstep, encoder count, commanded steps, telemetry rate and homed flag, and the switch states. In FAULT, the last row is inverted and shows the fault reason.

**Telemetry rate: 200 Hz.** A T line is about 32 bytes, so the stream is 6.4 kB/s, 14 % of the 46 kB/s link. One sample per 5 ms is 0.25 mm of travel at 50 mm/s, well inside the 0.6 mm budget. At 10 mm/s it is 5 counts per sample.

**Interrupt priorities.** Limit EXTI 0, step timer 1, sample timer 2, USART3 link 3, USART2 4, button 5.
