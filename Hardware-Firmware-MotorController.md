# Hardware — Firmware — Motor Controller

**File**: [`hardware/firmware/motor_controller/motor_controller.ino`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino) (315 lines)
**MCU**: ESP32 (Xtensa LX6 dual-core, 240 MHz)

The motor controller is the sole bridge between `allocator.py` on the host and Gregor's four DC motors. It is intentionally minimal: one 8-byte command triggers one 8-byte response; all heavy computation (kinematics, EKF, trajectory planning) stays on the host.

The [Allocator Protocol](Allocator-Protocol) page documents the wire format from the host's perspective. This page documents the firmware implementation.

See also: [Encoder Firmware](Hardware-Firmware-Encoder) (sibling sketch, different MCU).

---

## Architecture overview

```mermaid
graph TB
    subgraph ISR["Interrupt context (IRAM)"]
        I0["motorISR0<br>M1 encoder"]
        I1["motorISR1<br>M2 encoder"]
        I2["motorISR2<br>M3 encoder"]
        I3["motorISR3<br>M4 encoder"]
    end

    subgraph LOOP["loop() — main context"]
        U["updateRPM()<br>EMA + timeout"]
        R["runUART()<br>state machine"]
        W["Watchdog check<br>200 ms"]
        B["Battery cache<br>every 5 ms"]
    end

    subgraph HW["Hardware peripherals"]
        ENC["Hall-effect encoders<br>GPIO rising edge"]
        PWM["ledc PWM<br>20 kHz / 10-bit"]
        ADC["ADC pin 13<br>battery divider"]
        UART["UART0 (USB)<br>921600 baud"]
    end

    ENC -->|"rising edge"| ISR
    ISR -->|"volatile period_us"| U
    U -->|"rpm[4]"| R
    R -->|"8-byte response"| UART
    R -->|"ledcWrite"| PWM
    ADC -->|"analogRead × 4"| B
    B -->|"cached_battery"| R
    W -->|"stopAllMotors"| PWM

    style ISR fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style LOOP fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style HW fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
```

<!-- Sources: motor_controller.ino:107-122 (ISR macro), :162-182 (updateRPM), :211-266 (runUART), :299-315 (loop) -->

The key design constraint is deterministic response latency. Every `loop()` iteration processes at most one incoming packet and emits exactly one response. Battery sampling is decoupled from the response path via a 5 ms cache.

---

## Configuration constants

| Constant | Value | Meaning | Source |
|---|---|---|---|
| `UART_BAUDRATE` | 921600 | baud on USB-CDC or UART2 | [line 34](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L34) |
| `PWM_FREQ` | 20 000 Hz | above audible range; reduces motor whine | [line 44](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L44) |
| `PWM_RESOLUTION` | 10 bit (0–1023) | `PWM_MAX = 1023` | [lines 45–46](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L45-L46) |
| `PPR` | 270 | encoder pulses per revolution | [line 49](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L49) |
| `FEEDBACK_TIMEOUT_US` | 6 000 µs | stall / zero-speed detection threshold | [line 50](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L50) |
| `DEBOUNCE_MIN_US` | 50 µs | minimum valid pulse period | [line 51](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L51) |
| `EMA_ALPHA` | 0.4 | RPM filter responsiveness | [line 55](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L55) |
| `WATCHDOG_MS` | 200 ms | comms loss → motors stop | [line 60](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L60) |
| `BATTERY_UPDATE_MS` | 5 ms | cache refresh cadence | [line 77](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L77) |

---

## Motor pin map

| Motor | Position | Dir pin | PWM pin | Sig (encoder) pin | Invert dir |
|---|---|---|---|---|---|
| M1 | Rear-right | 21 | 22 | 23 | Yes |
| M2 | Rear-left | 18 | 2 | 19 | No |
| M3 | Front-right | 14 | 12 | 27 | No |
| M4 | Front-left | 25 | 26 | 33 | Yes |

<!-- Source: motor_controller.ino:88-93 -->

Source: [`motor_controller.ino:88–93`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L88-L93).

The `invert_dir` flag accounts for motors mounted in mirrored orientations. The logical direction from the host protocol (1 = forward) is XOR'd with this flag before writing the direction GPIO.

---

## 4-motor ISR architecture — `DEFINE_MOTOR_ISR(N)`

`attachInterrupt()` requires a distinct function symbol for each interrupt source — it cannot take a parameter. The naive solution (four hand-written ISRs) duplicates the debounce logic in four places. Any future change (e.g. adjusting `DEBOUNCE_MIN_US`) must be applied in four identical locations.

The firmware uses a C preprocessor macro to generate four distinct symbols from one implementation:

<!-- Source: motor_controller.ino:111-122 -->
```c
#define DEFINE_MOTOR_ISR(N)                                                \
  void IRAM_ATTR motorISR##N() {                                           \
    uint32_t now = micros();                                               \
    uint32_t p = now - motors[N].last_rise_us;                             \
    if (p > DEBOUNCE_MIN_US && p < DEBOUNCE_MAX_US) motors[N].period_us = p; \
    motors[N].last_rise_us = now;                                          \
  }

DEFINE_MOTOR_ISR(0)
DEFINE_MOTOR_ISR(1)
DEFINE_MOTOR_ISR(2)
DEFINE_MOTOR_ISR(3)
```

Source: [`motor_controller.ino:111–122`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L111-L122).

`IRAM_ATTR` places each ISR in IRAM so it executes even when the flash cache is busy. The debounce window rejects pulses shorter than `DEBOUNCE_MIN_US` (50 µs, corresponding to >11 000 RPM) and longer than `DEBOUNCE_MAX_US` (4× the timeout, i.e. 24 ms) as mechanical bounce or transient noise.

### Lock-free volatile reads on Xtensa LX6

The ISR writes `last_rise_us` and `period_us` as `volatile uint32_t`. The `loop()` context reads them without a mutex. The comment in the source is the rationale:

> *"No locks needed: loop() is the sole reader of ema_period_us / rpm, and 32-bit aligned volatile reads are atomic on Xtensa LX6."*

Source: [`motor_controller.ino:107–108`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L107-L108).

The Xtensa LX6 load/store instructions for naturally-aligned 32-bit operands are single-cycle and non-interruptible. A 32-bit volatile write from the ISR will either be fully visible or fully invisible to `loop()` — there is no torn read. The two fields (`last_rise_us` and `period_us`) are independent: `loop()` copies both with `uint32_t last_rise = motors[i].last_rise_us` and `uint32_t period = motors[i].period_us` at [`motor_controller.ino:165–166`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L165-L166) before using either.

---

## PWM inversion

The H-bridge used on Gregor stops a motor when both direction inputs are simultaneously high. The ESP32 `ledc` peripheral produces a high-level duty cycle: `ledcWrite(pin, 1023)` = always high, `ledcWrite(pin, 0)` = always low. To hold both H-bridge inputs high (motor stopped), the firmware needs duty 100% at speed = 0:

<!-- Source: motor_controller.ino:129-131 -->
```c
// PWM is inverted: 0 speed -> full PWM_MAX (stopped).
int duty = ((255 - speed) * PWM_MAX) / 255;
ledcWrite(MOTOR_CONFIG[id].pwm_pin, duty);
```

Source: [`motor_controller.ino:129–131`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L129-L131).

The mapping: `speed=0` → `duty=PWM_MAX=1023` (full high, motor stopped); `speed=255` → `duty=0` (full low, full drive). The `(255 - speed)` inversion means the host sends a natural 0=stop, 255=full-speed command byte.

---

## Battery ADC pipeline

Battery voltage arrives on pin 13 through a resistor divider with R1 = 100 kΩ (to ground) and R2 = 470 kΩ (to battery), giving:

```
ratio = R1 / (R1 + R2) = 100 / 570 ≈ 0.17544
```

Source: [`motor_controller.ino:38`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L38).

The `readBattery()` function walks four steps:

```mermaid
flowchart LR
    S1["4× analogRead<br>sum / 4"]
    S2["Scale to Vref<br>(raw / 4095) × 3.3 V"]
    S3["Undo divider<br>v_meas / 0.17544"]
    S4["Apply cal factor<br>× (16/10)"]
    S5["Wire byte<br>v_batt × 255/16"]

    S1 --> S2 --> S3 --> S4 --> S5

    style S1 fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style S2 fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style S3 fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style S4 fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style S5 fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
```

<!-- Sources: motor_controller.ino:152-158 -->

Source: [`motor_controller.ino:152–158`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L152-L158).

**Step 1 — Oversampling.** Four `analogRead()` calls are averaged. This is simple oversampling (not noise-gain oversampling): it reduces single-sample quantization noise and ADC noise by averaging, at the cost of 4× measurement time. The four samples are blocking; they run on the 5 ms battery cache path, not the UART response path.

**Step 2 — ADC → volts.** The ESP32 ADC is 12-bit (0–4095). With `ADC_ATTENDB_MAX` attenuation the full-scale input is 3.3 V. `(sum / 4) / 4095.0 * 3.3` gives the voltage at the ADC pin.

**Step 3 — Divider inversion.** Dividing by `VOLTAGE_DIVIDER_RATIO = 0.17544` recovers the battery-side voltage: `v_meas / 0.17544 ≈ v_meas × 5.7`.

**Step 4 — Empirical calibration.** `ADC_CAL_FACTOR = 16.0 / 10.0 = 1.6`. The ESP32 ADC has documented non-linearity at full-scale; the factor was derived empirically by comparing `readBattery()` output against a bench multimeter reading. Source: [`motor_controller.ino:40`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L40) (comment: "empirical non-linearity correction").

**Step 5 — Wire encoding.** `v_batt * (255.0 / 16.0)` maps 0–16 V to 0–255 for the single response byte. The host decodes with the inverse: `byte / 255.0 * 16.0`.

---

## RPM update and EMA filter

`updateRPM()` runs every `loop()` iteration. For each motor it:

1. Reads `last_rise_us` and `period_us` from volatile storage (lock-free, see above).
2. Checks if the motor has stalled: `period == 0` or `now - last_rise > FEEDBACK_TIMEOUT_US`. If stalled → `ema_period_us = 0`, `rpm = 0`.
3. On the first non-zero pulse, **seeds the EMA directly** rather than pulling from the initial 0: `ema_period_us = (float)period`. Source: [`motor_controller.ino:172–173`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L172-L173). Without seeding, the filter's first sample would be a weighted average of 0 and the true period, creating a spurious low-RPM transient at startup.
4. Subsequent samples apply EMA: `ema = α × period + (1 − α) × ema`, with α = 0.4.
5. Converts filtered period to RPM: `60 000 000 µs/min ÷ (ema_period_us × PPR)`.

Source: [`motor_controller.ino:162–182`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L162-L182).

The timeout `FEEDBACK_TIMEOUT_US = 6000 µs` corresponds to a minimum measurable speed of:

```
RPM_min = 60 000 000 / (6000 × 270) ≈ 37 RPM
```

Slower than 37 RPM is reported as 0. This is intentional: at very low speed the encoder period variance dominates, making RPM estimates unreliable.

---

## UART state machine

```mermaid
stateDiagram-v2
    [*] --> WAIT_START

    WAIT_START --> WAIT_START : byte ≠ 0x55
    WAIT_START --> COLLECT : byte = 0x55\nrx_buf[0]=byte, rx_count=1

    COLLECT --> COLLECT : rx_count < 8\nappend byte
    COLLECT --> CRC_CHECK : rx_count = 8

    CRC_CHECK --> DISPATCH : CRC OK\nlast_valid_ms = now\nwatchdog_fired = false
    CRC_CHECK --> WAIT_START : CRC fail\nflush FIFO\nsend STATUS_CHECKSUM_ERR

    DISPATCH --> WAIT_START : send response
```

<!-- Sources: motor_controller.ino:192-196 (state enum, vars), :211-265 (runUART) -->

Source: [`motor_controller.ino:192–266`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L192-L266).

**WAIT_START**: Scans the FIFO byte-by-byte until it sees `0x55` (the `START_BYTE`). Any other byte is silently discarded. This means the framing is self-synchronizing: a partially-received packet or stray byte is discarded without error.

**COLLECT**: Accumulates bytes into `rx_buf[]` until `rx_count == PACKET_SIZE (8)`. The transition resets `uart_state = WAIT_START` and `rx_count = 0` before the CRC check — so any early `return` or `break` leaves the machine in the correct state for the next packet.

**CRC mismatch handling.** The comment in the source explains the rationale for FIFO flush:

> *"Flush the FIFO before responding — a 0x55 byte inside the corrupted packet (or the next in-flight packet) would be picked up as a false start byte, cascading misalignment into the next frames."*

Source: [`motor_controller.ino:230–233`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L230-L233).

After the flush, `STATUS_CHECKSUM_ERR (0x02)` is sent and `runUART()` breaks out of the drain loop for this iteration. The host can retry immediately.

**One packet per drain pass.** The `break` at [`motor_controller.ino:264`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L264) ensures at most one command is processed per `loop()` call. Without it, a burst of packets would stall the RPM update and watchdog checks for an unbounded time.

---

## Command dispatch

| Command byte | Name | Effect | Source |
|---|---|---|---|
| `0x01` | `CMD_SET_ALL` | `setMotor(i, speed, dir)` for all 4 motors | [lines 245–251](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L245-L251) |
| `0x02` | `CMD_STOP_ALL` | `stopAllMotors()` | [lines 252–253](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L252-L253) |
| `0xFF` | `CMD_PING` | no-op; response carries current telemetry | [lines 254–255](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L254-L255) |
| other | — | `STATUS_INVALID_CMD (0x01)` returned | [lines 258–259](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L258-L259) |

Every path calls `sendResponse()`. The response carries current RPM for all four motors, battery byte, and the status code. Source: [`motor_controller.ino:201–208`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L201-L208).

---

## Comms watchdog

<!-- Source: motor_controller.ino:57-60, :305-308 -->
```c
// Comms watchdog — stop motors if no valid packet within this window.
// Must be >= 3-5x the host's inter-packet interval. Too short and the watchdog
// fires between packets, keeping motors stopped.
#define WATCHDOG_MS 200
```

Source: [`motor_controller.ino:57–60`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L57-L60).

`last_valid_ms` is updated on every successful CRC pass. If `millis() - last_valid_ms > 200` and `watchdog_fired == false`, `stopAllMotors()` is called and `watchdog_fired` is set — the stop fires once, not every iteration. The flag is cleared on the next valid packet.

At the host's typical 50 Hz command rate (20 ms inter-packet), 200 ms is 10 inter-packet intervals. The comment explains why the threshold must be at least 3–5×: OS scheduling jitter and USB CDC latency can delay packets by 10–50 ms even under normal operation. A threshold too close to the inter-packet interval would false-fire.

---

## Battery cache refresh strategy

`analogRead()` is a blocking call on the ESP32 — it blocks for roughly 50–100 µs per sample. Four samples take ~200–400 µs. Calling `readBattery()` on every `loop()` iteration would add hundreds of microseconds to every UART round-trip.

The solution is a 5 ms periodic cache:

<!-- Source: motor_controller.ino:310-313 -->
```c
if (now_ms >= battery_next_ms) {
    battery_next_ms = now_ms + BATTERY_UPDATE_MS;
    cached_battery = readBattery();
}
```

Source: [`motor_controller.ino:310–313`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L310-L313).

`sendResponse()` uses `cached_battery` directly. Battery voltage changes on a timescale of seconds; 5 ms staleness is invisible. The cache refresh happens after the UART drain pass in each `loop()` iteration, so the blocking read never lands on the response hot-path.

---

## CRC-8/MAXIM

The firmware uses CRC-8 with polynomial `0x31` (MAXIM/Dallas variant), initialized to `0x00`. The CRC covers bytes 0–6 of the 8-byte packet; byte 7 is the CRC itself.

<!-- Source: motor_controller.ino:140-148 -->
```c
uint8_t crc8(const uint8_t* data, int len) {
  uint8_t crc = 0x00;
  for (int i = 0; i < len; i++) {
    crc ^= data[i];
    for (int j = 0; j < 8; j++)
      crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : (crc << 1);
  }
  return crc;
}
```

Source: [`motor_controller.ino:140–148`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L140-L148).

**Note**: The encoder sketch uses poly `0x07` (CRC-8/SMBUS). These are per-link choices, not a project-wide constant. Do not assume the same CRC variant across both firmwares. See [Encoder Firmware — CRC-8](Hardware-Firmware-Encoder#crc-8-poly-0x07) for the encoder's CRC.

---

## `setup()` sequence

```mermaid
sequenceDiagram
    autonumber
    participant S as setup()
    participant GPIO as GPIO / ledc
    participant ISR as attachInterrupt
    participant ADC as ADC
    participant UART as UARTComm

    S->>GPIO: pinMode(dir_pin, OUTPUT) × 4
    S->>GPIO: pinMode(sig_pin, INPUT_PULLUP) × 4
    S->>GPIO: ledcAttach(pwm_pin, 20kHz, 10bit) × 4
    S->>GPIO: ledcWrite(pwm_pin, PWM_MAX=1023) — motors held stopped
    S->>ISR: attachInterrupt(sig_pin, motorISRN, RISING) × 4
    S->>ADC: analogReadResolution(12)
    S->>ADC: analogSetAttenuation(ADC_ATTENDB_MAX)
    S->>UART: begin(921600)
    S->>UART: setRxFIFOFull(1)
    S->>UART: setRxTimeout(2)
    S->>S: last_valid_ms = millis()
```

<!-- Sources: motor_controller.ino:270-297 -->

Source: [`motor_controller.ino:270–297`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L270-L297).

**`ledcWrite(pwm_pin, PWM_MAX)` in setup.** Because PWM is inverted, writing `PWM_MAX` at startup holds all motors stopped before any UART command arrives.

**`setRxFIFOFull(1)`**: Sets the UART hardware FIFO threshold to 1 byte. The interrupt fires (and the CPU wakes from any light-sleep state) as soon as the first byte of a packet arrives, minimizing packet latency.

**`setRxTimeout(2)`**: After the last received byte, if no further bytes arrive within 2 symbol times (~174 µs at 921 600 baud), the UART hardware raises an RX-timeout event. This causes partially-received packets to be flushed from the software FIFO so they do not block the state machine indefinitely.

---

## Main `loop()` — four sequential phases

```mermaid
flowchart TD
    A["updateRPM()<br>read volatile, apply EMA, compute RPM"]
    B["runUART()<br>drain FIFO, parse 1 packet, send response"]
    C{"watchdog_fired?<br>millis - last_valid > 200 ms?"}
    D["stopAllMotors()<br>watchdog_fired = true"]
    E{"battery cache<br>expired?"}
    F["readBattery()<br>update cached_battery"]
    G["next iteration"]

    A --> B --> C
    C -->|"no — or already fired"| E
    C -->|"yes"| D --> E
    E -->|"yes"| F --> G
    E -->|"no"| G

    style A fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style B fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style C fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style D fill:#4a2e2e,stroke:#d45b5b,color:#e0e0e0
    style E fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style F fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style G fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
```

<!-- Sources: motor_controller.ino:301-315 -->

Source: [`motor_controller.ino:301–315`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L301-L315).

Phase order is deliberate: RPM is updated before `runUART()` so the response always carries the freshest values computed this iteration. Watchdog and battery cache run after UART so they never add latency to the response path.

---

## Related pages

| Page | Relation |
|---|---|
| [Allocator Protocol](Allocator-Protocol) | wire protocol implemented by this firmware |
| [Hardware Firmware](Hardware-Firmware) | index — both ESP32 sketches, pin maps, flashing |
| [Hardware Firmware Encoder](Hardware-Firmware-Encoder) | sibling sketch on ESP32-C3; different CRC variant |
| [Lidar3D Overview](Lidar3D-Overview) | encoder consumer; not directly related to motor controller |
