# Hardware — Firmware — Encoder

**File**: [`hardware/firmware/encoder/encoder.ino`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino) (164 lines)
**MCU**: ESP32-C3 (RISC-V, 160 MHz single-core)

The encoder sketch reads the 270° rotary potentiometer that tracks Gregor's lidar tilt angle. It converts the wiper voltage to a calibrated angle in centi-degrees and transmits 7-byte framed packets at a fixed 200 Hz rate over UART. The consumer is `lidar3d.py`'s `UartAngleReader`. See [Lidar3D Overview](Lidar3D-Overview) for how packets are used.

See also: [Motor Controller Firmware](Hardware-Firmware-MotorController) (sibling sketch, ESP32 LX6, different CRC variant).

---

## Why ESP32-C3, not the same ESP32 as the motor controller

The motor controller runs on an ESP32 (Xtensa LX6, dual-core). The encoder sketch runs on an ESP32-C3 (RISC-V, single-core). The C3 is used here for two reasons:

1. **UART TX-only connection.** The encoder only transmits — it never receives commands. The C3's single `Serial1` instance configured with `UART_TX_PIN=20` and `RX=-1` is sufficient. Source: [`encoder.ino:102`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L102) (`Serial1.begin(UART_BAUD, SERIAL_8N1, -1, UART_TX_PIN)`).
2. **No ISR requirements.** The encoder does not need the Xtensa-specific `IRAM_ATTR` ISRs or the dual-core architecture of the LX6. The simpler C3 suffices.

The `setup()` comment notes that `Serial` (USB-CDC, pin default) is also opened at 115200 for boot diagnostics. Source: [`encoder.ino:101`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L101).

---

## Architecture overview

```mermaid
graph LR
    subgraph ADC["ADC reads (every loop)"]
        W["PIN_WIPER=2<br>pot wiper"]
        G["PIN_GND=0<br>pot low end"]
        V["PIN_VCC=4<br>pot high end"]
    end

    subgraph CAL["Ref calibration<br>(boot + every 5 s)"]
        RC["calibrateRef()<br>256-sample avg"]
    end

    subgraph FILTER["Signal processing"]
        TM["readTrimmedMeanMv()<br>32 samples, drop 4+4"]
        EMA["Q15 EMA<br>α ≈ 0.20"]
    end

    subgraph OUT["Output"]
        ANG["Angle mapping<br>(rel × 27000) / span"]
        PKT["Packet assembly<br>7 bytes @ 200 Hz"]
        PWM2["PWM mirror<br>PIN 8, 1 kHz"]
        UART2["Serial1 TX<br>pin 20, 921600 baud"]
    end

    G --> RC
    V --> RC
    RC -->|"refGndMv, refVccMv"| ANG
    W --> TM --> EMA --> ANG
    ANG --> PKT --> UART2
    EMA --> PWM2

    style ADC fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style CAL fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style FILTER fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style OUT fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
```

<!-- Sources: encoder.ino:9-14 (pins), :85-96 (recalibrateRefs), :74-83 (readTrimmedMeanMv), :131-137 (EMA), :140-147 (angle + PWM), :151-163 (packet + UART) -->

---

## Pin map

| Pin | Constant | Role | Source |
|---|---|---|---|
| GPIO 8 | `PWM_PIN` | PWM mirror output (1 kHz, 12-bit) | [line 10](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L10) |
| GPIO 2 | `PIN_WIPER` | ADC — potentiometer wiper | [line 11](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L11) |
| GPIO 0 | `PIN_GND` | ADC — potentiometer ground reference | [line 12](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L12) |
| GPIO 4 | `PIN_VCC` | ADC — potentiometer supply reference | [line 13](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L13) |
| GPIO 20 | `UART_TX_PIN` | UART1 TX → Raspberry Pi serial RX | [line 14](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L14) |

All three ADC pins use 11 dB attenuation (`ADC_11db`), giving a 0–3.3 V effective input range. Source: [`encoder.ino:105–107`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L105-L107).

---

## Reference auto-calibration

The potentiometer's ground and supply rails connect to `PIN_GND` and `PIN_VCC`. Rather than assuming these are exactly 0 V and 3.3 V, the firmware measures them through the same ADC path as the wiper.

This matters because:
- The ESP32-C3 ADC reference is ratiometric but not perfectly stable with temperature or supply voltage.
- `analogReadMilliVolts()` applies the chip's internal calibration (eFuse-based), but the pot supply may not be exactly 3.3 V.
- Measuring GND and VCC pins through the ADC yields the actual span in millivolts as seen by the converter, not a assumed value.

The calibration routine averages 256 samples per pin:

<!-- Source: encoder.ino:85-96 -->
```c
static void recalibrateRefs() {
    refGndMv = calibrateRef(PIN_GND);
    refVccMv = calibrateRef(PIN_VCC);
    if (refVccMv <= refGndMv) refVccMv = refGndMv + 1;  // guard div/0
}
```

Source: [`encoder.ino:92–96`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L92-L96).

The guard `refVccMv = refGndMv + 1` prevents a divide-by-zero in the angle mapping if the references converge (e.g. a power fault). Calibration runs at boot (`delay(50)` first, to let ADC settle) and every 5 s thereafter. Source: [`encoder.ino:111–113`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L111-L113) (boot) and [`encoder.ino:123–126`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L123-L126) (periodic).

---

## Trimmed-mean ADC sampling

Every loop iteration reads the wiper through `readTrimmedMeanMv()`:

1. Take 32 raw `analogReadMilliVolts()` samples into a buffer.
2. Sort with `qsort`.
3. Drop the 4 lowest and 4 highest values (`TRIM_EACH_SIDE = 4`).
4. Average the middle 24.

<!-- Source: encoder.ino:74-83 -->
```c
static uint16_t readTrimmedMeanMv(uint8_t pin) {
    uint16_t buf[SAMPLE_N];
    for (uint8_t i = 0; i < SAMPLE_N; i++) buf[i] = (uint16_t)analogReadMilliVolts(pin);
    qsort(buf, SAMPLE_N, sizeof(uint16_t), cmpU16);
    uint32_t sum = 0;
    for (uint8_t i = TRIM_EACH_SIDE; i < SAMPLE_N - TRIM_EACH_SIDE; i++) sum += buf[i];
    return (uint16_t)(sum / (SAMPLE_N - 2 * TRIM_EACH_SIDE));
}
```

Source: [`encoder.ino:74–83`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L74-L83).

Trimming 4 from each side (25% total) makes the estimator robust against transient spikes — electrostatic discharge, motor switching noise, ADC glitches — that a pure average would pass through. The cost is 32 ADC reads per loop iteration; at 921 600 baud UART and no other blocking work, this is acceptable.

---

## Q15 fixed-point EMA

After the trimmed mean, an exponential moving average smooths inter-sample jitter.

**Why Q15 instead of float?** The ESP32-C3's RISC-V core has no hardware floating-point unit. Every `float` multiply requires a software emulation routine (~10–40 cycles). Q15 fixed-point arithmetic uses only integer multiply and shift, which execute in 1–2 cycles.

Q15 representation: a 32-bit integer where the value `x` represents the real number `x / 32768`. The EMA alpha is:

```
EMA_ALPHA_Q15 = round(0.20 × 32768) = 6554
```

Source: [`encoder.ino:27`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L27).

The EMA update:

<!-- Source: encoder.ino:131-137 -->
```c
if (!emaInit) { emaQ15 = (int32_t)wiperMv << 15; emaInit = true; }
else {
    int32_t target = (int32_t)wiperMv << 15;
    emaQ15 += ((int64_t)(target - emaQ15) * EMA_ALPHA_Q15) >> 15;
}
int32_t smoothMv = emaQ15 >> 15;
```

Source: [`encoder.ino:131–137`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L131-L137).

Walking the arithmetic:

- `wiperMv << 15` scales millivolts into Q15 space (a 3300 mV wiper becomes `3300 × 32768 = 108 134 400`).
- `(target - emaQ15)` is the Q15 error.
- Multiplying by `EMA_ALPHA_Q15 = 6554` and right-shifting 15 is equivalent to multiplying by `6554 / 32768 ≈ 0.2`.
- The intermediate multiply uses `int64_t` to avoid 32-bit overflow (max error ~`108 134 400`, times `6554` = ~`708 × 10⁹`, which overflows `int32_t`).
- `emaQ15 >> 15` converts back to millivolts.

Seeding on first sample (`emaQ15 = wiperMv << 15`) prevents the same startup transient that the motor controller's RPM EMA also guards against.

---

## Angle mapping

The calibrated span and relative wiper position are used to compute angle in centi-degrees:

<!-- Source: encoder.ino:140-144 -->
```c
int32_t span = (int32_t)refVccMv - (int32_t)refGndMv;
int32_t rel  = smoothMv - (int32_t)refGndMv;
if (rel < 0)    rel = 0;
if (rel > span) rel = span;
int16_t angle_cdeg = (int16_t)((rel * 27000) / span);
```

Source: [`encoder.ino:140–144`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L140-L144).

**Why 27000?** The potentiometer has a 270° mechanical range. The firmware reports angle in centi-degrees (1/100 of a degree) so that `int16_t` can represent the full range without floating-point. `270° × 100 = 27000`. When `rel = span` (wiper at VCC end), `angle_cdeg = 27000`, i.e. 270.00°. When `rel = 0`, `angle_cdeg = 0`.

The consumer (`lidar3d.py`) applies `angle_offset_deg` and optionally `angle_invert` to map the pot's physical range to the servo's mechanical zero. That calibration is external to the firmware.

---

## Packet layout

```mermaid
classDiagram
    class Packet {
        +uint8_t sync = 0xAA
        +uint8_t seq
        +int16_t angle_cdeg
        +uint16_t wiper_mv
        +uint8_t crc
    }
```

<!-- Sources: encoder.ino:38-44 -->

| Byte | Field | Type | Value | Source |
|---|---|---|---|---|
| 0 | `sync` | `uint8_t` | `0xAA` (fixed) | [line 39](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L39) |
| 1 | `seq` | `uint8_t` | increments 0–255, wraps | [line 40](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L40) |
| 2–3 | `angle_cdeg` | `int16_t` LE | centi-degrees, 0–27000 | [line 41](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L41) |
| 4–5 | `wiper_mv` | `uint16_t` LE | smoothed wiper in mV | [line 42](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L42) |
| 6 | `crc` | `uint8_t` | CRC-8 over bytes 1–5 | [line 43](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L43) |

The struct is `__attribute__((packed))`. Source: [`encoder.ino:38`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L38). No padding bytes are present. The packet comment states it must match `lidar3d.py UartAngleReader`. Source: [`encoder.ino:32`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L32).

---

## CRC-8, poly `0x07`

The encoder uses CRC-8 with polynomial `0x07` (CRC-8/SMBUS variant), initialized to `0x00`. The CRC is computed over bytes 1–5 (all fields except `sync` and `crc` itself):

<!-- Source: encoder.ino:58-66 -->
```c
static uint8_t crc8(const uint8_t *data, size_t len) {
    uint8_t c = 0;
    while (len--) {
        c ^= *data++;
        for (uint8_t i = 0; i < 8; i++)
            c = (c & 0x80) ? (c << 1) ^ 0x07 : (c << 1);
    }
    return c;
}
```

Source: [`encoder.ino:58–66`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L58-L66).

The CRC is called as `crc8(((uint8_t*)&p) + 1, sizeof(Packet) - 2)` — pointer arithmetic to skip byte 0 (`sync`) and not include byte 6 (`crc`). Source: [`encoder.ino:161`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L161).

**Per-link CRC choice**: The motor controller uses poly `0x31` (CRC-8/MAXIM). The encoder uses poly `0x07` (CRC-8/SMBUS). These are independent per-link decisions. Do not share a CRC implementation between the two protocols without verifying which polynomial to use. See [Motor Controller — CRC-8/MAXIM](Hardware-Firmware-MotorController#crc-8maxim) for the motor controller variant.

---

## Fixed-rate output timing

The firmware outputs packets at a fixed 200 Hz regardless of how long the ADC reads and EMA computation take:

<!-- Source: encoder.ino:149-163 -->
```c
uint32_t nowUs = micros();
if ((int32_t)(nowUs - nextSendUs) >= 0) {
    nextSendUs += SEND_PERIOD_US;
    if ((int32_t)(nowUs - nextSendUs) > (int32_t)SEND_PERIOD_US)
        nextSendUs = nowUs + SEND_PERIOD_US;
    // ... assemble and send packet
}
```

Source: [`encoder.ino:149–163`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L149-L163).

`SEND_PERIOD_US = 1 000 000 / 200 = 5000 µs`. The timing design:

**Signed cast wraparound safety.** `micros()` returns `uint32_t`, which wraps every ~71 minutes. Casting the difference `(nowUs - nextSendUs)` to `int32_t` before comparing to 0 makes the comparison correct across the 32-bit wraparound boundary. If `nextSendUs` just crossed `2^32` and `nowUs` is slightly below it, the unsigned difference is large (~`2^32 - delta`) but the signed cast gives a small negative number, correctly indicating "not yet". Source: comment on [`encoder.ino:149`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L149).

**Slip recovery.** After advancing `nextSendUs += SEND_PERIOD_US`, the firmware checks whether the new deadline is already in the past by more than one period. If so, it resets to `nowUs + SEND_PERIOD_US`. This handles startup and any rare case where the main loop is blocked (e.g. a long calibration pass) — instead of firing multiple back-to-back packets to "catch up", it resynchronizes to the current time. Source: [`encoder.ino:153–154`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L153-L154).

---

## PWM mirror output

```c
int duty = (int)((rel * 4095) / span);
ledcWrite(PWM_PIN, duty);
```

Source: [`encoder.ino:146–147`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L146-L147).

`PWM_PIN` (GPIO 8) outputs a 1 kHz, 12-bit PWM proportional to the wiper position (0 = `GND` end, 4095 = `VCC` end). This mirrors the calibrated angular position as an analog voltage (after an RC low-pass filter external to the ESP32). The output is intended for diagnostic instruments — an oscilloscope or a voltmeter can verify pot range and linearity without connecting a UART decoder.

---

## `setup()` sequence

```mermaid
sequenceDiagram
    autonumber
    participant S as setup()
    participant USB as Serial (USB-CDC)
    participant U1 as Serial1 (UART TX-only)
    participant ADC as ADC
    participant PWM as ledc

    S->>USB: begin(115200) — diagnostics
    S->>U1: begin(921600, SERIAL_8N1, RX=-1, TX=20)
    S->>ADC: analogReadResolution(12)
    S->>ADC: analogSetPinAttenuation(WIPER, ADC_11db)
    S->>ADC: analogSetPinAttenuation(GND, ADC_11db)
    S->>ADC: analogSetPinAttenuation(VCC, ADC_11db)
    S->>PWM: ledcAttach(PWM_PIN, 1kHz, 12bit)
    S->>S: delay(50) — ADC settle
    S->>S: recalibrateRefs()
    S->>USB: printf boot info (GND, VCC mV, baud, rate)
```

<!-- Sources: encoder.ino:100-117 -->

Source: [`encoder.ino:100–117`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L100-L117).

The 50 ms `delay()` before `recalibrateRefs()` allows the ESP32-C3's ADC and its internal bandgap reference to stabilize after power-on. Calibrating immediately can produce `refGndMv` / `refVccMv` values that are several millivolts off.

---

## Main `loop()` data flow

```mermaid
flowchart TD
    A{"Cal interval<br>elapsed (5 s)?"}
    B["recalibrateRefs()<br>256 samples × 2 pins"]
    C["readTrimmedMeanMv(PIN_WIPER)<br>32 samples, sort, trim"]
    D["Q15 EMA update<br>emaQ15 += (target - ema) × α"]
    E["Angle mapping<br>angle_cdeg = (rel × 27000) / span"]
    F["PWM mirror<br>ledcWrite(duty)"]
    G{"Send window<br>open?"}
    H["Assemble Packet<br>sync, seq, angle, wiper, crc"]
    I["Serial1.write(7 bytes)"]
    J["next iteration"]

    A -->|"yes"| B --> C
    A -->|"no"| C
    C --> D --> E --> F --> G
    G -->|"yes"| H --> I --> J
    G -->|"no"| J

    style A fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style B fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style C fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style D fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style E fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style F fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style G fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style H fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style I fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style J fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
```

<!-- Sources: encoder.ino:122-163 (full loop body) -->

Source: [`encoder.ino:122–163`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L122-L163).

---

## Related pages

| Page | Relation |
|---|---|
| [Lidar3D Overview](Lidar3D-Overview) | consumes encoder packets via `UartAngleReader` |
| [Allocator Protocol](Allocator-Protocol) | motor controller protocol — compare CRC choices |
| [Hardware Firmware](Hardware-Firmware) | index — both ESP32 sketches, pin maps, flashing |
| [Hardware Firmware Motor Controller](Hardware-Firmware-MotorController) | sibling sketch on ESP32 LX6; different CRC variant |
