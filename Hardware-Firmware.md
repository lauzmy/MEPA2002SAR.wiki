# Hardware — Firmware

Two ESP32 sketches live under `hardware/firmware/`. Both are standalone Arduino projects with no ROS dependencies.

## Motor controller

**File**: `hardware/firmware/motor_controller/motor_controller.ino`

Runs on an ESP32 (Xtensa LX6). Manages four DC motors with encoder-based RPM feedback and UART communication with `allocator.py`.

| Feature | Detail |
|---|---|
| UART | USB serial (default) or UART2 pins 16/17; 921600 baud |
| PWM | 20 kHz, 10-bit, sysfs `ledcAttach` |
| Encoder | Hall-effect quadrature, 270 PPR; ISR per motor |
| RPM filter | EMA, α=0.4 |
| Battery ADC | Pin 13; 4-sample average; voltage divider 100k/(470k+100k) |
| Watchdog | 200 ms — stops motors if no valid packet |
| Protocol | See [Allocator Protocol](Allocator-Protocol) |

Source: `motor_controller.ino` lines 29-69.

### Motor pin map

| Motor | Dir pin | PWM pin | Sig pin | Invert dir |
|---|---|---|---|---|
| M1 (RR) | 21 | 22 | 23 | Yes |
| M2 (RL) | 18 | 2 | 19 | No |
| M3 (FR) | 14 | 12 | 27 | No |
| M4 (FL) | 25 | 26 | 33 | Yes |

Source: `motor_controller.ino` lines 88-93.

## Encoder (tilt potentiometer)

**File**: `hardware/firmware/encoder/encoder.ino`

Runs on an ESP32-C3. Reads a 270° potentiometer for the tilt-servo position and sends framed packets to `lidar3d.py` over UART.

| Feature | Detail |
|---|---|
| UART TX | Pin 20; 921600 baud on Serial1 |
| Output rate | 200 Hz fixed |
| ADC | 11 dB attenuation; 32-sample trimmed-mean per reading |
| Filter | EMA, α=0.20 (Q15 fixed-point) |
| Calibration | Auto-calibrates GND/VCC references at boot and every 5 s |

Source: `encoder.ino` lines 8-29.

### Packet layout (7 bytes)

```
[0]    sync     0xAA
[1]    seq      uint8 (wraps 0-255)
[2..3] angle    int16, centi-degrees (e.g. 12345 = 123.45°)
[4..5] wiper    uint16, millivolts (raw ADC reading after filter)
[6]    crc8     poly 0x07, init 0x00, over bytes 1..5
```

Source: `encoder.ino` lines 33-43. This layout must match `lidar3d.py`'s `UartAngleReader._consume()`. Source: `src/gregor_application/nodes/lidar3d.py` lines 25-33.

### Angle mapping

```c
int16_t angle_cdeg = (int16_t)((rel * 27000) / span);  // 0..27000 = 0..270°
```

Source: `encoder.ino` line 143. The `lidar3d` parameter `angle_offset_deg: 163.52` maps pot midpoint (135°) to servo center. `angle_invert: true` flips the sign. Source: `src/gregor_bringup/config/IRL/3d_mapping.yaml` lines 62-64.

## Flashing

Both sketches use the Arduino IDE or `arduino-cli`. No custom libraries beyond the ESP32 Arduino core are required.

```bash
# arduino-cli example (motor controller)
arduino-cli compile --fqbn esp32:esp32:esp32 hardware/firmware/motor_controller/
arduino-cli upload  --fqbn esp32:esp32:esp32 --port /dev/ttyUSB0 hardware/firmware/motor_controller/

# encoder (ESP32-C3)
arduino-cli compile --fqbn esp32:esp32:esp32c3 hardware/firmware/encoder/
arduino-cli upload  --fqbn esp32:esp32:esp32c3 --port /dev/ttyACM0 hardware/firmware/encoder/
```

USB port assignment: motor controller typically appears at `/dev/ttyUSB0`; encoder on the Pi's UART hardware port `/dev/ttyAMA1` (not USB — it is a direct UART connection using UART TX-only from the ESP32-C3).

## KiCad project

`hardware/electronics/Electronics.kicad_pro` — open with KiCad 8+. Contains the PCB integrating both ESP32 modules, the motor driver IC, ADC circuit, and power distribution.

## Related pages

| Page | Relation |
|---|---|
| [Allocator Protocol](Allocator-Protocol) | full wire protocol used by motor_controller |
| [Lidar3D Overview](Lidar3D-Overview) | how encoder packets are consumed by lidar3d |
| [Setup](Setup) | hardware device paths |
