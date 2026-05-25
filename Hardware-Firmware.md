# Hardware — Firmware

Two ESP32 sketches live under `hardware/firmware/`. Both are standalone Arduino projects with no ROS dependencies. Each has its own dedicated deep-dive page:

| Sketch | MCU | Deep-dive |
|---|---|---|
| `motor_controller.ino` | ESP32 (Xtensa LX6) | [Motor Controller](Hardware-Firmware-MotorController) |
| `encoder.ino` | ESP32-C3 (RISC-V) | [Encoder](Hardware-Firmware-Encoder) |

---

## Motor controller pin map

| Motor | Position | Dir pin | PWM pin | Sig (encoder) pin | Invert dir |
|---|---|---|---|---|---|
| M1 | Rear-right | 21 | 22 | 23 | Yes |
| M2 | Rear-left | 18 | 2 | 19 | No |
| M3 | Front-right | 14 | 12 | 27 | No |
| M4 | Front-left | 25 | 26 | 33 | Yes |

Source: [`motor_controller.ino:88–93`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/motor_controller/motor_controller.ino#L88-L93).

## Encoder pin map

| Pin | Role |
|---|---|
| GPIO 2 | Pot wiper (ADC) |
| GPIO 0 | Pot GND reference (ADC) |
| GPIO 4 | Pot VCC reference (ADC) |
| GPIO 8 | PWM mirror output |
| GPIO 20 | UART1 TX → Raspberry Pi |

Source: [`encoder.ino:10–14`](https://github.com/lauzmy/MEPA2002SAR/blob/Mola/hardware/firmware/encoder/encoder.ino#L10-L14).

---

## Flashing

Both sketches use the Arduino IDE or `arduino-cli`. No custom libraries beyond the ESP32 Arduino core are required.

```bash
# Motor controller (ESP32)
arduino-cli compile --fqbn esp32:esp32:esp32 hardware/firmware/motor_controller/
arduino-cli upload  --fqbn esp32:esp32:esp32 --port /dev/ttyUSB0 hardware/firmware/motor_controller/

# Encoder (ESP32-C3)
arduino-cli compile --fqbn esp32:esp32:esp32c3 hardware/firmware/encoder/
arduino-cli upload  --fqbn esp32:esp32:esp32c3 --port /dev/ttyACM0 hardware/firmware/encoder/
```

USB port assignment: motor controller typically appears at `/dev/ttyUSB0`; the encoder connects to the Pi's hardware UART (`/dev/ttyAMA1`) — it is a direct TX-only connection, not USB.

---

## KiCad project

`hardware/electronics/Electronics.kicad_pro` — open with KiCad 8+. Contains the PCB integrating both ESP32 modules, the motor driver IC, ADC circuit, and power distribution.

---

## Related pages

| Page | Relation |
|---|---|
| [Allocator Protocol](Allocator-Protocol) | wire protocol used by `motor_controller.ino` |
| [Lidar3D Overview](Lidar3D-Overview) | consumer of encoder packets |
| [Motor Controller](Hardware-Firmware-MotorController) | deep-dive: ISR architecture, UART state machine, battery ADC |
| [Encoder](Hardware-Firmware-Encoder) | deep-dive: Q15 EMA, trimmed-mean ADC, fixed-rate timing |
| [Setup](Setup) | hardware device paths |
