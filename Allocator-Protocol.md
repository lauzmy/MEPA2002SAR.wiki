# Allocator — Protocol

The ESP32 motor controller communicates over UART with a fixed 8-byte framed protocol. The same protocol is implemented on both sides: `allocator.py` (Python) and `motor_controller.ino` (C++/Arduino).

## Packet layout

Both command and response are 8 bytes.

### Command (host → ESP32)

| Byte | Field | Value |
|---|---|---|
| 0 | `START` | `0x55` |
| 1 | `CMD` | `0x01` = set motors, `0x02` = stop all, `0xFF` = ping/telemetry |
| 2 | `M1_SPD` | PWM 0–255 (rear-right) |
| 3 | `M2_SPD` | PWM 0–255 (rear-left) |
| 4 | `M3_SPD` | PWM 0–255 (front-right) |
| 5 | `M4_SPD` | PWM 0–255 (front-left) |
| 6 | `DIRS` | bits `[0][0][0][0][M4_DIR][M3_DIR][M2_DIR][M1_DIR]` (1=forward) |
| 7 | `CRC8` | CRC-8/MAXIM over bytes 0–6 |

Source: `hardware/firmware/motor_controller/motor_controller.ino` lines 7-9.

### Response (ESP32 → host)

| Byte | Field | Value |
|---|---|---|
| 0 | `START` | `0x55` |
| 1 | `STATUS` | `0x00` OK, `0x01` invalid cmd, `0x02` checksum error |
| 2 | `M1_RPM` | unsigned RPM 0–255 (rear-right) |
| 3 | `M2_RPM` | unsigned RPM 0–255 (rear-left) |
| 4 | `M3_RPM` | unsigned RPM 0–255 (front-right) |
| 5 | `M4_RPM` | unsigned RPM 0–255 (front-left) |
| 6 | `VBATT` | battery voltage: byte × (16/255) V |
| 7 | `CRC8` | CRC-8/MAXIM over bytes 0–6 |

Source: `motor_controller.ino` lines 10-12.

RPM values are unsigned. `allocator.py` re-signs them using `_last_dir_bits`: `signed_rpm = rpm * (2 * dir_bit - 1)`. Source: `allocator.py` line 151.

## CRC-8/MAXIM

Polynomial `0x31`, init `0x00`, covers bytes 0–6 (7 bytes). This is the MAXIM/Dallas 1-Wire CRC.

Python:
```python
CRC8_POLYNOMIAL = 0x31  # MAXIM CRC8 polynomial; must match ESP32.
```
Source: `allocator.py` line 22.

C++:
```cpp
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
Source: `motor_controller.ino` lines 139-148.

The polynomial must be identical on both sides. Any mismatch produces continuous `STATUS_CHECKSUM_ERR (0x02)` responses.

## Protocol sequence

```mermaid
sequenceDiagram
    autonumber
    participant HOST as allocator.py (20 Hz write)
    participant ESP32 as motor_controller ESP32

    HOST->>ESP32: [0x55][0x01][M1_SPD][M2_SPD][M3_SPD][M4_SPD][DIRS][CRC8]
    ESP32->>ESP32: apply motor PWM + direction
    ESP32->>HOST: [0x55][STATUS][M1_RPM][M2_RPM][M3_RPM][M4_RPM][VBATT][CRC8]
    HOST->>HOST: re-sign RPMs, compute odometry
    HOST->>HOST: publish /wheel/odometry, /battery_voltage
```

<!-- Sources: src/gregor_application/nodes/allocator.py lines 108-153, hardware/firmware/motor_controller/motor_controller.ino lines 200-265 -->

## Timing

| Rate | Direction | Source |
|---|---|---|
| 20 Hz | host → ESP32 | `WRITE_PERIOD_S = 0.05` |
| 50 Hz | ESP32 → host poll | `READ_PERIOD_S = 0.02` |
| 200 ms watchdog | ESP32 | stops motors if no valid packet |

Source: `allocator.py` lines 30-31, `motor_controller.ino` line 59 (`WATCHDOG_MS = 200`).

## Battery voltage

```python
VBATT_SCALE_V_PER_BYTE = 16.0 / 255.0
```

Source: `allocator.py` line 38. Published on `/battery_voltage` as `std_msgs/Float32`.

## Related pages

| Page | Relation |
|---|---|
| [Allocator Kinematics](Allocator-Kinematics) | how motor velocities are computed |
| [Hardware Firmware](Hardware-Firmware) | flashing motor_controller.ino |
