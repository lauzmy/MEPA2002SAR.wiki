# Allocator — Kinematics

`MecanumAllocator` translates `Twist` commands into per-motor velocities using mecanum inverse kinematics, and reconstructs body velocity from motor RPM via forward kinematics.

Source: `src/gregor_application/nodes/allocator.py`.

## Motor-to-corner wiring

The ESP32 firmware addresses motors M1–M4. The allocation comment in the code documents the physical wiring:

```
# Mecanum inverse kinematics: M4=FL, M3=FR, M2=RL, M1=RR.
```

Source: `allocator.py` line 112.

| Label | Physical corner | Variable |
|---|---|---|
| M1 | Rear-Right (RR) | `v_M1` |
| M2 | Rear-Left (RL) | `v_M2` |
| M3 | Front-Right (FR) | `v_M3` |
| M4 | Front-Left (FL) | `v_M4` |

This is the wiring as-soldered on the PCB. It does not match the alphabetical corner order of the URDF joints.

## Inverse kinematics (cmd_vel → motor velocities)

```python
v_M1 = self._target_vx + self._target_vy + self._L * self._target_wz
v_M2 = self._target_vx - self._target_vy - self._L * self._target_wz
v_M3 = self._target_vx + self._target_vy - self._L * self._target_wz
v_M4 = self._target_vx - self._target_vy + self._L * self._target_wz
```

Source: `allocator.py` lines 113-116. Note: `_target_wz = -msg.angular.z` (sign inverted at line 107) to match the motor wiring convention.

The IK matrix in compact form:

```
[v_M1]   [1   1   L ] [vx]
[v_M2] = [1  -1  -L ] [vy]
[v_M3]   [1   1  -L ] [wz]
[v_M4]   [1  -1   L ]
```

Where `L = lx + ly` is the combined half-wheelbase term. Source: `allocator.py` line 66.

## Forward kinematics (motor RPM → body velocity)

```python
vx =  (v4 + v3 + v2 + v1) / 4.0
vy = (-v4 + v3 - v2 + v1) / 4.0
wz = -(v4 - v3 - v2 + v1) / (4.0 * self._L)
```

Source: `allocator.py` lines 184-186. Comment at line 183: `# Forward kinematics (pseudo-inverse of IK in _write_motor_command). See wiki: Allocator/Kinematics.`

## Wheel geometry parameters

| Parameter | Default | Physical meaning |
|---|---|---|
| `lx` | `0.145/2 = 0.0725 m` | half-wheelbase (front-back, X) |
| `ly` | `0.160/2 = 0.080 m` | half-track (left-right, Y) |
| `wheel_radius` | `0.075/2 = 0.0375 m` | wheel radius |
| `max_rpm` | `170.0` | motor max RPM |
| `max_pwm` | `255` | ESP32 PWM command range |

These match the Gazebo plugin parameters in `gregor.urdf` (`wheelbase: 0.145`, `wheel_separation: 0.100`, `wheel_radius: 0.0375`). Source: `src/gregor_description/urdf/gregor.urdf` lines 637-640.

## Related pages

| Page | Relation |
|---|---|
| [Allocator Protocol](Allocator-Protocol) | the UART packet that carries PWM commands |
| [Allocator EKF Tuning](Allocator-EKF-Tuning) | why vy/wz covariance is high |
| [Hardware Robot Model](Hardware-Robot-Model) | wheel joint layout in URDF |
