# Thermal

Gregor carries an MLX90640 far-infrared thermal camera connected over I²C. Two nodes handle it:

| Node | Executable | Role |
|---|---|---|
| `thermal_reading` | `nodes/thermal_reading.py` | Reads 32×24 pixel frames from MLX90640; publishes raw thermal data |
| `thermal_processing` | `nodes/thermal_processing.py` | Processes raw data into coloured images; detects heat signatures |

Both nodes run in `gregor_real.launch.py`. Source: `src/gregor_bringup/launch/gregor_real.launch.py` lines 83-95.

The MLX90640 is mounted on `upper_level_link` via `Upper-Level_Rigid-6` joint at `xyz=(0.05725, 0.027508, 0.0565)`. Source: `src/gregor_description/urdf/gregor.urdf` lines 374-378.

> **TODO**: Deep-dive wiki pages for thermal_reading and thermal_processing were not in the migration plan's breadcrumb list. No `# See wiki:` pointers exist in the source files. Add breadcrumbs when design rationale needs documenting.

## Related pages

| Page | Relation |
|---|---|
| [Packages](Packages) | node inventory |
| [Hardware Robot Model](Hardware-Robot-Model) | sensor mount location |
