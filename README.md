# Vayu Dynamics — Parametric 5-inch Quadcopter Chassis

Parametric B-rep CAD generator built with **CadQuery** (OCP/OpenCascade) that constructs a
True-X 5-inch quadcopter chassis (`225 mm` motor-to-motor diagonal) with real thickness,
filleted internal corners, mounting holes, keep-out volumes, automated checks, manufacturing
exports, and a `pytest` suite.

## Project Layout

```
chassis/
  config.yaml          Single source of truth for all dimensions, densities, masses, and limits
  build_chassis.py     Builds B-rep solids, runs checks, exports STEP/DXF/STL/PNG/reports
  checks.py            Validity, interference, clearance, mass/CG, arm strength, DFM checks
  tests/
    test_chassis.py    pytest verification suite
  out/                 Generated artifacts
README.md              This file
```

## Prerequisites

Python 3.11+ with:

```powershell
python -m pip install cadquery ezdxf pyyaml numpy matplotlib pillow pytest
```

## How to Run

From inside the `chassis/` directory:

```powershell
python build_chassis.py --config config.yaml
```

To run the automated tests:

```powershell
pytest -v tests/test_chassis.py
```

## Changing Parameters

Edit `chassis/config.yaml`:

- **Frame geometry**: `prop_diameter_mm`, `motor_to_motor_diagonal_mm`, plate thicknesses,
  arm width/thickness, standoff height.
- **Battery**: `battery.length_mm`, `width_mm`, `height_mm`, `x_offset_mm`, `y_offset_mm`,
  `riser_height_mm`.
- **Material strength (for arm bending check)**: set
  `materials.cfrp.allowable_bending_stress_mpa` from your own coupon tests or supplier
  datasheet. While it is `null`, the safety factor check is honestly reported as `NOT RUN`.
- **Component masses**: update `components` in grams and positions in millimetres.

## Outputs (`chassis/out/`)

- `chassis_assembly.step` — Full assembly (STEP AP214, named parts & colours)
- `<part_name>.step` — Individual STEP file for every physical part
- `keepouts.step` — All `KEEPOUT_*` reserved volumes (separate file so they can be hidden)
- `analysis_copy.step` — Simplified chassis copy for Ansys meshing
- `bottom_plate.dxf`, `top_plate.dxf`, `arm.dxf` — Flat-plate cutting profiles for CNC/waterjet
- `battery_riser.stl`, `camera_mount.stl`, `gps_mast.stl`, `antenna_holder.stl`, `landing_foot.stl` — 3D-printable PETG parts
- `report.json` & `report.md` — Full parameter dump, assumptions, check results, mass table, CG, and unmodelled items
- `preview_iso.png` & `preview_top.png` — Shaded 3D isometric and top-down preview renders
