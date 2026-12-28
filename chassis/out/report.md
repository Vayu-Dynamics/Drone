# Vayu 5-inch True-X Quadcopter Chassis — Build & Verification Report

## Check Summary

| Check | Status | Key Result |
|---|---|---|
| 1. Solid Validity | **PASS** | 34 solids, 0 failed |
| 2. Interference | **PASS** | 0 unintended overlaps (tol 0.01 mm³) |
| 3. Clearance | **PASS** | Prop-to-part 6.584 mm, Prop-to-prop 32.099 mm, Prop-to-batt 5.2 mm, GPS 87.658 mm |
| 4. Mass & CG | **PASS** | Total 644.4 g (chassis 226.4 g), CG [-2.978, -0.0, 26.984] mm, XY offset 2.978 mm |
| 5. Arm Strength | **NOT RUN** | σ = 9.427 MPa (14.0 N tip load), SF = None |
| 6. Manufacturability | **PASS** | 7/7 rules PASS |
| 7. CAD Hygiene | **PASS** | Slivers (<1 mm): 0, B-spline faces: 0 |
| 8. Standoff Concentricity | **PASS** | Max error: 0.0 mm (tol 0.01 mm) |

## CAD Hygiene Details (Carbon Plates)

| Part | Edges | Slivers (<1 mm) | B-spline Edges | Faces | B-spline Faces | Status |
|---|---:|---:|---:|---:|---:|---|
| `bottom_plate` | 144 | 0 | 0 | 50 | 0 | **PASS** |
| `clamp_plate` | 120 | 0 | 0 | 42 | 0 | **PASS** |
| `top_plate` | 84 | 0 | 0 | 30 | 0 | **PASS** |
| `companion_carrier` | 60 | 0 | 0 | 22 | 0 | **PASS** |
| `arm_fr` | 27 | 0 | 0 | 11 | 0 | **PASS** |
| `arm_fl` | 27 | 0 | 0 | 11 | 0 | **PASS** |
| `arm_rl` | 27 | 0 | 0 | 11 | 0 | **PASS** |
| `arm_rr` | 27 | 0 | 0 | 11 | 0 | **PASS** |

## Mass & CG Breakdown

- **Chassis mass:** 226.4 g
- **Components mass:** 418.0 g
- **Total mass:** 644.4 g
- **CG (X, Y, Z):** `[-2.978, -0.0, 26.984]` mm

| Name | Category | Material | Mass (g) | CG (mm) |
|---|---|---|---:|---|
| `bottom_plate` | chassis | cfrp | 28.13 | `[0.0, 0.0, 1.25]` |
| `clamp_plate` | chassis | cfrp | 22.436 | `[0.0, 0.0, -6.0]` |
| `top_plate` | chassis | cfrp | 11.745 | `[-0.0, -0.0, 33.5]` |
| `companion_carrier` | chassis | cfrp | 14.548 | `[0.0, 0.0, -11.0]` |
| `arm_fr` | chassis | cfrp | 18.668 | `[63.62, -63.62, -2.5]` |
| `landing_foot_fr` | chassis | petg | 9.711 | `[79.55, -79.55, -18.01]` |
| `arm_fl` | chassis | cfrp | 18.668 | `[63.62, 63.62, -2.5]` |
| `landing_foot_fl` | chassis | petg | 9.711 | `[79.55, 79.55, -18.01]` |
| `arm_rl` | chassis | cfrp | 18.668 | `[-63.62, 63.62, -2.5]` |
| `landing_foot_rl` | chassis | petg | 9.711 | `[-79.55, 79.55, -18.01]` |
| `arm_rr` | chassis | cfrp | 18.668 | `[-63.62, -63.62, -2.5]` |
| `landing_foot_rr` | chassis | petg | 9.711 | `[-79.55, -79.55, -18.01]` |
| `standoff_fl` | chassis | aluminium | 1.639 | `[24.5, 15.0, 17.5]` |
| `standoff_fr` | chassis | aluminium | 1.639 | `[24.5, -15.0, 17.5]` |
| `standoff_rl` | chassis | aluminium | 1.639 | `[-24.5, 15.0, 17.5]` |
| `standoff_rr` | chassis | aluminium | 1.639 | `[-24.5, -15.0, 17.5]` |
| `battery_riser` | chassis | petg | 13.495 | `[0.0, 0.0, 41.67]` |
| `camera_mount` | chassis | petg | 3.96 | `[35.5, 0.0, 17.5]` |
| `gps_antenna_mast` | chassis | petg | 12.016 | `[-79.93, -0.0, 57.89]` |
| `motor_fr` | component | lumped | 33.0 | `[79.55, -79.55, 15.0]` |
| `motor_fl` | component | lumped | 33.0 | `[79.55, 79.55, 15.0]` |
| `motor_rl` | component | lumped | 33.0 | `[-79.55, 79.55, 15.0]` |
| `motor_rr` | component | lumped | 33.0 | `[-79.55, -79.55, 15.0]` |
| `esc_4in1` | component | lumped | 15.0 | `[0.0, 0.0, 10.0]` |
| `flight_controller` | component | lumped | 10.0 | `[0.0, 0.0, 21.0]` |
| `battery` | component | lumped | 210.0 | `[0.0, 0.0, 60.1]` |
| `camera` | component | lumped | 8.5 | `[35.5, 0.0, 17.5]` |
| `gps` | component | lumped | 12.0 | `[-93.5, 0.0, 106.0]` |
| `receiver` | component | lumped | 2.5 | `[-22.0, 0.0, 15.0]` |
| `wiring_and_hardware` | component | lumped | 28.0 | `[-8.0, 0.0, 10.0]` |

## Assumptions

- Coordinate system: +X forward (camera), +Y left, +Z up; bottom face of bottom_plate at Z = 0 mm.
- Motor-to-motor diagonal is 225 mm (True-X), placing motors at (+/-79.55, +/-79.55) mm.
- Double-shear arm retention: 4 replaceable 5 mm CFRP arms (Z = -5..0 mm) are sandwiched between bottom_plate (2.5 mm) and lower clamp_plate (2.0 mm) with 2x M3 bolts at r = 48 and 62 mm.
- Companion computer (90x60x25 mm) sits on an isolated 2.0 mm companion_carrier plate beneath the clamp_plate with exact Raspberry Pi 5 (58x49 mm) mounting holes; zero orphan holes exist on bottom_plate or top_plate.
- Top plate is a clean analytic 90x46 mm rounded rectangle (R10 mm tangent arcs, no cantilevered tail) with symmetric battery strap slots at X = +/-30 mm (60 mm spacing, 22x3.5 mm rounded ends).
- All standoff holes match identically between bottom_plate and top_plate at (+/-24.5, +/-15.0) mm.
- Dedicated 3D-printed TPU/PETG rear gps_antenna_mast bolts to top_plate rear, sweeps beneath KEEPOUT_BATTERY, holds antenna collar at X = -71.0 mm and GPS puck at (-93.5, 0.0, 100.1..112.1) mm.
- Battery riser (10.6 mm PETG) elevates the 105x38x30 mm battery to Z = 45.1..75.1 mm so KEEPOUT_BATTERY clears the 5-inch prop discs (Z = 30..40 mm) vertically by >= 5 mm.
- Repeated parts (arms, standoffs, landing feet) are built once in local origin frames and placed in the STEP AP214 assembly via cq.Location transforms.

## Not Modelled

- Screw threads inside aluminium standoffs (smooth tubular sleeves, ID 3.2 mm).
- Fasteners (M3/M2 screws, nuts, washers, heat-set inserts) and battery straps.
- Individual carbon-fibre ply layup/anisotropy (isotropic bulk density used).
- Wires, connectors, PCBs, motors, propellers, camera optics, GPS internals — reserved as KEEPOUT_* volumes.
- Non-structural TPU/PETG mounts and cosmetic fillets < 1.5 mm are omitted from analysis_copy.step for Ansys Student meshing.
