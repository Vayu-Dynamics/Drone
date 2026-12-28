# Vayu 5-inch True-X Quadcopter Chassis (v3) — Verification Report

## Check Summary

| Check | Status | Key Result |
|---|---|---|
| 1. Solid Validity | **PASS** | 35 solids, 0 failed |
| 2. Interference | **PASS** | 0 unintended overlaps (tol 0.01 mm³) |
| 3. Clearance (2D/3D) | **PASS** | 3D min=19.01 mm, 2D batt=10.142 mm, 2D comp=12.214 mm, GPS=91.746 mm |
| 4. Mass & CG | **PASS** | Total 688.51 g (chassis 270.52 g), CG [-2.787, 0.0, 25.514] mm, XY offset 2.787 mm |
| 5. Arm Strength | **NOT RUN** | σ = 12.32 MPa, SF = None |
| 6. Manufacturability | **PASS** | 7/7 rules PASS |
| 7. CAD Hygiene | **PASS** | Slivers(<1mm)=0, B-spline edges=0, B-spline faces=0 |
| 8. Standoff Concentricity | **PASS** | Max error=0.0 mm |
| 9. Fastener Access | **PASS** | Min standoff-to-arm=8.269 mm, Min stack-to-arm=14.633 mm |

## Curve-Type Counts per Carbon Plate

| Part | Edges | LINE | CIRCLE | BSPLINE | OTHER | Slivers (<1 mm) | B-spline Faces |
|---|---:|---:|---:|---:|---:|---:|---:|
| `bottom_plate` | 144 | 76 | 68 | 0 | 0 | 0 | 0 |
| `clamp_plate` | 144 | 76 | 68 | 0 | 0 | 0 | 0 |
| `top_plate` | 84 | 48 | 36 | 0 | 0 | 0 | 0 |
| `companion_carrier` | 60 | 36 | 24 | 0 | 0 | 0 | 0 |
| `hub_spacer` | 72 | 44 | 28 | 0 | 0 | 0 | 0 |
| `arm_fr` | 63 | 31 | 32 | 0 | 0 | 0 | 0 |
| `arm_fl` | 63 | 31 | 32 | 0 | 0 | 0 | 0 |
| `arm_rl` | 63 | 31 | 32 | 0 | 0 | 0 | 0 |
| `arm_rr` | 63 | 31 | 32 | 0 | 0 | 0 | 0 |

## Min Payload Diagonal (for 2D XY Prop Clearance >= 5 mm)

- `companion_computer` (90×60 mm): **`241.41 mm`**
- `battery + margin + cable exit`: **`244.71 mm`**
- Configured diagonal: **`256.0 mm`**

## Mass & CG Breakdown

- Total: **688.51 g** (chassis 270.52 g, components 418.0 g)
- CG (X, Y, Z): **`[-2.787, 0.0, 25.514]` mm**

| Name | Category | Material | Mass (g) | CG (mm) |
|---|---|---|---:|---|
| `bottom_plate` | chassis | cfrp | 27.862 | `[0.0, 0.0, 1.25]` |
| `clamp_plate` | chassis | cfrp | 22.29 | `[-0.0, 0.0, -6.0]` |
| `top_plate` | chassis | cfrp | 11.798 | `[0.0, 0.0, 33.5]` |
| `companion_carrier` | chassis | cfrp | 14.548 | `[0.0, 0.0, -11.0]` |
| `hub_spacer` | chassis | cfrp | 36.457 | `[0.0, 0.0, -2.5]` |
| `arm_fr` | chassis | cfrp | 20.276 | `[69.33, -69.33, -2.5]` |
| `landing_foot_fr` | chassis | petg | 9.711 | `[90.51, -90.51, -18.01]` |
| `arm_fl` | chassis | cfrp | 20.276 | `[69.33, 69.33, -2.5]` |
| `landing_foot_fl` | chassis | petg | 9.711 | `[90.51, 90.51, -18.01]` |
| `arm_rl` | chassis | cfrp | 20.276 | `[-69.33, 69.33, -2.5]` |
| `landing_foot_rl` | chassis | petg | 9.711 | `[-90.51, 90.51, -18.01]` |
| `arm_rr` | chassis | cfrp | 20.276 | `[-69.33, -69.33, -2.5]` |
| `landing_foot_rr` | chassis | petg | 9.711 | `[-90.51, -90.51, -18.01]` |
| `standoff_fl` | chassis | aluminium | 1.639 | `[24.5, 15.0, 17.5]` |
| `standoff_fr` | chassis | aluminium | 1.639 | `[24.5, -15.0, 17.5]` |
| `standoff_rl` | chassis | aluminium | 1.639 | `[-24.5, 15.0, 17.5]` |
| `standoff_rr` | chassis | aluminium | 1.639 | `[-24.5, -15.0, 17.5]` |
| `battery_riser` | chassis | petg | 15.08 | `[-0.0, 0.0, 42.12]` |
| `camera_mount` | chassis | petg | 3.96 | `[35.5, 0.0, 17.5]` |
| `gps_antenna_mast` | chassis | petg | 12.016 | `[-79.93, 0.0, 57.89]` |
| `motor_fr` | component | lumped | 33.0 | `[90.51, -90.51, 15.0]` |
| `motor_fl` | component | lumped | 33.0 | `[90.51, 90.51, 15.0]` |
| `motor_rl` | component | lumped | 33.0 | `[-90.51, 90.51, 15.0]` |
| `motor_rr` | component | lumped | 33.0 | `[-90.51, -90.51, 15.0]` |
| `esc_4in1` | component | lumped | 15.0 | `[0.0, 0.0, 10.0]` |
| `flight_controller` | component | lumped | 10.0 | `[0.0, 0.0, 21.0]` |
| `battery` | component | lumped | 210.0 | `[0.0, 0.0, 61.1]` |
| `camera` | component | lumped | 8.5 | `[35.5, 0.0, 17.5]` |
| `gps` | component | lumped | 12.0 | `[-93.5, 0.0, 106.0]` |
| `receiver` | component | lumped | 2.5 | `[-22.0, 0.0, 15.0]` |
| `wiring_and_hardware` | component | lumped | 28.0 | `[-8.0, 0.0, 10.0]` |

## Assumptions

- Clearance mode: option_b_2d_xy with motor_to_motor_diagonal_mm = 256.0 mm (minimum for 2D XY clearance of battery+3mm+8mm cable exit is 254.6 mm; companion 90x60 is 241.7 mm).
- Every part is built in its own local Z=0..t origin frame and positioned in chassis_assembly.step via explicit cq.Location transforms.
- Double-shear sandwich: bottom_plate (2.5 mm), clamp_plate (2.0 mm), arms (5.0 mm) + central octagonal anti-rotation hub_spacer (5.0 mm, r_in=38.8 mm, 0.2 mm slip gap to arm roots at r=39.0 mm).
- Stack patterns: 30.5x30.5 mm M3 (3.2 mm) + 20x20 mm M2 (2.2 mm) matched on bottom_plate, clamp_plate, and top_plate (hole-to-hole web = 4.725 mm >= 4.5 mm).
- Standoff holes (+/-24.5, +/-15.0 mm) are concentric on bottom_plate, clamp_plate, and top_plate (0.000 mm error), with >11 mm clearance to the 5 mm arm roots.
- Central 16x10 mm wire-routing slot is aligned identically on bottom_plate, clamp_plate, and hub_spacer.
- All plate cuts use exact plate-local cutBlind(-thickness); zero cutThruAll() cutters translated outside the plate.

## Not Modelled

- Screw threads inside aluminium standoffs (smooth tubular sleeves, ID 3.2 mm).
- Fasteners (M3/M2 screws, nuts, washers, inserts) and battery straps.
- Individual carbon-fibre ply layup/anisotropy (isotropic bulk density used).
- Wires, connectors, PCBs, motors, propellers, camera optics, GPS internals — reserved as KEEPOUT_* volumes.
- Non-structural TPU/PETG mounts and cosmetic fillets < 1.5 mm are omitted from analysis_copy.step.
