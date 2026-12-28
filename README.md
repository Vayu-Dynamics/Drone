# Vayu 5-inch True-X Quadcopter Chassis

Parametric CadQuery (OCP) quadcopter chassis (`256 mm` diagonal, 5-inch props) with double-shear arm clamping, octagonal anti-rotation hub spacer, and pre-exported STEP, DXF, and STL files.

## How to Open the Model

All ready-to-open files are in `chassis/out/`.

### SOLIDWORKS
1. Open SOLIDWORKS and click **File → Open**.
2. Set the file filter to **STEP (\*.step; \*.stp)**.
3. Select `chassis/out/chassis_assembly.step` (all parts, named and coloured).
4. Optional: open `chassis/out/keepouts.step` to inspect reserved spaces for the FC/ESC stack, battery, motors, prop discs, camera, GPS, and companion computer.

**If the viewport looks blank after import:**
- Press **`F`** (Zoom to Fit), or **`Ctrl+7`** (Isometric) then **`F`**.
- Press **`Ctrl+Q`** to force a rebuild.
- Check the **FeatureManager Design Tree** on the left; right-click hidden/grey items and click **Show**.
- If 3D Interconnect still shows an empty screen: **Tools → Options → System Options → Import**, uncheck **Enable 3D Interconnect**, and re-open `chassis_assembly.step`.

### FreeCAD / Fusion 360 / Onshape / eDrawings
- **FreeCAD:** **File → Open** → `chassis/out/chassis_assembly.step` (press **`V`**, **`F`** to fit).
- **Fusion 360:** **File → Open → Open from my computer** → `chassis/out/chassis_assembly.step`.
- **Onshape:** **Create → Import** → `chassis/out/chassis_assembly.step`.
- **eDrawings:** double-click or drag `chassis/out/chassis_assembly.step` into the window.

### Ansys Student (FEA)
- **Solid mesh:** import `chassis/out/analysis_copy.step` (structural CFRP bodies only; TPU mounts and small cosmetic features removed).
- **Shell mesh:** import `chassis/out/analysis_midsurfaces.step` (planar mid-surfaces of the plates and arms).

### CNC / Waterjet (DXF)
Open these 1:1 mm profiles in your CAM tool:
- `chassis/out/bottom_plate.dxf` (`2.5 mm` CFRP)
- `chassis/out/clamp_plate.dxf` (`2.0 mm` CFRP)
- `chassis/out/top_plate.dxf` (`2.0 mm` CFRP)
- `chassis/out/hub_spacer.dxf` (`5.0 mm` CFRP)
- `chassis/out/arm.dxf` (`5.0 mm` CFRP, cut ×4)

### 3D Printing (STL, PETG / TPU)
Slice directly in PrusaSlicer / Bambu Studio / Cura (`≥ 3` walls):
- `chassis/out/battery_riser.stl`
- `chassis/out/camera_mount.stl`
- `chassis/out/gps_antenna_mast.stl`
- `chassis/out/landing_foot.stl` (print ×4)

### Quick Preview (No CAD App Needed)
- `chassis/out/preview_iso.png`
- `chassis/out/preview_top.png`
- `chassis/out/report.md` (mass, CG, clearances, curve counts, check results)

## Regenerate & Test

```powershell
python -m pip install cadquery ezdxf pyyaml numpy matplotlib pillow pytest
cd chassis
python build_chassis.py --config config.yaml
pytest -v tests/test_chassis.py
```

Edit dimensions, masses, clearance mode (`option_b_2d_xy` vs `option_a_3d_vertical`), or `materials.cfrp.allowable_bending_stress_mpa` in `chassis/config.yaml`.
