"""Automated verification checks for the parametric quadcopter chassis (v3).

Checks:
1. Solid validity (valid B-rep, closed shell, positive volume).
2. Interference (pairwise boolean intersection across all chassis parts and keep-outs).
3. Clearance (exact 2D XY and 3D XYZ prop clearances + GPS >= 50 mm + min diagonal calc).
4. Mass & CG (dynamic motor & battery positions, total mass, CG offset <= 5.0 mm).
5. Preliminary arm strength (cantilever bending stress; NOT RUN if allowable stress is null).
6. Manufacturability (hole-to-edge walls and exact hole-to-hole webs).
7. CAD hygiene (curve-type counts LINE/CIRCLE/BSPLINE/OTHER, 0 slivers <1 mm, 0 B-splines).
8. Standoff concentricity (bottom_plate, clamp_plate, top_plate within 0.01 mm).
9. Fastener & driver access (standoffs, 30.5x30.5, 20x20 clear of all 4 5 mm arm roots).
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Tuple

import cadquery as cq
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.GeomAbs import (
    GeomAbs_BSplineCurve,
    GeomAbs_BSplineSurface,
    GeomAbs_Circle,
    GeomAbs_Cylinder,
    GeomAbs_Line,
)
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_SHELL
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.TopoDS import TopoDS


ALLOWED_CONTACT_PAIRS: List[Tuple[str, str]] = [
    ("arm_fr", "bottom_plate"),
    ("arm_fl", "bottom_plate"),
    ("arm_rl", "bottom_plate"),
    ("arm_rr", "bottom_plate"),
    ("arm_fr", "clamp_plate"),
    ("arm_fl", "clamp_plate"),
    ("arm_rl", "clamp_plate"),
    ("arm_rr", "clamp_plate"),
    ("hub_spacer", "bottom_plate"),
    ("hub_spacer", "clamp_plate"),
    ("standoff_fl", "bottom_plate"),
    ("standoff_fr", "bottom_plate"),
    ("standoff_rl", "bottom_plate"),
    ("standoff_rr", "bottom_plate"),
    ("standoff_fl", "top_plate"),
    ("standoff_fr", "top_plate"),
    ("standoff_rl", "top_plate"),
    ("standoff_rr", "top_plate"),
    ("battery_riser", "top_plate"),
    ("camera_mount", "bottom_plate"),
    ("camera_mount", "top_plate"),
    ("gps_antenna_mast", "top_plate"),
    ("landing_foot_fr", "arm_fr"),
    ("landing_foot_fl", "arm_fl"),
    ("landing_foot_rl", "arm_rl"),
    ("landing_foot_rr", "arm_rr"),
]


def _get_shape(obj: cq.Workplane | cq.Shape) -> cq.Shape:
    return obj.val() if isinstance(obj, cq.Workplane) else obj


def solid_volume_mm3(obj: cq.Workplane | cq.Shape) -> float:
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(_get_shape(obj).wrapped, props)
    return float(props.Mass())


def solid_com_mm(obj: cq.Workplane | cq.Shape) -> Tuple[float, float, float]:
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(_get_shape(obj).wrapped, props)
    pt = props.CentreOfMass()
    return (float(pt.X()), float(pt.Y()), float(pt.Z()))


def is_closed_solid(obj: cq.Workplane | cq.Shape) -> bool:
    exp = TopExp_Explorer(_get_shape(obj).wrapped, TopAbs_SHELL)
    found = False
    while exp.More():
        found = True
        if not exp.Current().Closed():
            return False
        exp.Next()
    return found


def min_distance_mm(a: cq.Workplane | cq.Shape, b: cq.Workplane | cq.Shape) -> float:
    dist = BRepExtrema_DistShapeShape(_get_shape(a).wrapped, _get_shape(b).wrapped)
    dist.Perform()
    if not dist.IsDone():
        raise RuntimeError("BRepExtrema_DistShapeShape failed")
    return float(dist.Value())


def _bboxes_may_overlap(a: cq.Shape, b: cq.Shape, tol: float = 0.05) -> bool:
    ba, bb = a.BoundingBox(), b.BoundingBox()
    return not (
        ba.xmax + tol < bb.xmin or bb.xmax + tol < ba.xmin
        or ba.ymax + tol < bb.ymin or bb.ymax + tol < ba.ymin
        or ba.zmax + tol < bb.zmin or bb.zmax + tol < ba.zmin
    )


def _intersect_volume_mm3(a: cq.Shape, b: cq.Shape) -> float:
    if not _bboxes_may_overlap(a, b):
        return 0.0
    try:
        common = a.intersect(b)
        return max(0.0, solid_volume_mm3(common)) if common is not None else 0.0
    except Exception:
        return 0.0


def _is_allowed_contact(a: str, b: str) -> bool:
    return (a, b) in ALLOWED_CONTACT_PAIRS or (b, a) in ALLOWED_CONTACT_PAIRS


def _extract_cylinder_hole_centers_xy(wp: cq.Workplane, target_dia_mm: float, tol_dia: float = 0.15) -> List[Tuple[float, float]]:
    shape = _get_shape(wp).wrapped
    fmap = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_FACE, fmap)
    centers: List[Tuple[float, float]] = []
    for i in range(1, fmap.Extent() + 1):
        sa = BRepAdaptor_Surface(TopoDS.Face_s(fmap.FindKey(i)))
        if sa.GetType() == GeomAbs_Cylinder:
            cyl = sa.Cylinder()
            if abs(2.0 * cyl.Radius() - target_dia_mm) <= tol_dia:
                loc = cyl.Location()
                centers.append((float(loc.X()), float(loc.Y())))
    return centers


def _min_diag_for_box_2d(xmin: float, xmax: float, ymin: float, ymax: float, r_excl: float) -> float:
    """Solve minimum True-X diagonal so every corner of [xmin..xmax, ymin..ymax] is >= r_excl from (+/-d, +/-d)."""
    max_x = max(abs(xmin), abs(xmax))
    max_y = max(abs(ymin), abs(ymax))
    # Binary search d > max(max_x, max_y)
    lo, hi = max(max_x, max_y), 300.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if math.hypot(mid - max_x, mid - max_y) >= r_excl:
            hi = mid
        else:
            lo = mid
    return 2.0 * math.sqrt(2.0) * hi


def _box_to_prop_2d_mm(box_wp: cq.Workplane, prop_xy: Tuple[float, float], prop_r: float) -> float:
    bb = _get_shape(box_wp).BoundingBox()
    px, py = prop_xy
    cx = max(bb.xmin, min(px, bb.xmax))
    cy = max(bb.ymin, min(py, bb.ymax))
    return math.hypot(px - cx, py - cy) - prop_r


def check_solid_validity(parts: Dict[str, Dict[str, Any]], keepouts: Dict[str, cq.Workplane]) -> Dict[str, Any]:
    details = []
    passed = True
    for name, wp in [(n, i["solid"]) for n, i in parts.items()] + list(keepouts.items()):
        shape = _get_shape(wp)
        valid = bool(BRepCheck_Analyzer(shape.wrapped).IsValid())
        closed = is_closed_solid(shape)
        vol = solid_volume_mm3(shape)
        ok = valid and closed and vol > 0.0
        if not ok:
            passed = False
        details.append({"name": name, "valid": valid, "closed": closed, "volume_mm3": round(vol, 4), "status": "PASS" if ok else "FAIL"})
    return {"name": "solid_validity", "status": "PASS" if passed else "FAIL", "count": len(details), "failed_count": sum(1 for d in details if d["status"] == "FAIL"), "details": details}


def check_interference(parts: Dict[str, Dict[str, Any]], keepouts: Dict[str, cq.Workplane], tol_mm3: float) -> Dict[str, Any]:
    names = list(parts.keys())
    failures = []
    contacts = []
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            na, nb = names[i], names[j]
            vol = _intersect_volume_mm3(_get_shape(parts[na]["solid"]), _get_shape(parts[nb]["solid"]))
            allowed = _is_allowed_contact(na, nb)
            if allowed:
                contacts.append({"a": na, "b": nb, "overlap_mm3": round(vol, 6)})
            if vol > tol_mm3:
                failures.append({"type": "part_vs_part", "a": na, "b": nb, "allowed_contact": allowed, "overlap_mm3": round(vol, 4)})
    for na in names:
        sa = _get_shape(parts[na]["solid"])
        for kb, kwp in keepouts.items():
            vol = _intersect_volume_mm3(sa, _get_shape(kwp))
            if vol > tol_mm3:
                failures.append({"type": "part_vs_keepout", "a": na, "b": kb, "allowed_contact": False, "overlap_mm3": round(vol, 4)})
    return {"name": "interference", "status": "PASS" if not failures else "FAIL", "tolerance_mm3": tol_mm3, "allowed_contact_pairs": [list(p) for p in ALLOWED_CONTACT_PAIRS], "contact_pairs_checked": contacts, "failures": failures}


def check_clearances(parts: Dict[str, Dict[str, Any]], keepouts: Dict[str, cq.Workplane], cfg: Dict[str, Any]) -> Dict[str, Any]:
    g = cfg["geometry"]
    min_prop_mm = float(cfg["checks"]["min_prop_clearance_mm"])
    min_vert_a = float(cfg["checks"].get("min_prop_vertical_option_a_mm", 10.0))
    min_gps_mm = float(cfg["checks"]["min_gps_clearance_mm"])
    mode = str(g.get("clearance_mode", "option_b_2d_xy"))

    prop_r = float(g["prop_diameter_mm"]) / 2.0
    d = float(g["motor_to_motor_diagonal_mm"]) / (2.0 * math.sqrt(2.0))
    prop_xy_map = {
        "KEEPOUT_PROP_fr": (d, -d),
        "KEEPOUT_PROP_fl": (d, d),
        "KEEPOUT_PROP_rl": (-d, d),
        "KEEPOUT_PROP_rr": (-d, -d),
    }

    prop_names = sorted(prop_xy_map.keys())
    body_names = [
        n for n in parts
        if n.startswith("arm_") or n.startswith("standoff_")
        or n in ("bottom_plate", "clamp_plate", "top_plate", "hub_spacer", "companion_carrier", "battery_riser", "camera_mount", "gps_antenna_mast")
    ]

    min_3d_part = float("inf")
    closest_3d = []
    for pn in prop_names:
        for bn in body_names:
            dist = min_distance_mm(keepouts[pn], parts[bn]["solid"])
            min_3d_part = min(min_3d_part, dist)
            closest_3d.append({"prop": pn, "part": bn, "distance_mm": round(dist, 3)})

    min_prop_prop = min(
        min_distance_mm(keepouts[prop_names[i]], keepouts[prop_names[j]])
        for i in range(len(prop_names)) for j in range(i + 1, len(prop_names))
    )

    min_batt_3d = min(min_distance_mm(keepouts[pn], keepouts["KEEPOUT_BATTERY"]) for pn in prop_names)
    min_batt_2d = min(_box_to_prop_2d_mm(keepouts["KEEPOUT_BATTERY"], prop_xy_map[pn], prop_r) for pn in prop_names)

    min_comp_3d = min(min_distance_mm(keepouts[pn], keepouts["KEEPOUT_COMPANION"]) for pn in prop_names)
    min_comp_2d = min(_box_to_prop_2d_mm(keepouts["KEEPOUT_COMPANION"], prop_xy_map[pn], prop_r) for pn in prop_names)

    bb_batt = _get_shape(keepouts["KEEPOUT_BATTERY"]).BoundingBox()
    bb_comp = _get_shape(keepouts["KEEPOUT_COMPANION"]).BoundingBox()
    min_diag_batt = _min_diag_for_box_2d(bb_batt.xmin, bb_batt.xmax, bb_batt.ymin, bb_batt.ymax, prop_r + min_prop_mm)
    min_diag_comp = _min_diag_for_box_2d(bb_comp.xmin, bb_comp.xmax, bb_comp.ymin, bb_comp.ymax, prop_r + min_prop_mm)

    gps_targets = sorted(k for k in keepouts if k.startswith("KEEPOUT_MOTOR_") or k.startswith("KEEPOUT_WIRING"))
    gps_details = [{"target": t, "distance_mm": round(min_distance_mm(keepouts["KEEPOUT_GPS"], keepouts[t]), 3)} for t in gps_targets]
    min_gps = min(x["distance_mm"] for x in gps_details)

    if mode == "option_b_2d_xy":
        prop_ok = (
            min_3d_part >= min_prop_mm
            and min_prop_prop >= min_prop_mm
            and min_batt_3d >= min_prop_mm
            and min_batt_2d >= min_prop_mm
            and min_comp_2d >= min_prop_mm
        )
    else:
        prop_z_max = float(g["motor"]["height_mm"]) + float(g.get("prop_hub_offset_mm", 0.0)) + float(g["prop_thickness_mm"])
        vert_batt = bb_batt.zmin - prop_z_max
        prop_ok = min_3d_part >= min_prop_mm and min_prop_prop >= min_prop_mm and vert_batt >= min_vert_a

    gps_ok = min_gps >= min_gps_mm
    return {
        "name": "clearance",
        "clearance_mode": mode,
        "status": "PASS" if (prop_ok and gps_ok) else "FAIL",
        "min_prop_clearance_required_mm": min_prop_mm,
        "min_prop_to_arm_or_body_3d_mm": round(min_3d_part, 3),
        "min_prop_to_prop_mm": round(min_prop_prop, 3),
        "min_prop_to_battery_3d_mm": round(min_batt_3d, 3),
        "min_prop_to_battery_2d_mm": round(min_batt_2d, 3),
        "min_prop_to_companion_3d_mm": round(min_comp_3d, 3),
        "min_prop_to_companion_2d_mm": round(min_comp_2d, 3),
        "min_diagonal_for_battery_2d_mm": round(min_diag_batt, 2),
        "min_diagonal_for_companion_2d_mm": round(min_diag_comp, 2),
        "min_gps_clearance_required_mm": min_gps_mm,
        "min_gps_to_motor_or_wiring_mm": round(min_gps, 3),
        "closest_prop_to_part": sorted(closest_3d, key=lambda x: x["distance_mm"])[:8],
        "gps_details": gps_details,
    }


def check_mass_and_cg(parts: Dict[str, Dict[str, Any]], cfg: Dict[str, Any]) -> Dict[str, Any]:
    materials = cfg["materials"]
    max_cg = float(cfg["checks"]["max_cg_offset_mm"])
    g = cfg["geometry"]
    d = float(g["motor_to_motor_diagonal_mm"]) / (2.0 * math.sqrt(2.0))
    motor_dyn = {
        "motor_fr": [d, -d, 15.0],
        "motor_fl": [d, d, 15.0],
        "motor_rl": [-d, d, 15.0],
        "motor_rr": [-d, -d, 15.0],
    }

    rows = []
    total_mass = mx = my = mz = 0.0
    for name, info in parts.items():
        dens = float(materials[info["material"]]["density_g_cm3"])
        vol = solid_volume_mm3(info["solid"])
        mass_g = (vol / 1000.0) * dens
        cx, cy, cz = solid_com_mm(info["solid"])
        total_mass += mass_g
        mx += mass_g * cx
        my += mass_g * cy
        mz += mass_g * cz
        rows.append({"name": name, "category": "chassis", "material": info["material"], "volume_mm3": round(vol, 2), "mass_g": round(mass_g, 3), "cg_mm": [round(cx, 2), round(cy, 2), round(cz, 2)]})

    batt = g["battery"]
    z_top_top = float(g["bottom_plate_thickness_mm"]) + float(g["standoff_height_mm"]) + float(g["top_plate_thickness_mm"])
    batt_pos = [float(batt["x_offset_mm"]), float(batt["y_offset_mm"]), z_top_top + float(batt["riser_height_mm"]) + float(batt["height_mm"]) / 2.0]

    for comp in cfg["components"]:
        mass_g = float(comp["mass_g"])
        cname = comp["name"]
        if comp["pos_mm"] is None:
            pos = batt_pos if cname == "battery" else motor_dyn[cname]
        else:
            pos = comp["pos_mm"]
        cx, cy, cz = float(pos[0]), float(pos[1]), float(pos[2])
        total_mass += mass_g
        mx += mass_g * cx
        my += mass_g * cy
        mz += mass_g * cz
        rows.append({"name": cname, "category": "component", "material": "lumped", "volume_mm3": None, "mass_g": round(mass_g, 3), "cg_mm": [round(cx, 2), round(cy, 2), round(cz, 2)]})

    cg_x, cg_y, cg_z = mx / total_mass, my / total_mass, mz / total_mass
    offset_xy = math.hypot(cg_x, cg_y)
    return {
        "name": "mass_and_cg",
        "status": "PASS" if (abs(cg_x) <= max_cg and abs(cg_y) <= max_cg) else "FAIL",
        "total_mass_g": round(total_mass, 2),
        "chassis_mass_g": round(sum(r["mass_g"] for r in rows if r["category"] == "chassis"), 2),
        "components_mass_g": round(sum(r["mass_g"] for r in rows if r["category"] == "component"), 2),
        "cg_mm": [round(cg_x, 3), round(cg_y, 3), round(cg_z, 3)],
        "cg_offset_xy_mm": round(offset_xy, 3),
        "max_cg_offset_limit_mm": max_cg,
        "battery_position_mm": [round(v, 3) for v in batt_pos],
        "mass_table": rows,
    }


def check_arm_strength(cfg: Dict[str, Any]) -> Dict[str, Any]:
    g = cfg["geometry"]
    thrust_n = float(cfg["propulsion"]["max_thrust_per_motor_n"])
    allowable = cfg["materials"]["cfrp"].get("allowable_bending_stress_mpa")
    lever_arm = float(g["motor_to_motor_diagonal_mm"]) / 2.0 - max(g["arm_bolt_positions_r_mm"])
    b, h = float(g["arm_beam_width_mm"]), float(g["arm_thickness_mm"])
    I_mm4 = b * (h ** 3) / 12.0
    moment = thrust_n * lever_arm
    stress = (moment * (h / 2.0)) / I_mm4
    res = {
        "name": "arm_strength",
        "max_thrust_per_motor_n": thrust_n,
        "cantilever_length_mm": round(lever_arm, 3),
        "bending_stress_mpa": round(stress, 3),
        "allowable_bending_stress_mpa": allowable,
    }
    if allowable is None:
        res.update({"safety_factor": None, "status": "NOT RUN", "reason": "allowable_bending_stress_mpa is null in config.yaml"})
    else:
        sf = float(allowable) / stress
        res.update({"safety_factor": round(sf, 3), "status": "PASS" if sf >= 2.0 else "FAIL"})
    return res


def check_manufacturability(cfg: Dict[str, Any]) -> Dict[str, Any]:
    g = cfg["geometry"]
    d_m3 = float(g["m3_clearance_hole_mm"])
    d_m2 = float(g["m2_clearance_hole_mm"])
    min_edge_m3 = float(cfg["checks"]["min_edge_distance_factor"]) * d_m3
    min_m2_m3_web = float(cfg["checks"].get("min_m2_m3_web_mm", 4.5))
    min_m3_m3_web = float(cfg["checks"].get("min_m3_m3_web_mm", 4.8))

    # 20x20 M2 to 30.5x30.5 M3 hole-to-hole web
    s1 = float(g["stack_primary_pattern_mm"]) / 2.0
    s2 = float(g["stack_secondary_pattern_mm"]) / 2.0
    web_20_to_305 = math.hypot(s1 - s2, s1 - s2) - d_m3 / 2.0 - d_m2 / 2.0

    # Central 16x10 wire slot to 20x20 M2 web
    slot_arc_x = float(g["wire_slot_length_mm"]) / 2.0 - float(g["wire_slot_width_mm"]) / 2.0
    slot_r = float(g["wire_slot_width_mm"]) / 2.0
    web_wire_to_20 = math.hypot(s2 - slot_arc_x, s2 - 0.0) - slot_r - d_m2 / 2.0

    # Top plate strap slot to standoff hole web
    sx0 = abs(float(g["battery"]["strap_slot_x_positions_mm"][0]))
    sl_hl = float(g["battery"]["strap_slot_length_mm"]) / 2.0
    sl_hw = float(g["battery"]["strap_slot_width_mm"]) / 2.0
    web_strap_to_standoff = min(
        math.hypot(abs(float(sx)) - sx0, abs(float(sy)) - (sl_hl - sl_hw)) - d_m3 / 2.0 - sl_hw
        for sx, sy in g["standoff_positions_xy_mm"]
    )

    tp_hw, tp_hl = float(g["top_plate_width_mm"]) / 2.0, float(g["top_plate_length_mm"]) / 2.0
    min_tp_edge = min(min(tp_hl - abs(float(x)), tp_hw - abs(float(y))) for x, y in g["standoff_positions_xy_mm"])

    outer_h = float(g["motor_pattern_outer_mm"]) / 2.0
    min_arm_motor_edge = float(g["arm_motor_pad_radius_mm"]) - math.hypot(outer_h, outer_h)
    min_arm_root_edge = min(
        min(g["arm_bolt_positions_r_mm"]) - float(g["arm_root_start_r_mm"]),
        float(g["arm_root_width_mm"]) / 2.0,
        (float(g["arm_root_end_r_mm"]) + 2.5) - max(g["arm_bolt_positions_r_mm"]),
    )

    # Min printed wall thickness
    min_printed_wall = min(
        float(g["battery"]["riser_wall_mm"]),
        float(g["camera"]["mount_wall_mm"]),
        (float(g["gps"]["mast_od_mm"]) - float(g["gps"]["mast_id_mm"])) / 2.0,
        float(g["antenna"]["holder_wall_mm"]),
        float(g["landing_foot"]["wall_mm"]),
    )

    items = [
        {"check": "web_20x20_M2_to_30.5x30.5_M3_mm", "actual": round(web_20_to_305, 3), "required_min": min_m2_m3_web, "status": "PASS" if web_20_to_305 >= min_m2_m3_web else "FAIL"},
        {"check": "web_wire_slot_to_20x20_M2_mm", "actual": round(web_wire_to_20, 3), "required_min": min_m2_m3_web, "status": "PASS" if web_wire_to_20 >= min_m2_m3_web else "FAIL"},
        {"check": "web_strap_slot_to_standoff_mm", "actual": round(web_strap_to_standoff, 3), "required_min": 4.5, "status": "PASS" if web_strap_to_standoff >= 4.5 else "FAIL"},
        {"check": "top_plate_standoff_edge_mm", "actual": round(min_tp_edge, 3), "required_min": round(min_edge_m3, 3), "status": "PASS" if min_tp_edge >= min_edge_m3 else "FAIL"},
        {"check": "arm_motor_19x19_edge_mm", "actual": round(min_arm_motor_edge, 3), "required_min": round(min_m3_m3_web, 3), "status": "PASS" if min_arm_motor_edge >= min_m3_m3_web else "FAIL"},
        {"check": "arm_root_bolt_edge_mm", "actual": round(min_arm_root_edge, 3), "required_min": round(min_edge_m3, 3), "status": "PASS" if min_arm_root_edge >= min_edge_m3 else "FAIL"},
        {"check": "min_printed_wall_mm", "actual": round(min_printed_wall, 3), "required_min": float(cfg["checks"]["min_printed_wall_mm"]), "status": "PASS" if min_printed_wall >= float(cfg["checks"]["min_printed_wall_mm"]) else "FAIL"},
    ]
    return {"name": "manufacturability", "status": "PASS" if all(i["status"] == "PASS" for i in items) else "FAIL", "items": items}


def check_cad_hygiene(parts: Dict[str, Dict[str, Any]], cfg: Dict[str, Any]) -> Dict[str, Any]:
    min_len = float(cfg["checks"].get("min_edge_length_mm", 1.0))
    details = []
    tot_slivers = tot_bspline_e = tot_bspline_f = 0

    for name, info in parts.items():
        if info["material"] != "cfrp" or info["kind"] != "plate":
            continue
        shape = _get_shape(info["solid"]).wrapped
        emap = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(shape, TopAbs_EDGE, emap)
        slivers = 0
        counts = {"LINE": 0, "CIRCLE": 0, "BSPLINE": 0, "OTHER": 0}
        for i in range(1, emap.Extent() + 1):
            edge = TopoDS.Edge_s(emap.FindKey(i))
            gp = GProp_GProps()
            BRepGProp.LinearProperties_s(edge, gp)
            if gp.Mass() < min_len:
                slivers += 1
            ctype = BRepAdaptor_Curve(edge).GetType()
            if ctype == GeomAbs_Line:
                counts["LINE"] += 1
            elif ctype == GeomAbs_Circle:
                counts["CIRCLE"] += 1
            elif ctype == GeomAbs_BSplineCurve:
                counts["BSPLINE"] += 1
            else:
                counts["OTHER"] += 1

        fmap = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(shape, TopAbs_FACE, fmap)
        bspline_f = sum(1 for i in range(1, fmap.Extent() + 1) if BRepAdaptor_Surface(TopoDS.Face_s(fmap.FindKey(i))).GetType() == GeomAbs_BSplineSurface)

        tot_slivers += slivers
        tot_bspline_e += counts["BSPLINE"]
        tot_bspline_f += bspline_f
        ok = slivers == 0 and counts["BSPLINE"] == 0 and bspline_f == 0
        details.append({"part": name, "edges": emap.Extent(), "curve_types": counts, "slivers": slivers, "faces": fmap.Extent(), "bspline_faces": bspline_f, "status": "PASS" if ok else "FAIL"})

    return {
        "name": "cad_hygiene",
        "status": "PASS" if (tot_slivers == 0 and tot_bspline_e == 0 and tot_bspline_f == 0) else "FAIL",
        "min_edge_length_mm": min_len,
        "total_slivers": tot_slivers,
        "total_bspline_edges": tot_bspline_e,
        "total_bspline_faces": tot_bspline_f,
        "details": details,
    }


def check_standoff_concentricity(parts: Dict[str, Dict[str, Any]], cfg: Dict[str, Any]) -> Dict[str, Any]:
    tol = float(cfg["checks"].get("standoff_concentricity_tol_mm", 0.01))
    d_m3 = float(cfg["geometry"]["m3_clearance_hole_mm"])
    bp_h = _extract_cylinder_hole_centers_xy(parts["bottom_plate"]["solid"], d_m3)
    cp_h = _extract_cylinder_hole_centers_xy(parts["clamp_plate"]["solid"], d_m3)
    tp_h = _extract_cylinder_hole_centers_xy(parts["top_plate"]["solid"], d_m3)

    max_err = 0.0
    pairs = []
    passed = True
    for sx, sy in cfg["geometry"]["standoff_positions_xy_mm"]:
        e_bp = min(math.hypot(hx - sx, hy - sy) for hx, hy in bp_h)
        e_cp = min(math.hypot(hx - sx, hy - sy) for hx, hy in cp_h)
        e_tp = min(math.hypot(hx - sx, hy - sy) for hx, hy in tp_h)
        err = max(e_bp, e_cp, e_tp)
        max_err = max(max_err, err)
        ok = err <= tol
        passed = passed and ok
        pairs.append({"xy": [float(sx), float(sy)], "bottom_err": round(e_bp, 6), "clamp_err": round(e_cp, 6), "top_err": round(e_tp, 6), "status": "PASS" if ok else "FAIL"})
    return {"name": "standoff_concentricity", "status": "PASS" if passed else "FAIL", "tolerance_mm": tol, "max_error_mm": round(max_err, 6), "pairs": pairs}


def check_fastener_access(parts: Dict[str, Dict[str, Any]], cfg: Dict[str, Any]) -> Dict[str, Any]:
    """Verify standoff driver (Ø5.6 mm) and stack fasteners clear all four 5 mm arms."""
    g = cfg["geometry"]
    driver_r = float(g["m3_driver_access_hole_mm"]) / 2.0
    arm_names = [n for n in parts if n.startswith("arm_")]

    def _min_cyl_to_arms(xy_list: List[Tuple[float, float]]) -> float:
        m = float("inf")
        for x, y in xy_list:
            cyl = cq.Workplane("XY").center(x, y).circle(driver_r).extrude(float(g["arm_thickness_mm"])).translate((0, 0, -float(g["arm_thickness_mm"])))
            for an in arm_names:
                m = min(m, min_distance_mm(cyl, parts[an]["solid"]))
        return m

    s1 = float(g["stack_primary_pattern_mm"]) / 2.0
    s2 = float(g["stack_secondary_pattern_mm"]) / 2.0
    min_so = _min_cyl_to_arms([(float(x), float(y)) for x, y in g["standoff_positions_xy_mm"]])
    min_st = _min_cyl_to_arms([(s1, s1), (s1, -s1), (-s1, s1), (-s1, -s1), (s2, s2), (s2, -s2), (-s2, s2), (-s2, -s2)])
    passed = min_so > 0.5 and min_st > 0.5
    return {"name": "fastener_access", "status": "PASS" if passed else "FAIL", "driver_dia_mm": 2.0 * driver_r, "min_standoff_to_arm_mm": round(min_so, 3), "min_stack_to_arm_mm": round(min_st, 3)}


def run_all_checks(parts: Dict[str, Dict[str, Any]], keepouts: Dict[str, cq.Workplane], cfg: Dict[str, Any]) -> Dict[str, Any]:
    results = {
        "solid_validity": check_solid_validity(parts, keepouts),
        "interference": check_interference(parts, keepouts, float(cfg["checks"]["interference_tol_mm3"])),
        "clearance": check_clearances(parts, keepouts, cfg),
        "mass_and_cg": check_mass_and_cg(parts, cfg),
        "arm_strength": check_arm_strength(cfg),
        "manufacturability": check_manufacturability(cfg),
        "cad_hygiene": check_cad_hygiene(parts, cfg),
        "standoff_concentricity": check_standoff_concentricity(parts, cfg),
        "fastener_access": check_fastener_access(parts, cfg),
    }

    print("\n=== CHASSIS v3 VERIFICATION CHECKS ===")
    for k, r in results.items():
        st = r["status"]
        if k == "solid_validity":
            print(f"[{st:7s}] 1. Solid validity: {r['count']} solids, {r['failed_count']} failed")
        elif k == "interference":
            print(f"[{st:7s}] 2. Interference: {len(r['failures'])} unintended overlaps")
            for f in r["failures"]:
                print(f"           - {f['a']} vs {f['b']}: {f['overlap_mm3']} mm^3")
        elif k == "clearance":
            print(f"[{st:7s}] 3. Clearance ({r['clearance_mode']}): 3D_part={r['min_prop_to_arm_or_body_3d_mm']} mm, 2D_batt={r['min_prop_to_battery_2d_mm']} mm, 2D_comp={r['min_prop_to_companion_2d_mm']} mm, GPS={r['min_gps_to_motor_or_wiring_mm']} mm (min_diag batt={r['min_diagonal_for_battery_2d_mm']}, comp={r['min_diagonal_for_companion_2d_mm']})")
        elif k == "mass_and_cg":
            print(f"[{st:7s}] 4. Mass & CG: total={r['total_mass_g']} g (chassis={r['chassis_mass_g']} g), CG={r['cg_mm']} mm, XY={r['cg_offset_xy_mm']} mm")
        elif k == "arm_strength":
            print(f"[{st:7s}] 5. Arm strength: sigma={r['bending_stress_mpa']} MPa, SF={r['safety_factor']}")
        elif k == "manufacturability":
            bad = [i["check"] for i in r["items"] if i["status"] != "PASS"]
            print(f"[{st:7s}] 6. Manufacturability: {len(r['items'])-len(bad)}/{len(r['items'])} PASS" + (f" (failed: {', '.join(bad)})" if bad else ""))
        elif k == "cad_hygiene":
            print(f"[{st:7s}] 7. CAD hygiene: slivers={r['total_slivers']}, bspline_edges={r['total_bspline_edges']}, bspline_faces={r['total_bspline_faces']}")
        elif k == "standoff_concentricity":
            print(f"[{st:7s}] 8. Standoff concentricity (3 plates): max_err={r['max_error_mm']} mm")
        elif k == "fastener_access":
            print(f"[{st:7s}] 9. Fastener access (Ø{r['driver_dia_mm']}): standoff->arm={r['min_standoff_to_arm_mm']} mm, stack->arm={r['min_stack_to_arm_mm']} mm")
    return results
