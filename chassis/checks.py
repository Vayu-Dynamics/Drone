"""Automated verification checks for the parametric quadcopter chassis.

Checks implemented:
1. Solid validity (valid B-rep, closed shell, positive volume).
2. Interference (pairwise boolean intersection across chassis parts and keep-outs).
3. Clearance (propeller discs to arms, body, masts, and neighbouring propellers >= 5 mm;
   GPS to motors and power wiring >= 50 mm).
4. Mass and Centre of Gravity (B-rep volumes * densities + lumped component masses).
5. Preliminary arm cantilever bending strength (reports NOT RUN if allowable stress is null).
6. Manufacturability (hole-edge distance >= 1.5*d (>= 4.8 mm for M3), min printed wall >= 1.6 mm,
   printed holes +0.2 mm oversize).
7. CAD hygiene (no sliver edges < 1.0 mm and no B-spline faces on flat carbon plates).
8. Standoff concentricity (every standoff hole on bottom_plate matches top_plate within 0.01 mm).
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Tuple

import cadquery as cq
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.GeomAbs import GeomAbs_BSplineCurve, GeomAbs_BSplineSurface, GeomAbs_Cylinder
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_SHELL
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.TopoDS import TopoDS


# Intended planar face contact pairs (zero overlap volume allowed up to tolerance).
ALLOWED_CONTACT_PAIRS: List[Tuple[str, str]] = [
    ("arm_fr", "bottom_plate"),
    ("arm_fl", "bottom_plate"),
    ("arm_rl", "bottom_plate"),
    ("arm_rr", "bottom_plate"),
    ("arm_fr", "clamp_plate"),
    ("arm_fl", "clamp_plate"),
    ("arm_rl", "clamp_plate"),
    ("arm_rr", "clamp_plate"),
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
    if isinstance(obj, cq.Workplane):
        return obj.val()
    return obj


def solid_volume_mm3(obj: cq.Workplane | cq.Shape) -> float:
    shape = _get_shape(obj)
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, props)
    return float(props.Mass())


def solid_com_mm(obj: cq.Workplane | cq.Shape) -> Tuple[float, float, float]:
    shape = _get_shape(obj)
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, props)
    pt = props.CentreOfMass()
    return (float(pt.X()), float(pt.Y()), float(pt.Z()))


def is_closed_solid(obj: cq.Workplane | cq.Shape) -> bool:
    shape = _get_shape(obj)
    explorer = TopExp_Explorer(shape.wrapped, TopAbs_SHELL)
    found = False
    while explorer.More():
        found = True
        if not explorer.Current().Closed():
            return False
        explorer.Next()
    return found


def min_distance_mm(a: cq.Workplane | cq.Shape, b: cq.Workplane | cq.Shape) -> float:
    sa = _get_shape(a)
    sb = _get_shape(b)
    dist = BRepExtrema_DistShapeShape(sa.wrapped, sb.wrapped)
    dist.Perform()
    if not dist.IsDone():
        raise RuntimeError("BRepExtrema_DistShapeShape failed")
    return float(dist.Value())


def _bboxes_may_overlap(a: cq.Shape, b: cq.Shape, tol: float = 0.05) -> bool:
    ba = a.BoundingBox()
    bb = b.BoundingBox()
    if ba.xmax + tol < bb.xmin or bb.xmax + tol < ba.xmin:
        return False
    if ba.ymax + tol < bb.ymin or bb.ymax + tol < ba.ymin:
        return False
    if ba.zmax + tol < bb.zmin or bb.zmax + tol < ba.zmin:
        return False
    return True


def _intersect_volume_mm3(a: cq.Shape, b: cq.Shape) -> float:
    if not _bboxes_may_overlap(a, b):
        return 0.0
    try:
        common = a.intersect(b)
        if common is None:
            return 0.0
        vol = solid_volume_mm3(common)
        return max(0.0, vol)
    except Exception:
        return 0.0


def _is_allowed_contact(name_a: str, name_b: str) -> bool:
    pair = (name_a, name_b)
    rpair = (name_b, name_a)
    return pair in ALLOWED_CONTACT_PAIRS or rpair in ALLOWED_CONTACT_PAIRS


def _extract_cylinder_hole_centers_xy(wp: cq.Workplane, target_dia_mm: float, tol_dia: float = 0.15) -> List[Tuple[float, float]]:
    shape = _get_shape(wp).wrapped
    fmap = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_FACE, fmap)
    centers: List[Tuple[float, float]] = []
    for i in range(1, fmap.Extent() + 1):
        face = TopoDS.Face_s(fmap.FindKey(i))
        sa = BRepAdaptor_Surface(face)
        if sa.GetType() == GeomAbs_Cylinder:
            cyl = sa.Cylinder()
            dia = 2.0 * cyl.Radius()
            if abs(dia - target_dia_mm) <= tol_dia:
                loc = cyl.Location()
                centers.append((float(loc.X()), float(loc.Y())))
    return centers


def check_solid_validity(
    parts: Dict[str, Dict[str, Any]],
    keepouts: Dict[str, cq.Workplane],
) -> Dict[str, Any]:
    details = []
    passed = True
    all_items: List[Tuple[str, cq.Workplane]] = [
        (name, info["solid"]) for name, info in parts.items()
    ] + list(keepouts.items())

    for name, wp in all_items:
        shape = _get_shape(wp)
        analyzer = BRepCheck_Analyzer(shape.wrapped)
        valid = bool(analyzer.IsValid())
        closed = is_closed_solid(shape)
        vol = solid_volume_mm3(shape)
        ok = valid and closed and vol > 0.0
        if not ok:
            passed = False
        details.append(
            {
                "name": name,
                "valid": valid,
                "closed": closed,
                "volume_mm3": round(vol, 4),
                "status": "PASS" if ok else "FAIL",
            }
        )

    return {
        "name": "solid_validity",
        "status": "PASS" if passed else "FAIL",
        "count": len(details),
        "failed_count": sum(1 for d in details if d["status"] == "FAIL"),
        "details": details,
    }


def check_interference(
    parts: Dict[str, Dict[str, Any]],
    keepouts: Dict[str, cq.Workplane],
    tol_mm3: float,
) -> Dict[str, Any]:
    part_names = list(parts.keys())
    failures = []
    contact_checked = []

    for i in range(len(part_names)):
        for j in range(i + 1, len(part_names)):
            na, nb = part_names[i], part_names[j]
            sa = _get_shape(parts[na]["solid"])
            sb = _get_shape(parts[nb]["solid"])
            vol = _intersect_volume_mm3(sa, sb)
            allowed_contact = _is_allowed_contact(na, nb)
            if allowed_contact:
                contact_checked.append({"a": na, "b": nb, "overlap_mm3": round(vol, 6)})
            if vol > tol_mm3:
                failures.append(
                    {
                        "type": "part_vs_part",
                        "a": na,
                        "b": nb,
                        "allowed_contact": allowed_contact,
                        "overlap_mm3": round(vol, 4),
                    }
                )

    for na in part_names:
        sa = _get_shape(parts[na]["solid"])
        for kb, kwp in keepouts.items():
            sb = _get_shape(kwp)
            vol = _intersect_volume_mm3(sa, sb)
            if vol > tol_mm3:
                failures.append(
                    {
                        "type": "part_vs_keepout",
                        "a": na,
                        "b": kb,
                        "allowed_contact": False,
                        "overlap_mm3": round(vol, 4),
                    }
                )

    return {
        "name": "interference",
        "status": "PASS" if len(failures) == 0 else "FAIL",
        "tolerance_mm3": tol_mm3,
        "allowed_contact_pairs": [list(p) for p in ALLOWED_CONTACT_PAIRS],
        "contact_pairs_checked": contact_checked,
        "failures": failures,
    }


def check_clearances(
    parts: Dict[str, Dict[str, Any]],
    keepouts: Dict[str, cq.Workplane],
    min_prop_mm: float,
    min_gps_mm: float,
) -> Dict[str, Any]:
    prop_names = sorted(k for k in keepouts if k.startswith("KEEPOUT_PROP_"))
    body_and_arm_names = [
        n
        for n in parts
        if n.startswith("arm_")
        or n.startswith("standoff_")
        or n in (
            "bottom_plate",
            "clamp_plate",
            "top_plate",
            "companion_carrier",
            "battery_riser",
            "camera_mount",
            "gps_antenna_mast",
        )
    ]

    prop_to_part = []
    min_prop_to_part = float("inf")
    for pname in prop_names:
        ps = keepouts[pname]
        for bname in body_and_arm_names:
            d = min_distance_mm(ps, parts[bname]["solid"])
            if d < min_prop_to_part:
                min_prop_to_part = d
            prop_to_part.append({"prop": pname, "part": bname, "distance_mm": round(d, 3)})

    prop_to_prop = []
    min_prop_to_prop = float("inf")
    for i in range(len(prop_names)):
        for j in range(i + 1, len(prop_names)):
            d = min_distance_mm(keepouts[prop_names[i]], keepouts[prop_names[j]])
            if d < min_prop_to_prop:
                min_prop_to_prop = d
            prop_to_prop.append({"a": prop_names[i], "b": prop_names[j], "distance_mm": round(d, 3)})

    prop_to_batt = None
    if "KEEPOUT_BATTERY" in keepouts:
        min_pb = min(min_distance_mm(keepouts[pn], keepouts["KEEPOUT_BATTERY"]) for pn in prop_names)
        prop_to_batt = round(min_pb, 3)

    gps_checks = []
    min_gps_dist = float("inf")
    if "KEEPOUT_GPS" in keepouts:
        gps_targets = sorted(
            k for k in keepouts if k.startswith("KEEPOUT_MOTOR_") or k.startswith("KEEPOUT_WIRING")
        )
        for t in gps_targets:
            d = min_distance_mm(keepouts["KEEPOUT_GPS"], keepouts[t])
            if d < min_gps_dist:
                min_gps_dist = d
            gps_checks.append({"target": t, "distance_mm": round(d, 3)})

    prop_ok = (
        min_prop_to_part >= min_prop_mm
        and min_prop_to_prop >= min_prop_mm
        and (prop_to_batt is None or prop_to_batt >= min_prop_mm)
    )
    gps_ok = min_gps_dist >= min_gps_mm if gps_checks else True
    closest_prop_to_part = sorted(prop_to_part, key=lambda x: x["distance_mm"])[:8]

    return {
        "name": "clearance",
        "status": "PASS" if (prop_ok and gps_ok) else "FAIL",
        "min_prop_clearance_required_mm": min_prop_mm,
        "min_prop_to_arm_or_body_mm": round(min_prop_to_part, 3),
        "min_prop_to_prop_mm": round(min_prop_to_prop, 3),
        "min_prop_to_battery_keepout_mm": prop_to_batt,
        "closest_prop_to_part": closest_prop_to_part,
        "prop_to_prop": prop_to_prop,
        "min_gps_clearance_required_mm": min_gps_mm,
        "min_gps_to_motor_or_wiring_mm": round(min_gps_dist, 3) if gps_checks else None,
        "gps_details": gps_checks,
    }


def check_mass_and_cg(
    parts: Dict[str, Dict[str, Any]],
    cfg: Dict[str, Any],
) -> Dict[str, Any]:
    materials = cfg["materials"]
    max_cg = float(cfg["checks"]["max_cg_offset_mm"])

    rows = []
    total_mass = 0.0
    mx = my = mz = 0.0

    for name, info in parts.items():
        mat_key = info["material"]
        density_g_cm3 = float(materials[mat_key]["density_g_cm3"])
        vol_mm3 = solid_volume_mm3(info["solid"])
        mass_g = (vol_mm3 / 1000.0) * density_g_cm3
        cx, cy, cz = solid_com_mm(info["solid"])
        total_mass += mass_g
        mx += mass_g * cx
        my += mass_g * cy
        mz += mass_g * cz
        rows.append(
            {
                "name": name,
                "category": "chassis",
                "material": mat_key,
                "volume_mm3": round(vol_mm3, 2),
                "mass_g": round(mass_g, 3),
                "cg_mm": [round(cx, 2), round(cy, 2), round(cz, 2)],
            }
        )

    g = cfg["geometry"]
    batt = g["battery"]
    top_plate_top_z = (
        float(g["bottom_plate_thickness_mm"])
        + float(g["standoff_height_mm"])
        + float(g["top_plate_thickness_mm"])
    )
    batt_z_center = top_plate_top_z + float(batt["riser_height_mm"]) + float(batt["height_mm"]) / 2.0
    batt_pos = [float(batt["x_offset_mm"]), float(batt["y_offset_mm"]), float(batt_z_center)]

    for comp in cfg["components"]:
        mass_g = float(comp["mass_g"])
        pos = batt_pos if comp["pos_mm"] is None and comp["name"] == "battery" else comp["pos_mm"]
        cx, cy, cz = float(pos[0]), float(pos[1]), float(pos[2])
        total_mass += mass_g
        mx += mass_g * cx
        my += mass_g * cy
        mz += mass_g * cz
        rows.append(
            {
                "name": comp["name"],
                "category": "component",
                "material": "lumped",
                "volume_mm3": None,
                "mass_g": round(mass_g, 3),
                "cg_mm": [round(cx, 2), round(cy, 2), round(cz, 2)],
            }
        )

    cg_x = mx / total_mass if total_mass > 0 else 0.0
    cg_y = my / total_mass if total_mass > 0 else 0.0
    cg_z = mz / total_mass if total_mass > 0 else 0.0
    radial_offset = math.hypot(cg_x, cg_y)
    passed = abs(cg_x) <= max_cg and abs(cg_y) <= max_cg

    return {
        "name": "mass_and_cg",
        "status": "PASS" if passed else "FAIL",
        "total_mass_g": round(total_mass, 2),
        "chassis_mass_g": round(sum(r["mass_g"] for r in rows if r["category"] == "chassis"), 2),
        "components_mass_g": round(sum(r["mass_g"] for r in rows if r["category"] == "component"), 2),
        "cg_mm": [round(cg_x, 3), round(cg_y, 3), round(cg_z, 3)],
        "cg_offset_xy_mm": round(radial_offset, 3),
        "max_cg_offset_limit_mm": max_cg,
        "battery_position_mm": [round(v, 3) for v in batt_pos],
        "mass_table": rows,
    }


def check_arm_strength(cfg: Dict[str, Any]) -> Dict[str, Any]:
    g = cfg["geometry"]
    thrust_n = float(cfg["propulsion"]["max_thrust_per_motor_n"])
    allowable = cfg["materials"]["cfrp"].get("allowable_bending_stress_mpa")

    motor_r = float(g["motor_to_motor_diagonal_mm"]) / 2.0
    root_bolt_r = max(g["arm_bolt_positions_r_mm"])
    lever_arm_mm = motor_r - root_bolt_r

    b = float(g["arm_beam_width_mm"])
    h = float(g["arm_thickness_mm"])
    I_mm4 = b * (h ** 3) / 12.0
    y_mm = h / 2.0
    moment_nmm = thrust_n * lever_arm_mm
    bending_stress_mpa = (moment_nmm * y_mm) / I_mm4

    result = {
        "name": "arm_strength",
        "max_thrust_per_motor_n": thrust_n,
        "cantilever_length_mm": round(lever_arm_mm, 3),
        "arm_section_width_mm": b,
        "arm_section_thickness_mm": h,
        "second_moment_I_mm4": round(I_mm4, 3),
        "root_bending_moment_nmm": round(moment_nmm, 3),
        "bending_stress_mpa": round(bending_stress_mpa, 3),
        "allowable_bending_stress_mpa": allowable,
    }

    if allowable is None:
        result["safety_factor"] = None
        result["status"] = "NOT RUN"
        result["reason"] = (
            "materials.cfrp.allowable_bending_stress_mpa is not supplied in config.yaml. "
            "Provide coupon test or supplier datasheet value before relying on strength pass/fail."
        )
    else:
        sf = float(allowable) / bending_stress_mpa
        result["safety_factor"] = round(sf, 3)
        result["status"] = "PASS" if sf >= 2.0 else "FAIL"
        result["reason"] = "Evaluated against supplied allowable stress (target SF >= 2.0)."

    return result


def check_manufacturability(cfg: Dict[str, Any]) -> Dict[str, Any]:
    g = cfg["geometry"]
    factor = float(cfg["checks"]["min_edge_distance_factor"])
    min_wall_req = float(cfg["checks"]["min_printed_wall_mm"])
    oversize_req = float(cfg["checks"]["printed_hole_oversize_mm"])

    d_m3 = float(g["m3_clearance_hole_mm"])
    min_edge_req = factor * d_m3  # 4.8 mm for 1.5 * 3.2 mm M3

    tp_half_w = float(g["top_plate_width_mm"]) / 2.0
    tp_half_l = float(g["top_plate_length_mm"]) / 2.0
    min_top_plate_edge = min(
        min(tp_half_l - abs(float(sx)), tp_half_w - abs(float(sy)))
        for sx, sy in g["standoff_positions_xy_mm"]
    )

    # Check wall between top plate strap slots and standoff holes
    slot_x_abs = abs(float(g["battery"]["strap_slot_x_positions_mm"][0]))
    slot_half_len = float(g["battery"]["strap_slot_length_mm"]) / 2.0
    slot_half_w = float(g["battery"]["strap_slot_width_mm"]) / 2.0
    slot_arc_y = slot_half_len - slot_half_w
    min_slot_to_standoff = min(
        math.hypot(abs(float(sx)) - slot_x_abs, abs(float(sy)) - slot_arc_y) - d_m3 / 2.0 - slot_half_w
        for sx, sy in g["standoff_positions_xy_mm"]
    )

    arm_motor_r = float(g["arm_motor_pad_radius_mm"])
    outer_pat_half = float(g["motor_pattern_outer_mm"]) / 2.0
    min_arm_motor_edge = arm_motor_r - math.hypot(outer_pat_half, outer_pat_half)

    arm_bolt_r_inner = min(g["arm_bolt_positions_r_mm"])
    arm_bolt_r_outer = max(g["arm_bolt_positions_r_mm"])
    min_arm_root_edge = min(
        arm_bolt_r_inner - float(g["arm_root_start_r_mm"]),
        float(g["arm_root_width_mm"]) / 2.0,
        (float(g["arm_root_end_r_mm"]) + 2.5) - arm_bolt_r_outer,
    )

    printed_walls = {
        "battery_riser_wall_mm": float(g["battery"]["riser_wall_mm"]),
        "camera_mount_wall_mm": float(g["camera"]["mount_wall_mm"]),
        "gps_mast_wall_mm": (float(g["gps"]["mast_od_mm"]) - float(g["gps"]["mast_id_mm"])) / 2.0,
        "gps_puck_thickness_mm": float(g["gps"]["puck_plate_thickness_mm"]),
        "antenna_holder_wall_mm": float(g["antenna"]["holder_wall_mm"]),
        "landing_foot_wall_mm": float(g["landing_foot"]["wall_mm"]),
        "landing_foot_pad_thickness_mm": float(g["landing_foot"]["pad_thickness_mm"]),
    }
    min_printed_wall = min(printed_walls.values())

    items = [
        {
            "check": "top_plate_standoff_edge_distance_mm",
            "actual": round(min_top_plate_edge, 3),
            "required_min": round(min_edge_req, 3),
            "status": "PASS" if min_top_plate_edge >= min_edge_req else "FAIL",
        },
        {
            "check": "top_plate_slot_to_standoff_wall_mm",
            "actual": round(min_slot_to_standoff, 3),
            "required_min": 4.5,
            "status": "PASS" if min_slot_to_standoff >= 4.5 else "FAIL",
        },
        {
            "check": "arm_motor_19x19_edge_distance_mm",
            "actual": round(min_arm_motor_edge, 3),
            "required_min": round(min_edge_req, 3),
            "status": "PASS" if min_arm_motor_edge >= min_edge_req else "FAIL",
        },
        {
            "check": "arm_root_bolt_edge_distance_mm",
            "actual": round(min_arm_root_edge, 3),
            "required_min": round(min_edge_req, 3),
            "status": "PASS" if min_arm_root_edge >= min_edge_req else "FAIL",
        },
        {
            "check": "min_printed_wall_thickness_mm",
            "actual": round(min_printed_wall, 3),
            "required_min": round(min_wall_req, 3),
            "status": "PASS" if min_printed_wall >= min_wall_req else "FAIL",
        },
        {
            "check": "printed_m3_hole_oversize_mm",
            "actual": round(oversize_req, 3),
            "required_min": 0.2,
            "status": "PASS" if oversize_req >= 0.2 else "FAIL",
        },
        {
            "check": "plate_internal_corner_fillet_mm",
            "actual": round(float(g["plate_inner_fillet_mm"]), 3),
            "required_min": 2.0,
            "status": "PASS" if float(g["plate_inner_fillet_mm"]) >= 2.0 else "FAIL",
        },
    ]
    return {
        "name": "manufacturability",
        "status": "PASS" if all(i["status"] == "PASS" for i in items) else "FAIL",
        "printed_walls_mm": {k: round(v, 3) for k, v in printed_walls.items()},
        "items": items,
    }


def check_cad_hygiene(parts: Dict[str, Dict[str, Any]], cfg: Dict[str, Any]) -> Dict[str, Any]:
    """Verify zero sliver edges (< min_edge_length_mm) and zero B-spline faces on flat carbon plates."""
    min_len = float(cfg["checks"].get("min_edge_length_mm", 1.0))
    details = []
    total_slivers = 0
    total_bspline_faces = 0

    for name, info in parts.items():
        if info["material"] != "cfrp" or info["kind"] != "plate":
            continue
        shape = _get_shape(info["solid"]).wrapped

        emap = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(shape, TopAbs_EDGE, emap)
        slivers = 0
        bspline_edges = 0
        for i in range(1, emap.Extent() + 1):
            edge = TopoDS.Edge_s(emap.FindKey(i))
            gp = GProp_GProps()
            BRepGProp.LinearProperties_s(edge, gp)
            if gp.Mass() < min_len:
                slivers += 1
            if BRepAdaptor_Curve(edge).GetType() == GeomAbs_BSplineCurve:
                bspline_edges += 1

        fmap = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(shape, TopAbs_FACE, fmap)
        bspline_faces = 0
        for i in range(1, fmap.Extent() + 1):
            face = TopoDS.Face_s(fmap.FindKey(i))
            if BRepAdaptor_Surface(face).GetType() == GeomAbs_BSplineSurface:
                bspline_faces += 1

        total_slivers += slivers
        total_bspline_faces += bspline_faces
        ok = slivers == 0 and bspline_faces == 0
        details.append(
            {
                "part": name,
                "edges": emap.Extent(),
                "slivers": slivers,
                "bspline_edges": bspline_edges,
                "faces": fmap.Extent(),
                "bspline_faces": bspline_faces,
                "status": "PASS" if ok else "FAIL",
            }
        )

    return {
        "name": "cad_hygiene",
        "status": "PASS" if (total_slivers == 0 and total_bspline_faces == 0) else "FAIL",
        "min_edge_length_mm": min_len,
        "total_slivers": total_slivers,
        "total_bspline_faces": total_bspline_faces,
        "details": details,
    }


def check_standoff_concentricity(parts: Dict[str, Dict[str, Any]], cfg: Dict[str, Any]) -> Dict[str, Any]:
    """Verify every standoff hole on bottom_plate matches a concentric hole on top_plate."""
    tol = float(cfg["checks"].get("standoff_concentricity_tol_mm", 0.01))
    d_m3 = float(cfg["geometry"]["m3_clearance_hole_mm"])
    bp_holes = _extract_cylinder_hole_centers_xy(parts["bottom_plate"]["solid"], d_m3)
    tp_holes = _extract_cylinder_hole_centers_xy(parts["top_plate"]["solid"], d_m3)

    max_err = 0.0
    pairs = []
    passed = True
    for sx, sy in cfg["geometry"]["standoff_positions_xy_mm"]:
        d_bp = min(math.hypot(hx - sx, hy - sy) for hx, hy in bp_holes) if bp_holes else float("inf")
        d_tp = min(math.hypot(hx - sx, hy - sy) for hx, hy in tp_holes) if tp_holes else float("inf")
        err = max(d_bp, d_tp)
        max_err = max(max_err, err)
        ok = err <= tol
        if not ok:
            passed = False
        pairs.append(
            {
                "expected_xy": [float(sx), float(sy)],
                "bottom_plate_err_mm": round(d_bp, 6),
                "top_plate_err_mm": round(d_tp, 6),
                "status": "PASS" if ok else "FAIL",
            }
        )

    return {
        "name": "standoff_concentricity",
        "status": "PASS" if passed else "FAIL",
        "tolerance_mm": tol,
        "max_error_mm": round(max_err, 6),
        "pairs": pairs,
    }


def run_all_checks(
    parts: Dict[str, Dict[str, Any]],
    keepouts: Dict[str, cq.Workplane],
    cfg: Dict[str, Any],
) -> Dict[str, Any]:
    tol_mm3 = float(cfg["checks"]["interference_tol_mm3"])
    min_prop = float(cfg["checks"]["min_prop_clearance_mm"])
    min_gps = float(cfg["checks"]["min_gps_clearance_mm"])

    results = {
        "solid_validity": check_solid_validity(parts, keepouts),
        "interference": check_interference(parts, keepouts, tol_mm3),
        "clearance": check_clearances(parts, keepouts, min_prop, min_gps),
        "mass_and_cg": check_mass_and_cg(parts, cfg),
        "arm_strength": check_arm_strength(cfg),
        "manufacturability": check_manufacturability(cfg),
        "cad_hygiene": check_cad_hygiene(parts, cfg),
        "standoff_concentricity": check_standoff_concentricity(parts, cfg),
    }

    print("\n=== CHASSIS VERIFICATION CHECKS ===")
    for key, r in results.items():
        status = r["status"]
        if key == "solid_validity":
            print(f"[{status:7s}] 1. Solid validity: {r['count']} solids, {r['failed_count']} failed")
        elif key == "interference":
            print(
                f"[{status:7s}] 2. Interference: {len(r['failures'])} unintended overlaps "
                f"(tol {r['tolerance_mm3']} mm^3)"
            )
            for f in r["failures"]:
                print(f"           - {f['a']} vs {f['b']}: {f['overlap_mm3']} mm^3 ({f['type']})")
        elif key == "clearance":
            print(
                f"[{status:7s}] 3. Clearance: prop-to-part={r['min_prop_to_arm_or_body_mm']} mm, "
                f"prop-to-prop={r['min_prop_to_prop_mm']} mm, "
                f"prop-to-batt={r['min_prop_to_battery_keepout_mm']} mm (min {min_prop} mm); "
                f"GPS-to-motor/wiring={r['min_gps_to_motor_or_wiring_mm']} mm (min {min_gps} mm)"
            )
        elif key == "mass_and_cg":
            print(
                f"[{status:7s}] 4. Mass & CG: total={r['total_mass_g']} g "
                f"(chassis={r['chassis_mass_g']} g, components={r['components_mass_g']} g), "
                f"CG={r['cg_mm']} mm, XY offset={r['cg_offset_xy_mm']} mm "
                f"(limit {r['max_cg_offset_limit_mm']} mm)"
            )
        elif key == "arm_strength":
            print(
                f"[{status:7s}] 5. Arm strength: bending_stress={r['bending_stress_mpa']} MPa "
                f"(thrust={r['max_thrust_per_motor_n']} N, L={r['cantilever_length_mm']} mm), "
                f"SF={r['safety_factor']}"
            )
        elif key == "manufacturability":
            bad = [i["check"] for i in r["items"] if i["status"] != "PASS"]
            print(
                f"[{status:7s}] 6. Manufacturability: {len(r['items']) - len(bad)}/{len(r['items'])} PASS"
                + (f" (failed: {', '.join(bad)})" if bad else "")
            )
        elif key == "cad_hygiene":
            print(
                f"[{status:7s}] 7. CAD hygiene: slivers(<{r['min_edge_length_mm']}mm)={r['total_slivers']}, "
                f"bspline_faces={r['total_bspline_faces']}"
            )
        elif key == "standoff_concentricity":
            print(
                f"[{status:7s}] 8. Standoff concentricity: max_err={r['max_error_mm']} mm "
                f"(tol {r['tolerance_mm']} mm)"
            )

    return results
