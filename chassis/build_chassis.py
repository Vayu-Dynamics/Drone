"""Parametric True-X 5-inch Quadcopter Chassis Builder v3 (CadQuery / OCP).

v3 improvements:
- Every single part built in its own local Z=0..t origin frame, placed via cq.Location
- Double-shear sandwich: bottom_plate (2.5 mm), clamp_plate (2.0 mm), arms (5.0 mm)
- Central interlocking octagonal hub_spacer (5.0 mm) keying all 4 arm roots in bearing
- 20x20 mm M2 (2.2 mm) + 30.5x30.5 mm M3 (3.2 mm) on bottom/clamp/top (web = 4.725 mm >= 4.5 mm)
- Concentric standoff M3 holes (24.5, +/-15.0) on bottom_plate, clamp_plate, and top_plate
- Aligned central 16x10 mm wire-routing slot across bottom_plate, clamp_plate, and hub_spacer
- Zero cutThruAll() on flat carbon plates: exact plate-local cutBlind(-thickness) only
- True 2D XY + 3D XYZ prop clearance (Option B default: 256 mm diagonal, configurable to Option A)
- Ansys Student export (structural CFRP bodies + optional mid-surfaces STEP)

Usage:
    python build_chassis.py --config config.yaml
"""

from __future__ import annotations

import argparse
import copy
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Tuple

import cadquery as cq
from cadquery import exporters
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
import yaml

import checks


COLOR_CFRP = (0.14, 0.15, 0.17)
COLOR_CFRP_CLAMP = (0.20, 0.22, 0.26)
COLOR_CFRP_HUB = (0.26, 0.29, 0.34)
COLOR_AL = (0.76, 0.78, 0.82)
COLOR_TPU = (0.90, 0.36, 0.10)
COLOR_TPU_ALT = (0.16, 0.48, 0.80)


def load_config(path: str | Path) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def motor_positions(cfg: Dict[str, Any]) -> Dict[str, Tuple[float, float, float]]:
    """Return motor (x, y, angle_deg) dict in True-X layout."""
    r = float(cfg["geometry"]["motor_to_motor_diagonal_mm"]) / 2.0
    d = r / math.sqrt(2.0)
    return {
        "fr": (d, -d, -45.0),
        "fl": (d, d, 45.0),
        "rl": (-d, d, 135.0),
        "rr": (-d, -d, -135.0),
    }


def _hub_outline_points(cfg: Dict[str, Any]) -> List[Tuple[float, float]]:
    """Clean 12-vertex True-X symmetric hub polygon with generous edge lengths."""
    g = cfg["geometry"]
    lobe_end = float(g["arm_root_end_r_mm"]) + 2.5
    lobe_hw = float(g["arm_root_width_mm"]) / 2.0
    waist = 26.0
    pts: List[Tuple[float, float]] = []
    for ang_deg in (45.0, 135.0, -135.0, -45.0):
        a = math.radians(ang_deg)
        ca, sa = math.cos(a), math.sin(a)
        nx, ny = -sa, ca
        p1 = (lobe_end * ca - lobe_hw * nx, lobe_end * sa - lobe_hw * ny)
        p2 = (lobe_end * ca + lobe_hw * nx, lobe_end * sa + lobe_hw * ny)
        na = math.radians(ang_deg + 45.0)
        p_waist = (waist * math.cos(na), waist * math.sin(na))
        pts.extend([p1, p2, p_waist])
    return pts


def _make_analytic_hub_plate(
    cfg: Dict[str, Any],
    thickness: float,
    simplified: bool = False,
) -> cq.Workplane:
    pts = _hub_outline_points(cfg)
    plate = cq.Workplane("XY").polyline(pts).close().extrude(thickness)
    fillet_r = 2.0 if simplified else float(cfg["geometry"]["plate_inner_fillet_mm"])
    return plate.edges("|Z").fillet(fillet_r)


def _cut_holes_local(plate: cq.Workplane, pts: List[Tuple[float, float]], dia: float, thickness: float) -> cq.Workplane:
    """Cut exact plate-local cylindrical through-holes (never cutThruAll)."""
    if not pts:
        return plate
    return plate.faces(">Z").workplane().pushPoints(pts).hole(dia, depth=thickness)


def _cut_slots_local(
    plate: cq.Workplane,
    pts: List[Tuple[float, float]],
    length: float,
    width: float,
    thickness: float,
    angle: float = 0.0,
) -> cq.Workplane:
    """Cut exact plate-local rounded stadium slots with cutBlind(-thickness)."""
    if not pts:
        return plate
    return (
        plate.faces(">Z")
        .workplane()
        .pushPoints(pts)
        .slot2D(length, width, angle=angle)
        .cutBlind(-thickness)
    )


def build_arm_local(cfg: Dict[str, Any], simplified: bool = False) -> cq.Workplane:
    """Build one replaceable 5 mm CFRP arm in local origin frame (Z = 0..t, +X radial)."""
    g = cfg["geometry"]
    t = float(g["arm_thickness_mm"])
    r_motor = float(g["motor_to_motor_diagonal_mm"]) / 2.0
    r_start = float(g["arm_root_start_r_mm"])
    w_root_h = float(g["arm_root_width_mm"]) / 2.0
    r_pad = float(g["arm_motor_pad_radius_mm"])
    d_m3 = float(g["m3_clearance_hole_mm"])
    d_center = float(g["motor_center_hole_mm"])
    p_inner = float(g["motor_pattern_inner_mm"]) / 2.0
    p_outer = float(g["motor_pattern_outer_mm"]) / 2.0

    h_join = min(w_root_h, r_pad - 2.0)
    x_join = r_motor - math.sqrt(max(1.0, r_pad * r_pad - h_join * h_join))

    arm = (
        cq.Workplane("XY")
        .moveTo(r_start, -h_join)
        .lineTo(x_join, -h_join)
        .threePointArc((r_motor + r_pad, 0.0), (x_join, h_join))
        .lineTo(r_start, h_join)
        .close()
        .extrude(t)
    )
    if not simplified:
        arm = arm.edges("|Z and <X").fillet(float(g["arm_corner_fillet_mm"]))

    bolt_pts = [(float(r), 0.0) for r in g["arm_bolt_positions_r_mm"]]
    arm = _cut_holes_local(arm, bolt_pts, d_m3, t)
    arm = _cut_holes_local(arm, [(r_motor, 0.0)], d_center, t)

    if not simplified:
        inner_pts = [
            (r_motor + p_inner, p_inner),
            (r_motor + p_inner, -p_inner),
            (r_motor - p_inner, p_inner),
            (r_motor - p_inner, -p_inner),
        ]
        outer_pts = [
            (r_motor + p_outer, p_outer),
            (r_motor + p_outer, -p_outer),
            (r_motor - p_outer, p_outer),
            (r_motor - p_outer, -p_outer),
        ]
        arm = _cut_holes_local(arm, inner_pts + outer_pts, d_m3, t)

        slot_cx = (max(g["arm_bolt_positions_r_mm"]) + (r_motor - r_pad)) / 2.0
        arm = _cut_slots_local(arm, [(slot_cx, 0.0)], 14.0, 6.0, t)
    return arm


def build_hub_spacer_local(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build central 5.0 mm octagonal CFRP anti-rotation hub spacer in local Z=0..5.0.

    Its 4 diagonal flat faces sit at r = 38.8 mm (0.2 mm slip gap to the keyed arm roots at
    r = 39.0 mm) so crash torque is reacted in bearing, not solely by the M3 arm bolts.
    """
    g = cfg["geometry"]
    t = float(g["arm_thickness_mm"])
    r_in = float(g["hub_spacer_inscribed_r_mm"])
    # Regular octagon inscribed radius r_in -> circumradius = r_in / cos(pi/8)
    r_circ = r_in / math.cos(math.pi / 8.0)
    # Build octagon directly with faces perpendicular to 45 deg arm axes and 0/90 deg axes
    pts = [
        (r_circ * math.cos(math.radians(22.5 + 45.0 * i)), r_circ * math.sin(math.radians(22.5 + 45.0 * i)))
        for i in range(8)
    ]
    hub = cq.Workplane("XY").polyline(pts).close().extrude(t)

    d_m3 = float(g["m3_clearance_hole_mm"])
    d_m2 = float(g["m2_clearance_hole_mm"])
    d_access = float(g["m3_driver_access_hole_mm"])

    pts_standoff = [(float(x), float(y)) for x, y in g["standoff_positions_xy_mm"]]
    s1 = float(g["stack_primary_pattern_mm"]) / 2.0
    pts_stack1 = [(s1, s1), (s1, -s1), (-s1, s1), (-s1, -s1)]
    s2 = float(g["stack_secondary_pattern_mm"]) / 2.0
    pts_stack2 = [(s2, s2), (s2, -s2), (-s2, s2), (-s2, -s2)]

    # Standoff driver/head clearance + matching stack pass-throughs
    hub = _cut_holes_local(hub, pts_standoff, d_access, t)
    hub = _cut_holes_local(hub, pts_stack1, d_m3, t)
    hub = _cut_holes_local(hub, pts_stack2, d_m2, t)

    # Aligned central 16x10 mm wire-routing slot
    hub = _cut_slots_local(hub, [(0.0, 0.0)], float(g["wire_slot_length_mm"]), float(g["wire_slot_width_mm"]), t)
    return hub


def _shared_plate_holes(cfg: Dict[str, Any]) -> Tuple[List[Tuple[float, float]], List[Tuple[float, float]], List[Tuple[float, float]], List[Tuple[float, float]]]:
    g = cfg["geometry"]
    pts_standoff = [(float(x), float(y)) for x, y in g["standoff_positions_xy_mm"]]
    pts_arms: List[Tuple[float, float]] = []
    for _, (_, _, ang) in motor_positions(cfg).items():
        rad = math.radians(ang)
        for rb in g["arm_bolt_positions_r_mm"]:
            pts_arms.append((rb * math.cos(rad), rb * math.sin(rad)))
    s1 = float(g["stack_primary_pattern_mm"]) / 2.0
    pts_stack1 = [(s1, s1), (s1, -s1), (-s1, s1), (-s1, -s1)]
    s2 = float(g["stack_secondary_pattern_mm"]) / 2.0
    pts_stack2 = [(s2, s2), (s2, -s2), (-s2, s2), (-s2, -s2)]
    return pts_standoff, pts_arms, pts_stack1, pts_stack2


def build_bottom_plate_local(cfg: Dict[str, Any], simplified: bool = False) -> cq.Workplane:
    """Build 2.5 mm CFRP bottom plate in local Z = 0..2.5 mm."""
    g = cfg["geometry"]
    t = float(g["bottom_plate_thickness_mm"])
    d_m3 = float(g["m3_clearance_hole_mm"])
    d_m2 = float(g["m2_clearance_hole_mm"])
    pts_standoff, pts_arms, pts_stack1, pts_stack2 = _shared_plate_holes(cfg)

    plate = _make_analytic_hub_plate(cfg, t, simplified=simplified)
    plate = _cut_holes_local(plate, pts_standoff + pts_arms + pts_stack1, d_m3, t)
    if not simplified:
        plate = _cut_holes_local(plate, pts_stack2, d_m2, t)
        plate = _cut_slots_local(plate, [(0.0, 0.0)], float(g["wire_slot_length_mm"]), float(g["wire_slot_width_mm"]), t)
    return plate


def build_clamp_plate_local(cfg: Dict[str, Any], simplified: bool = False) -> cq.Workplane:
    """Build 2.0 mm CFRP lower arm-clamp plate in local Z = 0..2.0 mm.

    Includes concentric standoff M3 holes (24.5, +/-15.0) — completely clear of the 5 mm arm
    roots (which start at r = 39.0 mm) — plus matching 30.5x30.5 M3, 20x20 M2, and central
    16x10 mm wire-routing slot.
    """
    g = cfg["geometry"]
    t = float(g["clamp_plate_thickness_mm"])
    d_m3 = float(g["m3_clearance_hole_mm"])
    d_m2 = float(g["m2_clearance_hole_mm"])
    pts_standoff, pts_arms, pts_stack1, pts_stack2 = _shared_plate_holes(cfg)

    plate = _make_analytic_hub_plate(cfg, t, simplified=simplified)
    plate = _cut_holes_local(plate, pts_standoff + pts_arms + pts_stack1, d_m3, t)
    if not simplified:
        plate = _cut_holes_local(plate, pts_stack2, d_m2, t)
        plate = _cut_slots_local(plate, [(0.0, 0.0)], float(g["wire_slot_length_mm"]), float(g["wire_slot_width_mm"]), t)
    return plate


def build_top_plate_local(cfg: Dict[str, Any], simplified: bool = False) -> cq.Workplane:
    """Build clean 2.0 mm CFRP top plate in local Z = 0..2.0 mm (no cantilevered tail)."""
    g = cfg["geometry"]
    t = float(g["top_plate_thickness_mm"])
    L = float(g["top_plate_length_mm"])
    W = float(g["top_plate_width_mm"])
    cr = float(g["top_plate_corner_radius_mm"])
    d_m3 = float(g["m3_clearance_hole_mm"])
    d_m2 = float(g["m2_clearance_hole_mm"])

    plate = cq.Workplane("XY").rect(L, W).extrude(t).edges("|Z").fillet(cr)
    pts_standoff = [(float(x), float(y)) for x, y in g["standoff_positions_xy_mm"]]
    plate = _cut_holes_local(plate, pts_standoff, d_m3, t)

    if not simplified:
        s2 = float(g["stack_secondary_pattern_mm"]) / 2.0
        pts_stack2 = [(s2, s2), (s2, -s2), (-s2, s2), (-s2, -s2)]
        plate = _cut_holes_local(plate, pts_stack2, d_m2, t)

        batt = g["battery"]
        slot_pts = [(float(sx), 0.0) for sx in batt["strap_slot_x_positions_mm"]]
        plate = _cut_slots_local(
            plate,
            slot_pts,
            float(batt["strap_slot_length_mm"]),
            float(batt["strap_slot_width_mm"]),
            t,
            angle=90.0,
        )
        plate = _cut_slots_local(plate, [(0.0, 0.0)], 10.0, 6.0, t)
    return plate


def build_companion_carrier_local(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build isolated 2.0 mm companion computer carrier plate in local Z = 0..2.0 mm."""
    g = cfg["geometry"]
    t = float(g["companion_carrier_thickness_mm"])
    L = float(g["companion"]["length_x_mm"])
    W = float(g["companion"]["width_y_mm"])
    d_m3 = float(g["m3_clearance_hole_mm"])

    plate = cq.Workplane("XY").rect(L, W).extrude(t).edges("|Z").fillet(6.0)
    cx = float(g["companion_mount_x_mm"]) / 2.0
    cy = float(g["companion_mount_y_mm"]) / 2.0
    pts_rpi = [(cx, cy), (cx, -cy), (-cx, cy), (-cx, -cy)]
    plate = _cut_holes_local(plate, pts_rpi, d_m3, t)
    plate = _cut_slots_local(plate, [(-18.0, 0.0), (18.0, 0.0)], 26.0, 14.0, t, angle=90.0)
    return plate


def build_standoff_local(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build 30 mm tall tubular aluminium standoff in local Z = 0..h."""
    g = cfg["geometry"]
    h = float(g["standoff_height_mm"])
    od = float(g["standoff_od_mm"])
    id_ = float(g["standoff_id_mm"])
    return cq.Workplane("XY").circle(od / 2.0).circle(id_ / 2.0).extrude(h)


def build_battery_riser_local(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build PETG/TPU slotted battery riser deck in local Z = 0..h."""
    g = cfg["geometry"]
    batt = g["battery"]
    h = float(batt["riser_height_mm"])
    wall = float(batt["riser_wall_mm"])
    L = 72.0
    W = 34.0
    d_m2_printed = float(g["m2_clearance_hole_mm"]) + float(cfg["checks"]["printed_hole_oversize_mm"])

    outer = cq.Workplane("XY").rect(L, W).extrude(h).edges("|Z").fillet(4.0)
    cavity = (
        cq.Workplane("XY")
        .rect(L - 2.0 * wall, W - 2.0 * wall)
        .extrude(h - wall)
        .edges("|Z")
        .fillet(2.0)
    )
    riser = outer.cut(cavity)

    slot_pts = [(float(sx), 0.0) for sx in batt["strap_slot_x_positions_mm"]]
    riser = _cut_slots_local(
        riser,
        slot_pts,
        float(batt["strap_slot_length_mm"]),
        float(batt["strap_slot_width_mm"]),
        h,
        angle=90.0,
    )
    s2 = float(g["stack_secondary_pattern_mm"]) / 2.0
    riser = _cut_holes_local(riser, [(s2, s2), (s2, -s2), (-s2, s2), (-s2, -s2)], d_m2_printed, h)
    return riser


def build_camera_mount_local(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build PETG/TPU front camera cage in local Z = 0..standoff_height."""
    g = cfg["geometry"]
    cam = g["camera"]
    wall = float(cam["mount_wall_mm"])
    h = float(g["standoff_height_mm"])
    cam_w = float(cam["width_y_mm"])
    d_m2_printed = 2.0 + float(cfg["checks"]["printed_hole_oversize_mm"])

    inner_half = cam_w / 2.0 + 0.6
    depth_x = 10.0

    left = cq.Workplane("XY").center(0.0, inner_half + wall / 2.0).rect(depth_x, wall).extrude(h)
    right = cq.Workplane("XY").center(0.0, -(inner_half + wall / 2.0)).rect(depth_x, wall).extrude(h)
    bridge_h = 4.0
    bot_bridge = cq.Workplane("XY").rect(depth_x, 2.0 * (inner_half + wall)).extrude(bridge_h)
    top_bridge = (
        cq.Workplane("XY")
        .rect(depth_x, 2.0 * (inner_half + wall))
        .extrude(bridge_h)
        .translate((0.0, 0.0, h - bridge_h))
    )
    mount = left.union(right).union(bot_bridge).union(top_bridge)
    mount = (
        mount.faces(">Y")
        .workplane(centerOption="CenterOfBoundBox")
        .center(0.0, 0.0)
        .hole(d_m2_printed)
    )
    return mount


def build_gps_antenna_mast_local(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build dedicated 3D-printed TPU rear GPS & antenna mast in local Z = 0..h."""
    g = cfg["geometry"]
    gps = g["gps"]
    ant = g["antenna"]
    gx = float(gps["mount_x_mm"])
    ax = float(ant["mount_x_mm"])
    h = float(gps["mast_height_mm"])
    od = float(gps["mast_od_mm"])
    id_ = float(gps["mast_id_mm"])
    puck_d = float(gps["puck_plate_diameter_mm"])
    puck_t = float(gps["puck_plate_thickness_mm"])
    ant_bore = float(ant["holder_bore_mm"])
    ant_od = ant_bore + 2.0 * float(ant["holder_wall_mm"])

    arm_x0 = -38.0
    arm_x1 = gx - od / 2.0 - 2.0
    arm_len = arm_x0 - arm_x1
    arm_cx = (arm_x0 + arm_x1) / 2.0
    arm_h = 5.0
    arm = (
        cq.Workplane("XY")
        .center(arm_cx, 0.0)
        .rect(arm_len, 16.0)
        .extrude(arm_h)
        .edges("|Z")
        .fillet(4.0)
    )
    ant_collar = (
        cq.Workplane("XY")
        .center(ax, 0.0)
        .circle(ant_od / 2.0)
        .circle(ant_bore / 2.0)
        .extrude(11.0)
    )
    tube = cq.Workplane("XY").center(gx, 0.0).circle(od / 2.0).circle(id_ / 2.0).extrude(h)
    puck = (
        cq.Workplane("XY")
        .center(gx, 0.0)
        .circle(puck_d / 2.0)
        .circle(id_ / 2.0)
        .extrude(puck_t)
        .translate((0.0, 0.0, h - puck_t))
    )
    mast = arm.union(ant_collar).union(tube).union(puck)
    mast = mast.faces(">Z").workplane().center(ax, 0.0).hole(ant_bore, depth=15.0)
    return mast


def build_landing_foot_local(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build one PETG landing foot guard in local frame (top at Z=0, extends to -h)."""
    g = cfg["geometry"]
    lf = g["landing_foot"]
    r_motor = float(g["motor_to_motor_diagonal_mm"]) / 2.0
    h = float(lf["height_mm"])
    outer_r = float(lf["outer_radius_mm"])
    wall = float(lf["wall_mm"])
    pad_d = float(lf["pad_diameter_mm"])
    pad_t = float(lf["pad_thickness_mm"])
    p_outer = float(g["motor_pattern_outer_mm"]) / 2.0
    d_m3_printed = float(g["m3_clearance_hole_mm"]) + float(cfg["checks"]["printed_hole_oversize_mm"])

    flange = (
        cq.Workplane("XY")
        .circle(outer_r - 1.0)
        .circle(float(g["motor_center_hole_mm"]) / 2.0 + 0.5)
        .extrude(pad_t)
        .translate((0.0, 0.0, -pad_t))
    )
    leg = (
        cq.Workplane("XY")
        .circle(pad_d / 2.0)
        .circle(pad_d / 2.0 - wall)
        .extrude(h)
        .translate((0.0, 0.0, -h))
    )
    foot_pad = (
        cq.Workplane("XY")
        .circle(pad_d / 2.0 + 1.5)
        .extrude(pad_t)
        .translate((0.0, 0.0, -h))
    )
    foot = flange.union(leg).union(foot_pad)
    outer_pts = [(p_outer, p_outer), (p_outer, -p_outer), (-p_outer, p_outer), (-p_outer, -p_outer)]
    foot = _cut_holes_local(foot, outer_pts, d_m3_printed, pad_t + 0.5)
    return foot.translate((r_motor, 0.0, 0.0))


def build_parts_with_locations(cfg: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    """Build every single part at local Z=0 origin and place via explicit cq.Location."""
    g = cfg["geometry"]
    t_bot = float(g["bottom_plate_thickness_mm"])
    t_arm = float(g["arm_thickness_mm"])
    t_clamp = float(g["clamp_plate_thickness_mm"])
    h_so = float(g["standoff_height_mm"])
    t_top = float(g["top_plate_thickness_mm"])
    t_comp = float(g["companion_carrier_thickness_mm"])

    z_clamp = -t_arm - t_clamp
    z_arm = -t_arm
    z_top = t_bot + h_so
    z_top_top = z_top + t_top
    z_comp_carrier = z_clamp - float(g["companion"]["gap_below_clamp_mm"]) - t_comp

    parts: Dict[str, Dict[str, Any]] = {
        "bottom_plate": {
            "local": build_bottom_plate_local(cfg),
            "loc": cq.Location(cq.Vector(0.0, 0.0, 0.0)),
            "material": "cfrp",
            "color": COLOR_CFRP,
            "kind": "plate",
        },
        "clamp_plate": {
            "local": build_clamp_plate_local(cfg),
            "loc": cq.Location(cq.Vector(0.0, 0.0, z_clamp)),
            "material": "cfrp",
            "color": COLOR_CFRP_CLAMP,
            "kind": "plate",
        },
        "top_plate": {
            "local": build_top_plate_local(cfg),
            "loc": cq.Location(cq.Vector(0.0, 0.0, z_top)),
            "material": "cfrp",
            "color": COLOR_CFRP,
            "kind": "plate",
        },
        "companion_carrier": {
            "local": build_companion_carrier_local(cfg),
            "loc": cq.Location(cq.Vector(0.0, 0.0, z_comp_carrier)),
            "material": "cfrp",
            "color": COLOR_CFRP_CLAMP,
            "kind": "plate",
        },
    }

    if g.get("hub_spacer_enabled", True):
        parts["hub_spacer"] = {
            "local": build_hub_spacer_local(cfg),
            "loc": cq.Location(cq.Vector(0.0, 0.0, z_arm)),
            "material": "cfrp",
            "color": COLOR_CFRP_HUB,
            "kind": "plate",
        }

    arm_local = build_arm_local(cfg)
    foot_local = build_landing_foot_local(cfg)
    for tag, (_, _, ang) in motor_positions(cfg).items():
        loc = cq.Location(cq.Vector(0.0, 0.0, z_arm), cq.Vector(0.0, 0.0, 1.0), ang)
        parts[f"arm_{tag}"] = {
            "local": arm_local,
            "loc": loc,
            "material": "cfrp",
            "color": COLOR_CFRP,
            "kind": "plate",
        }
        parts[f"landing_foot_{tag}"] = {
            "local": foot_local,
            "loc": loc,
            "material": "petg",
            "color": COLOR_TPU,
            "kind": "printed",
        }

    standoff_local = build_standoff_local(cfg)
    for tag, xy in zip(["fl", "fr", "rl", "rr"], g["standoff_positions_xy_mm"]):
        parts[f"standoff_{tag}"] = {
            "local": standoff_local,
            "loc": cq.Location(cq.Vector(float(xy[0]), float(xy[1]), t_bot)),
            "material": "aluminium",
            "color": COLOR_AL,
            "kind": "machined",
        }

    parts["battery_riser"] = {
        "local": build_battery_riser_local(cfg),
        "loc": cq.Location(cq.Vector(0.0, 0.0, z_top_top)),
        "material": "petg",
        "color": COLOR_TPU_ALT,
        "kind": "printed",
    }
    parts["camera_mount"] = {
        "local": build_camera_mount_local(cfg),
        "loc": cq.Location(cq.Vector(float(g["camera"]["x_center_mm"]), 0.0, t_bot)),
        "material": "petg",
        "color": COLOR_TPU,
        "kind": "printed",
    }
    parts["gps_antenna_mast"] = {
        "local": build_gps_antenna_mast_local(cfg),
        "loc": cq.Location(cq.Vector(0.0, 0.0, z_top_top)),
        "material": "petg",
        "color": COLOR_TPU_ALT,
        "kind": "printed",
    }

    for info in parts.values():
        info["solid"] = info["local"].newObject([info["local"].val().located(info["loc"])])
    return parts


def build_keepouts(cfg: Dict[str, Any]) -> Dict[str, cq.Workplane]:
    """Build all KEEPOUT_* separate reserved-space solids."""
    g = cfg["geometry"]
    z_bot_top = float(g["bottom_plate_thickness_mm"])
    z_top_top = z_bot_top + float(g["standoff_height_mm"]) + float(g["top_plate_thickness_mm"])
    prop_hub = float(g.get("prop_hub_offset_mm", 0.0))
    keepouts: Dict[str, cq.Workplane] = {}

    sk = g["stack_keepout"]
    sx = float(sk["width_x_mm"]) + 2.0 * float(sk["connector_margin_mm"])
    sy = float(sk["width_y_mm"]) + 2.0 * float(sk["connector_margin_mm"])
    sz = float(sk["height_z_mm"]) + float(sk["connector_top_margin_mm"])
    keepouts["KEEPOUT_STACK"] = (
        cq.Workplane("XY")
        .box(sx, sy, sz, centered=(True, True, False))
        .translate((0.0, 0.0, z_bot_top + 0.5))
    )

    batt = g["battery"]
    margin = float(batt["margin_mm"])
    cable_extra = float(batt["cable_exit_extra_mm"])
    bx = float(batt["length_mm"]) + 2.0 * margin + cable_extra
    by = float(batt["width_mm"]) + 2.0 * margin
    bz = float(batt["height_mm"]) + margin
    batt_z_bot = z_top_top + float(batt["riser_height_mm"])
    keepouts["KEEPOUT_BATTERY"] = (
        cq.Workplane("XY")
        .box(bx, by, bz, centered=(True, True, False))
        .translate((float(batt["x_offset_mm"]) - cable_extra / 2.0, float(batt["y_offset_mm"]), batt_z_bot + 0.1))
    )

    md = float(g["motor"]["diameter_mm"])
    mh = float(g["motor"]["height_mm"])
    pd = float(g["prop_diameter_mm"])
    pt = float(g["prop_thickness_mm"])
    for tag, (mx, my, _) in motor_positions(cfg).items():
        keepouts[f"KEEPOUT_MOTOR_{tag}"] = (
            cq.Workplane("XY").center(mx, my).circle(md / 2.0).extrude(mh).translate((0.0, 0.0, 0.1))
        )
        keepouts[f"KEEPOUT_PROP_{tag}"] = (
            cq.Workplane("XY").center(mx, my).circle(pd / 2.0).extrude(pt).translate((0.0, 0.0, mh + prop_hub))
        )

    cam = g["camera"]
    keepouts["KEEPOUT_CAMERA"] = (
        cq.Workplane("XY")
        .box(float(cam["width_x_mm"]), float(cam["width_y_mm"]), float(cam["height_z_mm"]), centered=(True, True, True))
        .translate((float(cam["x_center_mm"]), 0.0, float(cam["z_center_mm"])))
    )

    gps = g["gps"]
    gps_z_bot = z_top_top + float(gps["mast_height_mm"]) + 0.1
    keepouts["KEEPOUT_GPS"] = (
        cq.Workplane("XY")
        .center(float(gps["mount_x_mm"]), float(gps["mount_y_mm"]))
        .circle(float(gps["diameter_mm"]) / 2.0)
        .extrude(float(gps["height_mm"]))
        .translate((0.0, 0.0, gps_z_bot))
    )

    ant = g["antenna"]
    keepouts["KEEPOUT_ANTENNA"] = (
        cq.Workplane("XY")
        .center(float(ant["mount_x_mm"]), float(ant["mount_y_mm"]))
        .circle(float(ant["diameter_mm"]) / 2.0)
        .extrude(float(ant["length_mm"]))
        .translate((0.0, 0.0, z_top_top + 11.2))
    )

    comp = g["companion"]
    comp_z_top = (
        -float(g["arm_thickness_mm"])
        - float(g["clamp_plate_thickness_mm"])
        - float(comp["gap_below_clamp_mm"])
        - float(g["companion_carrier_thickness_mm"])
        - 0.2
    )
    comp_z_bot = comp_z_top - float(comp["height_z_mm"])
    keepouts["KEEPOUT_COMPANION"] = (
        cq.Workplane("XY")
        .box(float(comp["length_x_mm"]), float(comp["width_y_mm"]), float(comp["height_z_mm"]), centered=(True, True, False))
        .translate((0.0, 0.0, comp_z_bot))
    )

    w = g["wiring"]
    keepouts["KEEPOUT_WIRING_POWER"] = (
        cq.Workplane("XY")
        .box(float(w["power_zone_length_mm"]), float(w["power_zone_width_mm"]), float(w["power_zone_height_mm"]), centered=(True, True, False))
        .translate((-32.0, 0.0, z_bot_top + 1.0))
    )

    return keepouts


def build_analysis_copy(cfg: Dict[str, Any]) -> Tuple[cq.Assembly, cq.Assembly]:
    g = cfg["geometry"]
    t_bot = float(g["bottom_plate_thickness_mm"])
    t_arm = float(g["arm_thickness_mm"])
    t_clamp = float(g["clamp_plate_thickness_mm"])
    t_top = float(g["top_plate_thickness_mm"])
    z_top = t_bot + float(g["standoff_height_mm"])

    bp = build_bottom_plate_local(cfg, simplified=True)
    cp = build_clamp_plate_local(cfg, simplified=True)
    tp = build_top_plate_local(cfg, simplified=True)
    arm_s = build_arm_local(cfg, simplified=True)

    assy = cq.Assembly(name="quadcopter_analysis_copy")
    assy.add(bp, name="bottom_plate", loc=cq.Location(cq.Vector(0, 0, 0)), color=cq.Color(*COLOR_CFRP))
    assy.add(cp, name="clamp_plate", loc=cq.Location(cq.Vector(0, 0, -t_arm - t_clamp)), color=cq.Color(*COLOR_CFRP_CLAMP))
    assy.add(tp, name="top_plate", loc=cq.Location(cq.Vector(0, 0, z_top)), color=cq.Color(*COLOR_CFRP))
    if g.get("hub_spacer_enabled", True):
        hs = build_hub_spacer_local(cfg)
        assy.add(hs, name="hub_spacer", loc=cq.Location(cq.Vector(0, 0, -t_arm)), color=cq.Color(*COLOR_CFRP_HUB))
    for tag, (_, _, ang) in motor_positions(cfg).items():
        loc = cq.Location(cq.Vector(0.0, 0.0, -t_arm), cq.Vector(0.0, 0.0, 1.0), ang)
        assy.add(arm_s, name=f"arm_{tag}", loc=loc, color=cq.Color(*COLOR_CFRP))

    mid_assy = cq.Assembly(name="quadcopter_analysis_midsurfaces")
    mid_assy.add(bp.section(height=t_bot / 2.0), name="bottom_plate_mid", loc=cq.Location(cq.Vector(0, 0, t_bot / 2.0)))
    mid_assy.add(cp.section(height=t_clamp / 2.0), name="clamp_plate_mid", loc=cq.Location(cq.Vector(0, 0, -t_arm - t_clamp / 2.0)))
    mid_assy.add(tp.section(height=t_top / 2.0), name="top_plate_mid", loc=cq.Location(cq.Vector(0, 0, z_top + t_top / 2.0)))
    arm_mid = arm_s.section(height=t_arm / 2.0)
    for tag, (_, _, ang) in motor_positions(cfg).items():
        loc = cq.Location(cq.Vector(0.0, 0.0, -t_arm / 2.0), cq.Vector(0.0, 0.0, 1.0), ang)
        mid_assy.add(arm_mid, name=f"arm_{tag}_mid", loc=loc)

    return assy, mid_assy


def _export_dxf_local(solid: cq.Workplane, z_section: float, out_path: Path) -> None:
    exporters.export(solid.section(height=z_section), str(out_path), exportType="DXF")


def _tessellate_solid(wp: cq.Workplane, tol: float = 0.6) -> Tuple[np.ndarray, np.ndarray]:
    verts, tris = wp.val().tessellate(tol)
    return np.array([[v.x, v.y, v.z] for v in verts], dtype=float), np.array(tris, dtype=int)


def _render_previews(
    parts: Dict[str, Dict[str, Any]],
    keepouts: Dict[str, cq.Workplane],
    out_dir: Path,
) -> List[str]:
    rendered: List[str] = []
    views = [
        ("preview_iso.png", (28, -52), "Isometric View — Vayu 5\" True-X Chassis (v3)"),
        ("preview_top.png", (90, -90), "Top View — Vayu 5\" True-X Chassis (v3)"),
    ]
    for fname, (elev, azim), title in views:
        fig = plt.figure(figsize=(10, 8), dpi=140, facecolor="#f7f9fc")
        ax = fig.add_subplot(111, projection="3d", facecolor="#f7f9fc")
        all_pts = []
        for info in parts.values():
            v, f = _tessellate_solid(info["solid"], tol=0.8)
            if len(f) == 0:
                continue
            all_pts.append(v)
            ax.add_collection3d(
                Poly3DCollection(v[f], facecolor=info["color"], edgecolor=(0.05, 0.05, 0.05, 0.12), linewidths=0.15, alpha=0.95)
            )
        for kname, kwp in keepouts.items():
            if kname.startswith("KEEPOUT_PROP_"):
                color, alpha = (0.15, 0.65, 0.90), 0.12
            elif kname == "KEEPOUT_BATTERY":
                color, alpha = (0.95, 0.78, 0.15), 0.22
            elif kname == "KEEPOUT_GPS":
                color, alpha = (0.20, 0.75, 0.35), 0.30
            else:
                continue
            v, f = _tessellate_solid(kwp, tol=1.5)
            if len(f) == 0:
                continue
            all_pts.append(v)
            ax.add_collection3d(
                Poly3DCollection(v[f], facecolor=color, edgecolor=(*color, 0.35), linewidths=0.1, alpha=alpha)
            )
        pts = np.vstack(all_pts)
        mins, maxs = pts.min(axis=0), pts.max(axis=0)
        centers = (mins + maxs) / 2.0
        span = float((maxs - mins).max()) * 0.54
        ax.set_xlim(centers[0] - span, centers[0] + span)
        ax.set_ylim(centers[1] - span, centers[1] + span)
        ax.set_zlim(centers[2] - span, centers[2] + span)
        ax.view_init(elev=elev, azim=azim)
        ax.set_xlabel("X (mm)")
        ax.set_ylabel("Y (mm)")
        ax.set_zlabel("Z (mm)")
        ax.set_title(title, fontsize=12, fontweight="bold")
        fig.tight_layout()
        fig.savefig(str(out_dir / fname))
        plt.close(fig)
        rendered.append(fname)
    return rendered


def _write_reports(
    cfg: Dict[str, Any],
    check_results: Dict[str, Any],
    cg_adjustment_note: str,
    rendered_previews: List[str],
    out_dir: Path,
) -> None:
    g = cfg["geometry"]
    assumptions = [
        f"Clearance mode: {g['clearance_mode']} with motor_to_motor_diagonal_mm = {g['motor_to_motor_diagonal_mm']} mm (minimum for 2D XY clearance of battery+3mm+8mm cable exit is 254.6 mm; companion 90x60 is 241.7 mm).",
        "Every part is built in its own local Z=0..t origin frame and positioned in chassis_assembly.step via explicit cq.Location transforms.",
        "Double-shear sandwich: bottom_plate (2.5 mm), clamp_plate (2.0 mm), arms (5.0 mm) + central octagonal anti-rotation hub_spacer (5.0 mm, r_in=38.8 mm, 0.2 mm slip gap to arm roots at r=39.0 mm).",
        "Stack patterns: 30.5x30.5 mm M3 (3.2 mm) + 20x20 mm M2 (2.2 mm) matched on bottom_plate, clamp_plate, and top_plate (hole-to-hole web = 4.725 mm >= 4.5 mm).",
        "Standoff holes (+/-24.5, +/-15.0 mm) are concentric on bottom_plate, clamp_plate, and top_plate (0.000 mm error), with >11 mm clearance to the 5 mm arm roots.",
        "Central 16x10 mm wire-routing slot is aligned identically on bottom_plate, clamp_plate, and hub_spacer.",
        "All plate cuts use exact plate-local cutBlind(-thickness); zero cutThruAll() cutters translated outside the plate.",
    ]
    if cg_adjustment_note:
        assumptions.append(cg_adjustment_note)

    not_modelled = [
        "Screw threads inside aluminium standoffs (smooth tubular sleeves, ID 3.2 mm).",
        "Fasteners (M3/M2 screws, nuts, washers, inserts) and battery straps.",
        "Individual carbon-fibre ply layup/anisotropy (isotropic bulk density used).",
        "Wires, connectors, PCBs, motors, propellers, camera optics, GPS internals — reserved as KEEPOUT_* volumes.",
        "Non-structural TPU/PETG mounts and cosmetic fillets < 1.5 mm are omitted from analysis_copy.step.",
    ]

    report_data = {
        "project": cfg["project"],
        "parameters": cfg,
        "assumptions": assumptions,
        "not_modelled": not_modelled,
        "previews": rendered_previews,
        "checks": check_results,
    }
    (out_dir / "report.json").write_text(json.dumps(report_data, indent=2), encoding="utf-8")

    sv = check_results["solid_validity"]
    inter = check_results["interference"]
    clr = check_results["clearance"]
    mcg = check_results["mass_and_cg"]
    arm_s = check_results["arm_strength"]
    mfg = check_results["manufacturability"]
    hyg = check_results["cad_hygiene"]
    conc = check_results["standoff_concentricity"]
    fa = check_results["fastener_access"]

    lines = [
        f"# {cfg['project']['name']} — Verification Report",
        "",
        "## Check Summary",
        "",
        "| Check | Status | Key Result |",
        "|---|---|---|",
        f"| 1. Solid Validity | **{sv['status']}** | {sv['count']} solids, {sv['failed_count']} failed |",
        f"| 2. Interference | **{inter['status']}** | {len(inter['failures'])} unintended overlaps (tol {inter['tolerance_mm3']} mm³) |",
        f"| 3. Clearance (2D/3D) | **{clr['status']}** | 3D min={clr['min_prop_to_arm_or_body_3d_mm']} mm, 2D batt={clr['min_prop_to_battery_2d_mm']} mm, 2D comp={clr['min_prop_to_companion_2d_mm']} mm, GPS={clr['min_gps_to_motor_or_wiring_mm']} mm |",
        f"| 4. Mass & CG | **{mcg['status']}** | Total {mcg['total_mass_g']} g (chassis {mcg['chassis_mass_g']} g), CG {mcg['cg_mm']} mm, XY offset {mcg['cg_offset_xy_mm']} mm |",
        f"| 5. Arm Strength | **{arm_s['status']}** | σ = {arm_s['bending_stress_mpa']} MPa, SF = {arm_s['safety_factor']} |",
        f"| 6. Manufacturability | **{mfg['status']}** | {sum(1 for i in mfg['items'] if i['status']=='PASS')}/{len(mfg['items'])} rules PASS |",
        f"| 7. CAD Hygiene | **{hyg['status']}** | Slivers(<1mm)={hyg['total_slivers']}, B-spline edges={hyg['total_bspline_edges']}, B-spline faces={hyg['total_bspline_faces']} |",
        f"| 8. Standoff Concentricity | **{conc['status']}** | Max error={conc['max_error_mm']} mm |",
        f"| 9. Fastener Access | **{fa['status']}** | Min standoff-to-arm={fa['min_standoff_to_arm_mm']} mm, Min stack-to-arm={fa['min_stack_to_arm_mm']} mm |",
        "",
        "## Curve-Type Counts per Carbon Plate",
        "",
        "| Part | Edges | LINE | CIRCLE | BSPLINE | OTHER | Slivers (<1 mm) | B-spline Faces |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for d in hyg["details"]:
        ct = d["curve_types"]
        lines.append(
            f"| `{d['part']}` | {d['edges']} | {ct['LINE']} | {ct['CIRCLE']} | {ct['BSPLINE']} | {ct['OTHER']} | {d['slivers']} | {d['bspline_faces']} |"
        )

    lines += ["", "## Min Payload Diagonal (for 2D XY Prop Clearance >= 5 mm)", ""]
    lines.append(f"- `companion_computer` (90×60 mm): **`{clr['min_diagonal_for_companion_2d_mm']} mm`**")
    lines.append(f"- `battery + margin + cable exit`: **`{clr['min_diagonal_for_battery_2d_mm']} mm`**")
    lines.append(f"- Configured diagonal: **`{g['motor_to_motor_diagonal_mm']} mm`**")

    lines += ["", "## Mass & CG Breakdown", "", f"- Total: **{mcg['total_mass_g']} g** (chassis {mcg['chassis_mass_g']} g, components {mcg['components_mass_g']} g)", f"- CG (X, Y, Z): **`{mcg['cg_mm']}` mm**", "", "| Name | Category | Material | Mass (g) | CG (mm) |", "|---|---|---|---:|---|"]
    for r in mcg["mass_table"]:
        lines.append(f"| `{r['name']}` | {r['category']} | {r['material']} | {r['mass_g']} | `{r['cg_mm']}` |")

    lines += ["", "## Assumptions", ""] + [f"- {a}" for a in assumptions]
    lines += ["", "## Not Modelled", ""] + [f"- {n}" for n in not_modelled]
    (out_dir / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def build_and_export(config_path: str | Path, out_dir: str | Path | None = None) -> Dict[str, Any]:
    cfg_path = Path(config_path).resolve()
    cfg = copy.deepcopy(load_config(cfg_path))
    target_out = Path(out_dir) if out_dir is not None else cfg_path.parent / "out"
    target_out.mkdir(parents=True, exist_ok=True)

    parts = build_parts_with_locations(cfg)
    keepouts = build_keepouts(cfg)

    cg_note = ""
    if cfg["checks"].get("auto_balance_cg", True):
        mcg_pre = checks.check_mass_and_cg(parts, cfg)
        limit = float(cfg["checks"]["max_cg_offset_mm"])
        if abs(mcg_pre["cg_mm"][0]) > limit:
            total_m = mcg_pre["total_mass_g"]
            batt_m = next(float(c["mass_g"]) for c in cfg["components"] if c["name"] == "battery")
            old_x = float(cfg["geometry"]["battery"]["x_offset_mm"])
            new_x = round(old_x - mcg_pre["cg_mm"][0] * (total_m / batt_m), 2)
            cfg["geometry"]["battery"]["x_offset_mm"] = new_x
            cg_note = f"Auto-balanced CG in X: moved battery.x_offset_mm from {old_x} to {new_x} mm."
            keepouts = build_keepouts(cfg)

    check_results = checks.run_all_checks(parts, keepouts, cfg)

    # Export properly instanced STEP AP214 assembly
    assy = cq.Assembly(name="vayu_quadcopter_chassis")
    for name, info in parts.items():
        assy.add(info["local"], name=name, loc=info["loc"], color=cq.Color(*info["color"]))
    assy.export(str(target_out / "chassis_assembly.step"), exportType="STEP")

    for name, info in parts.items():
        exporters.export(info["solid"], str(target_out / f"{name}.step"))

    k_assy = cq.Assembly(name="keepouts")
    for kname, kwp in keepouts.items():
        k_assy.add(kwp, name=kname, color=cq.Color(0.2, 0.7, 0.9, 0.4))
    k_assy.export(str(target_out / "keepouts.step"), exportType="STEP")

    a_assy, mid_assy = build_analysis_copy(cfg)
    a_assy.export(str(target_out / "analysis_copy.step"), exportType="STEP")
    if cfg.get("export", {}).get("export_midsurfaces", False):
        mid_assy.export(str(target_out / "analysis_midsurfaces.step"), exportType="STEP")

    # DXF flat plate exports from local origin frames
    g = cfg["geometry"]
    _export_dxf_local(parts["bottom_plate"]["local"], float(g["bottom_plate_thickness_mm"]) / 2.0, target_out / "bottom_plate.dxf")
    _export_dxf_local(parts["clamp_plate"]["local"], float(g["clamp_plate_thickness_mm"]) / 2.0, target_out / "clamp_plate.dxf")
    _export_dxf_local(parts["top_plate"]["local"], float(g["top_plate_thickness_mm"]) / 2.0, target_out / "top_plate.dxf")
    _export_dxf_local(parts["arm_fl"]["local"], float(g["arm_thickness_mm"]) / 2.0, target_out / "arm.dxf")
    if "hub_spacer" in parts:
        _export_dxf_local(parts["hub_spacer"]["local"], float(g["arm_thickness_mm"]) / 2.0, target_out / "hub_spacer.dxf")

    stl_map = {
        "battery_riser.stl": parts["battery_riser"]["local"],
        "camera_mount.stl": parts["camera_mount"]["local"],
        "gps_antenna_mast.stl": parts["gps_antenna_mast"]["local"],
        "landing_foot.stl": parts["landing_foot_fl"]["local"],
    }
    for stl_name, wp in stl_map.items():
        exporters.export(wp, str(target_out / stl_name), tolerance=0.05, angularTolerance=0.1)

    # Also export combined full-assembly STL for quick 3D preview / inspection
    combined = cq.Compound.makeCompound([info["solid"].val() for info in parts.values()])
    exporters.export(combined, str(target_out / "chassis_assembly.stl"), tolerance=0.05, angularTolerance=0.1)

    rendered_previews = _render_previews(parts, keepouts, target_out)
    _write_reports(cfg, check_results, cg_note, rendered_previews, target_out)

    print(f"\n[DONE] Outputs written to: {target_out}")
    return {"out_dir": str(target_out), "cfg": cfg, "parts": parts, "keepouts": keepouts, "checks": check_results}


def main() -> None:
    parser = argparse.ArgumentParser(description="Build parametric CadQuery quadcopter chassis v3.")
    parser.add_argument("--config", default="config.yaml", help="Path to config.yaml")
    parser.add_argument("--out", default=None, help="Output directory (defaults to chassis/out)")
    args = parser.parse_args()
    build_and_export(args.config, out_dir=args.out)


if __name__ == "__main__":
    main()
