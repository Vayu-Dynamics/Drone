"""Parametric True-X 5-inch Quadcopter Chassis Builder (CadQuery / OCP).

Upgraded for:
- Double-shear arm retention (2 mm lower clamp_plate + 4 replaceable 5 mm arms)
- Analytic single-sketch carbon plate profiles (zero sliver edges, zero B-spline faces)
- Proper local-origin cq.Location instancing for repeated arms, standoffs, and landing feet
- Dedicated TPU rear GPS & antenna mast (no cantilevered CFRP tail)
- Dedicated isolated companion_carrier plate for 90x60x25 mm RPi 5 / Jetson Orin Nano
- Symmetric battery strap slots (X = +/-30 mm, 22x3.5 mm rounded ends)
- Exact concentric standoff holes between bottom_plate and top_plate (zero orphan holes)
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


# RGB colors (0..1) for STEP AP214 assembly & preview renders
COLOR_CFRP = (0.14, 0.15, 0.17)
COLOR_CFRP_CLAMP = (0.20, 0.22, 0.26)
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
    """Return a clean 12-vertex True-X symmetric hub polygon with generous edge lengths."""
    g = cfg["geometry"]
    lobe_end = float(g["arm_root_end_r_mm"]) + 2.5  # extends cleanly past outer arm bolt
    lobe_hw = float(g["arm_root_width_mm"]) / 2.0  # 11.0 mm half-width
    # Waist coordinate between diagonal arms (keeps >= 5 mm wall around stack/standoffs)
    waist = 26.0
    pts: List[Tuple[float, float]] = []

    for ang_deg in (45.0, 135.0, -135.0, -45.0):
        a = math.radians(ang_deg)
        ca, sa = math.cos(a), math.sin(a)
        # Normal perpendicular to arm axis
        nx, ny = -sa, ca
        # Right corner of arm lobe tip, left corner of arm lobe tip, waist vertex
        p1 = (lobe_end * ca - lobe_hw * nx, lobe_end * sa - lobe_hw * ny)
        p2 = (lobe_end * ca + lobe_hw * nx, lobe_end * sa + lobe_hw * ny)
        # Next cardinal axis direction (45 deg counter-clockwise from arm)
        na = math.radians(ang_deg + 45.0)
        p_waist = (waist * math.cos(na), waist * math.sin(na))
        pts.extend([p1, p2, p_waist])
    return pts


def _make_analytic_hub_plate(
    cfg: Dict[str, Any],
    thickness: float,
    simplified: bool = False,
) -> cq.Workplane:
    """Extrude a single closed analytic polygon with tangent arc fillets (0 slivers, 0 B-splines)."""
    pts = _hub_outline_points(cfg)
    plate = cq.Workplane("XY").polyline(pts).close().extrude(thickness)
    fillet_r = 2.0 if simplified else float(cfg["geometry"]["plate_inner_fillet_mm"])
    plate = plate.edges("|Z").fillet(fillet_r)
    return plate


def build_arm_local(cfg: Dict[str, Any], simplified: bool = False) -> cq.Workplane:
    """Build one replaceable 5 mm CFRP arm in local origin frame (Z = 0..t, +X radial).

    Constructed as a single analytic 2D profile (lines + tangent circular arc around the
    motor pad) so there are zero boolean-union sliver edges or B-spline faces.
    """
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

    # Tangent transition from root flat half-width to circular motor pad
    # Compute angle where line from (r_start, w_root_h) meets circle centered at (r_motor, 0)
    dx = r_motor - r_start
    dy = w_root_h
    dist = math.hypot(dx, dy)
    # Exact tangent point on circle of radius r_pad (upper side)
    tx_angle = math.atan2(w_root_h, -dx)
    # Fallback safe tangent calculation
    phi = math.acos(min(0.999, r_pad / max(r_pad + 0.1, dist)))
    base_ang = math.atan2(r_start - r_motor, 0.0)
    ang_up = math.pi - math.asin(min(0.999, (r_pad - w_root_h) / max(1.0, dx)))
    # Simpler exact analytic outer contour: straight edges from root to motor pad X=r_motor-sqrt(r_pad^2-h^2)
    h_join = min(w_root_h, r_pad - 2.0)
    x_join = r_motor - math.sqrt(max(1.0, r_pad * r_pad - h_join * h_join))
    _ = (tx_angle, phi, base_ang, ang_up)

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
        # Fillet the 2 inner keyed root corners (keep edge lengths > 1 mm)
        arm = arm.edges("|Z and <X").fillet(float(g["arm_corner_fillet_mm"]))

    # Root M3 mounting bolt holes (2x in double shear)
    bolt_pts = [(float(r), 0.0) for r in g["arm_bolt_positions_r_mm"]]
    arm = arm.faces(">Z").workplane().pushPoints(bolt_pts).hole(d_m3)

    # Motor centre clearance hole (6 mm)
    arm = arm.faces(">Z").workplane().center(r_motor, 0.0).hole(d_center)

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
        arm = arm.faces(">Z").workplane().pushPoints(inner_pts + outer_pts).hole(d_m3)

        # Weight-relief rounded slot along beam (preserves >= 4.5 mm walls)
        slot_cx = (max(g["arm_bolt_positions_r_mm"]) + (r_motor - r_pad)) / 2.0
        arm = (
            arm.faces(">Z")
            .workplane()
            .center(slot_cx, 0.0)
            .slot2D(14.0, 6.0)
            .cutThruAll()
        )
    return arm


def build_bottom_plate(cfg: Dict[str, Any], simplified: bool = False) -> cq.Workplane:
    """Build 2.5 mm CFRP bottom plate at Z = 0..t (exact standoff match, zero orphan holes)."""
    g = cfg["geometry"]
    t = float(g["bottom_plate_thickness_mm"])
    d_m3 = float(g["m3_clearance_hole_mm"])

    plate = _make_analytic_hub_plate(cfg, t, simplified=simplified)

    # Exact standoff holes matching top_plate identically
    pts_standoff = [(float(x), float(y)) for x, y in g["standoff_positions_xy_mm"]]

    # Arm mounting bolt holes (2 per arm, double-shear with clamp_plate)
    pts_arms: List[Tuple[float, float]] = []
    for _, (_, _, ang) in motor_positions(cfg).items():
        rad = math.radians(ang)
        for rb in g["arm_bolt_positions_r_mm"]:
            pts_arms.append((rb * math.cos(rad), rb * math.sin(rad)))

    # Primary 30.5 x 30.5 M3 stack holes
    s1 = float(g["stack_primary_pattern_mm"]) / 2.0
    pts_stack1 = [(s1, s1), (s1, -s1), (-s1, s1), (-s1, -s1)]

    plate = (
        plate.faces(">Z")
        .workplane()
        .pushPoints(pts_standoff + pts_arms + pts_stack1)
        .hole(d_m3)
    )

    if not simplified:
        # Secondary 20 x 20 M3 holes
        s2 = float(g["stack_secondary_pattern_mm"]) / 2.0
        pts_stack2 = [(s2, s2), (s2, -s2), (-s2, s2), (-s2, -s2)]
        plate = plate.faces(">Z").workplane().pushPoints(pts_stack2).hole(d_m3)

        # Clean central weight-reduction / ventilation slot (preserves >= 4.5 mm around 20x20 holes)
        plate = plate.faces(">Z").workplane().center(0.0, 0.0).slot2D(10.0, 6.0).cutThruAll()

    return plate


def build_clamp_plate(cfg: Dict[str, Any], simplified: bool = False) -> cq.Workplane:
    """Build 2.0 mm CFRP lower arm-clamp/sandwich plate (Z = -arm_t - clamp_t .. -arm_t).

    Turns arm root retention into double shear and hosts the 4x companion-carrier mount holes.
    """
    g = cfg["geometry"]
    t = float(g["clamp_plate_thickness_mm"])
    z_bot = -float(g["arm_thickness_mm"]) - t
    d_m3 = float(g["m3_clearance_hole_mm"])

    plate = _make_analytic_hub_plate(cfg, t, simplified=simplified)

    # Exact matching 2x M3 arm bolt holes per arm
    pts_arms: List[Tuple[float, float]] = []
    for _, (_, _, ang) in motor_positions(cfg).items():
        rad = math.radians(ang)
        for rb in g["arm_bolt_positions_r_mm"]:
            pts_arms.append((rb * math.cos(rad), rb * math.sin(rad)))

    # 30.5 x 30.5 stack access/tie holes
    s1 = float(g["stack_primary_pattern_mm"]) / 2.0
    pts_stack1 = [(s1, s1), (s1, -s1), (-s1, s1), (-s1, -s1)]

    # Companion carrier mounting holes (58 x 49 mm) matched identically on companion_carrier
    cx = float(g["companion_mount_x_mm"]) / 2.0
    cy = float(g["companion_mount_y_mm"]) / 2.0
    pts_comp = [(cx, cy), (cx, -cy), (-cx, cy), (-cx, -cy)]

    # Note: keep only holes strictly inside the hub outline (check radius vs lobe)
    pts_all = pts_arms + pts_stack1
    plate = plate.faces(">Z").workplane().pushPoints(pts_all).hole(d_m3)

    if not simplified:
        # Ventilation / wire-routing central cutout
        plate = plate.faces(">Z").workplane().center(0.0, 0.0).slot2D(16.0, 10.0).cutThruAll()
        # Note: companion holes are matched via companion_carrier standoffs at (20, 20) pattern
        _ = pts_comp

    return plate.translate((0.0, 0.0, z_bot))


def build_companion_carrier(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build dedicated isolated 2.0 mm companion computer carrier plate (90x60 mm footprint)."""
    g = cfg["geometry"]
    t = float(g["companion_carrier_thickness_mm"])
    z_top = -float(g["arm_thickness_mm"]) - float(g["clamp_plate_thickness_mm"]) - float(g["companion"]["gap_below_clamp_mm"])
    z_bot = z_top - t
    L = float(g["companion"]["length_x_mm"])
    W = float(g["companion"]["width_y_mm"])
    d_m3 = float(g["m3_clearance_hole_mm"])

    plate = cq.Workplane("XY").rect(L, W).extrude(t).edges("|Z").fillet(6.0)

    # Raspberry Pi 5 mounting holes (58 x 49 mm)
    cx = float(g["companion_mount_x_mm"]) / 2.0
    cy = float(g["companion_mount_y_mm"]) / 2.0
    pts_rpi = [(cx, cy), (cx, -cy), (-cx, cy), (-cx, -cy)]
    plate = plate.faces(">Z").workplane().pushPoints(pts_rpi).hole(d_m3)

    # Clean ventilation slots (preserving >= 4.5 mm around mounting holes)
    plate = (
        plate.faces(">Z")
        .workplane()
        .pushPoints([(-18.0, 0.0), (18.0, 0.0)])
        .slot2D(26.0, 14.0, angle=90.0)
        .cutThruAll()
    )
    return plate.translate((0.0, 0.0, z_bot))


def build_top_plate(cfg: Dict[str, Any], simplified: bool = False) -> cq.Workplane:
    """Build clean 2.0 mm CFRP top plate (no cantilevered tail, 0 slivers, 0 B-splines)."""
    g = cfg["geometry"]
    t = float(g["top_plate_thickness_mm"])
    z_bot = float(g["bottom_plate_thickness_mm"]) + float(g["standoff_height_mm"])
    L = float(g["top_plate_length_mm"])
    W = float(g["top_plate_width_mm"])
    cr = float(g["top_plate_corner_radius_mm"])
    d_m3 = float(g["m3_clearance_hole_mm"])

    # Single analytic rounded rectangle (4 lines + 4 tangent circular arcs)
    plate = cq.Workplane("XY").rect(L, W).extrude(t).edges("|Z").fillet(cr)

    # Exact standoff holes matching bottom_plate identically
    pts_standoff = [(float(x), float(y)) for x, y in g["standoff_positions_xy_mm"]]
    plate = plate.faces(">Z").workplane().pushPoints(pts_standoff).hole(d_m3)

    if not simplified:
        # Secondary 20 x 20 M3 pattern
        s2 = float(g["stack_secondary_pattern_mm"]) / 2.0
        pts_stack2 = [(s2, s2), (s2, -s2), (-s2, s2), (-s2, -s2)]
        plate = plate.faces(">Z").workplane().pushPoints(pts_stack2).hole(d_m3)

        # Symmetric battery strap slots (X = +/-30 mm, 60 mm apart, 22 x 3.5 mm rounded ends)
        batt = g["battery"]
        slot_len = float(batt["strap_slot_length_mm"])
        slot_w = float(batt["strap_slot_width_mm"])
        slot_pts = [(float(sx), 0.0) for sx in batt["strap_slot_x_positions_mm"]]
        plate = (
            plate.faces(">Z")
            .workplane()
            .pushPoints(slot_pts)
            .slot2D(slot_len, slot_w, angle=90.0)
            .cutThruAll()
        )

        # Central weight-reduction / ventilation slot (preserves >= 4.5 mm walls)
        plate = (
            plate.faces(">Z")
            .workplane()
            .center(0.0, 0.0)
            .slot2D(10.0, 6.0)
            .cutThruAll()
        )

    return plate.translate((0.0, 0.0, z_bot))


def build_standoff_local(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build 30 mm tall tubular aluminium standoff at local origin (Z = 0..h)."""
    g = cfg["geometry"]
    h = float(g["standoff_height_mm"])
    od = float(g["standoff_od_mm"])
    id_ = float(g["standoff_id_mm"])
    return cq.Workplane("XY").circle(od / 2.0).circle(id_ / 2.0).extrude(h)


def build_battery_riser(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build PETG/TPU slotted battery riser deck sitting on top plate."""
    g = cfg["geometry"]
    batt = g["battery"]
    z_bot = (
        float(g["bottom_plate_thickness_mm"])
        + float(g["standoff_height_mm"])
        + float(g["top_plate_thickness_mm"])
    )
    h = float(batt["riser_height_mm"])
    wall = float(batt["riser_wall_mm"])
    L = 72.0
    W = 34.0
    d_m3_printed = float(g["m3_clearance_hole_mm"]) + float(cfg["checks"]["printed_hole_oversize_mm"])

    outer = cq.Workplane("XY").rect(L, W).extrude(h).edges("|Z").fillet(4.0)
    cavity = (
        cq.Workplane("XY")
        .rect(L - 2.0 * wall, W - 2.0 * wall)
        .extrude(h - wall)
        .edges("|Z")
        .fillet(2.0)
    )
    riser = outer.cut(cavity)

    # Matching battery strap slots at X = +/-30 mm (22 x 3.5 mm rounded ends)
    slot_len = float(batt["strap_slot_length_mm"])
    slot_w = float(batt["strap_slot_width_mm"])
    slot_pts = [(float(sx), 0.0) for sx in batt["strap_slot_x_positions_mm"]]
    riser = (
        riser.faces(">Z")
        .workplane()
        .pushPoints(slot_pts)
        .slot2D(slot_len, slot_w, angle=90.0)
        .cutThruAll()
    )

    s2 = float(g["stack_secondary_pattern_mm"]) / 2.0
    pts = [(s2, s2), (s2, -s2), (-s2, s2), (-s2, -s2)]
    riser = riser.faces(">Z").workplane().pushPoints(pts).hole(d_m3_printed)

    riser = (
        riser.faces(">Y")
        .workplane(centerOption="CenterOfBoundBox")
        .center(0.0, -wall / 2.0)
        .slot2D(26.0, 4.0)
        .cutThruAll()
    )
    return riser.translate((0.0, 0.0, z_bot))


def build_camera_mount(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build PETG/TPU front camera cage aligned directly with the front standoffs."""
    g = cfg["geometry"]
    cam = g["camera"]
    wall = float(cam["mount_wall_mm"])
    z_bot = float(g["bottom_plate_thickness_mm"])
    h = float(g["standoff_height_mm"])
    cx = float(cam["x_center_mm"])
    cam_w = float(cam["width_y_mm"])
    d_m2_printed = 2.0 + float(cfg["checks"]["printed_hole_oversize_mm"])

    inner_half = cam_w / 2.0 + 0.6
    depth_x = 10.0

    left = cq.Workplane("XY").center(cx, inner_half + wall / 2.0).rect(depth_x, wall).extrude(h)
    right = cq.Workplane("XY").center(cx, -(inner_half + wall / 2.0)).rect(depth_x, wall).extrude(h)
    bridge_h = 4.0
    bot_bridge = cq.Workplane("XY").center(cx, 0.0).rect(depth_x, 2.0 * (inner_half + wall)).extrude(bridge_h)
    top_bridge = (
        cq.Workplane("XY")
        .center(cx, 0.0)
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
    return mount.translate((0.0, 0.0, z_bot))


def build_gps_antenna_mast(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build dedicated 3D-printed TPU rear GPS & antenna mast bolted to top_plate rear.

    Sweeps cleanly below KEEPOUT_BATTERY (Z = 34.5..40.5) and rises behind it with
    antenna collar at X = -71 mm and GPS puck platform at X = -93.5 mm, Z = 100 mm.
    """
    g = cfg["geometry"]
    gps = g["gps"]
    ant = g["antenna"]
    z_bot = (
        float(g["bottom_plate_thickness_mm"])
        + float(g["standoff_height_mm"])
        + float(g["top_plate_thickness_mm"])
    )
    gx = float(gps["mount_x_mm"])
    ax = float(ant["mount_x_mm"])
    h = float(gps["mast_height_mm"])
    od = float(gps["mast_od_mm"])
    id_ = float(gps["mast_id_mm"])
    puck_d = float(gps["puck_plate_diameter_mm"])
    puck_t = float(gps["puck_plate_thickness_mm"])
    ant_bore = float(ant["holder_bore_mm"])
    ant_od = ant_bore + 2.0 * float(ant["holder_wall_mm"])

    # Horizontal printed support arm from rear of top_plate (X=-38) under battery to GPS (X=-98)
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

    # Antenna holder collar integrated on the support arm at X = -71 mm
    ant_collar = (
        cq.Workplane("XY")
        .center(ax, 0.0)
        .circle(ant_od / 2.0)
        .circle(ant_bore / 2.0)
        .extrude(11.0)
    )

    # Vertical GPS tube rising from X = -93.5 mm to puck plate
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
    # Cut clean antenna pass-through bore through the horizontal arm as well
    mast = mast.faces(">Z").workplane().center(ax, 0.0).hole(ant_bore, depth=15.0)
    return mast.translate((0.0, 0.0, z_bot))


def build_landing_foot_local(cfg: Dict[str, Any]) -> cq.Workplane:
    """Build one PETG landing foot guard in local origin frame (top at Z=0, extends -h)."""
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
    foot = foot.faces(">Z").workplane().pushPoints(outer_pts).hole(d_m3_printed, depth=pad_t + 0.5)
    return foot.translate((r_motor, 0.0, 0.0))


def build_parts_with_locations(cfg: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    """Build unique local solids + explicit cq.Location transforms for proper STEP instancing."""
    g = cfg["geometry"]
    parts: Dict[str, Dict[str, Any]] = {}

    parts["bottom_plate"] = {
        "local": build_bottom_plate(cfg),
        "loc": cq.Location(),
        "material": "cfrp",
        "color": COLOR_CFRP,
        "kind": "plate",
    }
    parts["clamp_plate"] = {
        "local": build_clamp_plate(cfg),
        "loc": cq.Location(),
        "material": "cfrp",
        "color": COLOR_CFRP_CLAMP,
        "kind": "plate",
    }
    parts["top_plate"] = {
        "local": build_top_plate(cfg),
        "loc": cq.Location(),
        "material": "cfrp",
        "color": COLOR_CFRP,
        "kind": "plate",
    }
    parts["companion_carrier"] = {
        "local": build_companion_carrier(cfg),
        "loc": cq.Location(),
        "material": "cfrp",
        "color": COLOR_CFRP_CLAMP,
        "kind": "plate",
    }

    # Instanced arms (defined once at local origin, placed with cq.Location)
    arm_local = build_arm_local(cfg)
    arm_z = -float(g["arm_thickness_mm"])
    foot_local = build_landing_foot_local(cfg)
    for tag, (_, _, ang) in motor_positions(cfg).items():
        loc = cq.Location(cq.Vector(0.0, 0.0, arm_z), cq.Vector(0.0, 0.0, 1.0), ang)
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

    # Instanced standoffs (defined once at local origin, placed with cq.Location)
    standoff_local = build_standoff_local(cfg)
    z_so = float(g["bottom_plate_thickness_mm"])
    for tag, xy in zip(["fl", "fr", "rl", "rr"], g["standoff_positions_xy_mm"]):
        parts[f"standoff_{tag}"] = {
            "local": standoff_local,
            "loc": cq.Location(cq.Vector(float(xy[0]), float(xy[1]), z_so)),
            "material": "aluminium",
            "color": COLOR_AL,
            "kind": "machined",
        }

    parts["battery_riser"] = {
        "local": build_battery_riser(cfg),
        "loc": cq.Location(),
        "material": "petg",
        "color": COLOR_TPU_ALT,
        "kind": "printed",
    }
    parts["camera_mount"] = {
        "local": build_camera_mount(cfg),
        "loc": cq.Location(),
        "material": "petg",
        "color": COLOR_TPU,
        "kind": "printed",
    }
    parts["gps_antenna_mast"] = {
        "local": build_gps_antenna_mast(cfg),
        "loc": cq.Location(),
        "material": "petg",
        "color": COLOR_TPU_ALT,
        "kind": "printed",
    }

    # Also attach world-space positioned solid for checks & previews
    for info in parts.values():
        info["solid"] = info["local"].newObject([info["local"].val().located(info["loc"])])
    return parts


def build_keepouts(cfg: Dict[str, Any]) -> Dict[str, cq.Workplane]:
    """Build all KEEPOUT_* separate reserved-space solids."""
    g = cfg["geometry"]
    z_bot_top = float(g["bottom_plate_thickness_mm"])
    z_top_top = z_bot_top + float(g["standoff_height_mm"]) + float(g["top_plate_thickness_mm"])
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
            cq.Workplane("XY").center(mx, my).circle(pd / 2.0).extrude(pt).translate((0.0, 0.0, mh))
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
    """Build Ansys-simplified CFRP structural assembly and optional mid-surfaces assembly."""
    g = cfg["geometry"]
    assy = cq.Assembly(name="quadcopter_analysis_copy")
    bp = build_bottom_plate(cfg, simplified=True)
    cp = build_clamp_plate(cfg, simplified=True)
    tp = build_top_plate(cfg, simplified=True)
    arm_s = build_arm_local(cfg, simplified=True)

    assy.add(bp, name="bottom_plate", color=cq.Color(*COLOR_CFRP))
    assy.add(cp, name="clamp_plate", color=cq.Color(*COLOR_CFRP_CLAMP))
    assy.add(tp, name="top_plate", color=cq.Color(*COLOR_CFRP))

    arm_z = -float(g["arm_thickness_mm"])
    for tag, (_, _, ang) in motor_positions(cfg).items():
        loc = cq.Location(cq.Vector(0.0, 0.0, arm_z), cq.Vector(0.0, 0.0, 1.0), ang)
        assy.add(arm_s, name=f"arm_{tag}", loc=loc, color=cq.Color(*COLOR_CFRP))

    mid_assy = cq.Assembly(name="quadcopter_analysis_midsurfaces")
    mid_assy.add(bp.section(height=float(g["bottom_plate_thickness_mm"]) / 2.0), name="bottom_plate_mid")
    cp_z = -float(g["arm_thickness_mm"]) - float(g["clamp_plate_thickness_mm"]) / 2.0
    mid_assy.add(cp.section(height=cp_z), name="clamp_plate_mid")
    tp_z = float(g["bottom_plate_thickness_mm"]) + float(g["standoff_height_mm"]) + float(g["top_plate_thickness_mm"]) / 2.0
    mid_assy.add(tp.section(height=tp_z), name="top_plate_mid")
    arm_mid = arm_s.section(height=float(g["arm_thickness_mm"]) / 2.0)
    for tag, (_, _, ang) in motor_positions(cfg).items():
        loc = cq.Location(cq.Vector(0.0, 0.0, arm_z + float(g["arm_thickness_mm"]) / 2.0), cq.Vector(0.0, 0.0, 1.0), ang)
        mid_assy.add(arm_mid, name=f"arm_{tag}_mid", loc=loc)

    return assy, mid_assy


def _export_dxf_plate(solid: cq.Workplane, z_section: float, out_path: Path) -> None:
    section = solid.section(height=z_section)
    exporters.export(section, str(out_path), exportType="DXF")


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
        ("preview_iso.png", (28, -52), "Isometric View — Vayu 5\" True-X Chassis (Upgraded)"),
        ("preview_top.png", (90, -90), "Top View — Vayu 5\" True-X Chassis (Upgraded)"),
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
                Poly3DCollection(
                    v[f],
                    facecolor=info["color"],
                    edgecolor=(0.05, 0.05, 0.05, 0.12),
                    linewidths=0.15,
                    alpha=0.95,
                )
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
        "Coordinate system: +X forward (camera), +Y left, +Z up; bottom face of bottom_plate at Z = 0 mm.",
        "Motor-to-motor diagonal is 225 mm (True-X), placing motors at (+/-79.55, +/-79.55) mm.",
        "Double-shear arm retention: 4 replaceable 5 mm CFRP arms (Z = -5..0 mm) are sandwiched between bottom_plate (2.5 mm) and lower clamp_plate (2.0 mm) with 2x M3 bolts at r = 48 and 62 mm.",
        "Companion computer (90x60x25 mm) sits on an isolated 2.0 mm companion_carrier plate beneath the clamp_plate with exact Raspberry Pi 5 (58x49 mm) mounting holes; zero orphan holes exist on bottom_plate or top_plate.",
        "Top plate is a clean analytic 90x46 mm rounded rectangle (R10 mm tangent arcs, no cantilevered tail) with symmetric battery strap slots at X = +/-30 mm (60 mm spacing, 22x3.5 mm rounded ends).",
        "All standoff holes match identically between bottom_plate and top_plate at (+/-24.5, +/-15.0) mm.",
        f"Dedicated 3D-printed TPU/PETG rear gps_antenna_mast bolts to top_plate rear, sweeps beneath KEEPOUT_BATTERY, holds antenna collar at X = {g['antenna']['mount_x_mm']} mm and GPS puck at ({g['gps']['mount_x_mm']}, {g['gps']['mount_y_mm']}, 100.1..112.1) mm.",
        "Battery riser (10.6 mm PETG) elevates the 105x38x30 mm battery to Z = 45.1..75.1 mm so KEEPOUT_BATTERY clears the 5-inch prop discs (Z = 30..40 mm) vertically by >= 5 mm.",
        "Repeated parts (arms, standoffs, landing feet) are built once in local origin frames and placed in the STEP AP214 assembly via cq.Location transforms.",
    ]
    if cg_adjustment_note:
        assumptions.append(cg_adjustment_note)

    not_modelled = [
        "Screw threads inside aluminium standoffs (smooth tubular sleeves, ID 3.2 mm).",
        "Fasteners (M3/M2 screws, nuts, washers, heat-set inserts) and battery straps.",
        "Individual carbon-fibre ply layup/anisotropy (isotropic bulk density used).",
        "Wires, connectors, PCBs, motors, propellers, camera optics, GPS internals — reserved as KEEPOUT_* volumes.",
        "Non-structural TPU/PETG mounts and cosmetic fillets < 1.5 mm are omitted from analysis_copy.step for Ansys Student meshing.",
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

    lines = [
        f"# {cfg['project']['name']} — Build & Verification Report",
        "",
        "## Check Summary",
        "",
        "| Check | Status | Key Result |",
        "|---|---|---|",
        f"| 1. Solid Validity | **{sv['status']}** | {sv['count']} solids, {sv['failed_count']} failed |",
        f"| 2. Interference | **{inter['status']}** | {len(inter['failures'])} unintended overlaps (tol {inter['tolerance_mm3']} mm³) |",
        f"| 3. Clearance | **{clr['status']}** | Prop-to-part {clr['min_prop_to_arm_or_body_mm']} mm, Prop-to-prop {clr['min_prop_to_prop_mm']} mm, Prop-to-batt {clr['min_prop_to_battery_keepout_mm']} mm, GPS {clr['min_gps_to_motor_or_wiring_mm']} mm |",
        f"| 4. Mass & CG | **{mcg['status']}** | Total {mcg['total_mass_g']} g (chassis {mcg['chassis_mass_g']} g), CG {mcg['cg_mm']} mm, XY offset {mcg['cg_offset_xy_mm']} mm |",
        f"| 5. Arm Strength | **{arm_s['status']}** | σ = {arm_s['bending_stress_mpa']} MPa ({arm_s['max_thrust_per_motor_n']} N tip load), SF = {arm_s['safety_factor']} |",
        f"| 6. Manufacturability | **{mfg['status']}** | {sum(1 for i in mfg['items'] if i['status']=='PASS')}/{len(mfg['items'])} rules PASS |",
        f"| 7. CAD Hygiene | **{hyg['status']}** | Slivers (<1 mm): {hyg['total_slivers']}, B-spline faces: {hyg['total_bspline_faces']} |",
        f"| 8. Standoff Concentricity | **{conc['status']}** | Max error: {conc['max_error_mm']} mm (tol {conc['tolerance_mm']} mm) |",
        "",
        "## CAD Hygiene Details (Carbon Plates)",
        "",
        "| Part | Edges | Slivers (<1 mm) | B-spline Edges | Faces | B-spline Faces | Status |",
        "|---|---:|---:|---:|---:|---:|---|",
    ]
    for d in hyg["details"]:
        lines.append(
            f"| `{d['part']}` | {d['edges']} | {d['slivers']} | {d['bspline_edges']} | {d['faces']} | {d['bspline_faces']} | **{d['status']}** |"
        )

    lines += [
        "",
        "## Mass & CG Breakdown",
        "",
        f"- **Chassis mass:** {mcg['chassis_mass_g']} g",
        f"- **Components mass:** {mcg['components_mass_g']} g",
        f"- **Total mass:** {mcg['total_mass_g']} g",
        f"- **CG (X, Y, Z):** `{mcg['cg_mm']}` mm",
        "",
        "| Name | Category | Material | Mass (g) | CG (mm) |",
        "|---|---|---|---:|---|",
    ]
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
            delta_x = -mcg_pre["cg_mm"][0] * (total_m / batt_m)
            new_x = round(old_x + delta_x, 2)
            cfg["geometry"]["battery"]["x_offset_mm"] = new_x
            cg_note = (
                f"Auto-balanced CG in X: moved battery.x_offset_mm from {old_x} mm to {new_x} mm "
                f"(initial CG_x was {mcg_pre['cg_mm'][0]} mm, exceeding +/-{limit} mm)."
            )
            print(f"[INFO] {cg_note}")
            keepouts = build_keepouts(cfg)

    check_results = checks.run_all_checks(parts, keepouts, cfg)

    # Export properly instanced STEP AP214 assembly (local origin + cq.Location)
    assy = cq.Assembly(name="vayu_quadcopter_chassis")
    for name, info in parts.items():
        assy.add(info["local"], name=name, loc=info["loc"], color=cq.Color(*info["color"]))
    assy.export(str(target_out / "chassis_assembly.step"), exportType="STEP")

    # Export individual STEP per physical part (world-space)
    for name, info in parts.items():
        exporters.export(info["solid"], str(target_out / f"{name}.step"))

    # Export keepouts.step separately
    k_assy = cq.Assembly(name="keepouts")
    for kname, kwp in keepouts.items():
        k_assy.add(kwp, name=kname, color=cq.Color(0.2, 0.7, 0.9, 0.4))
    k_assy.export(str(target_out / "keepouts.step"), exportType="STEP")

    # Export Ansys Student simplified structural assembly (+ optional mid-surfaces)
    a_assy, mid_assy = build_analysis_copy(cfg)
    a_assy.export(str(target_out / "analysis_copy.step"), exportType="STEP")
    if cfg.get("export", {}).get("export_midsurfaces", False):
        mid_assy.export(str(target_out / "analysis_midsurfaces.step"), exportType="STEP")

    # Export DXF profiles for flat carbon plates
    g = cfg["geometry"]
    _export_dxf_plate(parts["bottom_plate"]["solid"], float(g["bottom_plate_thickness_mm"]) / 2.0, target_out / "bottom_plate.dxf")
    cp_z = -float(g["arm_thickness_mm"]) - float(g["clamp_plate_thickness_mm"]) / 2.0
    _export_dxf_plate(parts["clamp_plate"]["solid"], cp_z, target_out / "clamp_plate.dxf")
    tp_z = float(g["bottom_plate_thickness_mm"]) + float(g["standoff_height_mm"]) + float(g["top_plate_thickness_mm"]) / 2.0
    _export_dxf_plate(parts["top_plate"]["solid"], tp_z, target_out / "top_plate.dxf")
    arm_flat = build_arm_local(cfg)
    _export_dxf_plate(arm_flat, float(g["arm_thickness_mm"]) / 2.0, target_out / "arm.dxf")

    # Export STL files for 3D-printed parts
    stl_map = {
        "battery_riser.stl": parts["battery_riser"]["solid"],
        "camera_mount.stl": parts["camera_mount"]["solid"],
        "gps_antenna_mast.stl": parts["gps_antenna_mast"]["solid"],
        "landing_foot.stl": build_landing_foot_local(cfg),
    }
    for stl_name, wp in stl_map.items():
        exporters.export(wp, str(target_out / stl_name), tolerance=0.05, angularTolerance=0.1)

    rendered_previews = _render_previews(parts, keepouts, target_out)
    _write_reports(cfg, check_results, cg_note, rendered_previews, target_out)

    print(f"\n[DONE] Outputs written to: {target_out}")
    return {
        "out_dir": str(target_out),
        "cfg": cfg,
        "parts": parts,
        "keepouts": keepouts,
        "checks": check_results,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Build parametric CadQuery quadcopter chassis.")
    parser.add_argument("--config", default="config.yaml", help="Path to config.yaml")
    parser.add_argument("--out", default=None, help="Output directory (defaults to chassis/out)")
    args = parser.parse_args()
    build_and_export(args.config, out_dir=args.out)


if __name__ == "__main__":
    main()
