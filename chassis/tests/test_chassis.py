"""pytest verification suite for the parametric quadcopter chassis (v3)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import cadquery as cq
import pytest

CHASSIS_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(CHASSIS_DIR))

import build_chassis  # noqa: E402
import checks  # noqa: E402


@pytest.fixture(scope="session")
def build_result():
    return build_chassis.build_and_export(CHASSIS_DIR / "config.yaml", out_dir=CHASSIS_DIR / "out")


def test_required_outputs_exist(build_result):
    out_dir = Path(build_result["out_dir"])
    for fname in [
        "chassis_assembly.step",
        "keepouts.step",
        "analysis_copy.step",
        "analysis_midsurfaces.step",
        "bottom_plate.dxf",
        "clamp_plate.dxf",
        "top_plate.dxf",
        "hub_spacer.dxf",
        "arm.dxf",
        "battery_riser.stl",
        "camera_mount.stl",
        "gps_antenna_mast.stl",
        "landing_foot.stl",
        "report.json",
        "report.md",
    ]:
        fpath = out_dir / fname
        assert fpath.exists() and fpath.stat().st_size > 0, f"Missing or empty: {fpath}"


def test_all_solids_valid_closed_positive_volume(build_result):
    res = build_result["checks"]["solid_validity"]
    assert res["status"] == "PASS", f"Invalid solids: {[d for d in res['details'] if d['status'] != 'PASS']}"


def test_no_unintended_interference(build_result):
    res = build_result["checks"]["interference"]
    assert res["status"] == "PASS", f"Interference failures: {res['failures']}"


def test_clearances_2d_and_3d(build_result):
    res = build_result["checks"]["clearance"]
    assert res["status"] == "PASS", f"Clearance failed: {res}"
    assert res["min_prop_to_arm_or_body_3d_mm"] >= 5.0
    assert res["min_prop_to_battery_2d_mm"] >= 5.0
    assert res["min_prop_to_companion_2d_mm"] >= 5.0
    assert res["min_gps_to_motor_or_wiring_mm"] >= 50.0


def test_cad_hygiene_analytic_only(build_result):
    res = build_result["checks"]["cad_hygiene"]
    assert res["total_slivers"] == 0, f"Slivers found: {res['details']}"
    assert res["total_bspline_edges"] == 0, f"B-spline edges found: {res['details']}"
    assert res["total_bspline_faces"] == 0, f"B-spline faces found: {res['details']}"
    assert res["status"] == "PASS"


def test_manufacturability_and_webs(build_result):
    res = build_result["checks"]["manufacturability"]
    assert res["status"] == "PASS", f"Manufacturability failed: {[i for i in res['items'] if i['status'] != 'PASS']}"


def test_standoff_concentricity_all_three_plates(build_result):
    res = build_result["checks"]["standoff_concentricity"]
    assert res["max_error_mm"] <= 0.01, f"Standoff misalignment: {res}"
    assert res["status"] == "PASS"


def test_fastener_and_driver_access(build_result):
    res = build_result["checks"]["fastener_access"]
    assert res["status"] == "PASS", f"Fastener access blocked: {res}"
    assert res["min_standoff_to_arm_mm"] > 0.5
    assert res["min_stack_to_arm_mm"] > 0.5


def test_step_reimport_volume_within_tolerance(build_result):
    out_dir = Path(build_result["out_dir"])
    for name, info in build_result["parts"].items():
        reimp = cq.importers.importStep(str(out_dir / f"{name}.step"))
        orig_v = checks.solid_volume_mm3(info["solid"])
        reimp_v = checks.solid_volume_mm3(reimp)
        assert abs(reimp_v - orig_v) / orig_v <= 0.001, f"{name} volume mismatch"


def test_mass_and_cg_within_limits(build_result):
    res = build_result["checks"]["mass_and_cg"]
    assert res["status"] == "PASS"
    assert abs(res["cg_mm"][0]) <= res["max_cg_offset_limit_mm"]
    assert abs(res["cg_mm"][1]) <= res["max_cg_offset_limit_mm"]


def test_report_json_fields(build_result):
    data = json.loads((Path(build_result["out_dir"]) / "report.json").read_text(encoding="utf-8"))
    for key in ("cad_hygiene", "standoff_concentricity", "fastener_access", "clearance"):
        assert key in data["checks"]
