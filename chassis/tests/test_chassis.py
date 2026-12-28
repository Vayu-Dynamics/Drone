"""pytest verification suite for the upgraded parametric quadcopter chassis."""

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
    cfg_path = CHASSIS_DIR / "config.yaml"
    return build_chassis.build_and_export(cfg_path, out_dir=CHASSIS_DIR / "out")


def test_required_outputs_exist(build_result):
    out_dir = Path(build_result["out_dir"])
    expected_files = [
        "chassis_assembly.step",
        "keepouts.step",
        "analysis_copy.step",
        "analysis_midsurfaces.step",
        "bottom_plate.dxf",
        "clamp_plate.dxf",
        "top_plate.dxf",
        "arm.dxf",
        "battery_riser.stl",
        "camera_mount.stl",
        "gps_antenna_mast.stl",
        "landing_foot.stl",
        "report.json",
        "report.md",
    ]
    for fname in expected_files:
        fpath = out_dir / fname
        assert fpath.exists() and fpath.stat().st_size > 0, f"Missing or empty: {fpath}"


def test_all_solids_valid_closed_positive_volume(build_result):
    res = build_result["checks"]["solid_validity"]
    assert res["status"] == "PASS", f"Invalid solids: {[d for d in res['details'] if d['status'] != 'PASS']}"


def test_no_unintended_interference(build_result):
    res = build_result["checks"]["interference"]
    assert res["status"] == "PASS", f"Interference failures: {res['failures']}"


def test_clearances(build_result):
    res = build_result["checks"]["clearance"]
    assert res["status"] == "PASS", f"Clearance failed: {res}"
    assert res["min_prop_to_arm_or_body_mm"] >= 5.0
    assert res["min_prop_to_prop_mm"] >= 5.0
    assert res["min_gps_to_motor_or_wiring_mm"] >= 50.0


def test_cad_hygiene_no_slivers_or_bsplines(build_result):
    res = build_result["checks"]["cad_hygiene"]
    assert res["total_slivers"] == 0, f"Sliver edges found: {res['details']}"
    assert res["total_bspline_faces"] == 0, f"B-spline faces found: {res['details']}"
    assert res["status"] == "PASS"


def test_manufacturability_and_edge_distance(build_result):
    res = build_result["checks"]["manufacturability"]
    assert res["status"] == "PASS", f"Manufacturability failed: {[i for i in res['items'] if i['status'] != 'PASS']}"


def test_standoff_concentricity(build_result):
    res = build_result["checks"]["standoff_concentricity"]
    assert res["max_error_mm"] <= 0.01, f"Standoff misalignment: {res}"
    assert res["status"] == "PASS"


def test_step_reimport_volume_within_tolerance(build_result):
    out_dir = Path(build_result["out_dir"])
    parts = build_result["parts"]
    for name, info in parts.items():
        step_path = out_dir / f"{name}.step"
        assert step_path.exists(), f"Missing STEP file for {name}"
        reimported = cq.importers.importStep(str(step_path))
        orig_vol = checks.solid_volume_mm3(info["solid"])
        reimp_vol = checks.solid_volume_mm3(reimported)
        rel_err = abs(reimp_vol - orig_vol) / orig_vol
        assert rel_err <= 0.001, (
            f"{name}: STEP re-import volume mismatch {rel_err*100:.4f}% "
            f"(orig={orig_vol:.3f}, reimp={reimp_vol:.3f})"
        )


def test_mass_and_cg_within_limits(build_result):
    res = build_result["checks"]["mass_and_cg"]
    assert res["total_mass_g"] > 0.0
    assert abs(res["cg_mm"][0]) <= res["max_cg_offset_limit_mm"]
    assert abs(res["cg_mm"][1]) <= res["max_cg_offset_limit_mm"]
    assert res["status"] == "PASS"


def test_report_json_parseable(build_result):
    report_path = Path(build_result["out_dir"]) / "report.json"
    data = json.loads(report_path.read_text(encoding="utf-8"))
    assert "checks" in data
    assert "cad_hygiene" in data["checks"]
    assert "standoff_concentricity" in data["checks"]
    assert "assumptions" in data
    assert "not_modelled" in data
