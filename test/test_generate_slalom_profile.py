"""scripts/generate_slalom_profile.py 纯 Python 单元测试（无 ROS 依赖）。"""

import math
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "scripts"))

import generate_slalom_profile as gsp


def _parse_flat_array(yaml_text: str, key: str):
    start_marker = f"{key}: ["
    idx = yaml_text.index(start_marker) + len(start_marker)
    end = yaml_text.index("]", idx)
    raw = yaml_text[idx:end].replace("\n", " ")
    return [float(tok.strip()) for tok in raw.split(",") if tok.strip()]


def test_default_matches_official_assessment_slalom_yaml() -> None:
    ref_text = (REPO_ROOT / "config/profiles/assessment_slalom.yaml").read_text(
        encoding="utf-8"
    )
    ref_wps = _parse_flat_array(ref_text, "assessment_waypoints")
    ref_cones = _parse_flat_array(ref_text, "assessment_cone_markers")

    wps, cones, finish = gsp.compute_slalom_geometry(
        start=(2.5, 1.5), heading_rad=0.0, mirror_y=False, clearance_m=1.0
    )
    assert len(wps) == 13
    assert len(cones) == 4
    assert math.hypot(finish[0] - 8.5, finish[1] - 6.5) < 1e-6

    for i, (wx, wy) in enumerate(wps):
        assert math.isclose(wx, ref_wps[i * 3], abs_tol=1e-6)
        assert math.isclose(wy, ref_wps[i * 3 + 1], abs_tol=1e-6)
    for i, (cx, cy, r) in enumerate(cones):
        assert math.isclose(cx, ref_cones[i * 3], abs_tol=1e-6)
        assert math.isclose(cy, ref_cones[i * 3 + 1], abs_tol=1e-6)
        assert math.isclose(r, ref_cones[i * 3 + 2], abs_tol=1e-6)


def test_rotated_lattice_preserves_spacing_and_clearance() -> None:
    start = (-1.2, 3.4)
    heading = math.radians(37.0)
    wps, cones, finish = gsp.compute_slalom_geometry(
        start=start, heading_rad=heading, clearance_m=1.0
    )
    # 校验 1->2、2->3、3->4 相邻桩距与理论 sqrt(6^2 + 1^2) 一致。
    expected_diag = math.hypot(6.0, 1.0)
    assert math.isclose(
        math.hypot(cones[0][0] - start[0], cones[0][1] - start[1]),
        expected_diag,
        abs_tol=1e-6,
    )
    assert math.isclose(
        math.hypot(cones[1][0] - cones[0][0], cones[1][1] - cones[0][1]),
        expected_diag,
        abs_tol=1e-6,
    )
    assert math.isclose(
        math.hypot(cones[2][0] - cones[1][0], cones[2][1] - cones[1][1]),
        expected_diag,
        abs_tol=1e-6,
    )
    assert math.isclose(
        math.hypot(cones[3][0] - cones[2][0], cones[3][1] - cones[2][1]),
        expected_diag,
        abs_tol=1e-6,
    )
    assert math.isclose(
        math.hypot(finish[0] - cones[3][0], finish[1] - cones[3][1]),
        expected_diag,
        abs_tol=1e-6,
    )

    min_wp_cone_dist = min(
        math.hypot(wx - cx, wy - cy) for wx, wy in wps for cx, cy, _ in cones
    )
    assert min_wp_cone_dist >= 0.90


def test_cone1_auto_heading_and_mirror_y() -> None:
    start = (1.0, 2.0)
    true_heading = math.radians(-24.5)
    for mirror in (False, True):
        _, true_cones, _ = gsp.compute_slalom_geometry(
            start=start, heading_rad=true_heading, mirror_y=mirror
        )
        cone1_xy = (true_cones[0][0], true_cones[0][1])
        recovered_heading, dist = gsp.compute_heading_from_cone1(
            start, cone1_xy, mirror_y=mirror
        )
        assert math.isclose(dist, math.hypot(6.0, 1.0), abs_tol=1e-6)
        _, rec_cones, _ = gsp.compute_slalom_geometry(
            start=start, heading_rad=recovered_heading, mirror_y=mirror
        )
        assert (
            math.hypot(rec_cones[0][0] - cone1_xy[0], rec_cones[0][1] - cone1_xy[1])
            < 1e-6
        )


def test_cli_output_and_validation(tmp_path: Path, capsys) -> None:
    out_file = tmp_path / "field_slalom.yaml"
    rc = gsp.main(
        [
            "--start",
            "1.0",
            "2.0",
            "--cone1",
            "7.0",
            "3.0",
            "--max-linear",
            "0.8",
            "--max-accel",
            "2.0",
            "-o",
            str(out_file),
        ]
    )
    assert rc == 0
    text = out_file.read_text(encoding="utf-8")
    assert text.startswith("# ")
    assert "diesel_decision_node:" in text
    assert "assessment_start_paused: true" in text
    assert "assessment_max_linear_mps: 0.800" in text
    assert "assessment_max_accel_mps2: 2.000" in text
    assert len(_parse_flat_array(text, "assessment_waypoints")) == 39
    assert len(_parse_flat_array(text, "assessment_cone_markers")) == 12

    # 拒绝过小绕桩余量与超限速度。
    assert gsp.main(["--clearance", "0.40"]) == 2
    assert gsp.main(["--max-linear", "7.5"]) == 2
    _ = capsys.readouterr()
    with pytest.raises(ValueError):
        gsp.compute_heading_from_cone1((1.0, 1.0), (1.0, 1.0))
