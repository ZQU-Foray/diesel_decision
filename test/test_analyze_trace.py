"""纯 Python 标准库单测：验证黑匣子中文复盘脚本解析、事件提取与告警。"""

import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _load_analyzer():
    script_path = ROOT / "scripts" / "analyze_trace.py"
    spec = importlib.util.spec_from_file_location("analyze_trace", script_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


analyze_trace = _load_analyzer()


def _make_record(
    now_ms: int,
    skill: str,
    reason: str,
    chassis: str = "SpinVariable",
    fire: str = "Conserve",
    hp_ratio: float = 1.0,
    world_age_ms: int = 50,
    zone_age_ms: int = 400,
    pose_age_ms: int = 30,
    retreat_active: bool = False,
    eco_save_active: bool = False,
    estop: bool = False,
    life_state: str = "Alive",
    buffer_j: int = 50,
) -> dict:
    return {
        "now_ms": now_ms,
        "world_stamp_ms": now_ms - world_age_ms,
        "world_age_ms": world_age_ms,
        "zone_age_ms": zone_age_ms,
        "pose_age_ms": pose_age_ms,
        "policy_version": "m2-rule-v1",
        "team_side": "Red",
        "world": {
            "valid": True,
            "match_phase": "Running",
            "life_state": life_state,
            "hp_ratio": hp_ratio,
            "ammo": 500,
            "nav_ok": True,
            "estop": estop,
            "zone_valid": True,
            "zone_ally": True,
            "in_tunnel": False,
            "under_fire": False,
            "recent_dps": 0.0,
            "remain_s": 240,
            "ally_ctrl": 580,
            "enemy_ctrl": 420,
            "buffer_j": buffer_j,
            "heat": 40,
        },
        "mask": ["Hold", skill],
        "decision": {
            "skill": skill,
            "reason": reason,
            "chassis_mode": chassis,
            "aim_policy": "PreferHeavy42mm",
            "fire_policy": fire,
        },
        "dispatch": {
            "skill": skill,
            "reason": reason,
            "chassis_mode": chassis,
            "aim_policy": "PreferHeavy42mm",
            "fire_policy": fire,
        },
        "skill_failures": 0,
        "state": {
            "retreat_active": retreat_active,
            "opening_complete": True,
            "weakness_recovery_active": False,
            "tunnel_bypass_active": False,
            "short_pursue_active": False,
            "eco_save_active": eco_save_active,
        },
        "execution": {"phase": "Running", "detail": "skill_running"},
    }


def test_analyze_records_and_chinese_report(tmp_path: Path):
    records = [
        _make_record(1000, "OpeningCapture", "OpeningCapturePending", "AlignStraight"),
        _make_record(2000, "DefendCentral", "CentralZoneDefending", "SpinVariable"),
        _make_record(
            3000,
            "DefendCentral",
            "CentralZoneDefending",
            "EcoSave",
            eco_save_active=True,
            buffer_j=22,
        ),
        _make_record(
            4000,
            "Retreat",
            "HighThreatRetreat",
            "SpinVariable",
            hp_ratio=0.45,
            retreat_active=True,
            eco_save_active=False,
            buffer_j=42,
        ),
        _make_record(
            5000,
            "Hold",
            "EmergencyStop",
            "Stop",
            fire="HoldFire",
            estop=True,
            world_age_ms=500,
            retreat_active=True,
        ),
    ]
    trace_file = tmp_path / "sample_trace.jsonl"
    trace_file.write_text(
        "\n".join(json.dumps(item, ensure_ascii=False) for item in records) + "\n",
        encoding="utf-8",
    )

    loaded = analyze_trace.load_jsonl(trace_file)
    summary = analyze_trace.analyze_records(loaded)
    assert summary["total_frames"] == 5
    assert summary["duration_s"] == 4.0
    assert summary["safety_counts"]["EmergencyStop"] == 1
    assert summary["max_ages_ms"]["world"] == 500
    assert summary["final_control"] == {"ally": 580, "enemy": 420}

    report = analyze_trace.format_chinese_report(summary, source_name=trace_file.name)
    assert "中央区驻守" in report
    assert "进入底盘节能滞回" in report
    assert "退出底盘节能滞回" in report
    assert "触发撤退回血锁存" in report
    assert "急停触发" in report
    assert "[超限]" in report


def test_empty_trace_handled_gracefully(tmp_path: Path):
    empty_file = tmp_path / "empty.jsonl"
    empty_file.write_text("\n", encoding="utf-8")
    summary = analyze_trace.analyze_records(analyze_trace.load_jsonl(empty_file))
    assert summary["total_frames"] == 0
    assert "为空" in analyze_trace.format_chinese_report(summary)


def test_missing_age_fields_flagged_and_recovery_separated():
    rec1 = _make_record(1000, "Hold", "RecoveryCooldown", "Stop", "HoldFire")
    del rec1["world_age_ms"]
    rec1["pose_age_ms"] = -1
    rec2 = _make_record(1050, "Hold", "RecoveryExhausted", "Stop", "HoldFire")
    del rec2["world_age_ms"]

    summary = analyze_trace.analyze_records([rec1, rec2])
    assert summary["safety_counts"] == {}
    assert summary["recovery_counts"] == {
        "RecoveryCooldown": 1,
        "RecoveryExhausted": 1,
    }
    assert summary["max_ages_ms"]["world"] is None
    assert summary["missing_age_counts"]["world"] == 2
    assert summary["missing_age_counts"]["pose"] == 1

    report = analyze_trace.format_chinese_report(summary, source_name="bad.jsonl")
    assert "缺失/异常" in report
    assert "失败恢复退避统计" in report
    assert "10 Hz 主状态最大延迟：缺失" in report
    assert "-1 ms" not in report
