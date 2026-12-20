#!/usr/bin/env python3
"""将决策黑匣子 JSONL 日志解析为中文复盘报告（零第三方与 ROS 依赖）。"""

import argparse
import json
import sys
from collections import Counter
from pathlib import Path

SKILL_CN = {
    "Hold": "保持停机",
    "Patrol": "巡逻",
    "Pursue": "短距前压/追击",
    "Retreat": "撤退回血",
    "OpeningCapture": "开局抢占中央区",
    "DefendCentral": "中央区驻守",
    "RecaptureCentral": "中央区失控回占",
    "RecoverWeakness": "复活虚弱解封",
}

CHASSIS_CN = {
    "Stop": "停止",
    "AlignStraight": "摆正车身穿隧道",
    "FastMove": "高速直行",
    "SpinVariable": "变速小陀螺",
    "EcoSave": "缓冲能量节能",
}

AIM_CN = {
    "None": "关闭自瞄",
    "Scan360": "全向巡航搜索",
    "PreferZoneIntruder": "优先踩圈敌车",
    "PreferHeavy42mm": "优先1号重装",
    "PreferNearest": "优先近距目标",
    "TurnToHurtArmor": "快转受击装甲板",
}

FIRE_CN = {
    "HoldFire": "停火",
    "Conserve": "节流点射",
    "BurstFull": "全力压制",
}

REASON_CN = {
    "Selected": "常规选中",
    "InvalidWorld": "世界快照无效",
    "StaleWorld": "主状态超时过期",
    "EmergencyStop": "急停触发",
    "MaskedAction": "动作被掩码拦截",
    "DefaultPatrol": "默认巡逻",
    "ConfirmedEnemy": "确认敌方目标",
    "LowHp": "低血量触发撤退",
    "NoPositiveScore": "无正分候选",
    "RecoveringHp": "补给区回血中",
    "NavigationUnavailable": "导航不可用",
    "InvalidConfig": "配置参数非法",
    "RecoveryCooldown": "失败恢复冷却中",
    "RecoveryExhausted": "失败重试窗口退避",
    "LifecycleUnknown": "生命周期未知",
    "MatchNotRunning": "比赛未进行/已结束",
    "RobotDead": "机器人阵亡",
    "RobotWeak": "机器人复活虚弱",
    "OpeningCapturePending": "开局抢占进行中",
    "CentralZoneUnobserved": "中央区观测缺失/过期",
    "CentralZoneDefending": "中央区控区防守",
    "CentralZoneRecapture": "中央区失控回占",
    "RecoverWeakness": "复活无敌回补给区解虚弱",
    "EndgameHoldCentral": "残局优先死守中央区",
    "HighThreatRetreat": "42mm/高DPS威胁提前撤退",
    "ShortPursueActive": "有条件短距前压",
    "TunnelBypassed": "穿隧道受阻切绕外路",
}

TEAM_CN = {"Red": "红方（哨兵7号）", "Blue": "蓝方（哨兵107号）", "Unknown": "未知阵营"}

SAFETY_REASONS = {
    "EmergencyStop",
    "InvalidWorld",
    "StaleWorld",
    "MaskedAction",
    "NavigationUnavailable",
    "InvalidConfig",
    "LifecycleUnknown",
    "CentralZoneUnobserved",
}

RECOVERY_REASONS = {
    "RecoveryCooldown",
    "RecoveryExhausted",
}


def _cn(mapping: dict[str, str], key: str) -> str:
    return mapping.get(key, key)


def _fmt_time(rel_ms: int) -> str:
    total_s = max(0, rel_ms) / 1000.0
    minutes = int(total_s // 60)
    seconds = total_s - minutes * 60
    return f"{minutes:02d}:{seconds:04.1f}s"


def analyze_records(records: list[dict], max_events: int = 30) -> dict:
    """对 JSONL 解析后的记录列表执行统计与关键事件提取。"""
    if not records:
        return {
            "total_frames": 0,
            "duration_s": 0.0,
            "mean_period_ms": 0.0,
            "team_side": "Unknown",
            "policy_version": "unknown",
            "skill_counts": {},
            "chassis_counts": {},
            "aim_counts": {},
            "fire_counts": {},
            "safety_counts": {},
            "recovery_counts": {},
            "max_ages_ms": {"world": None, "zone": None, "pose": None},
            "missing_age_counts": {"world": 0, "zone": 0, "pose": 0},
            "final_control": {"ally": 0, "enemy": 0},
            "events": [],
            "total_events": 0,
        }

    start_ms = int(records[0].get("now_ms", 0))
    end_ms = int(records[-1].get("now_ms", start_ms))
    duration_s = max(0, end_ms - start_ms) / 1000.0
    mean_period_ms = (
        max(0, end_ms - start_ms) / (len(records) - 1) if len(records) > 1 else 0.0
    )

    skill_counts: Counter[str] = Counter()
    chassis_counts: Counter[str] = Counter()
    aim_counts: Counter[str] = Counter()
    fire_counts: Counter[str] = Counter()
    safety_counts: Counter[str] = Counter()
    recovery_counts: Counter[str] = Counter()

    max_ages: dict[str, int | None] = {"world": None, "zone": None, "pose": None}
    missing_ages: dict[str, int] = {"world": 0, "zone": 0, "pose": 0}

    events: list[str] = []
    prev_skill: str | None = None
    prev_retreat = False
    prev_weak = False
    prev_eco = False
    prev_bypass = False
    prev_estop = False
    prev_life: str | None = None

    for rec in records:
        now_ms = int(rec.get("now_ms", start_ms))
        rel_ms = now_ms - start_ms
        world = rec.get("world", {})
        dispatch = rec.get("dispatch", rec.get("decision", {}))
        state = rec.get("state", {})

        skill = str(dispatch.get("skill", "Hold"))
        reason = str(dispatch.get("reason", "Selected"))
        chassis = str(dispatch.get("chassis_mode", "Stop"))
        aim = str(dispatch.get("aim_policy", "None"))
        fire = str(dispatch.get("fire_policy", "HoldFire"))

        skill_counts[skill] += 1
        chassis_counts[chassis] += 1
        aim_counts[aim] += 1
        fire_counts[fire] += 1
        if reason in SAFETY_REASONS:
            safety_counts[reason] += 1
        elif reason in RECOVERY_REASONS:
            recovery_counts[reason] += 1

        for channel, field in (
            ("world", "world_age_ms"),
            ("zone", "zone_age_ms"),
            ("pose", "pose_age_ms"),
        ):
            raw_age = rec.get(field)
            if isinstance(raw_age, bool) or not isinstance(raw_age, int) or raw_age < 0:
                missing_ages[channel] += 1
            else:
                prev_max = max_ages[channel]
                max_ages[channel] = (
                    raw_age if prev_max is None else max(prev_max, raw_age)
                )

        hp_val = world.get("hp_ratio")
        hp_text = f"{hp_val * 100:.0f}%" if isinstance(hp_val, (int, float)) else "未知"
        buf_j = world.get("buffer_j", "?")
        life = str(world.get("life_state", "Unknown"))

        if prev_skill is not None and skill != prev_skill:
            events.append(
                f"[{_fmt_time(rel_ms)}] 技能切换：{_cn(SKILL_CN, prev_skill)} → "
                f"{_cn(SKILL_CN, skill)}（原因：{_cn(REASON_CN, reason)}，血量 {hp_text}）"
            )
        prev_skill = skill

        retreat_active = bool(state.get("retreat_active", False))
        if retreat_active and not prev_retreat:
            events.append(
                f"[{_fmt_time(rel_ms)}] 触发撤退回血锁存（当前血量 {hp_text}）"
            )
        elif not retreat_active and prev_retreat and life == "Alive":
            events.append(
                f"[{_fmt_time(rel_ms)}] 回满血解除撤退，重返战局（血量 {hp_text}）"
            )
        prev_retreat = retreat_active

        weak_active = bool(state.get("weakness_recovery_active", False))
        if weak_active and not prev_weak:
            events.append(
                f"[{_fmt_time(rel_ms)}] 进入复活虚弱回补给区锁存（血量 {hp_text}）"
            )
        elif not weak_active and prev_weak and life == "Alive":
            events.append(f"[{_fmt_time(rel_ms)}] 虚弱解除且血量回满，恢复正常作战")
        prev_weak = weak_active

        eco_active = bool(state.get("eco_save_active", False))
        if eco_active and not prev_eco:
            events.append(
                f"[{_fmt_time(rel_ms)}] 进入底盘节能滞回（缓冲能量 {buf_j} J）"
            )
        elif not eco_active and prev_eco:
            events.append(
                f"[{_fmt_time(rel_ms)}] 退出底盘节能滞回（缓冲能量 {buf_j} J）"
            )
        prev_eco = eco_active

        bypass_active = bool(state.get("tunnel_bypass_active", False))
        if bypass_active and not prev_bypass:
            events.append(f"[{_fmt_time(rel_ms)}] 隧道受阻，触发切换绕外路")
        prev_bypass = bypass_active

        estop = bool(world.get("estop", False))
        if estop and not prev_estop:
            events.append(f"[{_fmt_time(rel_ms)}] 收到急停信号，安全门强制停机停火")
        elif not estop and prev_estop:
            events.append(f"[{_fmt_time(rel_ms)}] 急停解除")
        prev_estop = estop

        if life == "Dead" and prev_life != "Dead":
            events.append(f"[{_fmt_time(rel_ms)}] 哨兵阵亡，进入停机等待复活")
        prev_life = life

    last_world = records[-1].get("world", {})
    return {
        "total_frames": len(records),
        "duration_s": duration_s,
        "mean_period_ms": mean_period_ms,
        "team_side": str(records[-1].get("team_side", "Unknown")),
        "policy_version": str(records[-1].get("policy_version", "unknown")),
        "skill_counts": dict(skill_counts),
        "chassis_counts": dict(chassis_counts),
        "aim_counts": dict(aim_counts),
        "fire_counts": dict(fire_counts),
        "safety_counts": dict(safety_counts),
        "recovery_counts": dict(recovery_counts),
        "max_ages_ms": max_ages,
        "missing_age_counts": missing_ages,
        "final_control": {
            "ally": int(last_world.get("ally_ctrl", 0)),
            "enemy": int(last_world.get("enemy_ctrl", 0)),
        },
        "events": events[:max_events],
        "total_events": len(events),
    }


def format_chinese_report(summary: dict, source_name: str = "") -> str:
    """将统计结果渲染为中文复盘报告。"""
    total = summary["total_frames"]
    if total == 0:
        return "黑匣子日志为空，无有效决策帧。"

    lines = []
    title = f"=== Diesel 哨兵决策黑匣子中文复盘报告（{source_name}）==="
    lines.append(title if source_name else "=== Diesel 哨兵决策黑匣子中文复盘报告 ===")
    lines.append(
        f"总帧数：{total} 帧 | 时长：{summary['duration_s']:.1f} 秒 | "
        f"平均周期：{summary['mean_period_ms']:.1f} ms"
    )
    lines.append(
        f"阵营：{_cn(TEAM_CN, summary['team_side'])} | "
        f"策略版本：{summary['policy_version']} | "
        f"终局控制度：我方 {summary['final_control']['ally']} vs "
        f"敌方 {summary['final_control']['enemy']}"
    )

    def append_dist(heading: str, counts: dict[str, int], mapping: dict[str, str]):
        lines.append(f"\n【{heading}】")
        for key, cnt in sorted(counts.items(), key=lambda kv: (-kv[1], kv[0])):
            pct = cnt * 100.0 / total
            lines.append(f"  - {_cn(mapping, key)}（{key}）：{cnt} 帧（{pct:.1f}%）")

    append_dist("技能分布", summary["skill_counts"], SKILL_CN)
    append_dist("底盘模式分布", summary["chassis_counts"], CHASSIS_CN)
    append_dist("自瞄偏好分布", summary["aim_counts"], AIM_CN)
    append_dist("火控建议分布", summary["fire_counts"], FIRE_CN)

    ages = summary["max_ages_ms"]
    missing = summary.get("missing_age_counts", {"world": 0, "zone": 0, "pose": 0})
    lines.append("\n【传感器新鲜度与安全门检查】")

    def fmt_age_line(label: str, channel: str, limit_ms: int) -> str:
        val = ages.get(channel)
        miss = int(missing.get(channel, 0))
        if val is None:
            return (
                f"  - {label}最大延迟：缺失（默认看门狗 {limit_ms} ms）"
                f" [缺失/异常，缺失 {miss} 帧]"
            )
        if miss > 0:
            status = (
                f" [超限且缺失 {miss} 帧]"
                if val > limit_ms
                else f" [缺失/异常，缺失 {miss} 帧]"
            )
        else:
            status = " [超限]" if val > limit_ms else " [正常]"
        return f"  - {label}最大延迟：{val} ms（默认看门狗 {limit_ms} ms）{status}"

    lines.append(fmt_age_line("10 Hz 主状态", "world", 400))
    lines.append(fmt_age_line("1 Hz 中央区", "zone", 2200))
    lines.append(fmt_age_line("定位位姿", "pose", 250))

    if summary["safety_counts"]:
        lines.append("  - 安全门拦截/降级统计：")
        for key, cnt in sorted(
            summary["safety_counts"].items(), key=lambda kv: (-kv[1], kv[0])
        ):
            lines.append(f"      * {_cn(REASON_CN, key)}（{key}）：{cnt} 帧")
    else:
        lines.append("  - 安全门拦截/降级统计：全程无安全门异常拦截")

    recovery_counts = summary.get("recovery_counts", {})
    if recovery_counts:
        lines.append("  - 失败恢复退避统计：")
        for key, cnt in sorted(recovery_counts.items(), key=lambda kv: (-kv[1], kv[0])):
            lines.append(f"      * {_cn(REASON_CN, key)}（{key}）：{cnt} 帧")

    lines.append(
        f"\n【关键战术事件时间轴（展示 {len(summary['events'])} / "
        f"共 {summary['total_events']} 条）】"
    )
    if summary["events"]:
        for item in summary["events"]:
            lines.append(f"  {item}")
    else:
        lines.append("  无技能或状态切换事件。")
    return "\n".join(lines)


def load_jsonl(path: Path) -> list[dict]:
    records = []
    with path.open("r", encoding="utf-8") as handle:
        for line_no, raw in enumerate(handle, start=1):
            text = raw.strip()
            if not text:
                continue
            try:
                records.append(json.loads(text))
            except json.JSONDecodeError as exc:
                raise ValueError(f"{path}:{line_no} JSON 解析失败: {exc}") from exc
    return records


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="解析 diesel_decision JSONL 黑匣子日志并生成中文复盘报告"
    )
    parser.add_argument("trace_file", type=Path, help="JSONL 黑匣子日志文件路径")
    parser.add_argument(
        "--max-events",
        type=int,
        default=30,
        help="时间轴最多展示的事件条数（默认 30）",
    )
    args = parser.parse_args(argv)
    if not args.trace_file.is_file():
        print(f"找不到黑匣子日志文件：{args.trace_file}", file=sys.stderr)
        return 1
    records = load_jsonl(args.trace_file)
    summary = analyze_records(records, max_events=max(1, args.max_events))
    print(format_chinese_report(summary, source_name=args.trace_file.name))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
