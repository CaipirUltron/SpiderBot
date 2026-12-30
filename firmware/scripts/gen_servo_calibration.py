#!/usr/bin/env python3
"""Generate firmware/include/config/ServoCalibration.hpp from config/servo_calibration.yaml.

Computes signed piecewise-linear us/deg slopes (slope_neg, slope_pos) directly
from measured (neg, zero_us, pos) calibration points — no manual dir_sign needed.
Runs automatically as a PlatformIO pre-build hook or standalone via python3.
Zero external Python dependencies required (uses PyYAML if installed, else stdlib).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

LEG_KEYS: Tuple[str, ...] = ("leg_1_fl", "leg_2_rl", "leg_3_fr", "leg_4_rr")
JOINT_KEYS: Tuple[str, ...] = ("j1_body", "j2_coxa", "j3_tibia")


@dataclass
class JointCal:
    channel: int
    servo_type: str
    min_us: int
    max_us: int
    zero_us: int
    stand_deg: float
    slope_neg: float  # signed us/deg for angle < 0
    slope_pos: float  # signed us/deg for angle >= 0


@dataclass
class RobotGeomCfg:
    l1_mm: float
    l2_mm: float
    l3_mm: float
    body_hx_mm: float
    body_hy_mm: float
    stance_r_mm: float
    stance_z_mm: float
    step_h_mm: float
    crawl_sway_mm: float


@dataclass
class CalData:
    pwm_freq: int
    hard_min: int
    hard_max: int
    gait_def_ms: int
    gait_min_ms: int
    gait_max_ms: int
    gait_step_ms: int
    robot: RobotGeomCfg
    joints: List[List[JointCal]]


def parseScalar(val_str: str) -> Any:
    text = val_str.strip()
    if text in ("null", "Null", "NULL", "~", ""):
        return None
    if (text.startswith('"') and text.endswith('"')) or (
        text.startswith("'") and text.endswith("'")
    ):
        return text[1:-1]
    if text.startswith("[") and text.endswith("]"):
        inner = text[1:-1].strip()
        if not inner:
            return []
        return [parseScalar(item) for item in splitTopLevel(inner, ",")]
    if text.startswith("{") and text.endswith("}"):
        inner = text[1:-1].strip()
        mapping: Dict[str, Any] = {}
        if not inner:
            return mapping
        for pair in splitTopLevel(inner, ","):
            k, sep, v = pair.partition(":")
            if not sep:
                raise ValueError(f"Invalid inline YAML entry: {pair!r}")
            mapping[k.strip()] = parseScalar(v)
        return mapping
    try:
        return int(text)
    except ValueError:
        try:
            return float(text)
        except ValueError:
            return text


def splitTopLevel(text: str, delim: str) -> List[str]:
    parts: List[str] = []
    depth = 0
    start = 0
    for idx, ch in enumerate(text):
        if ch in "[{":
            depth += 1
        elif ch in "]}":
            depth -= 1
        elif ch == delim and depth == 0:
            parts.append(text[start:idx].strip())
            start = idx + 1
    parts.append(text[start:].strip())
    return parts


def parseSimpleYaml(yaml_path: Path) -> Dict[str, Any]:
    """Parse config/servo_calibration.yaml using PyYAML if available, else stdlib fallback."""
    try:
        import yaml  # type: ignore

        with yaml_path.open("r", encoding="utf-8") as fh:
            loaded = yaml.safe_load(fh)
        if not isinstance(loaded, dict):
            raise ValueError(f"Expected YAML mapping at root of {yaml_path}")
        return loaded
    except ImportError:
        pass

    root: Dict[str, Any] = {}
    stack: List[Tuple[int, Dict[str, Any]]] = [(-1, root)]

    for raw_line in yaml_path.read_text(encoding="utf-8").splitlines():
        line = raw_line.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip(" "))
        key_part, sep, val_part = line.lstrip(" ").partition(":")
        if not sep:
            raise ValueError(f"Invalid YAML line in {yaml_path}: {raw_line!r}")

        key = key_part.strip()
        val_str = val_part.strip()

        while len(stack) > 1 and indent <= stack[-1][0]:
            stack.pop()
        parent = stack[-1][1]

        if val_str == "":
            child: Dict[str, Any] = {}
            parent[key] = child
            stack.append((indent, child))
        else:
            parent[key] = parseScalar(val_str)

    return root


def parseCalPoint(
    raw_pt: Any, label: str, expect_pos: bool, hard_min: int, hard_max: int
) -> Optional[Tuple[float, float]]:
    if raw_pt is None:
        return None
    if not isinstance(raw_pt, list) or len(raw_pt) != 2:
        raise ValueError(f"{label}: expected [deg, us] or null, got {raw_pt!r}")
    deg = float(raw_pt[0])
    us = float(raw_pt[1])
    if expect_pos and deg <= 0.0:
        raise ValueError(f"{label}: positive reference angle must be > 0 (got {deg})")
    if not expect_pos and deg >= 0.0:
        raise ValueError(f"{label}: negative reference angle must be < 0 (got {deg})")
    if not (hard_min <= us <= hard_max):
        raise ValueError(f"{label}: pulse {us} outside global [{hard_min}, {hard_max}]")
    return (deg, us)


def loadCalibration(yaml_path: Path) -> CalData:
    if not yaml_path.exists():
        raise FileNotFoundError(f"Calibration YAML not found: {yaml_path}")

    raw = parseSimpleYaml(yaml_path)
    glob = raw.get("global")
    gait_cfg = raw.get("gait")
    robot_cfg = raw.get("robot")
    legs_map = raw.get("legs")
    if (
        not isinstance(glob, dict)
        or not isinstance(gait_cfg, dict)
        or not isinstance(robot_cfg, dict)
        or not isinstance(legs_map, dict)
    ):
        raise ValueError("YAML must contain top-level 'global', 'gait', 'robot', and 'legs' mappings")

    pwm_freq = int(glob["pwm_freq_hz"])
    hard_min = int(glob["hard_min_us"])
    hard_max = int(glob["hard_max_us"])
    if not (100 <= hard_min < hard_max <= 3000):
        raise ValueError(f"Invalid global hard limits: [{hard_min}, {hard_max}]")

    gait_def_ms = int(gait_cfg["default_period_ms"])
    gait_min_ms = int(gait_cfg["min_period_ms"])
    gait_max_ms = int(gait_cfg["max_period_ms"])
    gait_step_ms = int(gait_cfg["speed_step_ms"])
    if not (200 <= gait_min_ms <= gait_def_ms <= gait_max_ms <= 60000):
        raise ValueError(
            f"Invalid gait period bounds: min={gait_min_ms}, default={gait_def_ms}, max={gait_max_ms}"
        )
    if gait_step_ms < 10 or gait_step_ms > (gait_max_ms - gait_min_ms):
        raise ValueError(f"Invalid gait speed_step_ms: {gait_step_ms}")

    robot = RobotGeomCfg(
        l1_mm=float(robot_cfg["l1_mm"]),
        l2_mm=float(robot_cfg["l2_mm"]),
        l3_mm=float(robot_cfg["l3_mm"]),
        body_hx_mm=float(robot_cfg["body_hx_mm"]),
        body_hy_mm=float(robot_cfg["body_hy_mm"]),
        stance_r_mm=float(robot_cfg["stance_r_mm"]),
        stance_z_mm=float(robot_cfg["stance_z_mm"]),
        step_h_mm=float(robot_cfg["step_h_mm"]),
        crawl_sway_mm=float(robot_cfg["crawl_sway_mm"]),
    )
    if robot.l1_mm <= 0.0 or robot.l2_mm <= 0.0 or robot.l3_mm <= 0.0:
        raise ValueError("Robot link lengths l1_mm, l2_mm, l3_mm must be > 0")

    seen_ch: set[int] = set()
    joints: List[List[JointCal]] = []

    for leg_key in LEG_KEYS:
        leg_cfg = legs_map.get(leg_key)
        if not isinstance(leg_cfg, dict):
            raise ValueError(f"Missing leg section '{leg_key}' in {yaml_path}")

        leg_row: List[JointCal] = []
        for joint_key in JOINT_KEYS:
            j_cfg = leg_cfg.get(joint_key)
            tag = f"{leg_key}.{joint_key}"
            if not isinstance(j_cfg, dict):
                raise ValueError(f"Missing joint '{tag}' in {yaml_path}")

            ch = int(j_cfg["ch"])
            min_us = int(j_cfg["min_us"])
            max_us = int(j_cfg["max_us"])
            zero_us = int(j_cfg["zero_us"])
            stand_deg = float(j_cfg.get("stand_deg", 0.0))
            servo_type = str(j_cfg.get("type", "SG90"))

            if ch < 0 or ch > 15:
                raise ValueError(f"{tag}: channel {ch} out of range 0..15")
            if ch in seen_ch:
                raise ValueError(f"Duplicate PCA9685 channel {ch} at {tag}")
            seen_ch.add(ch)

            if not (hard_min <= min_us < max_us <= hard_max):
                raise ValueError(f"{tag}: invalid min/max [{min_us}, {max_us}]")
            if not (hard_min <= zero_us <= hard_max):
                raise ValueError(f"{tag}: zero_us={zero_us} outside global [{hard_min}, {hard_max}]")

            neg_pt = parseCalPoint(j_cfg.get("neg"), f"{tag}.neg", False, hard_min, hard_max)
            pos_pt = parseCalPoint(j_cfg.get("pos"), f"{tag}.pos", True, hard_min, hard_max)
            if neg_pt is None and pos_pt is None:
                raise ValueError(f"{tag}: at least one of 'neg' or 'pos' must be provided")

            slope_neg = (zero_us - neg_pt[1]) / (-neg_pt[0]) if neg_pt is not None else None
            slope_pos = (pos_pt[1] - zero_us) / pos_pt[0] if pos_pt is not None else None

            if slope_neg is None:
                slope_neg = slope_pos
            if slope_pos is None:
                slope_pos = slope_neg
            assert slope_neg is not None and slope_pos is not None

            if slope_neg == 0.0 or slope_pos == 0.0:
                raise ValueError(f"{tag}: zero slope (reference pulse equals zero_us)")
            if (slope_neg > 0.0) != (slope_pos > 0.0):
                raise ValueError(
                    f"{tag}: non-monotonic calibration points! "
                    f"neg={neg_pt}, zero_us={zero_us}, pos={pos_pt}"
                )

            leg_row.append(
                JointCal(
                    channel=ch,
                    servo_type=servo_type,
                    min_us=min_us,
                    max_us=max_us,
                    zero_us=zero_us,
                    stand_deg=stand_deg,
                    slope_neg=slope_neg,
                    slope_pos=slope_pos,
                )
            )
        joints.append(leg_row)

    return CalData(
        pwm_freq=pwm_freq,
        hard_min=hard_min,
        hard_max=hard_max,
        gait_def_ms=gait_def_ms,
        gait_min_ms=gait_min_ms,
        gait_max_ms=gait_max_ms,
        gait_step_ms=gait_step_ms,
        robot=robot,
        joints=joints,
    )


def renderHeader(cal: CalData) -> str:
    lines: List[str] = [
        "#pragma once",
        "",
        "// AUTO-GENERATED from config/servo_calibration.yaml — DO NOT EDIT DIRECTLY.",
        "// Edit config/servo_calibration.yaml and rebuild to update this header.",
        "",
        "#include <stdint.h>",
        "",
        '#include "config/HardwareCfg.hpp"',
        "",
        "struct JointCalCfg {",
        "    uint8_t channel;",
        "    uint16_t min_us;",
        "    uint16_t max_us;",
        "    uint16_t zero_us;    // pulse (us) at 0 deg (stretched flat)",
        "    float stand_deg;     // nominal standing pose angle (deg)",
        "    float slope_neg;     // signed us/deg for angle < 0",
        "    float slope_pos;     // signed us/deg for angle >= 0",
        "};",
        "",
        "namespace ServoCalibration {",
        "",
        f"constexpr uint8_t kPwmFreq = {cal.pwm_freq};",
        f"constexpr uint16_t kHardMin = {cal.hard_min};",
        f"constexpr uint16_t kHardMax = {cal.hard_max};",
        "",
        f"constexpr uint16_t kGaitDefMs = {cal.gait_def_ms};",
        f"constexpr uint16_t kGaitMinMs = {cal.gait_min_ms};",
        f"constexpr uint16_t kGaitMaxMs = {cal.gait_max_ms};",
        f"constexpr uint16_t kGaitStepMs = {cal.gait_step_ms};",
        "",
        f"constexpr float kL1M = {cal.robot.l1_mm / 1000.0:.4f}f;",
        f"constexpr float kL2M = {cal.robot.l2_mm / 1000.0:.4f}f;",
        f"constexpr float kL3M = {cal.robot.l3_mm / 1000.0:.4f}f;",
        f"constexpr float kBodyHxM = {cal.robot.body_hx_mm / 1000.0:.4f}f;",
        f"constexpr float kBodyHyM = {cal.robot.body_hy_mm / 1000.0:.4f}f;",
        f"constexpr float kStanceRM = {cal.robot.stance_r_mm / 1000.0:.4f}f;",
        f"constexpr float kStanceZM = {cal.robot.stance_z_mm / 1000.0:.4f}f;",
        f"constexpr float kStepHM = {cal.robot.step_h_mm / 1000.0:.4f}f;",
        f"constexpr float kCrawlSwayM = {cal.robot.crawl_sway_mm / 1000.0:.4f}f;",
        "",
        "// Leg order: 0=FL (CH0..2), 1=RL (CH4..6), 2=FR (CH8..10), 3=RR (CH12..14).",
        "constexpr JointCalCfg kJointCal[HardwareCfg::kLegCount][HardwareCfg::kJointCount] = {",
    ]

    for leg_idx, leg_key in enumerate(LEG_KEYS):
        lines.append(f"    {{  // {leg_key}")
        for j_idx, j_cal in enumerate(cal.joints[leg_idx]):
            comma = "," if j_idx < len(JOINT_KEYS) - 1 else ""
            lines.append(
                f"        {{{j_cal.channel:2d}, {j_cal.min_us:4d}, {j_cal.max_us:4d}, "
                f"{j_cal.zero_us:4d}, {j_cal.stand_deg:6.1f}f, "
                f"{j_cal.slope_neg:+7.3f}f, {j_cal.slope_pos:+7.3f}f}}{comma}"
                f"  // {JOINT_KEYS[j_idx]} ({j_cal.servo_type})"
            )
        leg_comma = "," if leg_idx < len(LEG_KEYS) - 1 else ""
        lines.append(f"    }}{leg_comma}")

    lines.extend(
        [
            "};",
            "",
            "}  // namespace ServoCalibration",
            "",
        ]
    )
    return "\n".join(lines)


def generate(repo_root: Path) -> Path:
    yaml_path = repo_root / "config" / "servo_calibration.yaml"
    out_path = repo_root / "firmware" / "include" / "config" / "ServoCalibration.hpp"

    cal = loadCalibration(yaml_path)
    content = renderHeader(cal)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    if out_path.exists() and out_path.read_text(encoding="utf-8") == content:
        return out_path

    out_path.write_text(content, encoding="utf-8")
    print(f"[gen_servo_calibration] Updated {out_path}")
    return out_path


# PlatformIO pre-build hook entrypoint (executed via SCons Import("env"))
try:
    Import("env")  # type: ignore  # noqa: F821
    pio_dir = Path(env["PROJECT_DIR"])  # type: ignore  # noqa: F821
    generate(pio_dir.parent)
except NameError:
    if __name__ == "__main__":
        script_root = Path(__file__).resolve().parents[2]
        generate(script_root)
