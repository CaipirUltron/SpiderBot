#!/usr/bin/env python3
"""Generate firmware/include/config/ServoCalibration.hpp from config/servo_calibration.yaml.

Runs automatically as a PlatformIO pre-build script (extra_scripts = pre:...)
or standalone via `python3 firmware/scripts/gen_servo_calibration.py`.
Zero external Python dependencies required (uses PyYAML if installed, else stdlib parser).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

LEG_KEYS: Tuple[str, ...] = ("leg_1_fl", "leg_2_fr", "leg_3_rl", "leg_4_rr")
JOINT_KEYS: Tuple[str, ...] = ("j1_body", "j2_coxa", "j3_tibia")


@dataclass
class JointCal:
    channel: int
    servo_type: str
    neutral_us: int
    min_us: int
    max_us: int
    dir_sign: int
    notes: str


@dataclass
class CalData:
    pwm_freq: int
    hard_min: int
    hard_max: int
    joints: List[List[JointCal]]


def parseSimpleYaml(yaml_path: Path) -> Dict[str, object]:
    """Minimal indentation-based parser for config/servo_calibration.yaml (no PyYAML needed)."""
    try:
        import yaml  # type: ignore

        with yaml_path.open("r", encoding="utf-8") as fh:
            loaded = yaml.safe_load(fh)
        if not isinstance(loaded, dict):
            raise ValueError(f"Expected YAML mapping at root of {yaml_path}")
        return loaded
    except ImportError:
        pass

    root: Dict[str, object] = {}
    stack: List[Tuple[int, Dict[str, object]]] = [(-1, root)]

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
            child: Dict[str, object] = {}
            parent[key] = child
            stack.append((indent, child))
        else:
            if (val_str.startswith('"') and val_str.endswith('"')) or (
                val_str.startswith("'") and val_str.endswith("'")
            ):
                parent[key] = val_str[1:-1]
            else:
                try:
                    parent[key] = int(val_str)
                except ValueError:
                    parent[key] = val_str

    return root


def loadCalibration(yaml_path: Path) -> CalData:
    if not yaml_path.exists():
        raise FileNotFoundError(f"Calibration YAML not found: {yaml_path}")

    raw = parseSimpleYaml(yaml_path)
    glob = raw.get("global")
    legs_map = raw.get("legs")
    if not isinstance(glob, dict) or not isinstance(legs_map, dict):
        raise ValueError("YAML must contain top-level 'global' and 'legs' mappings")

    pwm_freq = int(glob["pwm_freq_hz"])
    hard_min = int(glob["hard_min_us"])
    hard_max = int(glob["hard_max_us"])
    if not (100 <= hard_min < hard_max <= 3000):
        raise ValueError(f"Invalid global hard limits: [{hard_min}, {hard_max}]")

    seen_ch: set[int] = set()
    joints: List[List[JointCal]] = []

    for leg_key in LEG_KEYS:
        leg_cfg = legs_map.get(leg_key)
        if not isinstance(leg_cfg, dict):
            raise ValueError(f"Missing leg section '{leg_key}' in {yaml_path}")

        leg_row: List[JointCal] = []
        for joint_key in JOINT_KEYS:
            j_cfg = leg_cfg.get(joint_key)
            if not isinstance(j_cfg, dict):
                raise ValueError(f"Missing joint '{leg_key}.{joint_key}' in {yaml_path}")

            ch = int(j_cfg["channel"])
            min_us = int(j_cfg["min_us"])
            max_us = int(j_cfg["max_us"])
            neutral_us = int(j_cfg["neutral_us"])
            dir_sign = int(j_cfg["dir_sign"])
            servo_type = str(j_cfg.get("servo_type", "SG90"))
            notes = str(j_cfg.get("notes", ""))

            if ch < 0 or ch > 15:
                raise ValueError(f"{leg_key}.{joint_key}: channel {ch} out of range 0..15")
            if ch in seen_ch:
                raise ValueError(f"Duplicate PCA9685 channel {ch} at {leg_key}.{joint_key}")
            seen_ch.add(ch)

            if not (hard_min <= min_us <= neutral_us <= max_us <= hard_max):
                raise ValueError(
                    f"{leg_key}.{joint_key}: invalid pulse bounds "
                    f"min={min_us}, neutral={neutral_us}, max={max_us} "
                    f"(global [{hard_min}, {hard_max}])"
                )
            if dir_sign not in (-1, 1):
                raise ValueError(f"{leg_key}.{joint_key}: dir_sign must be -1 or +1 (got {dir_sign})")

            leg_row.append(
                JointCal(
                    channel=ch,
                    servo_type=servo_type,
                    neutral_us=neutral_us,
                    min_us=min_us,
                    max_us=max_us,
                    dir_sign=dir_sign,
                    notes=notes,
                )
            )
        joints.append(leg_row)

    return CalData(pwm_freq=pwm_freq, hard_min=hard_min, hard_max=hard_max, joints=joints)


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
        "    uint16_t neutral_us;",
        "    uint16_t max_us;",
        "    int8_t dir_sign;",
        "};",
        "",
        "namespace ServoCalibration {",
        "",
        f"constexpr uint8_t kPwmFreq = {cal.pwm_freq};",
        f"constexpr uint16_t kHardMin = {cal.hard_min};",
        f"constexpr uint16_t kHardMax = {cal.hard_max};",
        "",
        "constexpr JointCalCfg kJointCal[HardwareCfg::kLegCount][HardwareCfg::kJointCount] = {",
    ]

    for leg_idx, leg_key in enumerate(LEG_KEYS):
        lines.append(f"    {{  // {leg_key}")
        for j_idx, j_cal in enumerate(cal.joints[leg_idx]):
            comma = "," if j_idx < len(JOINT_KEYS) - 1 else ""
            lines.append(
                f"        {{{j_cal.channel:2d}, {j_cal.min_us:4d}, {j_cal.neutral_us:4d}, "
                f"{j_cal.max_us:4d}, {j_cal.dir_sign:+2d}}}{comma}  // {JOINT_KEYS[j_idx]} ({j_cal.servo_type})"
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
