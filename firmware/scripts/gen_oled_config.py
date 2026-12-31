#!/usr/bin/env python3
"""Generate firmware/include/config/OledFaceConfig.hpp from config/oled_face.yaml.

Runs automatically as a PlatformIO pre-build hook for [env:uno_oled_test] or
standalone via python3. Zero external Python dependencies required.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Tuple

STARTUP_MODES: Tuple[str, ...] = ("eyes_auto", "slide_demo", "hold_mood", "rig_studio")

# Order must match enum class EyeMood (excluding Auto = 0; presets start at Neutral = 1).
MOOD_KEYS: Tuple[str, ...] = (
    "neutral",
    "happy",
    "surprised",
    "suspicious",
    "angry",
    "sad",
    "confused",
    "excited",
    "crazy",
    "focused",
    "sleepy",
)


@dataclass
class EyeGeomCfg:
    x_offset: int
    y: int
    w: int
    h: int
    r: int


@dataclass
class MoodPreset:
    key: str
    height_l: int
    height_r: int
    pupil_scale_l: int
    pupil_scale_r: int
    top_close_l: int
    top_close_r: int
    top_tilt_l: int
    top_tilt_r: int
    bot_close_l: int
    bot_close_r: int
    bot_tilt_l: int
    bot_tilt_r: int
    eye_dy_l: int
    eye_dy_r: int
    gaze_x: int
    gaze_y: int
    sparkle: int
    bounce: bool
    orbit: bool


@dataclass
class OledCfgData:
    startup_mode: str
    default_mood: str
    show_pupils: bool
    slide_period_ms: int
    frame_ms: int
    inner: EyeGeomCfg
    outer: EyeGeomCfg
    gaze_travel_x: int
    gaze_travel_y: int
    gaze_persp_pct: int
    ease_divisor: int
    moods: List[MoodPreset]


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


def parseScalar(val_str: str) -> Any:
    text = val_str.strip()
    if text in ("null", "Null", "NULL", "~", ""):
        return None
    if text in ("true", "True", "TRUE"):
        return True
    if text in ("false", "False", "FALSE"):
        return False
    if (text.startswith('"') and text.endswith('"')) or (
        text.startswith("'") and text.endswith("'")
    ):
        return text[1:-1]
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


def parseSimpleYaml(yaml_path: Path) -> Dict[str, Any]:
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


def checkRange(val: int, min_v: int, max_v: int, label: str) -> int:
    if not (min_v <= val <= max_v):
        raise ValueError(f"{label}={val} out of range [{min_v}, {max_v}]")
    return val


def readPair(
    cfg: Dict[str, Any], base_key: str, default: int, min_v: int, max_v: int, tag: str
) -> Tuple[int, int]:
    shared = int(cfg.get(base_key, default))
    left = int(cfg.get(f"{base_key}_l", shared))
    right = int(cfg.get(f"{base_key}_r", shared))
    return (
        checkRange(left, min_v, max_v, f"{tag}.{base_key}_l"),
        checkRange(right, min_v, max_v, f"{tag}.{base_key}_r"),
    )


def parseGeom(raw: Any, label: str) -> EyeGeomCfg:
    if not isinstance(raw, dict):
        raise ValueError(f"Missing geometry.{label} mapping")
    return EyeGeomCfg(
        x_offset=checkRange(int(raw["x_offset"]), 6, 56, f"geometry.{label}.x_offset"),
        y=checkRange(int(raw["y"]), 8, 56, f"geometry.{label}.y"),
        w=checkRange(int(raw["w"]), 8, 40, f"geometry.{label}.w"),
        h=checkRange(int(raw["h"]), 8, 48, f"geometry.{label}.h"),
        r=checkRange(int(raw["r"]), 0, 16, f"geometry.{label}.r"),
    )


def loadConfig(yaml_path: Path) -> OledCfgData:
    if not yaml_path.exists():
        raise FileNotFoundError(f"OLED face config YAML not found: {yaml_path}")

    raw = parseSimpleYaml(yaml_path)
    startup = raw.get("startup")
    geom = raw.get("geometry")
    anim = raw.get("animation")
    moods_raw = raw.get("moods")
    if (
        not isinstance(startup, dict)
        or not isinstance(geom, dict)
        or not isinstance(anim, dict)
        or not isinstance(moods_raw, dict)
    ):
        raise ValueError("YAML must contain 'startup', 'geometry', 'animation', and 'moods'")

    startup_mode = str(startup.get("mode", "eyes_auto"))
    if startup_mode not in STARTUP_MODES:
        raise ValueError(f"startup.mode={startup_mode!r} must be one of {STARTUP_MODES}")

    default_mood = str(startup.get("default_mood", "neutral"))
    if default_mood not in MOOD_KEYS:
        raise ValueError(f"startup.default_mood={default_mood!r} must be one of {MOOD_KEYS}")

    show_pupils = bool(startup.get("show_pupils", False))
    slide_period_ms = checkRange(int(startup.get("slide_period_ms", 4000)), 500, 60000, "slide_period_ms")
    frame_ms = checkRange(int(startup.get("frame_ms", 40)), 16, 200, "frame_ms")

    inner = parseGeom(geom.get("inner"), "inner")
    outer = parseGeom(geom.get("outer"), "outer")
    gaze_travel_x = checkRange(int(geom.get("gaze_travel_x_px", 14)), 0, 24, "gaze_travel_x_px")
    gaze_travel_y = checkRange(int(geom.get("gaze_travel_y_px", 10)), 0, 20, "gaze_travel_y_px")
    gaze_persp_pct = checkRange(int(geom.get("gaze_persp_pct", 12)), 0, 30, "gaze_persp_pct")
    ease_divisor = checkRange(int(anim.get("ease_divisor", 4)), 1, 10, "ease_divisor")

    moods: List[MoodPreset] = []
    for key in MOOD_KEYS:
        entry = moods_raw.get(key)
        if not isinstance(entry, dict):
            raise ValueError(f"Missing moods.{key} entry in {yaml_path}")
        tag = f"moods.{key}"
        h_l, h_r = readPair(entry, "height", 100, 15, 145, tag)
        ps_l, ps_r = readPair(entry, "pupil_scale", 30, 15, 65, tag)
        tc_l, tc_r = readPair(entry, "top_close", 0, 0, 100, tag)
        tt_l, tt_r = readPair(entry, "top_tilt", 0, -100, 100, tag)
        bc_l, bc_r = readPair(entry, "bot_close", 0, 0, 100, tag)
        bt_l, bt_r = readPair(entry, "bot_tilt", 0, -100, 100, tag)
        dy_l, dy_r = readPair(entry, "eye_dy", 0, -100, 100, tag)
        gx = checkRange(int(entry.get("gaze_x", 0)), -100, 100, f"{tag}.gaze_x")
        gy = checkRange(int(entry.get("gaze_y", 0)), -100, 100, f"{tag}.gaze_y")
        spk = checkRange(int(entry.get("sparkle", 0)), 0, 100, f"{tag}.sparkle")
        moods.append(
            MoodPreset(
                key=key,
                height_l=h_l,
                height_r=h_r,
                pupil_scale_l=ps_l,
                pupil_scale_r=ps_r,
                top_close_l=tc_l,
                top_close_r=tc_r,
                top_tilt_l=tt_l,
                top_tilt_r=tt_r,
                bot_close_l=bc_l,
                bot_close_r=bc_r,
                bot_tilt_l=bt_l,
                bot_tilt_r=bt_r,
                eye_dy_l=dy_l,
                eye_dy_r=dy_r,
                gaze_x=gx,
                gaze_y=gy,
                sparkle=spk,
                bounce=bool(entry.get("bounce", False)),
                orbit=bool(entry.get("orbit", False)),
            )
        )

    return OledCfgData(
        startup_mode=startup_mode,
        default_mood=default_mood,
        show_pupils=show_pupils,
        slide_period_ms=slide_period_ms,
        frame_ms=frame_ms,
        inner=inner,
        outer=outer,
        gaze_travel_x=gaze_travel_x,
        gaze_travel_y=gaze_travel_y,
        gaze_persp_pct=gaze_persp_pct,
        ease_divisor=ease_divisor,
        moods=moods,
    )


def renderHeader(cfg: OledCfgData) -> str:
    mode_idx = STARTUP_MODES.index(cfg.startup_mode)
    mood_idx = MOOD_KEYS.index(cfg.default_mood) + 1  # +1 because EyeMood::Auto == 0
    show_str = "true" if cfg.show_pupils else "false"

    lines: List[str] = [
        "#pragma once",
        "",
        "// AUTO-GENERATED from config/oled_face.yaml — DO NOT EDIT DIRECTLY.",
        "// Edit config/oled_face.yaml and rebuild to update this header.",
        "",
        "#include <stdint.h>",
        "",
        "#if defined(__AVR__)",
        "#include <avr/pgmspace.h>",
        "#define OLED_PROGMEM PROGMEM",
        "#else",
        "#define OLED_PROGMEM",
        "#endif",
        "",
        "enum class StartupMode : uint8_t {",
        "    EyesAuto = 0,",
        "    SlideDemo = 1,",
        "    HoldMood = 2,",
        "    RigStudio = 3,",
        "};",
        "",
        "struct EyeRectCfg {",
        "    int16_t x;",
        "    int16_t y;",
        "    uint8_t w;",
        "    uint8_t h;",
        "    uint8_t r;",
        "    bool is_left;",
        "};",
        "",
        "struct MoodPresetCfg {",
        "    uint8_t height_l;",
        "    uint8_t height_r;",
        "    uint8_t pupil_scale_l;",
        "    uint8_t pupil_scale_r;",
        "    uint8_t top_close_l;",
        "    uint8_t top_close_r;",
        "    int8_t top_tilt_l;",
        "    int8_t top_tilt_r;",
        "    uint8_t bot_close_l;",
        "    uint8_t bot_close_r;",
        "    int8_t bot_tilt_l;",
        "    int8_t bot_tilt_r;",
        "    int8_t eye_dy_l;",
        "    int8_t eye_dy_r;",
        "    int8_t gaze_x;",
        "    int8_t gaze_y;",
        "    uint8_t sparkle;",
        "    bool bounce;",
        "    bool orbit;",
        "};",
        "",
        "namespace OledFaceConfig {",
        "",
        f"constexpr StartupMode kStartupMode = static_cast<StartupMode>({mode_idx});",
        f"constexpr uint8_t kDefaultMoodIdx = {mood_idx};",
        f"constexpr bool kShowPupils = {show_str};",
        f"constexpr uint32_t kSlideMs = {cfg.slide_period_ms}UL;",
        f"constexpr uint32_t kFrameMs = {cfg.frame_ms}UL;",
        "",
        f"constexpr int8_t kGazeTravelX = {cfg.gaze_travel_x};",
        f"constexpr int8_t kGazeTravelY = {cfg.gaze_travel_y};",
        f"constexpr int8_t kGazePerspPct = {cfg.gaze_persp_pct};",
        f"constexpr int8_t kEaseDivisor = {cfg.ease_divisor};",
        "",
        "// Left-to-right: 0 = Outer-L, 1 = Inner-L, 2 = Inner-R, 3 = Outer-R.",
        "const EyeRectCfg kEyeRects[4] OLED_PROGMEM = {",
        f"    {{{64 - cfg.outer.x_offset}, {cfg.outer.y}, {cfg.outer.w}, {cfg.outer.h}, {cfg.outer.r}, true}},",
        f"    {{{64 - cfg.inner.x_offset}, {cfg.inner.y}, {cfg.inner.w}, {cfg.inner.h}, {cfg.inner.r}, true}},",
        f"    {{{64 + cfg.inner.x_offset}, {cfg.inner.y}, {cfg.inner.w}, {cfg.inner.h}, {cfg.inner.r}, false}},",
        f"    {{{64 + cfg.outer.x_offset}, {cfg.outer.y}, {cfg.outer.w}, {cfg.outer.h}, {cfg.outer.r}, false}},",
        "};",
        "",
        f"constexpr uint8_t kPresetCount = {len(cfg.moods)};",
        "const MoodPresetCfg kMoodPresets[kPresetCount] OLED_PROGMEM = {",
    ]

    for idx, m in enumerate(cfg.moods):
        comma = "," if idx < len(cfg.moods) - 1 else ""
        b_str = "true" if m.bounce else "false"
        o_str = "true" if m.orbit else "false"
        lines.append(
            f"    {{{m.height_l:3d}, {m.height_r:3d}, {m.pupil_scale_l:2d}, {m.pupil_scale_r:2d}, "
            f"{m.top_close_l:3d}, {m.top_close_r:3d}, {m.top_tilt_l:4d}, {m.top_tilt_r:4d}, "
            f"{m.bot_close_l:3d}, {m.bot_close_r:3d}, {m.bot_tilt_l:4d}, {m.bot_tilt_r:4d}, "
            f"{m.eye_dy_l:4d}, {m.eye_dy_r:4d}, {m.gaze_x:4d}, {m.gaze_y:4d}, "
            f"{m.sparkle:3d}, {b_str}, {o_str}}}{comma}  // {m.key}"
        )

    lines.extend(
        [
            "};",
            "",
            "inline EyeRectCfg loadEyeRect(uint8_t idx) {",
            "    EyeRectCfg out;",
            "#if defined(__AVR__)",
            "    memcpy_P(&out, &kEyeRects[idx], sizeof(EyeRectCfg));",
            "#else",
            "    out = kEyeRects[idx];",
            "#endif",
            "    return out;",
            "}",
            "",
            "inline MoodPresetCfg loadMoodPreset(uint8_t idx) {",
            "    MoodPresetCfg out;",
            "#if defined(__AVR__)",
            "    memcpy_P(&out, &kMoodPresets[idx], sizeof(MoodPresetCfg));",
            "#else",
            "    out = kMoodPresets[idx];",
            "#endif",
            "    return out;",
            "}",
            "",
            "}  // namespace OledFaceConfig",
            "",
        ]
    )
    return "\n".join(lines)


def generate(repo_root: Path) -> Path:
    yaml_path = repo_root / "config" / "oled_face.yaml"
    out_path = repo_root / "firmware" / "include" / "config" / "OledFaceConfig.hpp"

    cfg = loadConfig(yaml_path)
    content = renderHeader(cfg)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    if out_path.exists() and out_path.read_text(encoding="utf-8") == content:
        return out_path

    out_path.write_text(content, encoding="utf-8")
    print(f"[gen_oled_config] Updated {out_path}")
    return out_path


try:
    Import("env")  # type: ignore  # noqa: F821
    pio_dir = Path(env["PROJECT_DIR"])  # type: ignore  # noqa: F821
    generate(pio_dir.parent)
except NameError:
    if __name__ == "__main__":
        script_root = Path(__file__).resolve().parents[2]
        generate(script_root)
