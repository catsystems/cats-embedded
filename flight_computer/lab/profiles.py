# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""Validate flight settings and generate a data-only override for a private build.

No user-supplied strings become C++ source. The hardware build also runs the
firmware's own validator before creating the action map or starting any task.
"""
import hashlib
import json


EVENTS = ("CALIBRATE", "READY", "LIFTOFF", "MAX_V", "APOGEE", "MAIN_DEPLOYMENT",
          "TOUCHDOWN", "CUSTOM_1", "CUSTOM_2")
ROWS = ("ev_calibrate", "ev_ready", "ev_liftoff", "ev_burnout", "ev_apogee",
        "ev_main_deployment", "ev_touchdown", "ev_custom1", "ev_custom2")
BATTERIES = ("LI-ION", "LI-PO", "ALKALINE")
SPEEDS = tuple(f"{100 / divisor:.4g}Hz" for divisor in range(1, 11))
TIMERS = range(1, 5)
# CLI fields -> default, min, max, member of cats_config_t.
SCALARS = {
    "acc_threshold": (35, 30, 80, "control_settings.liftoff_acc_threshold"),
    "main_altitude": (200, 10, 65535, "control_settings.main_altitude"),
    "rec_elements": (0xffffffff, 0, 0xffffffff, "rec_mask"),
    "rec_speed": (0, 0, 9, "rec_speed_idx"),
    "servo1_init_pos": (0, 0, 1000, "initial_servo_position[0]"),
    "servo2_init_pos": (0, 0, 1000, "initial_servo_position[1]"),
    "buzzer_volume": (100, 0, 100, "buzzer_volume"),
}
DEFAULT_ACTIONS = {
    "ev_ready": [7, 1], "ev_liftoff": [7, 2], "ev_touchdown": [7, 0],
    "ev_apogee": [2, 1, 1, 2000, 2, 0], "ev_main_deployment": [3, 1, 1, 2000, 3, 0],
}


def _number(value, key, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f"{key} requires an integer from {low} to {high}")
    return value


def _actions(row, items):
    if not isinstance(items, list) or len(items) > 16 or len(items) % 2:
        raise ValueError(f"{row} requires up to eight action and argument pairs")
    actions = []
    for pos in range(0, len(items), 2):
        action = _number(items[pos], f"{row} action", 0, 7)
        arg = _number(items[pos + 1], f"{row} argument", 0, (0, 32767, 1, 1, 1, 1000, 1000, 2)[action])
        if not action:
            continue
        if len(actions) != pos:
            raise ValueError(f"{row} contains actions after a terminator")
        # Scratch recording is one transaction per launch. Don't allow a
        # timer or late event to start another recording or erase evidence.
        if action == 7 and (pos or DEFAULT_ACTIONS.get(row) != [7, arg]):
            raise ValueError(f"{row} only permits the standard recorder command as its first action")
        actions.extend((action, arg))
    return actions


def normalize(profile: dict) -> dict:
    """Return a fresh canonical configuration. Omitted fields use Vega defaults."""
    if not isinstance(profile, dict):
        raise ValueError("Expected a Vega configuration object")
    cfg = {}
    for key, (default, low, high, _) in SCALARS.items():
        value = profile.get(key, default)
        if key == "rec_speed" and value in SPEEDS:
            value = SPEEDS.index(value)
        cfg[key] = _number(value, key, low, high)
    cfg["battery_type"] = profile.get("battery_type", BATTERIES[0])
    if cfg["battery_type"] not in BATTERIES:
        raise ValueError("Unknown Vega battery type")
    for key in ROWS:
        cfg[key] = _actions(key, profile.get(key, DEFAULT_ACTIONS.get(key, [])))
    edges = {event: [] for event in EVENTS}
    for i in TIMERS:
        prefix = f"timer{i}_"
        for field in ("start", "trigger"):
            key = prefix + field
            cfg[key] = profile.get(key, EVENTS[0])
            if cfg[key] not in EVENTS:
                raise ValueError(f"{key} requires a Vega event name")
        key = prefix + "duration"
        cfg[key] = _number(profile.get(key, 0), key, 0, 1200000)
        if cfg[key]:
            edges[cfg[prefix + "start"]].append(cfg[prefix + "trigger"])
    if not profile.keys() <= cfg.keys():
        raise ValueError("Unsupported Vega setting. Radio and testing controls are unavailable on the bench.")

    def check_chain(event, path):
        if event in path:
            raise ValueError("Timer cycle in Vega configuration")
        for target in edges[event]:
            check_chain(target, path | {event})

    for event in EVENTS:
        check_chain(event, set())
    return cfg


_DEFAULTS = normalize({})


def _id(cfg: dict) -> int:
    if cfg == _DEFAULTS:
        return 0
    raw = json.dumps(cfg, sort_keys=True, separators=(",", ":")).encode()
    return int.from_bytes(hashlib.sha256(raw).digest()[:4], "big") or 1


def profile_id(profile: dict) -> int:
    """Trace correlation only. Store the full normalized profile with the case."""
    return _id(normalize(profile))


def settings(profile: dict) -> list:
    """Settings markers expected from the board, including the legacy default."""
    cfg = normalize(profile)
    values = [cfg[k] for k in ("acc_threshold", "main_altitude", "rec_elements", "rec_speed")]
    marker = _id(cfg)
    if marker:
        values.append(marker)
    return [[i, value] for i, value in enumerate(values, 1)]


def header(profile: dict) -> str:
    """Contents of lab/selected_profile.hpp for a temporary build snapshot."""
    cfg = normalize(profile)
    marker = _id(cfg)
    lines = ["// Generated by Vega Flight Lab. Local to this build.",
             f"inline constexpr uint32_t id = {marker}U;"]
    if not marker:
        return "\n".join(lines + ["inline void apply(cats_config_t&) {}", ""])
    lines.append("inline void apply(cats_config_t& config) {")
    for key, (_, _, _, member) in SCALARS.items():
        lines.append(f"  config.{member} = {cfg[key]}U;")
    lines.append(f"  config.battery_type = static_cast<battery_type_e>({BATTERIES.index(cfg['battery_type'])});")
    for i in TIMERS:
        prefix = f"timer{i}_"
        duration = cfg[prefix + "duration"]
        start = EVENTS.index(cfg[prefix + "start"])
        trigger = EVENTS.index(cfg[prefix + "trigger"])
        lines.append(f"  config.timers[{i-1}] = {{{duration}U, {start}, {trigger}}};")
    lines.append("  for (auto& row : config.action_array) for (auto& value : row) value = 0;")
    for i, row in enumerate(ROWS):
        for j, value in enumerate(cfg[row]):
            lines.append(f"  config.action_array[{i}][{j}] = {value};")
    return "\n".join(lines + ["}", ""])
