"""Read the shared forward-pause values and apply the Gazebo calibration."""

import json
import math
import stat
import tempfile

import yaml


STAGES = ("climb", "roof_cruise", "descend")
MODES = ("off", "hover_only", "stage_avoidance")
MODE_KEY = "forward_pause_modes"
DETOUR_RAY_BUDGET_KEY = "detour_ray_traverse_budget"
VISUALIZATION_KEY = "forward_pause_visualization"
VISUALIZATION_FIELDS = ("live_points", "remembered_points", "route_corridor", "inflated_body")
FIELDS = (
    ("forward_pause_forward_margin_m", "前向余量（m）", 0.0),
    ("forward_pause_side_margin_m", "侧向余量（m）", 0.33),
    ("forward_pause_observation_distance_m", "观察距离（m）", 0.0),
    ("forward_pause_memory_confirm_scans", "记忆确认帧数", 3),
)


def validate_settings(values):
    modes = values.get(MODE_KEY, dict.fromkeys(STAGES, "off"))
    if (not isinstance(modes, dict) or modes.keys() != set(STAGES)
            or any(mode not in MODES for mode in modes.values()) or modes["descend"] == "stage_avoidance"):
        raise ValueError("避障阶段配置无效，下降仅支持关避障和只悬停")
    settings = {MODE_KEY: {stage: modes[stage] for stage in STAGES}}
    for key, label, default in FIELDS:
        raw = values.get(key, default)
        try:
            value = float(raw)
        except (TypeError, ValueError, OverflowError):
            raise ValueError(f"{label}应为数值") from None
        if isinstance(raw, bool) or not math.isfinite(value) or value < 0:
            raise ValueError(f"{label}应为非负有限数值")
        if key == "forward_pause_side_margin_m" and value > 2:
            raise ValueError(f"{label}应在 0–2 之间")
        if key == "forward_pause_memory_confirm_scans":
            if not value.is_integer() or not 2 <= value <= 2147483647:
                raise ValueError("记忆确认帧数应为至少 2 的整数，并在 ROS 整数范围内")
            value = int(value)
        settings[key] = value
    return settings


def visualization_settings(values):
    configured = values.get(VISUALIZATION_KEY, {})
    if not isinstance(configured, dict):
        raise ValueError("避障可视化配置需要 YAML 映射")
    flags = {key: configured.get(key, True) for key in VISUALIZATION_FIELDS}
    if any(not isinstance(value, bool) for value in flags.values()):
        raise ValueError("避障可视化开关应为 true 或 false")
    return flags


def load_shared_settings(path):
    snapshot = path.read_bytes()
    try:
        document = yaml.safe_load(snapshot)
    except yaml.YAMLError as error:
        raise ValueError(f"无法读取避障 YAML {path} · {error}") from None
    if not isinstance(document, dict):
        raise ValueError(f"避障配置 {path} 需要 YAML 映射")
    settings = validate_settings(document)
    if DETOUR_RAY_BUDGET_KEY in document:
        budget = document[DETOUR_RAY_BUDGET_KEY]
        if type(budget) is not int or not 0 <= budget <= 2147483647:
            raise ValueError("绕行净空射线上限应为 ROS 整数范围内的非负整数")
        settings[DETOUR_RAY_BUDGET_KEY] = budget
    settings[VISUALIZATION_KEY] = visualization_settings(document)
    return settings, snapshot


def simulation_settings(template, settings):
    config = yaml.safe_load(template.read_text(encoding="utf-8"))
    values = validate_settings(settings)
    config.update(values)
    if DETOUR_RAY_BUDGET_KEY in settings:
        config[DETOUR_RAY_BUDGET_KEY] = settings[DETOUR_RAY_BUDGET_KEY]
    config[VISUALIZATION_KEY] = visualization_settings(settings)
    stop = max(config["risk_action_distance_m"],
               config["risk_speed_bound_mps"] * config["risk_latency_s"] + config["risk_braking_distance_m"])
    stop += config["forward_pause_forward_margin_m"]
    if stop > config["risk_horizon_m"]:
        raise ValueError(f"前向余量过大，仿真停车走廊 {stop:g} m 超过 {config['risk_horizon_m']:g} m 上限")
    distance = config["forward_pause_observation_distance_m"]
    max_range = config.get("max_range_m", 20.0)
    if distance and not stop <= distance <= max_range:
        raise ValueError(f"观察距离须为 0 或在停车走廊 {stop:g} m 与雷达量程 {max_range:g} m 之间")
    return config


def save_shared_settings(path, values, snapshot):
    if path.read_bytes() != snapshot:
        raise RuntimeError("避障配置已变化，请重新读取后再保存")
    settings = validate_settings(values)
    text = snapshot.decode("utf-8")
    document = yaml.safe_load(text)
    root = yaml.compose(text, Loader=yaml.SafeLoader)
    edits = []
    missing = {}

    def collect(nodes, original, updated, *, allow_missing=False):
        for key, value in updated.items():
            candidates = [current for name, current in nodes.value if name.value == key]
            if not candidates and allow_missing:
                missing[key] = value
                continue
            if len(candidates) != 1:
                raise ValueError(f"避障配置需要唯一的字段 {key}")
            node = candidates[0]
            if key == MODE_KEY:
                collect(node, original[key], value)
            elif original[key] != value:
                if not isinstance(node, yaml.nodes.ScalarNode) or node.start_mark.line != node.end_mark.line:
                    raise ValueError(f"字段 {key} 需要单行数值或模式")
                edits.append((node.start_mark.index, node.end_mark.index, json.dumps(value)))

    collect(root, document, settings, allow_missing=True)
    if missing:
        if root.flow_style:
            raise ValueError("新增避障字段需要使用分行的 YAML 映射")
        end = root.end_mark.index
        newline = "\r\n" if "\r\n" in text else "\n"
        extra = yaml.safe_dump(missing, sort_keys=False).replace("\n", newline)
        prefix = "" if end == 0 or text[end - 1] == "\n" else newline
        edits.append((end, end, prefix + extra))
    for start, end, replacement in sorted(edits, reverse=True):
        text = text[:start] + replacement + text[end:]
    if yaml.safe_load(text) != {**document, **settings}:
        raise ValueError("无法仅更新指定避障字段，请检查 YAML 引用或重复字段")

    data = text.encode("utf-8")
    if data == snapshot:
        return
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        pending = path.with_name(stream.name.rsplit("/", 1)[-1])
        try:
            stream.write(data)
            stream.flush()
            pending.chmod(stat.S_IMODE(path.stat().st_mode))
            if path.read_bytes() != snapshot:
                raise RuntimeError("避障配置已变化，请重新读取后再保存")
            pending.replace(path)
        finally:
            pending.unlink(missing_ok=True)
