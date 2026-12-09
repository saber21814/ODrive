"""Shared finite electrical-angle profiles for the platform and a single rod."""

from copy import deepcopy
import math
import struct

from open_loop_contract import MAX_MOVE_MS, MAX_MOVE_RAD, MAX_MOVE_SPEED


PRESETS = {"Z 升降": 2, "横滚": 3, "俯仰": 4, "X 平移": 0, "Y 平移": 1, "偏航": 5}
STEPS = (25, 50, 80)
DEFAULT_SPEED = 20.0
GROUP_ACCELERATION = 10.0
WIRE_ROD = struct.Struct("<5f")
WIRE_FLOAT = struct.Struct("<f")


def group_timing(targets):
    seconds, peak = 0.0, 0.0
    for distance, speed, acceleration, _, ramp in targets:
        if not distance:
            continue
        distance, speed = abs(distance), abs(speed)
        ramp_distance = speed**2 / (2 * acceleration)
        if distance <= ramp_distance:
            motion = math.sqrt(2 * distance / acceleration)
            rod_peak = acceleration * motion
        else:
            motion = speed / acceleration + (distance - ramp_distance) / speed
            rod_peak = speed
        seconds, peak = max(seconds, motion, ramp), max(peak, rod_peak)
    return seconds, peak


def make_profile(config, settings, preset, direction, amplitude, speed=DEFAULT_SPEED):
    if preset not in PRESETS or direction not in (-1, 1):
        raise ValueError("请选择有效的平台方向与正反向")
    amplitude = parse_setting(amplitude, "最大单杆电角", MAX_MOVE_RAD, "rad")
    speed = parse_setting(speed, "最大单杆速度", MAX_MOVE_SPEED, "rad/s")
    rows = settings["boards"]
    if any(not row["serial"] for row in rows):
        raise ValueError("请补齐六路板卡序列号")
    if any(row.get("extend_sign") not in (-1, 1) for row in rows):
        raise ValueError("请按单杆试验记录填写六路伸出符号")
    try:
        electrical = [(float(row["current_a"]), float(row["ramp_s"])) for row in rows]
    except (KeyError, ValueError, TypeError):
        raise ValueError("请填写六路单杆已验证的电流和建流时间") from None
    if not all(math.isfinite(value) and value > 0 for pair in electrical for value in pair):
        raise ValueError("电流和建流时间须为有限正数")
    reference = settings.get("open_loop_reference_height_mm")
    if reference is None:
        reference = config["calibration"].get("home_height_mm")
    if reference is None:
        if preset != "Z 升降":
            raise ValueError("请先录入装配参考高度，当前可测试对称升降")
        weights = [1.0] * 6
    else:
        from stewart_motion import Platform

        geometry = deepcopy(config)
        geometry["calibration"]["home_height_mm"] = float(reference)
        platform = Platform(geometry)
        if platform.condition(platform.home) >= geometry["limits"]["condition_reject"]:
            raise ValueError("装配参考位姿接近奇异点")
        column = platform.jacobian(platform.home)[:, PRESETS[preset]]
        peak = max(abs(column))
        if not math.isfinite(peak) or peak <= 1e-9:
            raise ValueError("该方向在装配参考位姿无法生成动作")
        weights = [float(value) / peak for value in column]

    targets = []
    for row, weight, (current, ramp) in zip(rows, weights, electrical):
        if abs(weight) <= 1e-9:
            targets.append((0.0,) * 5)
            continue
        signed = direction * row["extend_sign"] * weight
        try:
            target = WIRE_ROD.unpack(WIRE_ROD.pack(
                amplitude * signed, speed * signed, GROUP_ACCELERATION * abs(weight), current, ramp))
            current_ramp, = WIRE_FLOAT.unpack(WIRE_FLOAT.pack(target[3] / target[4]))
        except (OverflowError, ZeroDivisionError, struct.error):
            raise ValueError("六路开环参数超出板端数值范围") from None
        if not all(math.isfinite(value) and value != 0 for value in (*target, current_ramp)):
            raise ValueError("六路开环参数超出板端数值范围")
        targets.append(target)
    seconds, _ = group_timing(targets)
    if seconds + 0.3 > MAX_MOVE_MS / 1000:
        raise ValueError(f"预计运行时间超过板端 {MAX_MOVE_MS / 1000:g} 秒时限，请提高速度或减小电角度")
    duration_ms = min(MAX_MOVE_MS, math.ceil(1000 * (seconds + 1)))
    return targets, duration_ms


def parse_setting(value, label, maximum, unit):
    try:
        number = float(value)
        if 0 < number <= maximum:
            return number
    except (TypeError, ValueError, OverflowError):
        pass
    raise ValueError(f"{label}须大于 0 且不超过 {maximum} {unit}")


def make_single_profile(direction, distance, speed, acceleration, current, ramp):
    try:
        values = (float(value) for value in (distance, speed, acceleration, current, ramp))
        distance, speed, acceleration, current, ramp = struct.unpack("<5f", struct.pack("<5f", *values))
    except (ValueError, TypeError, OverflowError, struct.error):
        raise ValueError("请输入可由板卡接收的有限正数") from None
    if direction not in (-1, 1) or not all(
            math.isfinite(value) and value > 0 for value in (distance, speed, acceleration, current, ramp)):
        raise ValueError("方向或单杆参数无效，参数须为有限正数")
    if distance > 6000 or speed > 450:
        raise ValueError("项目上限为 6000 rad、450 rad/s")
    try:
        current_ramp, = struct.unpack("<f", struct.pack("<f", current / ramp))
    except OverflowError:
        current_ramp = math.inf
    if not math.isfinite(current_ramp) or current_ramp <= 0:
        raise ValueError("电流和建流时间的组合超出板卡数值范围")
    ramp_distance = speed**2 / (2 * acceleration)
    motion = (math.sqrt(2 * distance / acceleration) if distance <= ramp_distance
              else speed / acceleration + (distance - ramp_distance) / speed)
    seconds = max(motion, ramp) + 0.3
    if seconds * 1000 > MAX_MOVE_MS:
        raise ValueError("预计运行时间超过板端 1350 s 时限")
    duration = min(MAX_MOVE_MS, math.ceil((seconds + 0.7) * 1000))
    return (direction * distance, direction * speed, acceleration, current, ramp), duration
