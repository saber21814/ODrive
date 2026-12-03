"""USB commissioning for V1.3 boards, with independent read-only TCP verification."""

import json
import math
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import threading
import time

from open_loop_link import OpenCommand, STATUS
from platform_link import Board
from rh_transport import CommandRejected, EthernetClient, ProtocolError, board_address
from usb_link import usb_drivers, usb_ports


USB_DISCOVERY_TIMEOUT = 4.0
USB_REBOOT_TIMEOUT = 9.0
USB_READ_TIMEOUT = 8.0
USB_SAVE_TIMEOUT = 19.0
BOARD_V13 = 0x1301
IDLE = 1
UNDEFINED = 0
BENCH_STATUS_COMMAND = 28
BENCH_STATUS = struct.Struct("<5Ii6I4f2IQ3I")
F32 = struct.Struct("<f")
FLOAT_PAIR = struct.Struct("<2f")
BUS_FIELDS = ("dc_bus_undervoltage_trip_level", "dc_bus_overvoltage_trip_level")


def discover_usb_boards():
    try:
        _, comports = usb_drivers()
        ports = usb_ports(comports)
    except (ImportError, OSError) as error:
        raise RuntimeError(f"无法读取 USB 板卡列表 · {error}") from error
    duplicates = [serial for serial, matches in ports.items() if len(matches) != 1]
    if duplicates:
        raise RuntimeError("USB 序列号冲突 · " + "、".join(sorted(duplicates)))
    return tuple(sorted(ports))


def _validate_serial(serial):
    if not isinstance(serial, str) or not re.fullmatch(r"[0-9A-F]{12}", serial):
        raise ValueError("USB 序列号应为 12 位大写十六进制")


def _validate_slot(slot):
    if type(slot) is not int or not 1 <= slot <= 6:
        raise ValueError("网口通道应为 1–6 的整数")


def _f32(value):
    return F32.unpack(F32.pack(value))[0]


def _requested_threshold(value, label):
    if value is None:
        return None
    message = f"{label}阈值须为有限正数"
    if isinstance(value, bool):
        raise ValueError(message)
    try:
        threshold = _f32(float(value))
    except (TypeError, ValueError, OverflowError, struct.error) as error:
        raise ValueError(message) from error
    if not math.isfinite(threshold) or threshold <= 0:
        raise ValueError(message)
    return threshold


def _validate_threshold_pair(low, high):
    if not (math.isfinite(low) and math.isfinite(high) and 0 < low < high):
        raise ValueError("母线阈值须满足 0 < 欠压 < 过压，请检查未勾选项的板内值")


def _requested_negative_current(value):
    if value is None:
        return None
    message = "母线回生电流下限须为有限非正数，单位 A"
    if isinstance(value, bool):
        raise ValueError(message)
    try:
        current = float(value)
        rounded = _f32(current)
    except (TypeError, ValueError, OverflowError, struct.error) as error:
        raise ValueError(message) from error
    if not math.isfinite(rounded) or current > 0 or (rounded == 0 and current != 0):
        raise ValueError(message)
    return rounded


def _requested_parameters(slot, resistance_ohm, inductance_mh, *, undervoltage_v=None, overvoltage_v=None,
                          negative_current_a=None, brake_requested=False):
    if slot is not None:
        _validate_slot(slot)
    low = _requested_threshold(undervoltage_v, "欠压")
    high = _requested_threshold(overvoltage_v, "过压")
    regen = _requested_negative_current(negative_current_a)
    if low is not None and high is not None:
        _validate_threshold_pair(low, high)
    if resistance_ohm is None and inductance_mh is None:
        if slot is None and low is None and high is None and regen is None and not brake_requested:
            raise ValueError("请选择要写入的网口通道、R/L 或母线保护参数")
        return slot, None, None, low, high, regen
    if resistance_ohm is None or inductance_mh is None:
        raise ValueError("R/L 须成对填写")
    if isinstance(resistance_ohm, bool) or isinstance(inductance_mh, bool):
        raise ValueError("R/L 须为有限正数")
    try:
        resistance = _f32(float(resistance_ohm))
        inductance = _f32(float(inductance_mh) / 1000)
    except (TypeError, ValueError, OverflowError, struct.error) as error:
        raise ValueError("R/L 须为有限正数") from error
    if not all(math.isfinite(value) and value > 0 for value in (resistance, inductance)):
        raise ValueError("R/L 须为有限正数")
    return slot, resistance, inductance, low, high, regen


def _requested_brake(resistance_ohm, enabled):
    if resistance_ohm is None and enabled is None:
        return None
    if resistance_ohm is None or type(enabled) is not bool:
        raise ValueError("请同时指定制动电阻阻值和启用状态")
    message = "制动电阻阻值须为有限正数，单位 Ω"
    if isinstance(resistance_ohm, bool):
        raise ValueError(message)
    try:
        resistance = _f32(float(resistance_ohm))
    except (TypeError, ValueError, OverflowError, struct.error) as error:
        raise ValueError(message) from error
    if not math.isfinite(resistance) or resistance <= 0:
        raise ValueError(message)
    return resistance, enabled


def _tools_path(repo_path):
    if repo_path is not None and not isinstance(repo_path, (str, os.PathLike)):
        raise ValueError("boards.json 的 firmware_repo 应为仓库路径")
    roots = (Path(repo_path),) if repo_path else Path(__file__).resolve().parents
    tools = next((root / "tools" for root in roots if (root / "tools/odrive/__init__.py").is_file()), None)
    if tools is None:
        raise RuntimeError("找不到本项目的 USB Fibre 库，请核对 boards.json 的 firmware_repo")
    return tools.resolve()


def _worker(serial, repo_path, parameters, timeout):
    _validate_serial(serial)
    tools = _tools_path(repo_path)
    recovery = ("请重启板卡并重新读取，避免重复写入" if isinstance(parameters, dict) and "adopt_rl" in parameters
                else "请重新连接并读回，避免重复写入")
    try:
        result = subprocess.run(
            [sys.executable, "-B", str(Path(__file__).resolve()), serial, str(tools), json.dumps(parameters)],
            capture_output=True, text=True, encoding="utf-8", errors="replace",
            env={**os.environ, "PYTHONIOENCODING": "utf-8"},
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0), timeout=timeout,
        )
    except subprocess.TimeoutExpired as error:
        status = (f"保存未确认 · USB 读回超时，{recovery}"
                  if parameters is not None else "USB 读回超时")
        raise RuntimeError(status) from error
    if result.returncode:
        details = result.stderr.strip().splitlines()
        raise RuntimeError(details[-1] if details else "USB 操作失败")
    try:
        snapshot = json.loads(result.stdout.strip().splitlines()[-1])
    except (IndexError, json.JSONDecodeError) as error:
        status = (f"保存未确认 · USB 未返回有效读回，{recovery}"
                  if parameters is not None else "USB 未返回有效读回")
        raise RuntimeError(status) from error
    if not isinstance(snapshot, dict) or snapshot.get("serial") != serial:
        detail = "USB 子进程回读序列号不匹配"
        raise RuntimeError(f"保存未确认 · {detail}，{recovery}" if parameters is not None else detail)
    return snapshot


def read_usb_board(serial, repo_path=None):
    return _worker(serial, repo_path, None, USB_READ_TIMEOUT)


def save_usb_board(serial, repo_path=None, *, slot=None, resistance_ohm=None, inductance_mh=None,
                   undervoltage_v=None, overvoltage_v=None, negative_current_a=None,
                   brake_resistance_ohm=None, brake_enabled=None):
    brake = _requested_brake(brake_resistance_ohm, brake_enabled)
    parameters = _requested_parameters(slot, resistance_ohm, inductance_mh,
                                       undervoltage_v=undervoltage_v, overvoltage_v=overvoltage_v,
                                       negative_current_a=negative_current_a, brake_requested=brake is not None)
    operation = parameters if brake is None else {"parameters": parameters, "brake": brake}
    return _worker(serial, repo_path, operation, USB_SAVE_TIMEOUT)


def adopt_board_rl(serial, repo_path=None, *, expected_resistance_ohm, expected_inductance_mh):
    _, resistance, inductance, _, _, _ = _requested_parameters(
        None, expected_resistance_ohm, expected_inductance_mh)
    return _worker(serial, repo_path, {"adopt_rl": (resistance, inductance)}, USB_SAVE_TIMEOUT)


def _read_connected_board(board, serial):
    reported = f"{int(board.serial_number):012X}"
    if reported != serial:
        raise RuntimeError(f"USB 序列号不匹配 · 回读 {reported}")
    rehab = board.rehab
    if rehab.board_revision != BOARD_V13:
        raise RuntimeError(f"板卡版本不支持 V1.3 配置 · 0x{rehab.board_revision:04X}")
    axis = board.axis0
    motor = axis.motor
    low, high = _bus_thresholds(board.config)
    return {
        "serial": reported,
        "slot": int(rehab.network_slot),
        "config_loaded": int(board.user_config_loaded),
        "resistance_ohm": float(motor.config.phase_resistance),
        "inductance_mh": float(motor.config.phase_inductance) * 1000,
        "voltage": float(board.vbus_voltage),
        "undervoltage_v": low,
        "overvoltage_v": high,
        "negative_current_a": float(board.config.dc_max_negative_current),
        "brake_resistance_ohm": float(board.config.brake_resistance),
        "brake_enabled": bool(board.config.enable_brake_resistor),
        "brake_armed": bool(board.brake_resistor_armed),
        "phy_link": bool(rehab.network_link),
        "pwm_enabled": bool(motor.is_armed),
        "calibrated": bool(motor.is_calibrated),
        "pre_calibrated": bool(motor.config.pre_calibrated),
        "direction": int(axis.encoder.config.direction),
        "axis_state": int(axis.current_state),
        "pending_state": int(axis.requested_state),
        "owner": int(rehab.owner),
        "network_state": int(rehab.network_state),
        "network_error": int(rehab.network_last_error),
        "uptime_ms": int(rehab.uptime_ms),
    }


def _require_idle(snapshot):
    if (snapshot["axis_state"] != IDLE or snapshot["pending_state"] != UNDEFINED
            or snapshot["pwm_enabled"] or snapshot["owner"]):
        raise RuntimeError("请先确认板卡待机、PWM 关闭且控制权空闲")


def _bus_thresholds(config):
    return tuple(float(getattr(config, field)) for field in BUS_FIELDS)


def _write_bus_thresholds(config, target, changes):
    current = _bus_thresholds(config)
    # Raise the upper limit first if the new lower limit crosses it.
    order = (1, 0) if target[0] >= current[1] else (0, 1)
    for index in order:
        if changes[index] and F32.pack(current[index]) != F32.pack(target[index]):
            setattr(config, BUS_FIELDS[index], target[index])
    if FLOAT_PAIR.pack(*_bus_thresholds(config)) != FLOAT_PAIR.pack(*target):
        raise RuntimeError("母线阈值写入值与 RAM 回读不一致")


def _brake_fields(snapshot):
    return snapshot["brake_resistance_ohm"], snapshot["brake_enabled"]


def _same_brake(first, second):
    return F32.pack(first[0]) == F32.pack(second[0]) and first[1] == second[1]


def _write_brake(config, target):
    resistance, enabled = target
    old_enabled = bool(config.enable_brake_resistor)
    if old_enabled and not enabled:
        config.enable_brake_resistor = False
        if config.enable_brake_resistor:
            raise RuntimeError("板端未确认关闭制动电阻")
    if F32.pack(config.brake_resistance) != F32.pack(resistance):
        config.brake_resistance = resistance
        if F32.pack(config.brake_resistance) != F32.pack(resistance):
            raise RuntimeError("制动电阻阻值与 RAM 回读不一致")
    if enabled and not old_enabled:
        config.enable_brake_resistor = True


def _restore_ram(board, serial, before, *, rl_changed, bus_changes, regen_changed=False,
                 brake_changed=False, restore_slot=False):
    try:
        _require_idle(_read_connected_board(board, serial))
    except Exception:
        return False

    restored = True
    if restore_slot:
        try:
            restored = bool(board.rehab.set_network_slot(before["slot"]))
        except Exception:
            restored = False
    if any(bus_changes):
        try:
            _write_bus_thresholds(board.config, (before["undervoltage_v"], before["overvoltage_v"]), bus_changes)
        except Exception:
            restored = False
    if regen_changed:
        try:
            original = before["negative_current_a"]
            board.config.dc_max_negative_current = original
            restored = F32.pack(board.config.dc_max_negative_current) == F32.pack(original) and restored
        except Exception:
            restored = False
    if brake_changed:
        try:
            original = _brake_fields(before)
            config = board.config
            _write_brake(config, original)
            restored = (_same_brake((config.brake_resistance, config.enable_brake_resistor), original)
                        and restored)
        except Exception:
            restored = False
    if rl_changed:
        try:
            original_rl = before["resistance_ohm"], before["inductance_mh"] / 1000
            config = board.axis0.motor.config
            config.phase_inductance = original_rl[1]
            config.phase_resistance = original_rl[0]
            restored_rl = FLOAT_PAIR.pack(config.phase_resistance, config.phase_inductance)
            restored = restored_rl == FLOAT_PAIR.pack(*original_rl) and restored
        except Exception:
            restored = False
    return restored


def _validate_current_gains(config, resistance, inductance):
    try:
        bandwidth = float(config.current_control_bandwidth)
        p_gain = _f32(bandwidth * inductance)
        plant_pole = _f32(resistance / inductance)
        i_gain = _f32(plant_pole * p_gain)
    except (OverflowError, struct.error) as error:
        raise RuntimeError("R/L 会导致板端电流环增益溢出") from error
    if not all(math.isfinite(value) for value in (p_gain, plant_pole, i_gain)):
        raise RuntimeError("R/L 会导致板端电流环增益无效")


def _require_board_rl(config, expected):
    actual = (config.phase_resistance, config.phase_inductance)
    if not all(math.isfinite(value) and value > 0 for value in actual):
        raise RuntimeError("板内 R/L 须为有限正数，请先读取并核对原始数据")
    if FLOAT_PAIR.pack(*actual) != FLOAT_PAIR.pack(*expected):
        raise RuntimeError("板内 R/L 与确认值不同，请重新读取")
    return actual


def _restore_adoption(board, serial, before):
    try:
        _require_idle(_read_connected_board(board, serial))
        axis = board.axis0
        axis.motor.config.pre_calibrated = before["pre_calibrated"]
        axis.encoder.config.direction = before["direction"]
        restored = _read_connected_board(board, serial)
        return all(restored[key] == before[key] for key in ("direction", "pre_calibrated", "calibrated"))
    except Exception:
        return False


def _save_connected_board(board, serial, parameters, reconnect, object_lost, *, clock=time.perf_counter,
                          sleep=time.sleep, adopted_rl=None, brake=None):
    before = _read_connected_board(board, serial)
    _require_idle(before)
    slot, resistance, inductance, low, high, regen = parameters
    bus_requested = low is not None or high is not None
    # The active slot comes from boot. Matching live values still need a save.
    if (adopted_rl is None and brake is None and resistance is None and not bus_requested and regen is None
            and slot == before["slot"] and before["config_loaded"]):
        return {**before, "save_performed": False}

    expected_slot = before["slot"] if slot is None else slot
    original_bus = before["undervoltage_v"], before["overvoltage_v"]
    expected_bus = (original_bus[0] if low is None else low, original_bus[1] if high is None else high)
    if bus_requested:
        _validate_threshold_pair(*expected_bus)
    bus_changes = (low is not None and low != original_bus[0], high is not None and high != original_bus[1])
    original_regen = before["negative_current_a"]
    expected_regen = original_regen if regen is None else regen
    regen_changed = regen is not None and F32.pack(regen) != F32.pack(original_regen)
    brake_changed = brake is not None and not _same_brake(_brake_fields(before), brake)
    config = board.axis0.motor.config
    original_rl = (config.phase_resistance, config.phase_inductance)
    rl_changed = resistance is not None and (resistance, inductance) != original_rl
    if resistance is not None:
        _validate_current_gains(config, resistance, inductance)

    target_direction = before["direction"]
    if adopted_rl is not None:
        original_rl = _require_board_rl(config, adopted_rl)
        if not float(config.current_control_bandwidth) > 0:
            raise RuntimeError("板内电流环带宽无效")
        _validate_current_gains(config, *original_rl)
        if target_direction not in (-1, 0, 1):
            raise RuntimeError("板内方向须为 0、+1 或 -1，请核对参数")
        target_direction = target_direction or 1

    adoption_started = False
    slot_staged = False
    try:
        if rl_changed:
            # The setter updates PI gains, so establish a nonzero L first.
            config.phase_inductance = inductance
            config.phase_resistance = resistance
            if (config.phase_resistance, config.phase_inductance) != (resistance, inductance):
                raise RuntimeError("R/L 写入值与 RAM 回读不一致")
        if any(bus_changes):
            _write_bus_thresholds(board.config, expected_bus, bus_changes)
        if regen_changed:
            board.config.dc_max_negative_current = expected_regen
        if brake_changed:
            _write_brake(board.config, brake)
        current = _read_connected_board(board, serial)
        _require_idle(current)
        if bus_requested and FLOAT_PAIR.pack(current["undervoltage_v"], current["overvoltage_v"]) != FLOAT_PAIR.pack(*expected_bus):
            raise RuntimeError("母线阈值在保存前发生变化，请重新读取")
        if regen is not None and F32.pack(current["negative_current_a"]) != F32.pack(expected_regen):
            raise RuntimeError("母线回生电流下限与 RAM 回读不一致")
        if brake is not None and not _same_brake(_brake_fields(current), brake):
            raise RuntimeError("制动电阻配置与 RAM 回读不一致")
        # Replace any pending slot left by a failed save, including when the
        # operator edits other settings. The visible slot is the active boot value.
        if not board.rehab.set_network_slot(expected_slot):
            raise RuntimeError("板端拒绝写入网口通道")
        slot_staged = True
        if adopted_rl is not None:
            _require_board_rl(config, adopted_rl)
            adoption_started = True
            if target_direction != before["direction"]:
                board.axis0.encoder.config.direction = target_direction
            if int(board.axis0.encoder.config.direction) != target_direction:
                raise RuntimeError("方向写入值与 RAM 回读不一致")
            if not before["pre_calibrated"] or not before["calibrated"]:
                config.pre_calibrated = True
            current = _read_connected_board(board, serial)
            _require_idle(current)
            _require_board_rl(config, adopted_rl)
            if not current["pre_calibrated"] or not current["calibrated"] or current["direction"] != target_direction:
                raise RuntimeError("方向或校准标志与 RAM 回读不一致")
    except Exception as error:
        restored_adoption = not adoption_started or _restore_adoption(board, serial, before)
        if rl_changed or any(bus_changes) or regen_changed or brake_changed or slot_staged:
            if not _restore_ram(board, serial, before, rl_changed=rl_changed, bus_changes=bus_changes,
                                regen_changed=regen_changed, brake_changed=brake_changed, restore_slot=slot_staged):
                restored_adoption = False
        if not restored_adoption:
            raise RuntimeError(f"保存未执行 · {error} · RAM 恢复未确认，请重启并重新读取") from error
        raise RuntimeError(f"保存未执行 · {error}") from error

    sent_at = clock()
    try:
        save_result = board.save_configuration()
    except object_lost:
        # Save calls NVIC_SystemReset and can disconnect before returning.
        pass
    except Exception as error:
        retry_note = ("请重启并重新读取，避免重复写入" if adopted_rl is not None
                      else "请重连读回，避免重复写入")
        raise RuntimeError(f"保存未确认 · {error} · {retry_note}") from error
    else:
        if save_result is False:
            restored = _restore_ram(board, serial, before, rl_changed=rl_changed,
                                    bus_changes=bus_changes, regen_changed=regen_changed,
                                    brake_changed=brake_changed, restore_slot=True)
            if adoption_started:
                restored = _restore_adoption(board, serial, before) and restored
            if restored:
                raise RuntimeError("板端拒绝保存 · RAM 临时改动已撤回")
            raise RuntimeError("板端拒绝保存 · RAM 恢复未确认，请重启并读回")

    expected_rl = original_rl if resistance is None else (resistance, inductance)
    deadline = sent_at + USB_REBOOT_TIMEOUT
    while clock() < deadline:
        try:
            other = reconnect(min(0.7, max(0.0, deadline - clock())))
            if other is not None and other is not board:
                after = _read_connected_board(other, serial)
                elapsed_ms = int((clock() - sent_at) * 1000)
                # A changed active slot proves the configuration was loaded at
                # boot. With an unchanged slot, require a fresh Fibre object and an
                # uptime discontinuity to reject USB-only re-enumeration.
                slot_activated = expected_slot != before["slot"] and after["slot"] == expected_slot
                continued_ms = (after["uptime_ms"] - current["uptime_ms"]) & 0xFFFFFFFF
                restarted = after["uptime_ms"] <= elapsed_ms + 150 and abs(continued_ms - elapsed_ms) > 150
                if slot_activated or restarted:
                    after_rl = (other.axis0.motor.config.phase_resistance, other.axis0.motor.config.phase_inductance)
                    after_bus = after["undervoltage_v"], after["overvoltage_v"]
                    _require_idle(after)
                    if (not after["config_loaded"] or after["slot"] != expected_slot
                            or FLOAT_PAIR.pack(*after_rl) != FLOAT_PAIR.pack(*expected_rl)):
                        raise RuntimeError("保存未确认 · 重启后的通道、NVM 状态或 R/L 与预期不一致")
                    if FLOAT_PAIR.pack(*after_bus) != FLOAT_PAIR.pack(*expected_bus):
                        raise RuntimeError("保存未确认 · 重启后的欠压或过压阈值与预期不一致")
                    if F32.pack(after["negative_current_a"]) != F32.pack(expected_regen):
                        raise RuntimeError("保存未确认 · 重启后的母线回生电流下限与预期不一致")
                    if brake is not None and not _same_brake(_brake_fields(after), brake):
                        raise RuntimeError("保存未确认 · 重启后的制动电阻配置与预期不一致")
                    if adopted_rl is not None and (after["direction"] != target_direction
                                                     or not after["pre_calibrated"] or not after["calibrated"]):
                        raise RuntimeError("保存未确认 · 重启后的方向或校准标志与预期不一致")
                    return {**after, "save_performed": True}
        except object_lost:
            pass
        except RuntimeError as error:
            if str(error).startswith("保存未确认"):
                raise
            raise RuntimeError(f"保存未确认 · {error}") from error
        sleep(min(0.12, max(0.0, deadline - clock())))
    retry_note = ("请重启并重新读取，避免重复写入" if adopted_rl is not None
                  else "请重连读回，避免重复写入")
    raise RuntimeError(f"保存未确认 · 未读回同一块板的新启动配置，{retry_note}")


def _native_operation(serial, tools, parameters):
    sys.path.insert(0, str(tools))
    import odrive
    import fibre

    if Path(odrive.__file__).resolve().parent != tools / "odrive":
        raise RuntimeError("加载到了其他版本的 ODrive Fibre 库")

    def discover(timeout):
        cancel = fibre.Event()
        timer = threading.Timer(timeout, cancel.set)
        timer.daemon = True
        timer.start()
        try:
            return odrive.find_any(serial_number=serial, cancellation_token=cancel)
        finally:
            timer.cancel()

    board = discover(USB_DISCOVERY_TIMEOUT)
    if board is None:
        raise RuntimeError(f"原生 USB Fibre 未连接到 {serial}")
    if parameters is None:
        return _read_connected_board(board, serial)
    if isinstance(parameters, dict) and "adopt_rl" in parameters:
        return _save_connected_board(board, serial, (None,) * 6, discover, fibre.ObjectLostError,
                                     adopted_rl=parameters["adopt_rl"])
    if isinstance(parameters, dict):
        return _save_connected_board(board, serial, parameters["parameters"], discover, fibre.ObjectLostError,
                                     brake=parameters["brake"])
    return _save_connected_board(board, serial, parameters, discover, fibre.ObjectLostError)


def verify_tcp_board(serial, slot, *, address_for=board_address):
    _validate_serial(serial)
    _validate_slot(slot)
    host, port = address_for(slot)
    client = EthernetClient(Board(slot, serial), (host, port), timeout=0.35)
    try:
        client.connect()
        for _ in range(10):
            body = client.request(BENCH_STATUS_COMMAND, BENCH_STATUS)
            revision, stage = body[:2]
            if revision != BOARD_V13 or stage != 6:
                raise ProtocolError("网口返回的板型或固件配置不匹配")
            if body[2] != IDLE or body[4] & 1:
                raise ProtocolError("TCP 状态未确认待机且 PWM 关闭")
        try:
            open_status = client.request(OpenCommand.STATUS, STATUS)
        except CommandRejected as error:
            if error.result not in (4, 6):
                raise
            open_loop_supported = False
        else:
            if open_status[0] != 1:
                raise ProtocolError("网口开环状态版本不匹配")
            open_loop_supported = True
        return {
            "serial": serial, "slot": slot, "host": host, "port": port, "samples": 10,
            "axis_state": body[2], "pwm_enabled": bool(body[4] & 1), "voltage": body[12],
            "fault": " / ".join(f"0x{value:X}" for value in (body[11], *body[16:]) if value),
            "open_loop_supported": open_loop_supported,
        }
    except OSError as error:
        raise RuntimeError(f"TCP 未应答 · {host}:{port} · {error}") from error
    except (ProtocolError, CommandRejected) as error:
        raise RuntimeError(f"TCP 状态核对失败 · {host}:{port} · {error}") from error
    finally:
        client.close()


if __name__ == "__main__":
    try:
        print(json.dumps(_native_operation(sys.argv[1], Path(sys.argv[2]), json.loads(sys.argv[3]))))
    except Exception as error:
        print(str(error) or type(error).__name__, file=sys.stderr)
        raise SystemExit(1) from None
