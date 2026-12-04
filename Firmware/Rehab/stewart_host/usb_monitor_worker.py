"""Read one board through native USB Fibre in an isolated worker process."""

import json
import math
from pathlib import Path
import sys
from threading import Timer
import time

from usb_provision import BOARD_V13, _validate_serial


DISCOVERY_TIMEOUT_S = 3.0
SAMPLE_PERIOD_S = 0.05
SLOW_PERIOD_S = 0.25


def _fields(source, *fields):
    """Keep unavailable fields null. A transport exception aborts the sample."""
    result = {}
    for key, attribute, convert in fields:
        try:
            value = getattr(source, attribute)
        except AttributeError:
            value = None
        if value is not None and not (isinstance(value, float) and not math.isfinite(value)):
            try:
                value = convert(value)
            except (TypeError, ValueError, OverflowError):
                value = None
        result[key] = None if isinstance(value, float) and not math.isfinite(value) else value
    return result


class FibreSampler:
    def __init__(self, board, serial):
        if f"{int(board.serial_number):012X}" != serial:
            raise RuntimeError("USB 序列号不匹配")
        self.platform = board.rehab
        if int(self.platform.board_revision) != BOARD_V13:
            raise RuntimeError("USB 板型不是 V1.3")
        self.board = board
        self.axis = board.axis0
        self.motor = self.axis.motor
        self.control = self.motor.current_control

    def _offsets(self):
        return _fields(self.motor, ("dc_calib_pha_a", "DC_calib_phA", float),
                       ("dc_calib_phb_a", "DC_calib_phB", float),
                       ("dc_calib_phc_a", "DC_calib_phC", float))

    def read_static(self):
        config = self.motor.config
        board_config = self.board.config
        return {
            "board_revision": BOARD_V13,
            **_fields(self.platform, ("network_slot", "network_slot", int)),
            **_fields(config, ("resistance_ohm", "phase_resistance", float),
                      ("inductance_h", "phase_inductance", float),
                      ("current_control_bandwidth_rad_s", "current_control_bandwidth", float),
                      ("requested_current_range_a", "requested_current_range", float),
                      ("current_limit_a", "current_lim", float),
                      ("current_limit_margin_a", "current_lim_margin", float)),
            **self._offsets(),
            **_fields(board_config, ("brake_enabled", "enable_brake_resistor", bool),
                      ("brake_resistance_ohm", "brake_resistance", float),
                      ("undervoltage_v", "dc_bus_undervoltage_trip_level", float),
                      ("overvoltage_v", "dc_bus_overvoltage_trip_level", float),
                      ("negative_current_a", "dc_max_negative_current", float)),
        }

    def read_sample(self, *, include_slow):
        sample = {
            **_fields(self.platform, ("uptime_ms", "uptime_ms", int)),
            **_fields(self.motor, ("ia_a", "current_meas_phA", float),
                      ("ib_a", "current_meas_phB", float), ("ic_a", "current_meas_phC", float),
                      ("pwm_enabled", "is_armed", bool), ("motor_error", "error", int)),
            **_fields(self.control, ("id_command_a", "Id_setpoint", float),
                      ("iq_command_a", "Iq_setpoint", float), ("id_a", "Id_measured", float),
                      ("iq_a", "Iq_measured", float)),
            **_fields(self.board, ("voltage_v", "vbus_voltage", float),
                      ("ibus_a", "ibus", float), ("system_error", "error", int)),
            **_fields(self.axis, ("axis_state", "current_state", int), ("axis_error", "error", int)),
        }
        if include_slow:
            sample.update(_fields(self.motor, ("effective_current_limit_a", "effective_current_lim", float),
                                  ("motor_last_error_time_s", "last_error_time", float)))
            sample.update(_fields(self.axis, ("driver_error", "last_drv_fault", int)))
            sample.update(_fields(self.board, ("brake_armed", "brake_resistor_armed", bool),
                                  ("brake_saturated", "brake_resistor_saturated", bool),
                                  ("brake_command_current_a", "brake_resistor_current", float)))
            sample.update(self._offsets())
        return sample

    def samples(self, *, clock=time.perf_counter, sleep=time.sleep):
        slow_due = -math.inf
        while True:
            started = clock()
            include_slow = started >= slow_due
            sample = self.read_sample(include_slow=include_slow)
            ended = clock()
            if include_slow:
                slow_due = started + SLOW_PERIOD_S
            yield {"started_s": started, "ended_s": ended, **sample}
            remaining = started + SAMPLE_PERIOD_S - clock()
            if remaining > 0:
                sleep(remaining)


def _discover(tools, serial):
    _validate_serial(serial)
    if not (tools / "odrive" / "__init__.py").is_file():
        raise RuntimeError("找不到本项目的 USB Fibre 库")
    sys.path.insert(0, str(tools))
    import odrive
    import fibre

    if Path(odrive.__file__).resolve().parent != tools / "odrive":
        raise RuntimeError("加载到了其他版本的 ODrive Fibre 库")
    cancel = fibre.Event()
    timer = Timer(DISCOVERY_TIMEOUT_S, cancel.set)
    timer.daemon = True
    timer.start()
    try:
        board = odrive.find_any(serial_number=serial, cancellation_token=cancel)
    finally:
        timer.cancel()
    if board is None:
        raise RuntimeError("USB Fibre 未读到所选板卡")
    return board


def _emit(record):
    print(json.dumps(record, ensure_ascii=True, allow_nan=False), flush=True)


def main(argv):
    if len(argv) != 2:
        _emit({"type": "error", "message": "参数应为 Fibre 工具目录和板卡序列号"})
        return 2
    tools, serial = argv
    try:
        sampler = FibreSampler(_discover(Path(tools).resolve(), serial), serial)
        _emit({"type": "connected", "serial": serial, "static": sampler.read_static()})
        for sample in sampler.samples():
            _emit({"type": "sample", "serial": serial, "sample": sample})
    except BrokenPipeError:
        return 1
    except Exception as error:
        _emit({"type": "error", "serial": serial, "message": str(error) or type(error).__name__})
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
