"""Read existing fault state after the drive has stopped."""

from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import subprocess
import sys
from threading import Timer

from rh_transport import ProtocolError


USB_FAULT_TIMEOUT = 5.0
FIBRE_DISCOVERY_TIMEOUT = 3.0


def _number(value):
    value = float(value)
    return value if math.isfinite(value) else None


def _sample_details(source, **values):
    return {
        "source": source,
        "sampled": "after_stop",
        "sampled_at": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
        **values,
    }


def read_tcp_fault(client, deadline):
    """Use the caller's verified, serialized TCP session."""
    from usb_provision import BENCH_STATUS, BENCH_STATUS_COMMAND, BOARD_V13

    (revision, stage, axis_state, pending_state, flags, direction, motor_type, owner,
     bench_phase, run_id, outcome, platform, voltage, undervoltage, overvoltage, current_limit,
     system, axis, motor, encoder, controller, driver) = client.request(
         BENCH_STATUS_COMMAND, BENCH_STATUS, deadline=deadline)
    if (revision, stage) != (BOARD_V13, 6):
        raise ProtocolError("网口故障读回的板型或固件阶段不匹配")
    if axis_state != 1 or pending_state != 0 or flags & 1 or owner or bench_phase:
        raise ProtocolError("网口故障读回时板卡未确认待机")

    return {
        "faults": dict(system=system, axis=axis, motor=motor, encoder=encoder,
                       controller=controller, driver=driver, platform=platform),
        "details": _sample_details(
            "tcp_bench_status", axis_state=axis_state, pending_state=pending_state,
            pwm_enabled=bool(flags & 1), calibrated=bool(flags & 2), gate_ready=bool(flags & 4),
            physical_stop=bool(flags & 8), inhibited=bool(flags & 16), step_dir=bool(flags & 32),
            direction=direction, motor_type=motor_type, bench_id=run_id, bench_outcome=outcome,
            voltage_v=_number(voltage), undervoltage_v=_number(undervoltage),
            overvoltage_v=_number(overvoltage), current_limit_a=_number(current_limit),
        ),
    }


def _read_fibre_board(board, serial):
    from usb_provision import BOARD_V13

    if f"{int(board.serial_number):012X}" != serial:
        raise RuntimeError("USB 故障读回序列号不匹配")
    platform = board.rehab
    if int(platform.board_revision) != BOARD_V13:
        raise RuntimeError("USB 故障读回板型不匹配")
    axis = board.axis0
    motor = axis.motor
    config = board.config
    axis_state, pending_state, pwm = int(axis.current_state), int(axis.requested_state), bool(motor.is_armed)
    if axis_state != 1 or pending_state != 0 or pwm or platform.owner:
        raise RuntimeError("USB 故障读回时板卡未确认待机")

    return {
        "faults": {
            "system": int(board.error), "axis": int(axis.error), "motor": int(motor.error),
            "encoder": int(axis.encoder.error), "controller": int(axis.controller.error),
            "driver": int(axis.last_drv_fault), "platform": int(platform.faults),
        },
        "details": _sample_details(
            "usb_fibre", axis_state=axis_state, pending_state=pending_state, pwm_enabled=pwm,
            calibrated=bool(motor.is_calibrated), gate_ready=bool(platform.gate_ready),
            physical_stop=bool(platform.physical_stop), uptime_ms=int(platform.uptime_ms),
            voltage_v=_number(board.vbus_voltage), ibus_a=_number(board.ibus),
            undervoltage_v=_number(config.dc_bus_undervoltage_trip_level),
            overvoltage_v=_number(config.dc_bus_overvoltage_trip_level),
            negative_current_a=_number(config.dc_max_negative_current),
            brake_resistance_ohm=_number(config.brake_resistance),
            brake_enabled=bool(config.enable_brake_resistor), brake_armed=bool(board.brake_resistor_armed),
            brake_saturated=bool(board.brake_resistor_saturated),
            brake_command_current_a=_number(board.brake_resistor_current),
            current_limit_a=_number(motor.config.current_lim),
        ),
    }


def _native_reads(serials, tools):
    sys.path.insert(0, str(tools))
    import odrive
    import fibre

    if Path(odrive.__file__).resolve().parent != tools / "odrive":
        raise RuntimeError("加载到了其他版本的 ODrive Fibre 库")

    def read(serial):
        cancel = fibre.Event()
        timer = Timer(FIBRE_DISCOVERY_TIMEOUT, cancel.set)
        timer.daemon = True
        timer.start()
        try:
            board = odrive.find_any(serial_number=serial, cancellation_token=cancel)
        finally:
            timer.cancel()
        if board is None:
            raise RuntimeError("USB Fibre 未读到该板")
        return _read_fibre_board(board, serial)

    with ThreadPoolExecutor(max_workers=len(serials)) as executor:
        futures = {executor.submit(read, serial): serial for serial in serials}
        for future in as_completed(futures):
            serial = futures[future]
            try:
                result = future.result()
            except Exception as exc:
                result = {"error": str(exc) or type(exc).__name__}
            print(json.dumps({"serial": serial, "result": result}, ensure_ascii=False, allow_nan=False),
                  flush=True)


def read_usb_faults(serials, repo_path=None):
    """Return per-board results even if another USB read runs out of time."""
    from usb_provision import _tools_path, _validate_serial

    serials = tuple(dict.fromkeys(serials))
    if not serials:
        return {}
    for serial in serials:
        _validate_serial(serial)
    message = "USB 故障子进程未返回该板"
    try:
        tools = _tools_path(repo_path)
        result = subprocess.run(
            [sys.executable, "-B", str(Path(__file__).resolve()), str(tools), *serials],
            capture_output=True, encoding="utf-8", errors="replace", timeout=USB_FAULT_TIMEOUT,
            env={**os.environ, "PYTHONIOENCODING": "utf-8"},
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        output = result.stdout
        if result.returncode and result.stderr.strip():
            message = result.stderr.strip().splitlines()[-1]
    except subprocess.TimeoutExpired as error:
        output = (error.stdout or b"").decode("utf-8", errors="replace")
        message = "USB 故障读回超时"
    except (OSError, RuntimeError, ValueError) as error:
        return {serial: {"error": str(error)} for serial in serials}

    readings = {}
    for line in output.splitlines():
        try:
            record = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(record, dict) and record.get("serial") in serials and isinstance(record.get("result"), dict):
            readings[record["serial"]] = record["result"]
    return {serial: readings.get(serial, {"error": message}) for serial in serials}


if __name__ == "__main__":
    try:
        _native_reads(sys.argv[2:], Path(sys.argv[1]))
    except Exception as error:
        print(str(error) or type(error).__name__, file=sys.stderr)
        raise SystemExit(1) from None
