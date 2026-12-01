"""Clear one board through the existing native USB Fibre interface."""

import math
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time


CLEAR_COMMAND_TIMEOUT = 8


def clear_connected_board(board, serial, *, settle=time.sleep):
    if f"{int(board.serial_number):012X}" != serial:
        raise RuntimeError("USB 序列号不匹配")
    axis, rehab = board.axis0, board.rehab
    voltage = float(board.vbus_voltage)
    low = float(board.config.dc_bus_undervoltage_trip_level)
    high = float(board.config.dc_bus_overvoltage_trip_level)
    if not (math.isfinite(high) and 0 < low < voltage < high):
        raise RuntimeError(f"母线 {voltage:.2f} V，须恢复至板端设定窗口 {low:g}–{high:g} V")
    if (axis.current_state != 1 or axis.requested_state != 0 or axis.motor.is_armed
            or rehab.owner or rehab.physical_stop or not rehab.gate_ready):
        raise RuntimeError("请先确认板卡待机、PWM 关闭、驱动就绪且急停已释放")

    def read_faults():
        return tuple(int(value) for value in (
            board.error, axis.error, axis.motor.error, axis.encoder.error, axis.controller.error, rehab.faults))

    cleared = any(read_faults())
    if cleared:
        board.clear_errors()
        settle(0.15)
    faults = read_faults()
    if any(faults):
        raise RuntimeError("板端回读仍有故障 · " + " / ".join(f"0x{fault:X}" for fault in faults))
    if axis.current_state != 1 or axis.motor.is_armed:
        raise RuntimeError("清错后未确认待机和 PWM 关闭")
    status = "清故障已读回" if cleared else "板端当前无故障"
    return f"{serial} {status} · 母线 {voltage:.2f} V · PWM 关闭"


def clear_board(serial, repo_path=None):
    if not re.fullmatch("[0-9A-F]{12}", serial):
        raise ValueError("USB 序列号应为 12 位十六进制")
    if repo_path is not None and not isinstance(repo_path, (str, os.PathLike)):
        raise ValueError("boards.json 的 firmware_repo 应为仓库路径")
    roots = (Path(repo_path),) if repo_path else Path(__file__).resolve().parents
    tools = next((root / "tools" for root in roots if (root / "tools/odrive/__init__.py").is_file()), None)
    if tools is None:
        raise RuntimeError("找不到本项目的 USB Fibre 库，请核对 boards.json 的 firmware_repo")
    script = Path(__file__).resolve()
    try:
        result = subprocess.run(
            [sys.executable, "-B", str(script), serial, str(tools.resolve())], capture_output=True, text=True,
            encoding="utf-8", errors="replace", env={**os.environ, "PYTHONIOENCODING": "utf-8"},
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0), timeout=CLEAR_COMMAND_TIMEOUT)
    except subprocess.TimeoutExpired as error:
        raise RuntimeError("USB 清故障读回超时，请核对板卡状态") from error
    if result.returncode:
        lines = result.stderr.strip().splitlines()
        raise RuntimeError(lines[-1] if lines else "USB 清故障失败")
    lines = result.stdout.strip().splitlines()
    if not lines:
        raise RuntimeError("USB 清故障未收到读回")
    return lines[-1]


def _native_clear(serial, tools):
    sys.path.insert(0, str(tools))
    import odrive
    import fibre

    if Path(odrive.__file__).resolve().parent != tools / "odrive":
        raise RuntimeError("加载到了其他版本的 ODrive Fibre 库")
    cancel = fibre.Event()
    timer = threading.Timer(4, cancel.set)
    timer.daemon = True
    timer.start()
    try:
        board = odrive.find_any(serial_number=serial, cancellation_token=cancel)
    finally:
        timer.cancel()
    if board is None:
        raise RuntimeError(f"原生 USB Fibre 未连接到 {serial}")
    return clear_connected_board(board, serial)


if __name__ == "__main__":
    try:
        print(_native_clear(sys.argv[1], Path(sys.argv[2])))
    except Exception as error:
        print(str(error) or type(error).__name__, file=sys.stderr)
        raise SystemExit(1) from None
