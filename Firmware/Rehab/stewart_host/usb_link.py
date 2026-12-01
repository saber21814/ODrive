"""Stewart platform transport over the V1.3 RH USB CDC interfaces."""

from pathlib import Path
import re
import struct
import sys
import threading
import time

from platform_link import GroupLink
from rh_transport import Command, CommandRejected, ProtocolError, RhSession


ODRIVE_USB_ID = (0x1209, 0x0D32)
DIAGNOSTICS = struct.Struct("<63I")
SCAN_PERIOD = 0.5
USB_TIMEOUT = 0.04
USB_WRITE_TIMEOUT = 0.010
USB_READ_POLL = 0.001


def usb_drivers():
    local = Path(__file__).resolve().with_name(".usb-deps")
    if local.is_dir() and str(local) not in sys.path:
        sys.path.insert(0, str(local))
    from serial import Serial
    from serial.tools.list_ports import comports

    return Serial, comports


def usb_ports(comports):
    ports = {}
    for port in comports():
        serial = (port.serial_number or "").upper()
        if (port.vid, port.pid) == ODRIVE_USB_ID and re.fullmatch("[0-9A-F]{12}", serial):
            ports.setdefault(serial, []).append(port.device)
    return ports


class UsbDirectory:
    """Enumerate ports independently of the platform command loop."""

    def __init__(self, drivers):
        self.drivers = drivers
        self.lock = threading.Lock()
        self.shutdown = threading.Event()
        self.ports = {}
        self.make_serial = None
        self.error = ""
        self.thread = threading.Thread(target=self._scan, name="stewart-usb-scan", daemon=True)

    def _scan(self):
        try:
            make_serial, comports = self.drivers()
        except ImportError:
            with self.lock:
                self.error = "USB 串口组件缺失，请安装 requirements.txt 中的 pyserial"
            return
        while not self.shutdown.is_set():
            error = ""
            try:
                ports = usb_ports(comports)
            except OSError as exc:
                ports = {}
                error = f"USB 扫描失败 · {exc}"
            with self.lock:
                self.make_serial, self.ports, self.error = make_serial, ports, error
            self.shutdown.wait(SCAN_PERIOD)

    def lookup(self, serial):
        with self.lock:
            ports = self.ports.get(serial, ())
            if len(ports) > 1:
                raise ProtocolError("USB 序列号冲突 · " + "、".join(ports))
            if not ports:
                raise ConnectionError(self.error or "等待 USB")
            return ports[0], self.make_serial

    def snapshot(self):
        with self.lock:
            return set(self.ports), self.error


class UsbClient(RhSession):
    def __init__(self, board, directory):
        super().__init__("USB", USB_TIMEOUT)
        self.board = board
        self.directory = directory
        self.stream = None
        self.supports_platform = None
        self.next_diagnostics = 0.0
        self.detail = ""

    def connect(self):
        port, make_serial = self.directory.lookup(self.board.serial)
        self.stream = make_serial(port=port, baudrate=115200, timeout=0,
                                  write_timeout=USB_WRITE_TIMEOUT)
        self.stream.reset_input_buffer()
        _, identity = self.handshake()
        if identity != int(self.board.serial, 16):
            raise ProtocolError(f"序列号不符 · 读回 {identity:012X}")
        self.detail = f"dev{self.board.slot - 1} · {port}" if self.board.slot else f"未登记 · {port}"

    def close(self):
        if self.stream is not None:
            try:
                self.stream.close()
            except OSError:
                pass
            self.stream = None
        self.session = self.sequence = 0
        self.supports_platform = None
        self.next_diagnostics = 0.0
        self.detail = ""

    def platform_status(self, response):
        if self.supports_platform is not False:
            try:
                status = super().platform_status(response)
            except CommandRejected as error:
                if self.supports_platform or error.result not in (4, 6):
                    raise
                self.supports_platform = False
            else:
                self.supports_platform = True
                return status
        # Preserve diagnostics for older boards that verify their serial number
        # but lack USB platform commands. Never supply synthetic position data.
        now = time.monotonic()
        if now >= self.next_diagnostics:
            words = self.request(Command.DIAGNOSTICS, DIAGNOSTICS)
            armed = "已使能" if words[29] else "未使能"
            fault = f" · 保护 0x{words[2]:X}" if words[2] else ""
            self.detail = f"dev{self.board.slot - 1} · {self.stream.port} · Stage {words[11]} · PWM {armed}{fault}"
            self.next_diagnostics = now + SCAN_PERIOD
        return None

    def request(self, command, response=None, payload=b"", *, deadline=None):
        if command in (Command.HELLO, Command.GET_IDENTITY, Command.DIAGNOSTICS, Command.PLATFORM_STATUS):
            if payload:
                raise ValueError("USB 查询指令不接受参数")
        elif not (self.supports_platform and Command.PLATFORM_PREPARE <= command <= Command.PLATFORM_RELEASE):
            raise ValueError("USB 指令未开放")
        return super().request(command, response, payload, deadline=deadline)

    def _send(self, data, deadline):
        if deadline <= self.clock():
            raise TimeoutError("USB 发送时限已过")
        if self.stream.write(data) != len(data) or deadline <= self.clock():
            raise TimeoutError("USB 发送超时")

    def _recv_exact(self, size, deadline):
        # Set timeouts once at open. Changing them through pySerial on
        # Windows reconfigures the port and can exceed a heartbeat period.
        data = bytearray()
        while len(data) < size:
            remaining = deadline - self.clock()
            if remaining <= 0:
                raise TimeoutError("USB 响应超时")
            chunk = self.stream.read(size - len(data))
            if chunk:
                data.extend(chunk)
            else:
                time.sleep(min(USB_READ_POLL, remaining))
        return data


class UsbGroupLink(GroupLink):
    period = 0.028
    lead_ms = 24
    setpoint_budget = 0.011  # Reserve the remaining lead time for a group STOP.
    worker_name = "stewart-usb"

    def __init__(self, boards_path, calibration_path, *, drivers=usb_drivers):
        self.directory = UsbDirectory(drivers)
        super().__init__(boards_path, calibration_path, address_for=lambda _: self.directory, client_factory=UsbClient)
        self.registered = {board.serial for board in self.boards if board.serial}

    def start(self):
        if self.thread is None:
            self.directory.thread.start()
        super().start()

    def close(self):
        self.directory.shutdown.set()
        super().close()

    def snapshot(self):
        sample = super().snapshot()
        serials, error = self.directory.snapshot()
        if error and sample["state"] == "idle":
            sample["reason"] = error
        sample["unregistered"] = tuple(sorted(serials - self.registered))
        return sample
