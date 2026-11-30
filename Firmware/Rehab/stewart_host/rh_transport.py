"""RH transport, adapted from the six-channel bench client."""

from enum import IntEnum
import socket
import struct
import time
import zlib

HEADER = struct.Struct('<2sBBHHII')
WORD = struct.Struct('<I')
HELLO_REPLY = struct.Struct('<III')
IDENTITY = struct.Struct('<IQ')
RESULTS = (
    '成功', '轴状态不允许', '参数无效', '通道忙', '会话不持有通道', '板卡有故障',
    '固件不支持', '指令已过期', '会话或序号无效', '板端命令队列已满', '板端保护条件未满足',
)


class Command(IntEnum):
    HELLO = 1
    GET_IDENTITY = 27


class ProtocolError(RuntimeError):
    pass


class CommandRejected(RuntimeError):
    def __init__(self, result):
        self.result = result
        super().__init__(RESULTS[result])


def board_address(slot):
    return f'192.168.11.{20 + slot}', 39400


class EthernetClient:
    """A single verified board session. Requests are serialized by its worker."""

    def __init__(self, config, address=None, *, timeout=0.08):
        self.config = config
        self.address = address if address is not None else board_address(config.slot)
        self.timeout = timeout
        self.sock = None
        self.session = self.sequence = 0

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            finally:
                self.sock = None
        self.session = self.sequence = 0

    def connect(self):
        self.sock = socket.create_connection(self.address, self.timeout)
        try:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.request(Command.HELLO, HELLO_REPLY)
            slot, serial = self.request(Command.GET_IDENTITY, IDENTITY)
            if (slot, serial) != (self.config.slot, int(self.config.serial, 16)):
                raise ProtocolError(f'板卡身份不匹配，收到通道 {slot} · {serial:012X}')
        except Exception:
            self.close()
            raise

    def _recv_exact(self, size, deadline):
        data = bytearray()
        while len(data) < size:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('网口响应超时')
            self.sock.settimeout(remaining)
            chunk = self.sock.recv(size - len(data))
            if not chunk:
                raise ConnectionError('板卡已断开 TCP')
            data.extend(chunk)
        return data

    def request(self, command, response=None, payload=b''):
        if self.sequence == 0xFFFFFFFF:
            raise ProtocolError('网口会话序号用尽，请重连')
        self.sequence += 1
        packet = HEADER.pack(b'RH', 1, 0, len(payload), command, self.session, self.sequence) + payload
        deadline = time.monotonic() + self.timeout
        self.sock.settimeout(self.timeout)
        self.sock.sendall(packet + WORD.pack(zlib.crc32(packet)))
        header = self._recv_exact(HEADER.size, deadline)
        magic, version, flags, length, code, session, sequence = HEADER.unpack(header)
        hello = command == Command.HELLO
        if ((magic, version, flags) != (b'RH', 1, 1) or code != command or
                sequence != self.sequence or not 4 <= length <= 256 or
                (not hello and session != self.session)):
            raise ProtocolError('网口响应头不匹配')
        data = self._recv_exact(length + WORD.size, deadline)
        checksum, = WORD.unpack_from(data, length)
        if zlib.crc32(data[:length], zlib.crc32(header)) != checksum:
            raise ProtocolError('网口响应 CRC 错误')
        result, = WORD.unpack_from(data)
        if result:
            if result >= len(RESULTS) or length != WORD.size or (hello and session):
                raise ProtocolError('网口错误响应格式无效')
            raise CommandRejected(result)
        if length != WORD.size + (response.size if response is not None else 0):
            raise ProtocolError('网口响应长度不匹配')
        body = response.unpack_from(data, WORD.size) if response is not None else ()
        if hello:
            if not session or body != (1, 256, 0x1201):
                raise ProtocolError('板卡的 RH 协议版本不兼容')
            self.session = session
        return body
