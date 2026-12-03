"""FCCF v0.5 协议的 Python 实现（仅依赖标准库）。

与 C / Zig / Rust 版全开配置行为一致：可变长控制字节、2 字节地址、指令回显、
长度字段 4 字节时用 CRC32-ISO-HDLC（否则 CRC16-Modbus）、全字段小端、
10 ms 单轮超时 / 50 ms 事务预算、从机去重、
噪声防护与抗干扰统计。

Python 版始终启用全部功能，不提供 C/Zig/Rust/Verilog 那种编译期功能裁剪。

最小示例::

    from fccf import Config, Node, Response

    sent = []
    node = Node(Config(addr=1, write=sent.append))

    def on_ping(frame, resp):
        resp.code = 0

    node.bind_cmd(5, on_ping)
    node.feed(bytes.fromhex("AF 24 05"))
    print(sent[0].hex(" ").upper())  # AF 25 05 01 00

Python 版用闭包捕获上下文（与 Rust 版一致），不需要 C/Zig 的 user 指针。
收发缓冲由 Node 按 Config 中的容量自行分配；绑定表用 dict，不限制槽位。
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import IntEnum
from typing import Callable, Dict, Optional, Union

__all__ = [
    "HEAD_FLAG", "ADDR_BYTES", "CTRL_M_S", "CTRL_CRC", "CTRL_ECHO", "CTRL_ADDR_EN",
    "ADDR_NONE", "ADDR_MAX", "ADDR_RESERVED",
    "ERR_NONE", "ERR_UNKNOWN_CMD", "ERR_PARAM", "ERR_BUSY", "ERR_FRAME",
    "ERR_TIMEOUT", "ERR_DISCARD", "ERR_RANGE", "ERR_LENGTH", "ERR_UNSUPPORTED",
    "ERR_STATE", "ERR_STORAGE", "ERR_HARDWARE", "ERR_RESOURCE", "ERR_NOT_READY",
    "ERR_UNSPEC", "ERR_ANY",
    "TIMEOUT_MS", "RETRY_BUDGET_MS", "DEDUP_MS", "FRAME_IDLE_MS", "RESYNC_TRIES",
    "RX_MIN", "TX_MIN", "CMD_OK", "CMD_ER",
    "Status", "FccfError", "Config", "Frame", "Response", "Stats", "Node",
    "crc16", "crc32", "frame_len",
]

# ---------------- 协议常量 ----------------

HEAD_FLAG = 0xAF
ADDR_BYTES = 2

CTRL_M_S = 0x80
CTRL_CRC = 0x40
CTRL_ECHO = 0x20
CTRL_ADDR_EN = 0x10
USER_POS = 2
USER_MASK = 3 << USER_POS
LEN_POS = 0
LEN_MASK = 3

SIZE_NONE = 0
SIZE_1 = 1
SIZE_2 = 2
SIZE_4 = 3

ADDR_NONE = 0x0000
ADDR_MAX = 0xFFFE
ADDR_RESERVED = 0xFFFF

CRC16_BYTES = 2
CRC32_BYTES = 4

ERR_NONE = 0x00
ERR_UNKNOWN_CMD = 0x01
ERR_PARAM = 0x02
ERR_BUSY = 0x03
ERR_FRAME = 0x04
ERR_TIMEOUT = 0x05
ERR_DISCARD = 0x06
ERR_RANGE = 0x10
ERR_LENGTH = 0x11
ERR_UNSUPPORTED = 0x12
ERR_STATE = 0x13
ERR_STORAGE = 0x20
ERR_HARDWARE = 0x21
ERR_RESOURCE = 0x22
ERR_NOT_READY = 0x23
ERR_UNSPEC = 0x7F
ERR_ANY = 0xFF

TIMEOUT_MS = 10
RETRY_BUDGET_MS = 50
DEDUP_MS = RETRY_BUDGET_MS + TIMEOUT_MS
FRAME_IDLE_MS = 100
RESYNC_TRIES = 4
RX_MIN = 4
TX_MIN = 6

# "OK" / "ER" 按小端解释成的 2 字节指令值
CMD_OK = 0x4B4F
CMD_ER = 0x5245

# 解码步骤返回值
_MORE = 0
_FRAME = 1
_FAIL = -1
_OVER = -2

BytesLike = Union[bytes, bytearray, memoryview]


def _as_bytes(data: BytesLike) -> bytes:
    """把 bytes-like 转成不可变 bytes；拒绝 str，避免静默按 UTF-8 编码。"""
    if isinstance(data, (bytes, bytearray, memoryview)):
        return bytes(data)
    raise TypeError("data must be bytes, bytearray or memoryview")


def _u32diff(now: int, then: int) -> int:
    """模拟 C 的 uint32_t 回绕减法。"""
    return (now - then) & 0xFFFFFFFF


# ---------------- 工具函数 ----------------


def crc16(data: BytesLike) -> int:
    """CRC16-Modbus（poly 0xA001，init 0xFFFF），返回标准寄存器值。

    协议所有多字节字段小端，帧尾由编码器按低字节先发写出，与 Modbus RTU 一致。
    """
    crc = 0xFFFF
    for b in _as_bytes(data):
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def crc32(data: BytesLike) -> int:
    """CRC-32/ISO-HDLC（zlib 兼容）：poly 0xEDB88320，init/xorout 0xFFFFFFFF。

    "123456789" -> 0xCBF43926；帧尾由编码器按低字节先发写出。
    """
    crc = 0xFFFFFFFF
    for b in _as_bytes(data):
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if crc & 1 else 0)
    return crc ^ 0xFFFFFFFF


def _crc_bytes(len_size: int) -> int:
    """帧尾校验宽度：长度字段 4 字节 -> CRC32，否则 CRC16。"""
    return CRC32_BYTES if len_size == 4 else CRC16_BYTES


def _frame_fp(data: bytes) -> int:
    """去重指纹：固定用 CRC32（与 C / Zig / Rust 全开配置一致）。"""
    return crc32(data)


def _put_le(buf: bytearray, offset: int, value: int, nbytes: int) -> None:
    for j in range(nbytes):
        buf[offset + j] = (value >> (8 * j)) & 0xFF


def _width_code(value: int) -> int:
    if value == 0:
        return SIZE_NONE
    if value <= 0xFF:
        return SIZE_1
    if value <= 0xFFFF:
        return SIZE_2
    return SIZE_4


def _width_bytes(code: int) -> int:
    return 4 if code == SIZE_4 else code


def frame_len(data: BytesLike) -> int:
    """按已收到的前缀推算整帧长度（含帧头与 CRC）；信息不足或非法返回 -1。

    纯函数，不读也不改节点状态。规则与编解码一致：多字节字段小端，
    控制字节的宽度编码决定指令 / 长度字段大小。不做 CRC 校验，也不判断地址。
    """
    b = _as_bytes(data)
    if len(b) < 2 or b[0] != HEAD_FLAG:
        return -1

    cb = b[1]
    us = _width_bytes((cb & USER_MASK) >> USER_POS)
    ls = _width_bytes(cb & LEN_MASK)

    need = 2
    if cb & CTRL_ADDR_EN:
        need += ADDR_BYTES
    if cb & CTRL_M_S:
        need += ADDR_BYTES
    need += us

    if len(b) < need + ls:
        return -1

    ulen = 0
    for i in range(ls):
        ulen |= b[need + i] << (8 * i)

    if ulen > 0xFFFFFFFF - need - ls:
        return -1
    need += ls + ulen
    if cb & CTRL_CRC:
        need += _crc_bytes(ls)
    if need > 0x7FFFFFFF:
        return -1
    return need


# ---------------- 数据类型 ----------------


class Status(IntEnum):
    """本地 API 返回码（协议错误码在应答数据域，见 ERR_*）。"""

    OK = 0
    BAD_ARG = -1
    NO_SPACE = -2
    TX_BUSY = -3
    NO_WRITE = -4


class FccfError(ValueError):
    """构造 Node 时配置非法；``status`` 对应 Status 中的值。"""

    def __init__(self, status: Status, message: str) -> None:
        super().__init__(message)
        self.status = status


@dataclass
class Config:
    """节点配置。

    ``tx_cap`` / ``rx_cap`` 是收发缓冲字节数，Node 自行分配；
    ``dup_cap`` 为去重缓存字节数，0 表示不启用去重。
    ``write(data)`` 是物理层发送出口，必填（可在构造后赋值）。
    """

    addr: int = ADDR_NONE
    dst: int = ADDR_NONE
    crc: bool = True
    echo: bool = True
    require_crc: bool = False
    timeout_ms: int = TIMEOUT_MS
    retry_budget_ms: int = RETRY_BUDGET_MS
    frame_idle_ms: int = FRAME_IDLE_MS
    resync_tries: int = RESYNC_TRIES
    tx_cap: int = 64
    rx_cap: int = 64
    dup_cap: int = 64
    write: Optional[Callable[[bytes], None]] = None


@dataclass
class Frame:
    src: int = 0
    dst: int = 0
    cmd: int = 0
    echo: bool = False
    data: bytes = b""


@dataclass
class Response:
    code: int = ERR_NONE
    data: bytes = b""


@dataclass
class Stats:
    frames: int = 0  # 成功收齐的帧数
    bad: int = 0     # 结构或 CRC 错误被丢弃的候选帧
    drop: int = 0    # 超长 / 半帧静默超时
    resync: int = 0  # 坏帧内重新找到帧头的次数


CmdFn = Callable[[Frame, Response], None]
DataFn = Callable[[Frame], None]
ReplyFn = Callable[[Frame], None]
ErrorFn = Callable[[int], None]
WriteFn = Callable[[bytes], None]


class Node:
    """FCCF 节点：编码、解码、绑定分发、事务重发与去重。"""

    def __init__(self, cfg: Config) -> None:
        if not isinstance(cfg, Config):
            raise FccfError(Status.BAD_ARG, "cfg must be a Config instance")
        if cfg.tx_cap < TX_MIN or cfg.rx_cap < RX_MIN or cfg.dup_cap < 0:
            raise FccfError(Status.BAD_ARG, "buffer capacity too small")
        if not 0 <= cfg.addr <= ADDR_MAX:
            raise FccfError(Status.BAD_ARG, "addr out of range")

        self.cfg = replace(cfg)
        if self.cfg.timeout_ms <= 0:
            self.cfg.timeout_ms = TIMEOUT_MS
        if self.cfg.retry_budget_ms <= 0:
            self.cfg.retry_budget_ms = RETRY_BUDGET_MS
        if self.cfg.retry_budget_ms < self.cfg.timeout_ms:
            self.cfg.retry_budget_ms = self.cfg.timeout_ms
        if not self.cfg.crc:
            self.cfg.require_crc = False
        if self.cfg.frame_idle_ms < 0:
            self.cfg.frame_idle_ms = 0
        if self.cfg.resync_tries < 0:
            self.cfg.resync_tries = 0

        self.tx_buf = bytearray(self.cfg.tx_cap)
        self.rx_buf = bytearray(self.cfg.rx_cap)
        self.dup_buf = bytearray(self.cfg.dup_cap) if self.cfg.dup_cap else None

        # 解码状态
        self.st = "head"
        self.pos = 0
        self.need = 0
        self.value = 0
        self.data_len = 0
        self.data_start = 0
        self.user_size = 0
        self.len_size = 0
        self.ctrl = 0
        self.frame = Frame()
        self.in_cb = False
        self.rx_dirty = False
        self.last_rx_ms = 0
        self.stat = Stats()

        # 在途事务
        self.pending = False
        self.timer_valid = False
        self.pend_echo = False
        self.timer_ms = 0
        self.start_ms = 0
        self.retry = 0
        self.tx_len = 0
        self.tick_ms = 0
        self.pend_cmd = 0
        self.pend_dst = 0

        # 去重
        self.dup_valid = False
        self.dup_crc = 0
        self.dup_tick = 0
        self.dup_len = 0

        # 绑定表（dict，重复绑定即覆盖）
        self.cmd_binds: Dict[int, CmdFn] = {}
        self.cmd_data_binds: Dict[int, CmdFn] = {}
        self.data_fn: Optional[DataFn] = None
        self.reply_fn: Optional[ReplyFn] = None
        self.err_binds: Dict[int, ErrorFn] = {}

    # ---------------- 回调工具 ----------------

    def _call(self, fn: Callable[..., None], *args: object) -> None:
        """调用用户回调 / write，期间屏蔽对同一实例的 feed/poll 重入。"""
        self.in_cb = True
        try:
            fn(*args)
        finally:
            self.in_cb = False

    def _write(self, data: bytes) -> None:
        if self.cfg.write is not None:
            self._call(self.cfg.write, bytes(data))

    # ---------------- 绑定 ----------------

    def bind_cmd(self, cmd: int, fn: CmdFn) -> Status:
        """绑定「纯指令」处理（该指令不带数据时触发）。"""
        if cmd == 0 or not callable(fn):
            return Status.BAD_ARG
        self.cmd_binds[cmd] = fn
        return Status.OK

    def bind_cmd_data(self, cmd: int, fn: CmdFn) -> Status:
        """绑定「指令 + 数据」处理。"""
        if cmd == 0 or not callable(fn):
            return Status.BAD_ARG
        self.cmd_data_binds[cmd] = fn
        return Status.OK

    def bind_data(self, fn: DataFn) -> Status:
        """绑定裸数据帧（无指令）处理。"""
        if not callable(fn):
            return Status.BAD_ARG
        self.data_fn = fn
        return Status.OK

    def bind_reply(self, fn: ReplyFn) -> Status:
        """绑定应答到达回调。"""
        if not callable(fn):
            return Status.BAD_ARG
        self.reply_fn = fn
        return Status.OK

    def bind_error(self, code: int, fn: ErrorFn) -> Status:
        """按错误码绑定本地错误回调；ERR_ANY 为兜底。"""
        if not callable(fn):
            return Status.BAD_ARG
        self.err_binds[code] = fn
        return Status.OK

    def _emit_error(self, code: int) -> None:
        fn = self.err_binds.get(code) or self.err_binds.get(ERR_ANY)
        if fn is not None:
            self._call(fn, code)

    # ---------------- 编码 ----------------

    def _encode(
        self,
        addr_en: bool,
        with_src: bool,
        dst: int,
        src: int,
        cmd: int,
        echo: bool,
        prefix: Optional[int],
        data: bytes,
    ) -> int:
        """编码到 tx_buf，返回帧长；0 表示缓冲不足或字段非法。"""
        ulen = len(data) + (1 if prefix is not None else 0)
        if ulen > 0xFFFFFFFF or cmd < 0 or cmd > 0xFFFFFFFF or dst < 0 or src < 0:
            return 0
        uc = _width_code(cmd)
        lc = _width_code(ulen)
        us = _width_bytes(uc)
        ls = _width_bytes(lc)
        crc_n = _crc_bytes(ls) if self.cfg.crc else 0
        total = 2 + (ADDR_BYTES if addr_en else 0) + (ADDR_BYTES if with_src else 0) + us + ls + ulen + crc_n
        if total > self.cfg.tx_cap:
            return 0

        ctrl = 0
        if with_src:
            ctrl |= CTRL_M_S
        if crc_n:
            ctrl |= CTRL_CRC
        if echo and cmd != 0:
            ctrl |= CTRL_ECHO
        if addr_en:
            ctrl |= CTRL_ADDR_EN
        ctrl |= (uc << USER_POS) | lc

        p = self.tx_buf
        i = 0
        p[i] = HEAD_FLAG; i += 1
        p[i] = ctrl; i += 1
        if addr_en:
            _put_le(p, i, dst, ADDR_BYTES)
            i += ADDR_BYTES
        if with_src:
            _put_le(p, i, src, ADDR_BYTES)
            i += ADDR_BYTES
        if us:
            _put_le(p, i, cmd, us)
            i += us
        if ls:
            _put_le(p, i, ulen, ls)
            i += ls
        if prefix is not None:
            p[i] = prefix & 0xFF
            i += 1
        if data:
            p[i:i + len(data)] = data
            i += len(data)
        if crc_n:
            # 覆盖范围：校验字段之前的全部字节
            _put_le(p, i, crc32(p[:i]) if ls == 4 else crc16(p[:i]), crc_n)
            i += crc_n
        return i

    # ---------------- 发送 ----------------

    def send_cmd(self, dst: int, cmd: int) -> Status:
        """只发指令，不带长度字段。"""
        if cmd == 0:
            return Status.BAD_ARG
        return self.send_cmd_data(dst, cmd, b"")

    def send_data(self, dst: int, data: BytesLike) -> Status:
        """裸数据帧，无指令字段。"""
        return self._send_raw(dst, 0, data)

    def send_cmd_data(self, dst: int, cmd: int, data: BytesLike) -> Status:
        """指令 + 数据；cmd = 0 时等价于 send_data。"""
        if cmd == 0:
            return self._send_raw(dst, 0, data)
        return self._send_raw(dst, cmd, data)

    def _send_raw(self, dst: int, cmd: int, data: BytesLike) -> Status:
        if self.cfg.write is None:
            return Status.NO_WRITE
        if self.pending:
            return Status.TX_BUSY
        if not isinstance(cmd, int) or not 0 <= cmd <= 0xFFFFFFFF:
            return Status.BAD_ARG
        if not isinstance(dst, int) or dst < 0:
            return Status.BAD_ARG

        try:
            payload = _as_bytes(data)
        except TypeError:
            return Status.BAD_ARG
        d = dst if dst else self.cfg.dst
        if d > ADDR_MAX:
            return Status.BAD_ARG
        addr_en = d != 0
        with_src = addr_en and self.cfg.addr != 0
        echo = self.cfg.echo and cmd != 0

        total = self._encode(addr_en, with_src, d, self.cfg.addr, cmd, echo, None, payload)
        if not total:
            return Status.NO_SPACE

        self.tx_len = total
        self.pend_cmd = cmd
        self.pend_dst = d
        self.pend_echo = echo
        self.pending = True
        self.retry = 0
        self.timer_valid = False
        self._write(self.tx_buf[:total])
        return Status.OK

    # ---------------- 解码状态机 ----------------

    def _rx_reset(self) -> None:
        self.st = "head"
        self.pos = 0
        self.need = 0
        self.value = 0
        self.data_len = 0
        self.data_start = 0
        self.user_size = 0
        self.len_size = 0
        self.ctrl = 0
        self.frame = Frame()

    def _rx_crc_bytes(self) -> int:
        return _crc_bytes(self.len_size) if self.ctrl & CTRL_CRC else 0

    def _go_crc(self) -> None:
        if self.ctrl & CTRL_CRC:
            self.st = "crc"
            self.need = self._rx_crc_bytes()
            self.value = 0
        else:
            self.st = "done"

    def _go_data(self) -> bool:
        tail = self._rx_crc_bytes()
        room = self.cfg.rx_cap - self.pos if self.cfg.rx_cap > self.pos else 0
        self.frame.data = b""
        if room < tail or self.data_len > room - tail:
            # 装不下：整帧作废。退回 head 但保留 pos，让重同步仍能扫描已收字节。
            self.st = "head"
            return False
        if self.data_len:
            self.data_start = self.pos
            self.st = "data"
            self.need = self.data_len
        else:
            self._go_crc()
        return True

    def _go_len(self) -> bool:
        if self.len_size:
            self.st = "len"
            self.need = self.len_size
            self.value = 0
            return True
        self.data_len = 0
        return self._go_data()

    def _go_user(self) -> bool:
        if self.user_size:
            self.st = "user"
            self.need = self.user_size
            self.value = 0
            return True
        self.frame.cmd = 0
        return self._go_len()

    def _go_src(self) -> bool:
        if self.ctrl & CTRL_M_S:
            self.st = "src"
            self.need = ADDR_BYTES
            self.value = 0
            return True
        self.frame.src = 0
        return self._go_user()

    def _rx_byte(self, b: int) -> int:
        if self.st == "head":
            if b != HEAD_FLAG:
                return _MORE
            self.pos = 0
            self.rx_buf[self.pos] = b
            self.pos += 1
            self.st = "ctrl"
            return _MORE

        if self.pos >= self.cfg.rx_cap:
            return _OVER
        self.rx_buf[self.pos] = b
        self.pos += 1

        # 除 ctrl（need 本来未赋值）外，进入字段状态时 need 必须 >= 1。
        if self.st != "ctrl" and self.need == 0:
            self.st = "head"
            return _FAIL

        if self.st == "ctrl":
            # 控制字 0x00 承载零信息，按噪声丢弃：不计数、不上报、不应答。
            if b == 0:
                self._rx_reset()
                return _MORE
            if self.cfg.require_crc and not (b & CTRL_CRC):
                return _FAIL
            self.ctrl = b
            self.user_size = _width_bytes((b & USER_MASK) >> USER_POS)
            self.len_size = _width_bytes(b & LEN_MASK)
            self.frame = Frame(echo=bool(b & CTRL_ECHO))
            self.data_len = 0
            if b & CTRL_ADDR_EN:
                self.st = "dst"
                self.need = ADDR_BYTES
                self.value = 0
            elif not self._go_src():
                return _OVER
            return _MORE

        if self.st == "dst":
            self.value |= b << (8 * (ADDR_BYTES - self.need))
            self.need -= 1
            if self.need == 0:
                self.frame.dst = self.value
                if not self._go_src():
                    return _OVER
        elif self.st == "src":
            self.value |= b << (8 * (ADDR_BYTES - self.need))
            self.need -= 1
            if self.need == 0:
                self.frame.src = self.value
                if not self._go_user():
                    return _OVER
        elif self.st == "user":
            self.value |= b << (8 * (self.user_size - self.need))
            self.need -= 1
            if self.need == 0:
                self.frame.cmd = self.value
                if not self._go_len():
                    return _OVER
        elif self.st == "len":
            self.value |= b << (8 * (self.len_size - self.need))
            self.need -= 1
            if self.need == 0:
                self.data_len = self.value
                if not self._go_data():
                    return _OVER
        elif self.st == "data":
            self.need -= 1
            if self.need == 0:
                self.frame.data = bytes(self.rx_buf[self.data_start:self.pos])
                self._go_crc()
        elif self.st == "crc":
            width = self._rx_crc_bytes()
            self.value |= b << (8 * (width - self.need))
            self.need -= 1
            if self.need == 0:
                crc_len = self.pos - width  # 校验字段之前的所有字节
                ok = (crc32(self.rx_buf[:crc_len]) == self.value if width == CRC32_BYTES
                      else crc16(self.rx_buf[:crc_len]) == (self.value & 0xFFFF))
                if not ok:
                    return _FAIL
                self.st = "done"

        return _FRAME if self.st == "done" else _MORE

    def _rx_resync(self) -> int:
        """坏帧内从下一个 0xAF 重放，救出夹在里面的真帧；返回救出的帧数。"""
        end = self.pos
        tries = 0
        frames = 0

        while tries < self.cfg.resync_tries and end >= 2:
            tries += 1
            start = 0
            for k in range(1, end):
                if self.rx_buf[k] == HEAD_FLAG:
                    start = k
                    break
            if not start:
                break

            self._rx_reset()
            r = _MORE
            for k in range(start, end):
                r = self._rx_byte(self.rx_buf[k])
                if r != _MORE:
                    break
            self.stat.resync += 1

            if r == _FRAME:
                self._handle_frame()
                self._rx_reset()
                self.stat.frames += 1
                frames += 1
                return frames
            if r == _MORE:
                return frames  # 半帧：留着等后续字节，静默超时兜底
            end = self.pos  # 又坏一次，用更短的前缀再试

        self._rx_reset()
        return frames

    # ---------------- 帧处理与分发 ----------------

    def _is_reply_to_me(self, f: Frame) -> bool:
        if not self.pending:
            return False
        if self.pend_echo:
            if not f.echo or f.cmd != self.pend_cmd:
                return False
            if (self.ctrl & CTRL_M_S) and self.pend_dst != 0 and f.src != self.pend_dst:
                return False
            return True
        return f.cmd in (CMD_OK, CMD_ER)

    def _dispatch_cmd(self, f: Frame, resp: Response) -> None:
        with_data = bool(f.data)
        first = self.cmd_data_binds if with_data else self.cmd_binds
        second = self.cmd_binds if with_data else self.cmd_data_binds
        fn = first.get(f.cmd) or second.get(f.cmd)
        if fn is None:
            resp.code = ERR_UNKNOWN_CMD
            resp.data = b""
            return
        self._call(fn, f, resp)

    def _send_reply(self, req: Frame, resp: Optional[Response]) -> None:
        addr_en = bool(self.ctrl & CTRL_ADDR_EN)
        with_src = bool(self.ctrl & CTRL_M_S)
        dst = 0
        if addr_en:
            dst = req.src if with_src else self.cfg.addr
            if dst == 0:
                dst = req.dst

        if req.echo:
            code = resp.code if resp else ERR_NONE
            data = resp.data if resp else b""
            total = self._encode(addr_en, with_src, dst, self.cfg.addr,
                                 req.cmd, True, code, data)
        elif resp and resp.code != ERR_NONE:
            total = self._encode(addr_en, with_src, dst, self.cfg.addr,
                                 CMD_ER, False, resp.code, b"")
        else:
            total = self._encode(addr_en, with_src, dst, self.cfg.addr,
                                 CMD_OK, False, None, b"")
        if not total:
            return

        self._write(self.tx_buf[:total])

        # 缓存应答，供重发去重使用
        if self.dup_buf is not None and total <= len(self.dup_buf):
            self.dup_buf[:total] = self.tx_buf[:total]
            self.dup_len = total
            self.dup_tick = self.tick_ms
            self.dup_valid = True

    def _handle_frame(self) -> None:
        f = self.frame
        addr_en = bool(self.ctrl & CTRL_ADDR_EN)
        crc_len = self.pos - self._rx_crc_bytes()
        fp = _frame_fp(bytes(self.rx_buf[:crc_len]))  # 去重指纹，与帧校验宽度无关

        if addr_en and f.dst != self.cfg.addr:
            return  # 不是发给本机的，静默丢弃

        if self._is_reply_to_me(f):
            self.pending = False
            if self.reply_fn is not None:
                self._call(self.reply_fn, f)
            return

        if f.cmd in (CMD_OK, CMD_ER):
            return  # 无人认领的应答，忽略
        if self.pending:
            return  # 等待应答期间不产生应答帧（单工事务模型）

        # 重发去重：窗口内重复的请求原样重发上次应答，不重复执行
        if (self.dup_valid and self.dup_buf is not None and fp == self.dup_crc
                and self.dup_len and _u32diff(self.tick_ms, self.dup_tick) < DEDUP_MS):
            self._write(self.dup_buf[:self.dup_len])
            return

        if f.cmd:
            resp = Response()
            self._dispatch_cmd(f, resp)
            if not self.pending:
                self._send_reply(f, resp)
        else:
            if self.data_fn is not None:
                self._call(self.data_fn, f)
            if not self.pending:
                self._send_reply(f, None)

        self.dup_crc = fp

    # ---------------- 对外驱动 ----------------

    def feed(self, data: BytesLike) -> int:
        """喂入接收字节，返回本次收齐的帧数（含重同步救出的帧）。"""
        if self.in_cb:
            return 0
        b = _as_bytes(data)
        if not b:
            return 0

        self.rx_dirty = True
        frames = 0
        reported = False
        for byte in b:
            r = self._rx_byte(byte)
            if r == _FRAME:
                self._handle_frame()
                self._rx_reset()
                self.stat.frames += 1
                frames += 1
            elif r < 0:
                if r == _OVER:
                    self.stat.drop += 1
                else:
                    self.stat.bad += 1
                frames += self._rx_resync()
                if not reported:
                    reported = True
                    self._emit_error(ERR_FRAME)
        return frames

    def poll(self, now_ms: int) -> None:
        """周期驱动（建议 1 ms）：超时重发、超时上报、半帧静默丢弃。"""
        if self.in_cb:
            return

        now = now_ms & 0xFFFFFFFF
        self.tick_ms = now

        if self.rx_dirty:
            self.last_rx_ms = now
            self.rx_dirty = False

        if (self.st != "head" and self.cfg.frame_idle_ms
                and _u32diff(now, self.last_rx_ms) >= self.cfg.frame_idle_ms):
            self._rx_reset()
            self.stat.drop += 1

        if not self.pending:
            return

        if not self.timer_valid:
            self.start_ms = now
            self.timer_ms = now
            self.timer_valid = True
            return

        if _u32diff(now, self.timer_ms) < self.cfg.timeout_ms:
            return

        if _u32diff(now, self.start_ms) >= self.cfg.retry_budget_ms:
            self.pending = False
            self._emit_error(ERR_TIMEOUT)
            return

        self._write(self.tx_buf[:self.tx_len])
        self.retry += 1
        self.timer_ms = now

    def busy(self) -> bool:
        return self.pending

    def abort(self) -> None:
        self.pending = False

    def stats(self) -> Stats:
        """抗干扰统计快照。"""
        return replace(self.stat)
