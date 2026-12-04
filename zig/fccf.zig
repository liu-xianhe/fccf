//! FCCF v0.9 协议实现（Zig）
//!
//! 帧头为 AF 55 两字节；其后是协议控制 proto_ctrl 与命令控制 cmd_ctrl：
//!   proto_ctrl: m_s(单/双地址) / crc / echo / type(正常=0, 错误=1)，协议公共层
//!   cmd_ctrl:   addr_size / user_size / len_size，它本身就是命令身份
//!
//! user 是由 cmd_ctrl.user_size 声明宽度的定宽短数据，逐帧可变（序号、子类型等），
//! 因此不参与命令匹配：绑定只看 cmd_ctrl 整字节。
//!
//! 拓扑：单主机 + 多从机。addr_size=0 为点对点直连；m_s=0 为单地址总线
//! （地址是从机身份，从机地址不匹配静默丢弃）；m_s=1 为双地址交换模式
//! （目标 + 源，供交换设备回送应答）。从机在两种带地址模式下都做地址过滤。
//!
//! echo 位打开时，cmd_ctrl 之后紧跟 2 字节回传值（在地址之前）。
//! 回传值由调用方显式给出，属于协议层；应答必须原样回填，
//! 主机事务按回传值配对，与 cmd_ctrl / user 无关。
//!
//! 错误消息由协议层闭环：处理函数返回非 0 错误码即自动生成错误帧
//! （type=1，cmd_ctrl 保留 addr_size、user_size=2、len_size=0，错误码放 2 字节 user）；
//! 主机收到错误帧只触发本地错误回调，不进入响应回调。

const std = @import("std");

// ---------------- 协议常量 ----------------

pub const head1: u8 = 0xAF;
pub const head2: u8 = 0x55;
pub const head_bytes: u32 = 2;
pub const ctrl_bytes: u32 = 2;
pub const addr_reserved: u32 = 0xFFFFFFFF;
pub const addr_max: u32 = 0xFFFFFFFE;

pub const proto_m_s: u8 = 0x80;
pub const proto_crc: u8 = 0x40;
pub const proto_echo: u8 = 0x20;
pub const proto_type: u8 = 0x10;
pub const proto_reserved_mask: u8 = 0x0F;

pub const cmd_addr_pos: u3 = 6;
pub const cmd_addr_mask: u8 = 3 << cmd_addr_pos;
pub const cmd_user_pos: u3 = 4;
pub const cmd_user_mask: u8 = 3 << cmd_user_pos;
pub const cmd_len_pos: u3 = 2;
pub const cmd_len_mask: u8 = 3 << cmd_len_pos;
pub const cmd_reserved_mask: u8 = 0x03;

pub const size_none: u8 = 0;
pub const size_1: u8 = 1;
pub const size_2: u8 = 2;
pub const size_4: u8 = 3;

pub const crc16_bytes: u32 = 2;
pub const crc32_bytes: u32 = 4;

pub const timeout_ms: u32 = 10;
pub const retry_budget_ms: u32 = 50;
pub const dedup_ms: u32 = retry_budget_ms + timeout_ms;

pub const frame_idle_ms: u32 = 100;
pub const resync_tries: u32 = 4;
pub const rx_min: usize = 4;
pub const tx_min: usize = 6;

pub const bind_slots: usize = 12;
pub const req_slots: usize = 8;
pub const err_slots: usize = 6;

// 编译期功能裁剪；与 C 版宏一一对应
const feat_addr = true;
const feat_src = true;
const feat_echo = true;
const feat_crc16 = true;
const feat_crc32 = true;
const feat_long = true;

pub const Err = struct {
    pub const none: u8 = 0x00;
    pub const unknown_cmd: u8 = 0x01;
    pub const param: u8 = 0x02;
    pub const busy: u8 = 0x03;
    pub const frame: u8 = 0x04;
    pub const timeout: u8 = 0x05;
    pub const discard: u8 = 0x06;
    pub const range: u8 = 0x10;
    pub const length: u8 = 0x11;
    pub const unsupported: u8 = 0x12;
    pub const state: u8 = 0x13;
    pub const storage: u8 = 0x20;
    pub const hardware: u8 = 0x21;
    pub const resource: u8 = 0x22;
    pub const not_ready: u8 = 0x23;
    pub const unspec: u8 = 0x7F;
    pub const any: u8 = 0xFF;
};

pub const Error = error{
    BadArg,
    NoSpace,
    TxBusy,
    NoWrite,
    Disabled,
};

// ---------------- 公开类型 ----------------

pub const Frame = struct {
    proto_ctrl: u8 = 0,
    cmd_ctrl: u8 = 0,
    src: u32 = 0,
    dst: u32 = 0,
    user: u32 = 0,
    echo_value: u16 = 0,
    echo: bool = false,
    is_error: bool = false,
    data: []const u8 = &.{},
};

pub const Response = struct {
    cmd_ctrl: u8 = 0, // 0 = 沿用请求的 cmd_ctrl
    user: u32 = 0,
    data: []const u8 = &.{},
};

pub const Stats = struct {
    frames: u32 = 0,
    bad: u32 = 0,
    drop: u32 = 0,
    resync: u32 = 0,
    unsupported: u32 = 0,
};

pub const WriteFn = *const fn (ctx: ?*anyopaque, bytes: []const u8) void;
/// 返回 0 表示成功并填 resp；非 0 由库自动组错误消息
pub const CmdFn = *const fn (n: *Node, req: *const Frame, resp: *Response, ctx: ?*anyopaque) u8;
pub const ReplyFn = *const fn (n: *Node, f: *const Frame, ctx: ?*anyopaque) void;
pub const ErrorFn = *const fn (n: *Node, code: u8, ctx: ?*anyopaque) void;

pub const Config = struct {
    addr: u32 = 0,
    dst: u32 = 0,
    require_crc: bool = false,
    timeout: u32 = timeout_ms,
    retry_budget: u32 = retry_budget_ms,
    frame_idle: u32 = frame_idle_ms,
    resync_tries: u32 = resync_tries,
    tx_buf: []u8,
    rx_buf: []u8,
    dup_buf: ?[]u8 = null,
    write: ?WriteFn = null,
    ctx: ?*anyopaque = null,
};

const CmdBind = struct {
    cmd: u8 = 0,
    f: ?CmdFn = null,
    ctx: ?*anyopaque = null,
};

const ErrBind = struct {
    code: u8 = 0,
    f: ?ErrorFn = null,
    ctx: ?*anyopaque = null,
};

const Txn = struct {
    active: bool = false,
    req_proto: u8 = 0,
    req_cmd: u8 = 0,
    req_user: u32 = 0,
    echo_value: u16 = 0,
    on_resp: ?ReplyFn = null,
    ctx: ?*anyopaque = null,
    dst: u32 = 0,
    src: u32 = 0,
    data: []const u8 = &.{},
    timer_valid: bool = false,
    timer_ms: u32 = 0,
    start_ms: u32 = 0,
    retry: u32 = 0,
};

const State = enum { h1, h2, proto, cmd, echo, dst, src, user, len, data, crc, done };
const Step = enum { more, frame, fail, over, unsupported };

// ---------------- 工具函数 ----------------

fn putLe(buf: []u8, v: u32, nbytes: u32) void {
    var i: u32 = 0;
    while (i < nbytes) : (i += 1) {
        buf[i] = @truncate(v >> @as(u5, @intCast(8 * i)));
    }
}

fn widthBytes(code: u32) u32 {
    return if (code == size_4) 4 else code;
}

fn addrWidth(cmd: u8) u32 {
    return widthBytes((cmd & cmd_addr_mask) >> cmd_addr_pos);
}

fn userWidth(cmd: u8) u32 {
    return widthBytes((cmd & cmd_user_mask) >> cmd_user_pos);
}

fn lenWidth(cmd: u8) u32 {
    return widthBytes((cmd & cmd_len_mask) >> cmd_len_pos);
}

fn crcBytes(ls: u32) u32 {
    return if (ls == 4) crc32_bytes else crc16_bytes;
}

fn widthMax(w: u32) u32 {
    if (w >= 4) return 0xFFFFFFFF;
    return (@as(u32, 1) << @as(u5, @intCast(8 * w))) - 1;
}

fn valueFits(v: u32, w: u32) bool {
    if (w == 0) return v == 0;
    if (v == addr_reserved) return false;
    return v <= widthMax(w);
}

fn errorCmdFor(cmd: u8) u8 {
    // 错误帧：保留请求的地址宽度，user 固定 2 字节，长度域清零
    return (cmd & cmd_addr_mask) | (size_2 << cmd_user_pos);
}

pub fn crc16(data: []const u8) u16 {
    var crc: u16 = 0xFFFF;
    for (data) |b| {
        crc ^= b;
        var i: u4 = 0;
        while (i < 8) : (i += 1) {
            if (crc & 1 != 0) crc = (crc >> 1) ^ 0xA001 else crc >>= 1;
        }
    }
    return crc;
}

pub fn crc32(data: []const u8) u32 {
    var crc: u32 = 0xFFFFFFFF;
    for (data) |b| {
        crc ^= b;
        var i: u4 = 0;
        while (i < 8) : (i += 1) {
            const mask: u32 = if (crc & 1 != 0) 0xEDB88320 else 0;
            crc = (crc >> 1) ^ mask;
        }
    }
    return crc ^ 0xFFFFFFFF;
}

fn txCrcBytes(ls: u32) u32 {
    if (ls == 4) return if (feat_crc32 and feat_long) crc32_bytes else 0;
    return if (feat_crc16) crc16_bytes else 0;
}

fn frameFingerprint(data: []const u8) u32 {
    if (feat_crc32) return crc32(data);
    if (feat_crc16) return crc16(data);
    var h: u32 = 2166136261;
    for (data) |b| {
        h ^= b;
        h *%= 16777619;
    }
    return h;
}

fn unsupportedFeature(proto: u8, cmd: u8) bool {
    if (!feat_addr and addrWidth(cmd) != 0) return true;
    if (!feat_src and (proto & proto_m_s) != 0) return true;
    if (!feat_echo and (proto & proto_echo) != 0) return true;
    if (!feat_long and lenWidth(cmd) == 4) return true;
    if (!feat_crc16 and (proto & proto_crc) != 0 and lenWidth(cmd) != 4) return true;
    if (!feat_crc32 and (proto & proto_crc) != 0 and lenWidth(cmd) == 4) return true;
    return false;
}

// ---------------- Node ----------------

pub const Node = struct {
    cfg: Config,

    st: State = .h1,
    pos: usize = 0,
    need: u32 = 0,
    value: u32 = 0,
    data_len: u32 = 0,
    addr_size: u32 = 0,
    user_size: u32 = 0,
    len_size: u32 = 0,
    proto_ctrl: u8 = 0,
    cmd_ctrl: u8 = 0,
    frame: Frame = .{},

    in_cb: bool = false,
    rx_dirty: bool = false,
    last_rx_ms: u32 = 0,
    tick_ms: u32 = 0,
    stat: Stats = .{},

    binds: [bind_slots]CmdBind = @splat(.{}),
    bind_cnt: usize = 0,
    err_binds: [err_slots]ErrBind = @splat(.{}),
    err_cnt: usize = 0,

    txns: [req_slots]Txn = @splat(.{}),

    dup_valid: bool = false,
    dup_crc: u32 = 0,
    dup_tick: u32 = 0,
    dup_len: usize = 0,

    pub fn init(cfg: Config) Error!Node {
        if (cfg.tx_buf.len < tx_min or cfg.rx_buf.len < rx_min) return Error.BadArg;
        if (cfg.addr > addr_max or cfg.dst > addr_max) return Error.BadArg;
        if (cfg.write == null) return Error.NoWrite;

        var n = Node{ .cfg = cfg };
        if (n.cfg.timeout == 0) n.cfg.timeout = timeout_ms;
        if (n.cfg.retry_budget == 0) n.cfg.retry_budget = retry_budget_ms;
        if (n.cfg.retry_budget < n.cfg.timeout) n.cfg.retry_budget = n.cfg.timeout;
        if (!feat_crc16 and !feat_crc32) n.cfg.require_crc = false;
        return n;
    }

    pub fn stats(self: *const Node) Stats {
        return self.stat;
    }

    // ---- 绑定 ----

    pub fn bind(self: *Node, cmd: u8, f: CmdFn, ctx: ?*anyopaque) Error!void {
        if ((cmd & cmd_reserved_mask) != 0) return Error.BadArg;

        for (self.binds[0..self.bind_cnt]) |*b| {
            if (b.cmd == cmd) {
                b.f = f;
                b.ctx = ctx;
                return;
            }
        }
        if (self.bind_cnt >= bind_slots) return Error.NoSpace;
        self.binds[self.bind_cnt] = .{ .cmd = cmd, .f = f, .ctx = ctx };
        self.bind_cnt += 1;
    }

    pub fn bindError(self: *Node, code: u8, f: ErrorFn, ctx: ?*anyopaque) Error!void {
        for (self.err_binds[0..self.err_cnt]) |*b| {
            if (b.code == code) {
                b.f = f;
                b.ctx = ctx;
                return;
            }
        }
        if (self.err_cnt >= err_slots) return Error.NoSpace;
        self.err_binds[self.err_cnt] = .{ .code = code, .f = f, .ctx = ctx };
        self.err_cnt += 1;
    }

    // ---- 帧长预判 ----

    pub fn frameLen(data: []const u8) i64 {
        if (data.len < head_bytes + ctrl_bytes) return -1;
        if (data[0] != head1 or data[1] != head2) return -1;
        const proto = data[2];
        const cmd = data[3];
        if ((proto & proto_reserved_mask) != 0 or (cmd & cmd_reserved_mask) != 0) return -1;
        if (unsupportedFeature(proto, cmd)) return -1;

        const aw = addrWidth(cmd);
        const uw = userWidth(cmd);
        const lw = lenWidth(cmd);
        if ((proto & proto_m_s) != 0 and aw == 0) return -1;

        var need: u64 = head_bytes + ctrl_bytes;
        if ((proto & proto_echo) != 0) need += 2;
        if (aw != 0) need += aw;
        if ((proto & proto_m_s) != 0) need += aw;
        need += uw;

        if (data.len < need + lw) return -1;
        var ulen: u32 = 0;
        var i: u32 = 0;
        while (i < lw) : (i += 1) {
            ulen |= @as(u32, data[@intCast(need + i)]) << @as(u5, @intCast(8 * i));
        }
        if (@as(u64, ulen) > 0xFFFFFFFF - need - lw) return -1;
        need += lw + ulen;
        if ((proto & proto_crc) != 0) need += crcBytes(lw);
        if (need > 0x7FFFFFFF) return -1;
        return @intCast(need);
    }

    // ---- 编码 ----

    fn encode(self: *Node, proto_in: u8, cmd_in: u8, dst: u32, src: u32, user: u32, echo_value: u16, data: []const u8) Error!usize {
        var proto = proto_in;
        var cmd = cmd_in;
        if ((proto & proto_reserved_mask) != 0 or (cmd & cmd_reserved_mask) != 0) return Error.BadArg;

        if (!feat_addr) cmd &= ~cmd_addr_mask;
        if (!feat_src) proto &= ~proto_m_s;
        if (!feat_echo) proto &= ~proto_echo;
        if (!feat_long and lenWidth(cmd) == 4) return Error.Disabled;

        const aw = addrWidth(cmd);
        const uw = userWidth(cmd);
        const lw = lenWidth(cmd);
        const echo_n: u32 = if ((proto & proto_echo) != 0) 2 else 0;
        const dlen: u32 = @intCast(data.len);
        if (!valueFits(user, uw) or !valueFits(dlen, lw)) return Error.BadArg;
        if (aw != 0 and (!valueFits(dst, aw) or !valueFits(src, aw))) return Error.BadArg;

        var crc_n: u32 = 0;
        if ((proto & proto_crc) != 0) {
            crc_n = txCrcBytes(lw);
            if (crc_n == 0) proto &= ~proto_crc;
        }

        const total: u64 = head_bytes + ctrl_bytes + echo_n + aw +
            (if ((proto & proto_m_s) != 0) aw else 0) + uw + lw + dlen + crc_n;
        if (total > self.cfg.tx_buf.len) return Error.NoSpace;

        const p = self.cfg.tx_buf;
        var i: usize = 0;
        p[i] = head1;
        i += 1;
        p[i] = head2;
        i += 1;
        p[i] = proto;
        i += 1;
        p[i] = cmd;
        i += 1;
        if (echo_n != 0) {
            putLe(p[i..], echo_value, 2);
            i += 2;
        }
        if (aw != 0) {
            putLe(p[i..], dst, aw);
            i += @intCast(aw);
        }
        if ((proto & proto_m_s) != 0) {
            putLe(p[i..], src, aw);
            i += @intCast(aw);
        }
        if (uw != 0) {
            putLe(p[i..], user, uw);
            i += @intCast(uw);
        }
        if (lw != 0) {
            putLe(p[i..], dlen, lw);
            i += @intCast(lw);
        }
        if (data.len != 0) {
            @memcpy(p[i .. i + data.len], data);
            i += data.len;
        }
        if (crc_n != 0) {
            if (lw == 4) {
                putLe(p[i..], crc32(p[0..i]), crc32_bytes);
            } else {
                putLe(p[i..], crc16(p[0..i]), crc16_bytes);
            }
            i += @intCast(crc_n);
        }
        return i;
    }

    // ---- 解码状态机 ----

    fn rxReset(self: *Node) void {
        self.st = .h1;
        self.pos = 0;
        self.need = 0;
        self.value = 0;
        self.data_len = 0;
        self.addr_size = 0;
        self.user_size = 0;
        self.len_size = 0;
        self.proto_ctrl = 0;
        self.cmd_ctrl = 0;
    }

    fn rxCrcBytes(self: *const Node) u32 {
        return if ((self.proto_ctrl & proto_crc) != 0) crcBytes(self.len_size) else 0;
    }

    fn goCrc(self: *Node) void {
        if ((self.proto_ctrl & proto_crc) != 0) {
            self.st = .crc;
            self.need = self.rxCrcBytes();
            self.value = 0;
        } else {
            self.st = .done;
        }
    }

    fn goData(self: *Node) bool {
        const tail = self.rxCrcBytes();
        const room = self.cfg.rx_buf.len - self.pos;
        self.frame.data = &.{};
        if (room < tail or self.data_len > room - tail) {
            self.st = .h1;
            return false;
        }
        if (self.data_len != 0) {
            const n: usize = @intCast(self.data_len);
            self.frame.data = self.cfg.rx_buf[self.pos .. self.pos + n];
            self.st = .data;
            self.need = self.data_len;
        } else {
            self.goCrc();
        }
        return true;
    }

    fn goLen(self: *Node) bool {
        if (self.len_size != 0) {
            self.st = .len;
            self.need = self.len_size;
            self.value = 0;
            return true;
        }
        self.data_len = 0;
        return self.goData();
    }

    fn goUser(self: *Node) bool {
        if (self.user_size != 0) {
            self.st = .user;
            self.need = self.user_size;
            self.value = 0;
            return true;
        }
        self.frame.user = 0;
        return self.goLen();
    }

    fn goSrc(self: *Node) bool {
        if ((self.proto_ctrl & proto_m_s) != 0 and self.addr_size != 0) {
            self.st = .src;
            self.need = self.addr_size;
            self.value = 0;
            return true;
        }
        self.frame.src = 0;
        return self.goUser();
    }

    fn goDst(self: *Node) bool {
        if (self.addr_size != 0) {
            self.st = .dst;
            self.need = self.addr_size;
            self.value = 0;
            return true;
        }
        return self.goSrc();
    }

    fn goEcho(self: *Node) bool {
        if ((self.proto_ctrl & proto_echo) != 0) {
            self.st = .echo;
            self.need = 2;
            self.value = 0;
            return true;
        }
        return self.goDst();
    }

    fn rxByte(self: *Node, b: u8) Step {
        if (self.st == .h1) {
            if (b != head1) return .more;
            if (self.cfg.rx_buf.len < rx_min) return .fail;
            self.pos = 0;
            self.cfg.rx_buf[self.pos] = b;
            self.pos += 1;
            self.st = .h2;
            return .more;
        }

        if (self.pos >= self.cfg.rx_buf.len) return .over;
        self.cfg.rx_buf[self.pos] = b;
        self.pos += 1;

        if (self.st != .h2 and self.st != .proto and self.st != .cmd and self.need == 0) {
            self.st = .h1;
            return .fail;
        }

        switch (self.st) {
            .h2 => {
                if (b != head2) return .fail;
                self.st = .proto;
            },
            .proto => {
                if ((b & proto_reserved_mask) != 0) return .fail;
                if (self.cfg.require_crc and (b & proto_crc) == 0) return .fail;
                self.proto_ctrl = b;
                self.frame.proto_ctrl = b;
                self.frame.echo = (b & proto_echo) != 0;
                self.frame.is_error = (b & proto_type) != 0;
                self.st = .cmd;
            },
            .cmd => {
                if ((b & cmd_reserved_mask) != 0) return .fail;
                if (unsupportedFeature(self.proto_ctrl, b)) return .unsupported;
                self.cmd_ctrl = b;
                self.addr_size = addrWidth(b);
                self.user_size = userWidth(b);
                self.len_size = lenWidth(b);
                self.frame.cmd_ctrl = b;
                self.frame.user = 0;
                self.frame.echo_value = 0;
                self.frame.dst = 0;
                self.frame.src = 0;
                self.frame.data = &.{};
                self.data_len = 0;
                if (!self.goEcho()) return .over;
            },
            .echo => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (2 - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    self.frame.echo_value = @truncate(self.value);
                    if (!self.goDst()) return .over;
                }
            },
            .dst => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (self.addr_size - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    self.frame.dst = self.value;
                    if (!self.goSrc()) return .over;
                }
            },
            .src => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (self.addr_size - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    self.frame.src = self.value;
                    if (!self.goUser()) return .over;
                }
            },
            .user => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (self.user_size - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    self.frame.user = self.value;
                    if (!self.goLen()) return .over;
                }
            },
            .len => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (self.len_size - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    self.data_len = self.value;
                    if (!self.goData()) return .over;
                }
            },
            .data => {
                self.need -= 1;
                if (self.need == 0) self.goCrc();
            },
            .crc => {
                const width = self.rxCrcBytes();
                const crc_len: usize = self.pos - @as(usize, width);
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (width - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    var ok: bool = undefined;
                    if (feat_crc32 and feat_crc16) {
                        ok = if (width == crc32_bytes)
                            crc32(self.cfg.rx_buf[0..crc_len]) == self.value
                        else
                            crc16(self.cfg.rx_buf[0..crc_len]) == @as(u16, @truncate(self.value));
                    } else if (feat_crc32) {
                        ok = crc32(self.cfg.rx_buf[0..crc_len]) == self.value;
                    } else if (feat_crc16) {
                        ok = crc16(self.cfg.rx_buf[0..crc_len]) == @as(u16, @truncate(self.value));
                    } else {
                        ok = false;
                    }
                    if (!ok) return .fail;
                    self.st = .done;
                }
            },
            .done => {},
            .h1 => unreachable,
        }
        return if (self.st == .done) .frame else .more;
    }

    fn rxResync(self: *Node) usize {
        var end = self.pos;
        var tries: u32 = 0;
        var frames: usize = 0;

        while (tries < self.cfg.resync_tries and end >= head_bytes) {
            var start: usize = 0;
            tries += 1;
            var k: usize = 1;
            while (k + 1 < end) : (k += 1) {
                if (self.cfg.rx_buf[k] == head1 and self.cfg.rx_buf[k + 1] == head2) {
                    start = k;
                    break;
                }
            }
            if (start == 0) break;

            self.rxReset();
            var r: Step = .more;
            k = start;
            while (k < end) : (k += 1) {
                r = self.rxByte(self.cfg.rx_buf[k]);
                if (r != .more) break;
            }
            self.stat.resync += 1;

            if (r == .frame) {
                self.handleFrame();
                self.rxReset();
                self.stat.frames += 1;
                frames += 1;
                return frames;
            }
            if (r == .more) return frames;
            end = self.pos;
        }
        self.rxReset();
        return frames;
    }

    // ---- 分发 ----

    fn findBind(self: *Node, cmd: u8) ?*CmdBind {
        for (self.binds[0..self.bind_cnt]) |*b| {
            if (b.cmd == cmd) return b;
        }
        return null;
    }

    fn findErr(self: *Node, code: u8) ?*ErrBind {
        for (self.err_binds[0..self.err_cnt]) |*b| {
            if (b.code == code) return b;
        }
        return null;
    }

    fn emitError(self: *Node, code: u8) void {
        var b = self.findErr(code);
        if (b == null) b = self.findErr(Err.any);
        if (b) |eb| {
            if (eb.f) |f| {
                self.in_cb = true;
                f(self, code, eb.ctx);
                self.in_cb = false;
            }
        }
    }

    fn findTxn(self: *Node, echo_value: u16) ?*Txn {
        for (&self.txns) |*t| {
            if (t.active and t.echo_value == echo_value) return t;
        }
        return null;
    }

    fn writeFrame(self: *Node, len: usize) void {
        if (self.cfg.write) |w| {
            self.in_cb = true;
            w(self.cfg.ctx, self.cfg.tx_buf[0..len]);
            self.in_cb = false;
        }
    }

    fn cacheReply(self: *Node, len: usize) void {
        if (self.cfg.dup_buf) |buf| {
            if (len != 0 and len <= buf.len) {
                @memcpy(buf[0..len], self.cfg.tx_buf[0..len]);
                self.dup_len = len;
                self.dup_tick = self.tick_ms;
                self.dup_valid = true;
            }
        }
    }

    fn replyProtoOf(req_proto: u8) u8 {
        return req_proto & (proto_m_s | proto_crc | proto_echo);
    }

    fn replyDst(self: *const Node, req: *const Frame, proto: u8, cmd: u8) u32 {
        if (addrWidth(cmd) == 0) return 0;
        var d: u32 = if ((proto & proto_m_s) != 0) req.src else self.cfg.addr;
        if (d == 0) d = req.dst;
        return d;
    }

    fn sendOkReply(self: *Node, req: *const Frame, resp: *const Response) void {
        const proto = replyProtoOf(req.proto_ctrl);
        const cmd: u8 = if (resp.cmd_ctrl != 0) resp.cmd_ctrl else req.cmd_ctrl;
        const total = self.encode(proto, cmd, self.replyDst(req, proto, cmd), self.cfg.addr, resp.user, req.echo_value, resp.data) catch return;
        self.writeFrame(total);
        self.cacheReply(total);
    }

    fn sendErrorReply(self: *Node, req: *const Frame, code: u8) void {
        const proto = replyProtoOf(req.proto_ctrl) | proto_type;
        const cmd = errorCmdFor(req.cmd_ctrl);
        const total = self.encode(proto, cmd, self.replyDst(req, proto, cmd), self.cfg.addr, @as(u32, code), req.echo_value, &.{}) catch return;
        self.writeFrame(total);
        self.cacheReply(total);
    }

    fn handleFrame(self: *Node) void {
        const f = self.frame;
        const crc_len: usize = self.pos - @as(usize, self.rxCrcBytes());
        const fp = frameFingerprint(self.cfg.rx_buf[0..crc_len]);

        // 事务匹配优先于从机地址过滤：
        // 单地址总线模式下应答携带的是从机自身地址，不是主机地址，
        // 主机必须先按回传值认领应答，不能拿它和本机地址比较。
        const t: ?*Txn = if ((f.proto_ctrl & proto_echo) != 0)
            self.findTxn(f.echo_value)
        else
            null;

        if (f.is_error) {
            const code: u8 = if (f.user <= 0xFF) @intCast(f.user) else Err.unspec;
            if (t) |tx| {
                tx.active = false;
                self.emitError(code);
                return;
            }
            if (self.addr_size != 0 and (self.cfg.addr == 0 or f.dst != self.cfg.addr))
                return;
            self.emitError(code);
            return;
        }

        if (t) |tx| {
            const cb = tx.on_resp;
            const ctx = tx.ctx;
            tx.active = false;
            if (cb) |fnp| {
                self.in_cb = true;
                fnp(self, &f, ctx);
                self.in_cb = false;
            }
            return;
        }

        // 从机地址过滤：地址不匹配静默丢弃，不应答、不回错误帧。
        // addr_size=0 表示点对点直连，没有地址可过滤。
        if (self.addr_size != 0 and (self.cfg.addr == 0 or f.dst != self.cfg.addr))
            return;

        if (self.dup_valid and fp == self.dup_crc and self.dup_len != 0 and
            (self.tick_ms -% self.dup_tick) < dedup_ms)
        {
            self.writeFrame(self.dup_len);
            return;
        }

        if (self.findBind(f.cmd_ctrl)) |b| {
            var resp = Response{};
            const fnp = b.f orelse return;
            const ctx = b.ctx;
            self.in_cb = true;
            const code = fnp(self, &f, &resp, ctx);
            self.in_cb = false;
            const oc: u8 = if (resp.cmd_ctrl != 0) resp.cmd_ctrl else f.cmd_ctrl;
            if (code != Err.none) {
                self.sendErrorReply(&f, code);
            } else if (!valueFits(@as(u32, @intCast(resp.data.len)), lenWidth(oc)) or
                !valueFits(resp.user, userWidth(oc)))
            {
                self.sendErrorReply(&f, Err.length);
            } else {
                self.sendOkReply(&f, &resp);
            }
        } else {
            self.sendErrorReply(&f, Err.unknown_cmd);
        }

        self.dup_crc = fp;
    }

    // ---- 发送 ----

    fn submit(
        self: *Node,
        dst: u32,
        proto: u8,
        cmd: u8,
        user: u32,
        echo_value: u16,
        data: []const u8,
        tracked: bool,
        on_resp: ?ReplyFn,
        ctx: ?*anyopaque,
    ) Error!void {
        if (self.cfg.write == null) return Error.NoWrite;
        if ((proto & (proto_reserved_mask | proto_type)) != 0 or (cmd & cmd_reserved_mask) != 0)
            return Error.BadArg;
        if (!feat_long and lenWidth(cmd) == 4) return Error.Disabled;
        const dlen: u32 = @intCast(data.len);
        if (!valueFits(user, userWidth(cmd)) or !valueFits(dlen, lenWidth(cmd)))
            return Error.BadArg;
        if (tracked and (proto & proto_echo) == 0) return Error.BadArg;

        const d: u32 = if (dst != 0) dst else self.cfg.dst;
        if (d > addr_max) return Error.BadArg;

        // 双地址模式必须同时有目标地址和本机源地址
        if (feat_src and (proto & proto_m_s) != 0 and
            (addrWidth(cmd) == 0 or self.cfg.addr == 0))
            return Error.BadArg;

        // 单地址总线：多从机可能同时应答，主机必须串行。
        // 双地址交换模式由交换设备串行桥接，允许并行登记。
        if (feat_addr and addrWidth(cmd) != 0 and (proto & proto_m_s) == 0) {
            for (&self.txns) |*t| {
                if (t.active) return Error.TxBusy;
            }
        }

        var slot: ?*Txn = null;
        if (tracked) {
            if (self.findTxn(echo_value) != null) return Error.TxBusy;
            for (&self.txns) |*t| {
                if (!t.active) {
                    slot = t;
                    break;
                }
            }
            if (slot == null) return Error.NoSpace;
        }

        const total = try self.encode(proto, cmd, d, self.cfg.addr, user, echo_value, data);

        if (tracked) {
            slot.?.* = .{
                .active = true,
                .req_proto = proto,
                .req_cmd = cmd,
                .req_user = user,
                .echo_value = echo_value,
                .on_resp = on_resp,
                .ctx = ctx,
                .dst = d,
                .src = self.cfg.addr,
                .data = data,
            };
        }
        self.writeFrame(total);
    }

    pub fn send(self: *Node, dst: u32, proto: u8, cmd: u8, user: u32, echo_value: u16, data: []const u8) Error!void {
        return self.submit(dst, proto, cmd, user, echo_value, data, false, null, null);
    }

    pub fn request(
        self: *Node,
        dst: u32,
        proto: u8,
        cmd: u8,
        user: u32,
        echo_value: u16,
        data: []const u8,
        on_resp: ReplyFn,
        ctx: ?*anyopaque,
    ) Error!void {
        return self.submit(dst, proto, cmd, user, echo_value, data, true, on_resp, ctx);
    }

    pub fn abortReq(self: *Node, echo_value: u16) void {
        if (self.findTxn(echo_value)) |t| t.active = false;
    }

    // ---- 驱动 ----

    pub fn feed(self: *Node, data: []const u8) usize {
        if (self.in_cb) return 0;
        var frames: usize = 0;
        var reported = false;
        self.rx_dirty = true;

        for (data) |b| {
            switch (self.rxByte(b)) {
                .frame => {
                    self.handleFrame();
                    self.rxReset();
                    self.stat.frames += 1;
                    frames += 1;
                },
                .unsupported => {
                    self.stat.unsupported += 1;
                    if (!reported) {
                        reported = true;
                        self.emitError(Err.unsupported);
                    }
                },
                .fail => {
                    self.stat.bad += 1;
                    frames += self.rxResync();
                    if (!reported) {
                        reported = true;
                        self.emitError(Err.frame);
                    }
                },
                .over => {
                    self.stat.drop += 1;
                    frames += self.rxResync();
                    if (!reported) {
                        reported = true;
                        self.emitError(Err.frame);
                    }
                },
                .more => {},
            }
        }
        return frames;
    }

    pub fn poll(self: *Node, now_ms: u32) void {
        if (self.in_cb) return;
        self.tick_ms = now_ms;
        if (self.rx_dirty) {
            self.last_rx_ms = now_ms;
            self.rx_dirty = false;
        }
        if (self.st != .h1 and self.cfg.frame_idle != 0 and
            (now_ms -% self.last_rx_ms) >= self.cfg.frame_idle)
        {
            self.rxReset();
            self.stat.drop += 1;
        }

        for (&self.txns) |*t| {
            if (!t.active) continue;
            if (!t.timer_valid) {
                t.start_ms = now_ms;
                t.timer_ms = now_ms;
                t.timer_valid = true;
                continue;
            }
            if ((now_ms -% t.timer_ms) < self.cfg.timeout) continue;
            if ((now_ms -% t.start_ms) >= self.cfg.retry_budget) {
                t.active = false;
                self.emitError(Err.timeout);
                continue;
            }
            const total = self.encode(t.req_proto, t.req_cmd, t.dst, t.src, t.req_user, t.echo_value, t.data) catch continue;
            self.writeFrame(total);
            t.retry += 1;
            t.timer_ms = now_ms;
        }
    }

    pub fn busy(self: *const Node) bool {
        for (self.txns) |t| {
            if (t.active) return true;
        }
        return false;
    }

    pub fn abort(self: *Node) void {
        for (&self.txns) |*t| t.active = false;
    }
};

// ---------------- 测试 ----------------

const EV: u16 = 0x1234;

test "crc 基准与编码格式" {
    try std.testing.expectEqual(@as(u16, 0x4B37), crc16("123456789"));
    try std.testing.expectEqual(@as(u32, 0xCBF43926), crc32("123456789"));

    var f = Fixture{};
    try f.init(0, 0, false);
    try f.node.send(0, proto_echo, 0x10, 5, EV, &.{});
    try std.testing.expect(eqHex(f.ctx.out[0..f.ctx.len], "AF 55 20 10 34 12 05"));

    f.ctx.clear();
    try f.init(1, 0, false);
    try f.node.send(0xA5, proto_m_s | proto_echo, 0x90, 5, EV, &.{});
    try std.testing.expect(eqHex(f.ctx.out[0..f.ctx.len], "AF 55 A0 90 34 12 A5 00 01 00 05"));

    f.ctx.clear();
    try f.init(0, 0, false);
    const one = [1]u8{0x00};
    try f.node.send(0, proto_echo | proto_crc, 0x14, 5, EV, &one);
    try std.testing.expect(eqHex(f.ctx.out[0..f.ctx.len], "AF 55 60 14 34 12 05 01 00 B0 3B"));

    // 最小帧
    f.ctx.clear();
    try f.init(0, 0, false);
    try f.node.send(0, 0, 0, 0, 0, &.{});
    try std.testing.expect(eqHex(f.ctx.out[0..f.ctx.len], "AF 55 00 00"));
}

test "帧头 AF 55 与坏帧" {
    var f = Fixture{};
    try f.init(0, 0, false);
    try std.testing.expectEqual(@as(usize, 0), f.node.feed("\xAF\x00"));
    try std.testing.expectEqual(@as(usize, 0), f.node.feed("\xAF\x54\x20\x10\x05"));
    const st = f.node.stats();
    try std.testing.expect(st.bad == 2 and st.frames == 0);
}

test "命令键是 cmd_ctrl，user 是可变定宽数据，proto_ctrl 不参与；回传原样回填" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false);
    try f.node.bind(0x10, onCmd, null);
    _ = f.node.feed("\xAF\x55\x20\x10\x34\x12\x05");
    try std.testing.expect(g_cmd_cnt == 1 and g_user == 5 and g_proto == proto_echo and g_echo == EV);
    f.ctx.clear();
    _ = f.node.feed("\xAF\x55\x00\x10\x05");
    try std.testing.expect(g_cmd_cnt == 2 and g_proto == 0);
    // 同一 cmd_ctrl、不同 user 值：仍然命中同一绑定，user 只作为数据下发
    f.ctx.clear();
    _ = f.node.feed("\xAF\x55\x20\x10\x34\x12\xFF");
    try std.testing.expect(g_cmd_cnt == 3 and g_user == 0xFF);
}

test "不同 cmd_ctrl 触发不同处理，与 user 取值无关" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false);
    try f.node.bind(0x10, onCmd, null);
    try f.node.bind(0x20, onCmdB, null);
    _ = f.node.feed("\xAF\x55\x20\x10\x34\x12\x05");
    try std.testing.expect(g_cmd_cnt == 1 and !g_second);
    _ = f.node.feed("\xAF\x55\x20\x20\x34\x12\x05\x00");
    try std.testing.expect(g_second and g_cmd_cnt == 1);
}

test "未绑定自动生成错误消息，带错误 type 与原回传" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false);
    try f.node.bind(0x10, onCmd, null);
    _ = f.node.feed("\xAF\x55\x20\x20\x34\x12\x05\x00");
    try std.testing.expect(eqHex(f.ctx.out[0..f.ctx.len], "AF 55 30 20 34 12 01 00"));
}

test "回调返回错误码自动生成错误帧；成功应答回传原样回填" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false);
    g_ret = Err.param;
    try f.node.bind(0x14, onCmd, null);
    _ = f.node.feed("\xAF\x55\x20\x14\x34\x12\x05\x01\x00");
    try std.testing.expect(eqHex(f.ctx.out[0..f.ctx.len], "AF 55 30 20 34 12 02 00"));

    resetCounters();
    var f2 = Fixture{};
    try f2.init(0, 0, false);
    try f2.node.bind(0x14, onCmdData, null);
    _ = f2.node.feed("\xAF\x55\x20\x14\x34\x12\x05\x01\x00");
    try std.testing.expect(eqHex(f2.ctx.out[0..f2.ctx.len], "AF 55 20 14 34 12 09 01 AA"));
}

test "应答 cmd_ctrl 可以与请求不同" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false);
    try f.node.bind(0x14, onCmdAlt, null);
    _ = f.node.feed("\xAF\x55\x20\x14\x34\x12\x05\x01\x00");
    try std.testing.expect(eqHex(f.ctx.out[0..f.ctx.len], "AF 55 20 24 34 12 01 02 01 BB"));
}

test "主机 request 成功与错误分流" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false);
    try f.node.bindError(Err.param, onError, null);
    try f.node.request(0, proto_echo, 0x10, 5, EV, &.{}, onReply, null);
    _ = f.node.feed("\xAF\x55\x20\x14\x34\x12\x05\x01\xAA");
    try std.testing.expect(g_reply_cnt == 1 and g_reply_user == 5 and g_echo == EV and !f.node.busy());

    resetCounters();
    var f2 = Fixture{};
    try f2.init(0, 0, false);
    try f2.node.bindError(Err.param, onError, null);
    try f2.node.request(0, proto_echo, 0x10, 5, EV, &.{}, onReply, null);
    _ = f2.node.feed("\xAF\x55\x30\x20\x34\x12\x02\x00");
    try std.testing.expect(g_reply_cnt == 0 and g_err_cnt == 1 and g_err_code == Err.param);
    try std.testing.expect(!f2.node.busy());
}

test "request 必须开回传位；回传值不符不回调" {
    var f = Fixture{};
    try f.init(0, 0, false);
    try std.testing.expectError(Error.BadArg, f.node.request(0, 0, 0x10, 5, EV, &.{}, onReply, null));
    try f.node.request(0, proto_echo, 0x10, 5, EV, &.{}, onReply, null);
    _ = f.node.feed("\xAF\x55\x20\x14\x78\x56\x05\x01\xAA");
    try std.testing.expect(g_reply_cnt == 0 and f.node.busy());
}

test "事务忙、重发与 abort 按回传值" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false);
    try f.node.request(0, proto_echo, 0x10, 5, EV, &.{}, onReply, null);
    try std.testing.expectError(Error.TxBusy, f.node.request(0, proto_echo, 0x10, 5, EV, &.{}, onReply, null));
    const before = f.ctx.cnt;
    f.node.poll(10);
    f.node.poll(20);
    try std.testing.expect(f.ctx.cnt == before + 1);
    f.node.abortReq(EV);
    try std.testing.expect(!f.node.busy());
}

test "帧长预判与数据中的 AF 55" {
    try std.testing.expectEqual(@as(i64, 7), Node.frameLen("\xAF\x55\x20\x10\x34\x12\x05"));
    try std.testing.expectEqual(@as(i64, -1), Node.frameLen("\xAF\x55\x60\x14\x34\x12\x05"));
    try std.testing.expectEqual(@as(i64, 10), Node.frameLen("\xAF\x55\x20\x14\x34\x12\x05\x02"));

    var f = Fixture{};
    try f.init(0, 0, false);
    const frames = f.node.feed("\xAF\x55\x00\x04\x04\xAF\x55\x10\x05\xAF");
    try std.testing.expectEqual(@as(usize, 1), frames);
}

test "严格模式拒绝无 CRC 帧" {
    var f = Fixture{};
    try f.init(0, 0, false);
    f.node.cfg.require_crc = true;
    resetCounters();
    try f.node.bind(0x10, onCmd, null);
    _ = f.node.feed("\xAF\x55\x20\x10\x34\x12\x05");
    try std.testing.expect(g_cmd_cnt == 0);
}

test "从机地址过滤：只响应自身地址，错地址静默丢弃" {
    resetCounters();
    var f = Fixture{};
    try f.init(0xA5, 0, false);
    try f.node.bind(0x90, onCmd, null);

    _ = f.node.feed("\xAF\x55\x20\x90\x34\x12\xA6\x00\x05");
    try std.testing.expect(g_cmd_cnt == 0 and f.ctx.cnt == 0);

    _ = f.node.feed("\xAF\x55\x20\x90\x34\x12\xA5\x00\x05");
    try std.testing.expect(g_cmd_cnt == 1);
    try std.testing.expect(eqHex(f.ctx.out[0..f.ctx.len], "AF 55 20 90 34 12 A5 00 00"));
}

test "addr=0 的节点丢弃带地址帧" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false);
    try f.node.bind(0x90, onCmd, null);
    _ = f.node.feed("\xAF\x55\x20\x90\x34\x12\xA5\x00\x05");
    try std.testing.expect(g_cmd_cnt == 0 and f.ctx.cnt == 0);
}

test "主机按回传值认领带地址的应答与错误帧" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false);
    try f.node.bindError(Err.param, onError, null);

    try f.node.request(0xA5, proto_echo, 0x90, 5, EV, &.{}, onReply, null);
    _ = f.node.feed("\xAF\x55\x20\x90\x34\x12\xA5\x00\x05");
    try std.testing.expect(g_reply_cnt == 1 and !f.node.busy());

    resetCounters();
    try f.node.request(0xA5, proto_echo, 0x90, 5, EV, &.{}, onReply, null);
    _ = f.node.feed("\xAF\x55\x30\xA0\x34\x12\xA5\x00\x02\x00");
    try std.testing.expect(g_reply_cnt == 0 and g_err_cnt == 1 and g_err_code == Err.param);
    try std.testing.expect(!f.node.busy());
}

test "双地址请求与应答" {
    resetCounters();
    var f = Fixture{};
    try f.init(0x0100, 0, false);
    try f.node.send(0xA5, proto_m_s | proto_echo, 0x90, 5, EV, &.{});
    try std.testing.expect(eqHex(f.ctx.out[0..f.ctx.len], "AF 55 A0 90 34 12 A5 00 00 01 05"));

    resetCounters();
    var s = Fixture{};
    try s.init(0xA5, 0, false);
    try s.node.bind(0x90, onCmd, null);
    _ = s.node.feed("\xAF\x55\xA0\x90\x34\x12\xA5\x00\x00\x01\x05");
    try std.testing.expect(g_cmd_cnt == 1);
    try std.testing.expect(eqHex(s.ctx.out[0..s.ctx.len], "AF 55 A0 90 34 12 00 01 A5 00 00"));
}

test "带地址的错误帧固定 2 字节 user" {
    resetCounters();
    var f = Fixture{};
    try f.init(0xA5, 0, false);
    g_ret = Err.param;
    try f.node.bind(0x90, onCmd, null);
    _ = f.node.feed("\xAF\x55\x20\x90\x34\x12\xA5\x00\x05");
    try std.testing.expect(eqHex(f.ctx.out[0..f.ctx.len], "AF 55 30 A0 34 12 A5 00 02 00"));
}

test "m_s=1 需要 addr_size 与本机源地址" {
    try std.testing.expectEqual(@as(i64, -1), Node.frameLen("\xAF\x55\x80\x10"));

    var f = Fixture{};
    try f.init(0, 0, false);
    try std.testing.expectError(Error.BadArg, f.node.send(0xA5, proto_m_s | proto_echo, 0x90, 5, EV, &.{}));
    try std.testing.expectError(Error.BadArg, f.node.send(0xA5, proto_m_s | proto_echo, 0x10, 5, EV, &.{}));
}

test "单地址总线串行，双地址交换可并行" {
    var f = Fixture{};
    try f.init(0x0100, 0, false);
    try f.node.request(0xA5, proto_echo, 0x90, 5, 1, &.{}, onReply, null);
    try std.testing.expectError(Error.TxBusy, f.node.request(0xA6, proto_echo, 0x90, 5, 2, &.{}, onReply, null));

    f.node.abortReq(1);
    try f.node.request(0xA5, proto_m_s | proto_echo, 0x90, 5, 2, &.{}, onReply, null);
    try f.node.request(0xA6, proto_m_s | proto_echo, 0x90, 5, 3, &.{}, onReply, null);
    try std.testing.expect(f.node.busy());
}

const Ctx = struct {
    out: [512]u8 = undefined,
    len: usize = 0,
    cnt: usize = 0,

    fn clear(self: *Ctx) void {
        self.len = 0;
        self.cnt = 0;
    }

    fn write(ctx: ?*anyopaque, bytes: []const u8) void {
        const self: *Ctx = @ptrCast(@alignCast(ctx.?));
        @memcpy(self.out[self.len .. self.len + bytes.len], bytes);
        self.len += bytes.len;
        self.cnt += 1;
    }
};

const Fixture = struct {
    tx: [256]u8 = undefined,
    rx: [256]u8 = undefined,
    dup: [64]u8 = undefined,
    ctx: Ctx = .{},
    node: Node = undefined,

    fn init(self: *Fixture, addr: u32, dst: u32, dedup: bool) !void {
        var cfg = Config{
            .addr = addr,
            .dst = dst,
            .tx_buf = &self.tx,
            .rx_buf = &self.rx,
            .write = Ctx.write,
            .ctx = @ptrCast(&self.ctx),
        };
        if (dedup) cfg.dup_buf = &self.dup;
        self.node = try Node.init(cfg);
    }
};

var g_cmd_cnt: usize = 0;
var g_user: u32 = 0;
var g_second: bool = false;
var g_proto: u8 = 0;
var g_echo: u16 = 0;
var g_reply_cnt: usize = 0;
var g_reply_user: u32 = 0;
var g_err_cnt: usize = 0;
var g_err_code: u8 = 0;
var g_ret: u8 = Err.none;

fn resetCounters() void {
    g_cmd_cnt = 0;
    g_second = false;
    g_proto = 0;
    g_echo = 0;
    g_reply_cnt = 0;
    g_reply_user = 0;
    g_err_cnt = 0;
    g_err_code = 0;
    g_ret = Err.none;
}

fn onCmd(_: *Node, req: *const Frame, resp: *Response, _: ?*anyopaque) u8 {
    g_cmd_cnt += 1;
    g_user = req.user;
    g_proto = req.proto_ctrl;
    g_echo = req.echo_value;
    resp.cmd_ctrl = 0;
    resp.user = 0;
    resp.data = &.{};
    return g_ret;
}

fn onCmdB(_: *Node, req: *const Frame, resp: *Response, _: ?*anyopaque) u8 {
    g_second = true;
    g_echo = req.echo_value;
    resp.cmd_ctrl = 0;
    resp.user = 0;
    resp.data = &.{};
    return Err.none;
}

fn onCmdData(_: *Node, req: *const Frame, resp: *Response, _: ?*anyopaque) u8 {
    g_echo = req.echo_value;
    resp.cmd_ctrl = 0;
    resp.user = 9;
    resp.data = &[_]u8{0xAA};
    return Err.none;
}

fn onCmdAlt(_: *Node, req: *const Frame, resp: *Response, _: ?*anyopaque) u8 {
    g_echo = req.echo_value;
    resp.cmd_ctrl = 0x24;
    resp.user = 0x0201;
    resp.data = &[_]u8{0xBB};
    return Err.none;
}

fn onReply(_: *Node, f: *const Frame, _: ?*anyopaque) void {
    g_reply_cnt += 1;
    g_reply_user = f.user;
    g_echo = f.echo_value;
}

fn onError(_: *Node, code: u8, _: ?*anyopaque) void {
    g_err_cnt += 1;
    g_err_code = code;
}

fn eqHex(got: []const u8, hex: []const u8) bool {
    var want: [80]u8 = undefined;
    var n: usize = 0;
    var it = std.mem.tokenizeScalar(u8, hex, ' ');
    while (it.next()) |tok| {
        if (n >= want.len) return false;
        want[n] = std.fmt.parseInt(u8, tok, 16) catch return false;
        n += 1;
    }
    return n == got.len and std.mem.eql(u8, got, want[0..n]);
}
