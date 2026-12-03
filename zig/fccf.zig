//! FCCF v0.4 协议实现（Zig）
//!
//! 与 C 版 (c/src/fccf.c) 行为一致：可变长控制字节、3 字节地址、指令回显、
//! CRC16-Modbus、10 ms 单轮超时 / 50 ms 事务预算、从机去重。
//!
//! 接收处理按指令号绑定，每条绑定自带上下文指针：
//!     var node = try fccf.Node.init(.{ .addr = 1, .tx_buf = &tx, .rx_buf = &rx, .write = send });
//!     try node.bindCmd(5, onCmd5, &ctx5);          // 指令 5，无数据
//!     try node.bindCmdData(6, onCmd6, &ctx6);      // 指令 6，带数据
//!     node.bindData(onData, &ctxD);                // 裸数据帧
//!     try node.bindError(fccf.Err.timeout, onErr, &ctxE);
//!
//!     try node.sendCmd(0xA5, 5);                   // 只发指令
//!     try node.sendData(0xA5, bytes);              // 只发数据
//!     try node.sendCmdData(0xA5, 6, bytes);        // 指令 + 数据

const std = @import("std");

// ---------------- 协议常量 ----------------

pub const head_flag: u8 = 0xAF;
pub const addr_bytes: u32 = 3;

pub const ctrl_m_s: u8 = 0x80;
pub const ctrl_crc: u8 = 0x40;
pub const ctrl_echo: u8 = 0x20;
pub const ctrl_addr_en: u8 = 0x10;
pub const user_pos: u5 = 2;
pub const len_pos: u5 = 0;

pub const timeout_ms: u32 = 10;
pub const retry_budget_ms: u32 = 50;
pub const dedup_ms: u32 = retry_budget_ms + timeout_ms;

pub const addr_none: u32 = 0x000000;
pub const addr_max: u32 = 0xFFFFFE;
pub const addr_reserved: u32 = 0xFFFFFF;

/// 绑定表容量（编译期固定，无动态分配）
pub const cmd_slots: usize = 12;
pub const err_slots: usize = 6;

/// 错误绑定的兜底码
pub const err_any: u8 = 0xFF;

/// 应答错误码（回显应答数据域首字节）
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
};

pub const Error = error{
    BadArg,
    NoSpace,
    TxBusy,
    NoWrite,
};

/// "OK" / "ER" 的小端数值
const cmd_ok: u32 = 0x4B4F;
const cmd_er: u32 = 0x5245;

// ---------------- 类型 ----------------

pub const Frame = struct {
    src: u32 = 0,
    dst: u32 = 0,
    cmd: u32 = 0,
    echo: bool = false,
    data: []const u8 = &.{},
};

pub const Response = struct {
    code: u8 = Err.none,
    data: []const u8 = &.{},
};

pub const WriteFn = *const fn (ctx: ?*anyopaque, bytes: []const u8) void;

/// 指令处理：填 resp 即可，库负责组应答帧
pub const CmdFn = *const fn (n: *Node, req: *const Frame, resp: *Response, user: ?*anyopaque) void;
/// 裸数据帧处理（无指令），应答固定为 "OK"
pub const DataFn = *const fn (n: *Node, f: *const Frame, user: ?*anyopaque) void;
/// 应答到达
pub const ReplyFn = *const fn (n: *Node, f: *const Frame, user: ?*anyopaque) void;
/// 本地错误：坏帧 / 超时，code 为 Err.*
pub const ErrorFn = *const fn (n: *Node, code: u8, user: ?*anyopaque) void;

pub const Config = struct {
    addr: u32 = addr_none,
    dst: u32 = addr_none,
    crc: bool = true,
    echo: bool = true,
    timeout: u32 = timeout_ms,
    retry_budget: u32 = retry_budget_ms,
    tx_buf: []u8,
    rx_buf: []u8,
    dup_buf: ?[]u8 = null,
    write: ?WriteFn = null,
    ctx: ?*anyopaque = null,
};

const CmdBind = struct {
    cmd: u32 = 0,
    f: ?CmdFn = null,
    user: ?*anyopaque = null,
};

const ErrBind = struct {
    code: u8 = 0,
    f: ?ErrorFn = null,
    user: ?*anyopaque = null,
};

const State = enum { head, ctrl, dst, src, user, len, data, crc, done };

const Step = enum { more, frame, fail };

// ---------------- 工具 ----------------

fn putLe(buf: []u8, v: u32, nbytes: u32) void {
    var i: u32 = 0;
    while (i < nbytes) : (i += 1) {
        buf[i] = @truncate(v >> @as(u5, @intCast(8 * i)));
    }
}

fn widthCode(v: u32) u32 {
    if (v == 0) return 0;
    if (v <= 0xFF) return 1;
    if (v <= 0xFFFF) return 2;
    return 3; // 4 字节
}

fn widthBytes(code: u32) u32 {
    return if (code == 3) 4 else code;
}

/// CRC16-Modbus。返回值高字节即线上首字节（与 C 版 ModBusCRC16 一致），
/// 编码时按低字节先写，故帧尾 CRC 为高字节在前。
pub fn crc16(data: []const u8) u16 {
    var crc: u16 = 0xFFFF;
    for (data) |b| {
        crc ^= b;
        var i: u4 = 0;
        while (i < 8) : (i += 1) {
            if (crc & 1 != 0) crc = (crc >> 1) ^ 0xA001 else crc >>= 1;
        }
    }
    return @byteSwap(crc);
}

fn findBind(tbl: []CmdBind, cmd: u32) ?*CmdBind {
    for (tbl) |*b| {
        if (b.cmd == cmd) return b;
    }
    return null;
}

fn findErr(tbl: []ErrBind, code: u8) ?*ErrBind {
    for (tbl) |*b| {
        if (b.code == code) return b;
    }
    return null;
}

fn bindOne(tbl: *[cmd_slots]CmdBind, cnt: *usize, cmd: u32, f: CmdFn, user: ?*anyopaque) Error!void {
    if (findBind(tbl[0..cnt.*], cmd)) |b| {
        b.f = f;
        b.user = user;
        return;
    }
    if (cnt.* >= cmd_slots) return Error.NoSpace;
    tbl[cnt.*] = .{ .cmd = cmd, .f = f, .user = user };
    cnt.* += 1;
}

// ---------------- Node ----------------

pub const Node = struct {
    cfg: Config,

    st: State = .head,
    pos: u32 = 0,
    need: u32 = 0,
    value: u32 = 0,
    data_len: u32 = 0,
    data_start: u32 = 0,
    user_size: u32 = 0,
    len_size: u32 = 0,
    ctrl: u8 = 0,
    frame: Frame = .{},

    pending: bool = false,
    timer_valid: bool = false,
    pend_echo: bool = false,
    timer_ms: u32 = 0,
    start_ms: u32 = 0,
    retry: u32 = 0,
    tx_len: u32 = 0,
    tick_ms: u32 = 0,
    pend_cmd: u32 = 0,
    pend_dst: u32 = 0,

    dup_valid: bool = false,
    dup_crc: u16 = 0,
    dup_tick: u32 = 0,
    dup_len: u32 = 0,

    // 接收处理绑定
    cmd_binds: [cmd_slots]CmdBind = @splat(.{}),
    cmd_data_binds: [cmd_slots]CmdBind = @splat(.{}),
    cmd_cnt: usize = 0,
    cmd_data_cnt: usize = 0,
    data_fn: ?DataFn = null,
    data_user: ?*anyopaque = null,
    reply_fn: ?ReplyFn = null,
    reply_user: ?*anyopaque = null,
    err_binds: [err_slots]ErrBind = @splat(.{}),
    err_cnt: usize = 0,

    pub fn init(cfg: Config) Error!Node {
        if (cfg.tx_buf.len == 0 or cfg.rx_buf.len < 2) return Error.BadArg;
        if (cfg.addr > addr_max) return Error.BadArg;
        if (cfg.write == null) return Error.NoWrite;

        var n = Node{ .cfg = cfg };
        if (n.cfg.timeout == 0) n.cfg.timeout = timeout_ms;
        if (n.cfg.retry_budget == 0) n.cfg.retry_budget = retry_budget_ms;
        if (n.cfg.retry_budget < n.cfg.timeout) n.cfg.retry_budget = n.cfg.timeout;
        return n;
    }

    // ---- 接收处理绑定 ----

    /// 该指令不带数据时触发
    pub fn bindCmd(self: *Node, cmd: u32, f: CmdFn, user: ?*anyopaque) Error!void {
        if (cmd == 0) return Error.BadArg;
        try bindOne(&self.cmd_binds, &self.cmd_cnt, cmd, f, user);
    }

    /// 该指令带数据时触发
    pub fn bindCmdData(self: *Node, cmd: u32, f: CmdFn, user: ?*anyopaque) Error!void {
        if (cmd == 0) return Error.BadArg;
        try bindOne(&self.cmd_data_binds, &self.cmd_data_cnt, cmd, f, user);
    }

    /// 裸数据帧（无指令），不需要指令号
    pub fn bindData(self: *Node, f: DataFn, user: ?*anyopaque) void {
        self.data_fn = f;
        self.data_user = user;
    }

    /// 应答到达
    pub fn bindReply(self: *Node, f: ReplyFn, user: ?*anyopaque) void {
        self.reply_fn = f;
        self.reply_user = user;
    }

    /// 错误按码绑定；code = err_any 为兜底
    pub fn bindError(self: *Node, code: u8, f: ErrorFn, user: ?*anyopaque) Error!void {
        if (findErr(self.err_binds[0..self.err_cnt], code)) |b| {
            b.f = f;
            b.user = user;
            return;
        }
        if (self.err_cnt >= err_slots) return Error.NoSpace;
        self.err_binds[self.err_cnt] = .{ .code = code, .f = f, .user = user };
        self.err_cnt += 1;
    }

    // ---- 发送 ----

    /// 只发指令，不带数据段
    pub fn sendCmd(self: *Node, dst: u32, cmd: u32) Error!void {
        if (cmd == 0) return Error.BadArg;
        return self.sendRaw(dst, cmd, &.{});
    }

    /// 只发数据，无指令字段
    pub fn sendData(self: *Node, dst: u32, data: []const u8) Error!void {
        return self.sendRaw(dst, 0, data);
    }

    /// 指令 + 数据
    pub fn sendCmdData(self: *Node, dst: u32, cmd: u32, data: []const u8) Error!void {
        if (cmd == 0) return Error.BadArg;
        return self.sendRaw(dst, cmd, data);
    }

    /// 三档发送的公共实现：字段宽度按内容自动选择
    fn sendRaw(self: *Node, dst: u32, cmd: u32, data: []const u8) Error!void {
        if (self.pending) return Error.TxBusy;
        if (self.cfg.write == null) return Error.NoWrite;

        const d: u32 = if (dst != 0) dst else self.cfg.dst;
        if (d > addr_max) return Error.BadArg;
        const addr_en = d != 0;
        const with_src = addr_en and self.cfg.addr != 0;
        const echo = self.cfg.echo and cmd != 0;

        const total = try self.encode(addr_en, with_src, d, self.cfg.addr, cmd, echo, null, data);
        self.tx_len = total;
        self.pend_cmd = cmd;
        self.pend_dst = d;
        self.pend_echo = echo;
        self.pending = true;
        self.retry = 0;
        self.timer_valid = false;

        self.cfg.write.?(self.cfg.ctx, self.cfg.tx_buf[0..total]);
    }

    fn encode(
        self: *Node,
        addr_en: bool,
        with_src: bool,
        dst: u32,
        src: u32,
        cmd: u32,
        echo: bool,
        prefix: ?u8,
        data: []const u8,
    ) Error!u32 {
        const ulen: u32 = @intCast(data.len + @as(usize, if (prefix != null) 1 else 0));
        const uc = widthCode(cmd);
        const lc = widthCode(ulen);
        const us = widthBytes(uc);
        const ls = widthBytes(lc);
        const total: u32 = 2 + @as(u32, if (addr_en) addr_bytes else 0) +
            @as(u32, if (with_src) addr_bytes else 0) + us + ls + ulen +
            @as(u32, if (self.cfg.crc) 2 else 0);

        if (total > self.cfg.tx_buf.len) return Error.NoSpace;

        var ctrl: u8 = 0;
        if (with_src) ctrl |= ctrl_m_s;
        if (self.cfg.crc) ctrl |= ctrl_crc;
        if (echo and cmd != 0) ctrl |= ctrl_echo;
        if (addr_en) ctrl |= ctrl_addr_en;
        ctrl |= @as(u8, @intCast(uc)) << user_pos;
        ctrl |= @as(u8, @intCast(lc)) << len_pos;

        const p = self.cfg.tx_buf;
        var i: u32 = 0;
        p[i] = head_flag;
        i += 1;
        p[i] = ctrl;
        i += 1;
        if (addr_en) {
            putLe(p[i..], dst, addr_bytes);
            i += addr_bytes;
        }
        if (with_src) {
            putLe(p[i..], src, addr_bytes);
            i += addr_bytes;
        }
        if (us > 0) {
            putLe(p[i..], cmd, us);
            i += us;
        }
        if (ls > 0) {
            putLe(p[i..], ulen, ls);
            i += ls;
        }
        if (prefix) |c| {
            p[i] = c;
            i += 1;
        }
        if (data.len > 0) {
            @memcpy(p[i .. i + data.len], data);
            i += @intCast(data.len);
        }
        if (self.cfg.crc) {
            putLe(p[i..], crc16(p[0..i]), 2);
            i += 2;
        }
        return i;
    }

    // ---- 接收 ----

    fn rxReset(self: *Node) void {
        self.st = .head;
        self.pos = 0;
        self.need = 0;
        self.value = 0;
        self.data_len = 0;
        self.user_size = 0;
        self.len_size = 0;
        self.ctrl = 0;
    }

    fn goCrc(self: *Node) void {
        if (self.ctrl & ctrl_crc != 0) {
            self.st = .crc;
            self.need = 2;
            self.value = 0;
        } else {
            self.st = .done;
        }
    }

    fn goData(self: *Node) void {
        if (self.data_len > 0) {
            self.data_start = self.pos;
            self.st = .data;
            self.need = self.data_len;
        } else {
            self.goCrc();
        }
    }

    fn goLen(self: *Node) void {
        if (self.len_size > 0) {
            self.st = .len;
            self.need = self.len_size;
            self.value = 0;
        } else {
            self.data_len = 0;
            self.goData();
        }
    }

    fn goUser(self: *Node) void {
        if (self.user_size > 0) {
            self.st = .user;
            self.need = self.user_size;
            self.value = 0;
        } else {
            self.frame.cmd = 0;
            self.goLen();
        }
    }

    fn goSrc(self: *Node) void {
        if (self.ctrl & ctrl_m_s != 0) {
            self.st = .src;
            self.need = addr_bytes;
            self.value = 0;
        } else {
            self.frame.src = 0;
            self.goUser();
        }
    }

    fn rxByte(self: *Node, b: u8) Step {
        if (self.st == .head) {
            if (b != head_flag) return .more;
            self.pos = 0;
            self.cfg.rx_buf[self.pos] = b;
            self.pos += 1;
            self.st = .ctrl;
            return .more;
        }

        if (self.pos >= self.cfg.rx_buf.len) {
            self.rxReset();
            return .fail;
        }
        self.cfg.rx_buf[self.pos] = b;
        self.pos += 1;

        switch (self.st) {
            .ctrl => {
                self.ctrl = b;
                self.user_size = widthBytes(@intCast((b & (3 << user_pos)) >> user_pos));
                self.len_size = widthBytes(@intCast((b & (3 << len_pos)) >> len_pos));
                self.frame.echo = b & ctrl_echo != 0;
                self.frame.cmd = 0;
                self.frame.dst = 0;
                self.frame.src = 0;

                self.frame.data = &.{};
                self.data_len = 0;
                if (b & ctrl_addr_en != 0) {
                    self.st = .dst;
                    self.need = addr_bytes;
                    self.value = 0;
                } else {
                    self.goSrc();
                }
            },
            .dst => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (addr_bytes - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    self.frame.dst = self.value;
                    self.goSrc();
                }
            },
            .src => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (addr_bytes - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    self.frame.src = self.value;
                    self.goUser();
                }
            },
            .user => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (self.user_size - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    self.frame.cmd = self.value;
                    self.goLen();
                }
            },
            .len => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (self.len_size - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    self.data_len = self.value;
                    self.goData();
                }
            },
            .data => {
                self.need -= 1;
                if (self.need == 0) {
                    self.frame.data = self.cfg.rx_buf[self.data_start..self.pos];
                    self.goCrc();
                }
            },
            .crc => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (2 - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    const calc = crc16(self.cfg.rx_buf[0 .. self.pos - 2]);
                    if (calc != @as(u16, @truncate(self.value))) {
                        self.rxReset();
                        return .fail;
                    }
                    self.st = .done;
                }
            },
            else => {},
        }

        return if (self.st == .done) .frame else .more;
    }

    fn isReplyToMe(self: *Node, f: *const Frame) bool {
        if (!self.pending) return false;
        if (self.pend_echo) {
            if (!f.echo or f.cmd != self.pend_cmd) return false;
            if ((self.ctrl & ctrl_m_s != 0) and self.pend_dst != 0 and f.src != self.pend_dst) return false;
            return true;
        }
        return f.cmd == cmd_ok or f.cmd == cmd_er;
    }

    /// 指令分发：有数据先找"指令+数据"表，无数据先找"纯指令"表，再互为退路
    fn dispatchCmd(self: *Node, f: *const Frame, resp: *Response) void {
        const with_data = f.data.len > 0;
        const first = if (with_data)
            self.cmd_data_binds[0..self.cmd_data_cnt]
        else
            self.cmd_binds[0..self.cmd_cnt];
        const second = if (with_data)
            self.cmd_binds[0..self.cmd_cnt]
        else
            self.cmd_data_binds[0..self.cmd_data_cnt];

        const b = findBind(first, f.cmd) orelse findBind(second, f.cmd);
        if (b) |bb| {
            if (bb.f) |fun| fun(self, f, resp, bb.user);
        } else {
            resp.code = Err.unknown_cmd; // 未绑定的指令号
            resp.data = &.{};
        }
    }

    /// 错误上报：精确码 -> 兜底码 -> 丢弃
    fn emitError(self: *Node, code: u8) void {
        var b = findErr(self.err_binds[0..self.err_cnt], code);
        if (b == null) b = findErr(self.err_binds[0..self.err_cnt], err_any);
        if (b) |bb| {
            if (bb.f) |fun| fun(self, code, bb.user);
        }
    }

    fn sendReply(self: *Node, req: *const Frame, resp: ?*const Response) void {
        const addr_en = self.ctrl & ctrl_addr_en != 0;
        const with_src = self.ctrl & ctrl_m_s != 0;
        var dst: u32 = 0;
        if (addr_en) {
            dst = if (with_src) req.src else self.cfg.addr;
            if (dst == 0) dst = req.dst;
        }

        const total: u32 = blk: {
            if (req.echo) {
                const r = resp orelse break :blk self.encode(
                    addr_en,
                    with_src,
                    dst,
                    self.cfg.addr,
                    req.cmd,
                    true,
                    Err.none,
                    &.{},
                ) catch return;
                break :blk self.encode(
                    addr_en,
                    with_src,
                    dst,
                    self.cfg.addr,
                    req.cmd,
                    true,
                    r.code,
                    r.data,
                ) catch return;
            }
            if (resp) |r| {
                if (r.code != Err.none) {
                    break :blk self.encode(
                        addr_en,
                        with_src,
                        dst,
                        self.cfg.addr,
                        cmd_er,
                        false,
                        r.code,
                        &.{},
                    ) catch return;
                }
            }
            break :blk self.encode(
                addr_en,
                with_src,
                dst,
                self.cfg.addr,
                cmd_ok,
                false,
                null,
                &.{},
            ) catch return;
        };

        if (self.cfg.write) |w| w(self.cfg.ctx, self.cfg.tx_buf[0..total]);

        if (self.cfg.dup_buf) |dup| {
            if (total <= dup.len) {
                @memcpy(dup[0..total], self.cfg.tx_buf[0..total]);
                self.dup_len = total;
                self.dup_tick = self.tick_ms;
                self.dup_valid = true;
            }
        }
    }

    fn handleFrame(self: *Node) void {
        var f = self.frame;
        const addr_en = self.ctrl & ctrl_addr_en != 0;
        const crc_len: u32 = self.pos - @as(u32, if (self.ctrl & ctrl_crc != 0) 2 else 0);
        const fp = crc16(self.cfg.rx_buf[0..crc_len]);

        if (addr_en and f.dst != self.cfg.addr) return;

        if (self.isReplyToMe(&f)) {
            self.pending = false;
            if (self.reply_fn) |cb| cb(self, &f, self.reply_user);
            return;
        }

        if (f.cmd == cmd_ok or f.cmd == cmd_er) return;
        if (self.pending) return;

        // 去重：窗口内重复请求 -> 重发缓存应答
        if (self.dup_valid and self.cfg.dup_buf != null and fp == self.dup_crc and
            self.dup_len > 0 and (self.tick_ms -% self.dup_tick) < dedup_ms)
        {
            if (self.cfg.write) |w| w(self.cfg.ctx, self.cfg.dup_buf.?[0..self.dup_len]);
            return;
        }

        if (f.cmd != 0) {
            var resp = Response{};
            self.dispatchCmd(&f, &resp);
            if (!self.pending) self.sendReply(&f, &resp);
        } else {
            if (self.data_fn) |cb| cb(self, &f, self.data_user);
            if (!self.pending) self.sendReply(&f, null);
        }

        self.dup_crc = fp;
    }

    /// 喂入字节：返回是否收齐一帧
    pub fn feedByte(self: *Node, b: u8) bool {
        return switch (self.rxByte(b)) {
            .frame => blk: {
                self.handleFrame();
                self.rxReset();
                break :blk true;
            },
            .fail => blk: {
                self.emitError(Err.frame);
                break :blk false;
            },
            .more => false,
        };
    }

    /// 喂入一段字节：返回完成的帧数
    pub fn feed(self: *Node, bytes: []const u8) u32 {
        var frames: u32 = 0;
        for (bytes) |b| {
            if (self.feedByte(b)) frames += 1;
        }
        return frames;
    }

    /// 周期驱动（建议 1 ms）：超时重发 / 超时上报
    pub fn poll(self: *Node, now: u32) void {
        self.tick_ms = now;
        if (!self.pending) return;

        if (!self.timer_valid) {
            self.start_ms = now;
            self.timer_ms = now;
            self.timer_valid = true;
            return;
        }

        if (now -% self.timer_ms < self.cfg.timeout) return;

        if (now -% self.start_ms >= self.cfg.retry_budget) {
            self.pending = false;
            self.emitError(Err.timeout);
            return;
        }

        if (self.cfg.write) |w| w(self.cfg.ctx, self.cfg.tx_buf[0..self.tx_len]);
        self.retry += 1;
        self.timer_ms = now;
    }

    pub fn busy(self: *const Node) bool {
        return self.pending;
    }

    pub fn abort(self: *Node) void {
        self.pending = false;
    }
};

// ---------------- 测试 ----------------

const testing = std.testing;

fn hexToBytes(s: []const u8, out: []u8) []u8 {
    var i: usize = 0;
    var o: usize = 0;
    while (i < s.len) {
        if (s[i] == ' ') {
            i += 1;
            continue;
        }
        out[o] = std.fmt.parseInt(u8, s[i .. i + 2], 16) catch unreachable;
        o += 1;
        i += 2;
    }
    return out[0..o];
}

const Capture = struct {
    var buf: [256]u8 = undefined;
    var len: usize = 0;
    var cnt: u32 = 0;
    fn write(_: ?*anyopaque, data: []const u8) void {
        @memcpy(buf[len .. len + data.len], data);
        len += data.len;
        cnt += 1;
    }
    fn clear() void {
        len = 0;
        cnt = 0;
    }
    fn slice() []const u8 {
        return buf[0..len];
    }
};

var tx_buf: [64]u8 = undefined;
var rx_buf: [64]u8 = undefined;
var dup_buf: [64]u8 = undefined;

fn makeNode(addr: u32, crc: bool, echo: bool, dedup: bool) !Node {
    return Node.init(.{
        .addr = addr,
        .crc = crc,
        .echo = echo,
        .tx_buf = &tx_buf,
        .rx_buf = &rx_buf,
        .dup_buf = if (dedup) &dup_buf else null,
        .write = Capture.write,
    });
}

fn expectFrame(bytes: []const u8, hex: []const u8) !void {
    var want: [64]u8 = undefined;
    const w = hexToBytes(hex, &want);
    try testing.expectEqualSlices(u8, w, bytes);
}

var g_cmd_cnt: u32 = 0;
var g_code: u8 = Err.none;
var g_cmd: u32 = 0;
var g_len: u32 = 0;

fn onCmd(_: *Node, req: *const Frame, resp: *Response, _: ?*anyopaque) void {
    g_cmd_cnt += 1;
    g_cmd = req.cmd;
    g_len = @intCast(req.data.len);
    resp.code = g_code;
}

/// 按绑定区分上下文：记录调用者 id
const Marker = struct {
    id: i32,
    hits: u32 = 0,
};
var mk_a = Marker{ .id = 1 };
var mk_b = Marker{ .id = 2 };
var g_seen_id: i32 = -1;

fn onCmdUser(_: *Node, _: *const Frame, _: *Response, user: ?*anyopaque) void {
    const m: *Marker = @ptrCast(@alignCast(user.?));
    m.hits += 1;
    g_seen_id = m.id;
}

var g_reply_cnt: u32 = 0;
fn onReply(_: *Node, f: *const Frame, _: ?*anyopaque) void {
    g_reply_cnt += 1;
    g_cmd = f.cmd;
}

var g_err: u8 = 0;
var g_err_frame: u32 = 0;
var g_err_any: u32 = 0;

fn onErrFrame(_: *Node, code: u8, _: ?*anyopaque) void {
    g_err = code;
    g_err_frame += 1;
}
fn onErrAny(_: *Node, code: u8, _: ?*anyopaque) void {
    g_err = code;
    g_err_any += 1;
}

var g_data_cnt: u32 = 0;
var g_data_len: u32 = 0;
fn onData(_: *Node, f: *const Frame, _: ?*anyopaque) void {
    g_data_cnt += 1;
    g_data_len = @intCast(f.data.len);
}

test "编码: 点对点回显" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    try n.sendCmd(0, 5);
    try expectFrame(Capture.slice(), "AF 24 05");
}

test "编码: 主从地址" {
    Capture.clear();
    var n = try makeNode(0x000001, false, true, false);
    try n.sendCmd(0xA5, 5);
    try expectFrame(Capture.slice(), "AF B4 A5 00 00 01 00 00 05");
}

test "编码: 指令 + 数据 + 校验" {
    Capture.clear();
    var n = try makeNode(0, true, true, false);
    try n.sendCmdData(0, 5, &.{0x00});
    try expectFrame(Capture.slice(), "AF 65 05 01 00 45 FF");
}

test "编码: 裸数据帧" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    try n.sendData(0, &.{ 1, 2, 3, 4 });
    try expectFrame(Capture.slice(), "AF 01 04 01 02 03 04");
}

test "解码: 带校验帧通过" {
    var n = try makeNode(0, true, true, false);
    try n.bindError(err_any, onErrFrame, null);
    g_err = 0;
    _ = n.feed(&[_]u8{ 0xAF, 0x65, 0x05, 0x01, 0x00, 0x45, 0xFF });
    try testing.expectEqual(@as(u8, 0), g_err);
}

test "解码: 校验错误上报 FRAME" {
    var n = try makeNode(0, true, true, false);
    try n.bindError(Err.frame, onErrFrame, null);
    g_err = 0;
    _ = n.feed(&[_]u8{ 0xAF, 0x65, 0x05, 0x01, 0x00, 0x45, 0x00 });
    try testing.expectEqual(Err.frame, g_err);
}

test "从机: 回显应答" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    try n.bindCmd(5, onCmd, null);
    g_cmd_cnt = 0;
    g_code = Err.none;
    _ = n.feed(&[_]u8{ 0xAF, 0x24, 0x05 });
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
    try expectFrame(Capture.slice(), "AF 25 05 01 00");
}

test "从机: 未绑定的指令回 UNKNOWN_CMD" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    try n.bindCmd(5, onCmd, null);
    g_cmd_cnt = 0;
    _ = n.feed(&[_]u8{ 0xAF, 0x24, 0x07 });
    try testing.expectEqual(@as(u32, 0), g_cmd_cnt);
    try expectFrame(Capture.slice(), "AF 25 07 01 01");
}

test "绑定: 指令数据走 cmd_data 表" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    try n.bindCmdData(10, onCmd, null);
    g_cmd_cnt = 0;
    g_code = Err.none;
    _ = n.feed(&[_]u8{ 0xAF, 0x25, 0x0A, 0x02, 0xAA, 0xBB });
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
    try testing.expectEqual(@as(u32, 2), g_len);
    try expectFrame(Capture.slice(), "AF 25 0A 01 00");
}

test "绑定: 两张表互为退路" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    try n.bindCmd(11, onCmd, null);
    g_cmd_cnt = 0;
    g_code = Err.none;
    _ = n.feed(&[_]u8{ 0xAF, 0x25, 0x0B, 0x01, 0x01 });
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
    try testing.expectEqual(@as(u32, 1), g_len);
}

test "绑定: 用户指针按指令区分" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    try n.bindCmd(5, onCmdUser, &mk_a);
    try n.bindCmd(6, onCmdUser, &mk_b);
    mk_a.hits = 0;
    mk_b.hits = 0;
    _ = n.feed(&[_]u8{ 0xAF, 0x04, 0x05 });
    try testing.expectEqual(@as(i32, 1), g_seen_id);
    try testing.expectEqual(@as(u32, 1), mk_a.hits);
    try testing.expectEqual(@as(u32, 0), mk_b.hits);
    _ = n.feed(&[_]u8{ 0xAF, 0x04, 0x06 });
    try testing.expectEqual(@as(i32, 2), g_seen_id);
}

test "绑定: 裸数据帧不需要指令" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    n.bindData(onData, null);
    g_data_cnt = 0;
    _ = n.feed(&[_]u8{ 0xAF, 0x01, 0x04, 0x01, 0x02, 0x03, 0x04 });
    try testing.expectEqual(@as(u32, 1), g_data_cnt);
    try testing.expectEqual(@as(u32, 4), g_data_len);
    try expectFrame(Capture.slice(), "AF 08 4F 4B");
}

test "绑定: 错误按码 + 兜底" {
    var n = try makeNode(0, false, true, false);
    try n.bindError(Err.frame, onErrFrame, null);
    try n.bindError(err_any, onErrAny, null);
    g_err_frame = 0;
    g_err_any = 0;

    try n.sendCmd(0, 5);
    var t: u32 = 0;
    while (t <= 60) : (t += 1) n.poll(t);
    try testing.expectEqual(@as(u32, 0), g_err_frame);
    try testing.expectEqual(@as(u32, 1), g_err_any);
    try testing.expectEqual(Err.timeout, g_err);

    _ = n.feed(&[_]u8{ 0xAF, 0x65, 0x05, 0x01, 0x00, 0x45, 0x00 });
    try testing.expectEqual(@as(u32, 1), g_err_frame);
}

test "从机: 老式失败应答带错误码" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    try n.bindCmd(7, onCmd, null);
    g_code = Err.busy;
    _ = n.feed(&[_]u8{ 0xAF, 0x04, 0x07 });
    try expectFrame(Capture.slice(), "AF 09 45 52 01 03");
}

test "地址过滤: 非本机静默丢弃" {
    Capture.clear();
    var n = try makeNode(0x000001, false, true, false);
    try n.bindCmd(5, onCmd, null);
    g_cmd_cnt = 0;
    _ = n.feed(&[_]u8{ 0xAF, 0xB4, 0xA5, 0x00, 0x00, 0x01, 0x00, 0x00, 0x05 });
    try testing.expectEqual(@as(u32, 0), g_cmd_cnt);
    try testing.expectEqual(@as(usize, 0), Capture.len);
}

test "主机: 应答配对" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    n.bindReply(onReply, null);
    g_reply_cnt = 0;
    try n.sendCmd(0, 5);
    try testing.expect(n.busy());
    _ = n.feed(&[_]u8{ 0xAF, 0x25, 0x05, 0x01, 0x00 });
    try testing.expectEqual(@as(u32, 1), g_reply_cnt);
    try testing.expect(!n.busy());
}

test "重发: 10 ms x 5 次后超时" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    try n.bindError(Err.timeout, onErrFrame, null);
    g_err = 0;
    try n.sendCmd(0, 5);
    var t: u32 = 0;
    while (t <= 60) : (t += 1) n.poll(t);
    try testing.expectEqual(@as(u32, 5), Capture.cnt);
    try testing.expectEqual(Err.timeout, g_err);
    try testing.expect(!n.busy());
}

test "去重: 窗口内只执行一次" {
    Capture.clear();
    var n = try makeNode(0, false, true, true);
    try n.bindCmd(5, onCmd, null);
    g_cmd_cnt = 0;
    g_code = Err.none;
    n.poll(100);
    _ = n.feed(&[_]u8{ 0xAF, 0x24, 0x05 });
    _ = n.feed(&[_]u8{ 0xAF, 0x24, 0x05 });
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
    try testing.expectEqual(@as(u32, 2), Capture.cnt);
}

test "去重: 窗口外重新执行" {
    var n = try makeNode(0, false, true, true);
    try n.bindCmd(5, onCmd, null);
    g_cmd_cnt = 0;
    g_code = Err.none;
    n.poll(100);
    _ = n.feed(&[_]u8{ 0xAF, 0x24, 0x05 });
    n.poll(100 + dedup_ms + 1);
    _ = n.feed(&[_]u8{ 0xAF, 0x24, 0x05 });
    try testing.expectEqual(@as(u32, 2), g_cmd_cnt);
}

test "绑定: 表满返回 NoSpace" {
    var n = try makeNode(0, false, true, false);
    try n.bindCmd(1, onCmd, null);
    try n.bindCmd(1, onCmd, null); // 重复绑定只覆盖
    var i: u32 = 2;
    while (i <= cmd_slots) : (i += 1) {
        try n.bindCmd(i, onCmd, null);
    }
    try testing.expectError(Error.NoSpace, n.bindCmd(200, onCmd, null));
}
