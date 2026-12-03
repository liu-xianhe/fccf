//! FCCF v0.4 协议实现（Zig）
//!
//! 与 C 版 (c/src/fccf.c) 行为一致：可变长控制字节、2 字节地址、指令回显、
//! 长度字段 4 字节时用 CRC32-ISO-HDLC（否则 CRC16-Modbus）、
//! 10 ms 单轮超时 / 50 ms 事务预算、从机去重。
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
pub const addr_bytes: u32 = 2;

pub const ctrl_m_s: u8 = 0x80;
pub const ctrl_crc: u8 = 0x40;
pub const ctrl_echo: u8 = 0x20;
pub const ctrl_addr_en: u8 = 0x10;
pub const user_pos: u5 = 2;
pub const len_pos: u5 = 0;

pub const timeout_ms: u32 = 10;
pub const retry_budget_ms: u32 = 50;
pub const dedup_ms: u32 = retry_budget_ms + timeout_ms;

/// 抗干扰参数：半帧静默超时 / 单个坏帧内的重同步次数上限 / 缓冲最小值
pub const frame_idle_ms: u32 = 100;
pub const resync_tries: u32 = 4;
pub const rx_min: usize = 4;
pub const tx_min: usize = 6;

pub const addr_none: u32 = 0x0000;
pub const addr_max: u32 = 0xFFFE;
pub const addr_reserved: u32 = 0xFFFF;

/// 帧尾校验宽度：长度字段 4 字节 -> 4 字节 CRC32，否则 2 字节 CRC16
pub const crc16_bytes: u32 = 2;
pub const crc32_bytes: u32 = 4;

/// 功能裁剪开关（编译期 comptime 常量，false 时相关代码被编译器剔除）。
/// 与 C 的 FCCF_FEAT_* 一一对应；默认全开保持 v0.5 行为。
/// 修改这些常量即可裁剪；被裁功能收到对应控制位时上报 Err.unsupported。
pub const feat_addr: bool = true;
pub const feat_src: bool = true;
pub const feat_echo: bool = true;
pub const feat_crc16: bool = true;
pub const feat_crc32: bool = true;
pub const feat_long: bool = true;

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
    Disabled, // 请求了被裁剪掉的功能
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

/// 抗干扰统计：只增不减。bad/drop 长时间不涨说明线路干净。
pub const Stats = struct {
    frames: u32 = 0, // 成功收齐的帧
    bad: u32 = 0, // 结构或 CRC 错误被丢弃的候选帧
    drop: u32 = 0, // 超长(声明长度超出接收缓冲) / 半帧静默超时
    resync: u32 = 0, // 坏帧内部重新找到帧头的次数
    unsupported: u32 = 0, // 收到被裁剪功能控制位而丢弃的帧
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
    /// 严格模式：只接受控制字节带 CRC 的帧（需 crc = true）。
    /// 噪声里 0xAF 后跟一个 crc 位为 0 的控制字节就可能凑成"合法"短帧，
    /// 这是误启动的主要来源；打开后误判概率降到 1/65536 每帧头。
    require_crc: bool = false,
    timeout: u32 = timeout_ms,
    retry_budget: u32 = retry_budget_ms,
    /// 半帧静默超时，0 = 关闭
    frame_idle: u32 = frame_idle_ms,
    /// 坏帧内最多重同步几次（从坏帧字节里找 0xAF 救出真帧），0 = 关闭救帧
    resync_tries: u32 = resync_tries,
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

const Step = enum { more, frame, fail, over, unsupported };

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

/// CRC16-Modbus，返回标准 CRC 寄存器值（与 C 版 ModBusCRC16 一致）。
/// 协议所有多字节字段小端，编码时按低字节先写，故帧尾 CRC 也是低字节先发。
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

/// CRC-32/ISO-HDLC（zlib 兼容）：poly 0xEDB88320（反射），init/xorout 0xFFFFFFFF。
/// 与 C 版 Crc32ISOHDLC 一致："123456789" -> 0xCBF43926。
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

fn crcBytes(len_size: u32) u32 {
    return if (len_size == 4) crc32_bytes else crc16_bytes;
}

fn rxCrcBytes(self: *const Node) u32 {
    return if (self.ctrl & ctrl_crc != 0) crcBytes(self.len_size) else 0;
}

/// 发送侧实际可用的校验字节数: 被裁剪的校验模式降级为 0
fn txCrcBytes(ls: u32) u32 {
    if (ls == 4) {
        return if (feat_crc32 and feat_long) crc32_bytes else 0;
    }
    return if (feat_crc16) crc16_bytes else 0;
}

/// 去重指纹: 按编译进去的校验函数选, 都不在时用 FNV-1a
fn frameFp(data: []const u8) u32 {
    if (feat_crc32) return crc32(data);
    if (feat_crc16) return crc16(data);
    var h: u32 = 2166136261;
    for (data) |b| {
        h ^= b;
        h *%= 16777619;
    }
    return h;
}

/// 控制字是否触碰被裁剪掉的功能: 是则 true (触发 Err.unsupported)
fn unsupportedFeature(cb: u8) bool {
    const ls = widthBytes((cb & 3) >> len_pos);
    if (!feat_addr and cb & ctrl_addr_en != 0) return true;
    if (!feat_src and cb & ctrl_m_s != 0) return true;
    if (!feat_echo and cb & ctrl_echo != 0) return true;
    if (!feat_long and ls == 4) return true;
    if (cb & ctrl_crc != 0) {
        if (ls == 4 and !feat_crc32) return true;
        if (ls != 4 and !feat_crc16) return true;
    }
    return false;
}

/// 已收到 `bytes` 这个前缀时，整帧一共该有多少字节（含帧头与 CRC）。
/// 信息还不够（长度域都没收全）、帧头不对、或字段非法时返回 null。
///
/// 纯函数，不读也不改 Node 的解析状态——USART 中断靠它判断"这帧收完了"。
/// 规则与 encode/decode 完全一致：多字节字段小端，ctrl 的宽度编码决定字段大小。
pub fn frameLen(bytes: []const u8) ?usize {
    if (bytes.len < 2 or bytes[0] != head_flag) return null;
    const cb = bytes[1];
    if (unsupportedFeature(cb)) return null;
    const us: usize = @intCast(widthBytes(@intCast((cb & (3 << user_pos)) >> user_pos)));
    const ls: usize = @intCast(widthBytes(@intCast((cb & (3 << len_pos)) >> len_pos)));
    var need: usize = 2;
    if (cb & ctrl_addr_en != 0) need += @as(usize, addr_bytes);
    if (cb & ctrl_m_s != 0) need += @as(usize, addr_bytes);
    need += us; // 指令字段
    if (bytes.len < need + ls) return null; // 长度域还没收全，算不出来
    var ulen: usize = 0;
    for (0..ls) |i| {
        ulen |= @as(usize, bytes[need + i]) << @as(u5, @intCast(8 * i));
    }
    // 长度域最大 4 字节, 32 位平台上 need + ls + ulen 可能溢出 -> 视为非法
    need = std.math.add(usize, need + ls, ulen) catch return null;
    if (cb & ctrl_crc != 0) need += @as(usize, crcBytes(@intCast(ls)));
    // 与 C 版 int 返回值对齐: 超过 int32 可表达的帧视为非法
    if (need > 0x7FFFFFFF) return null;
    return need;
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

    in_cb: bool = false, // 正在用户回调里：重入的 feed/poll 直接忽略
    rx_dirty: bool = false, // 上一拍 poll 之后收到过字节
    last_rx_ms: u32 = 0, // 静默计时起点(第一次安静的 poll)
    stat: Stats = .{},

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
    dup_crc: u32 = 0,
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
        // 缓冲连最短的帧都装不下就不让初始化，免得后面出半初始化的实例
        if (cfg.tx_buf.len < tx_min or cfg.rx_buf.len < rx_min) return Error.BadArg;
        if (cfg.addr > addr_max) return Error.BadArg;
        if (cfg.write == null) return Error.NoWrite;

        var n = Node{ .cfg = cfg };
        if (n.cfg.timeout == 0) n.cfg.timeout = timeout_ms;
        if (n.cfg.retry_budget == 0) n.cfg.retry_budget = retry_budget_ms;
        if (n.cfg.retry_budget < n.cfg.timeout) n.cfg.retry_budget = n.cfg.timeout;
        if (!feat_crc16 and !feat_crc32) n.cfg.crc = false; // 两种校验都被裁剪
        if (!n.cfg.crc) n.cfg.require_crc = false; // 本机不校验时严格模式无从谈起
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

        const w = self.cfg.write.?;
        self.in_cb = true; // write 里重入本实例的 feed/poll 会被忽略
        w(self.cfg.ctx, self.cfg.tx_buf[0..total]);
        self.in_cb = false;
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
        var eff_addr = addr_en;
        var eff_src = with_src;
        var eff_echo = echo;
        if (!feat_addr) eff_addr = false;
        if (!feat_src) eff_src = false;
        if (!feat_echo) eff_echo = false;

        const ulen: u32 = @intCast(data.len + @as(usize, if (prefix != null) 1 else 0));
        const uc = widthCode(cmd);
        const lc = widthCode(ulen);
        const us = widthBytes(uc);
        const ls = widthBytes(lc);
        if (!feat_long and ls == 4) return Error.Disabled;
        const crc_n: u32 = if (self.cfg.crc) txCrcBytes(ls) else 0;
        const total: u32 = 2 + @as(u32, if (eff_addr) addr_bytes else 0) +
            @as(u32, if (eff_src) addr_bytes else 0) + us + ls + ulen + crc_n;

        if (total > self.cfg.tx_buf.len) return Error.NoSpace;

        var ctrl: u8 = 0;
        if (eff_src) ctrl |= ctrl_m_s;
        if (crc_n != 0) ctrl |= ctrl_crc;
        if (eff_echo and cmd != 0) ctrl |= ctrl_echo;
        if (eff_addr) ctrl |= ctrl_addr_en;
        ctrl |= @as(u8, @intCast(uc)) << user_pos;
        ctrl |= @as(u8, @intCast(lc)) << len_pos;

        const p = self.cfg.tx_buf;
        var i: u32 = 0;
        p[i] = head_flag;
        i += 1;
        p[i] = ctrl;
        i += 1;
        if (eff_addr) {
            putLe(p[i..], dst, addr_bytes);
            i += addr_bytes;
        }
        if (eff_src) {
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
        if (crc_n != 0) {
            // 覆盖范围：校验字段之前的全部字节
            if (ls == 4) {
                putLe(p[i..], crc32(p[0..i]), crc32_bytes);
            } else {
                putLe(p[i..], crc16(p[0..i]), crc16_bytes);
            }
            i += crc_n;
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
            self.need = rxCrcBytes(self);
            self.value = 0;
        } else {
            self.st = .done;
        }
    }

    /// 进入数据域。返回 false 表示声明的长度装不进接收缓冲 -> 立即判坏帧。
    /// 这是"不被噪声吞掉真帧"的关键：噪声的 ctrl 常把长度域解释成一个很大的数，
    /// 若无条件等齐，后面的合法帧会全被吃进这个假帧里。
    fn goData(self: *Node) bool {
        const tail: u32 = rxCrcBytes(self);
        const cap: u32 = @intCast(self.cfg.rx_buf.len);
        const room: u32 = if (cap > self.pos) cap - self.pos else 0;

        self.frame.data = &.{};
        if (room < tail or self.data_len > room - tail) {
            // 装不下: 这一帧作废。need 此时已是 0, 状态若留在 .len/.user,
            // 下一字节会做 8*(width-0)=32 位移 -> 移位溢出。退回 .head 但保留 pos,
            // 让 rxResync 仍能扫描已收字节。
            self.st = .head;
            return false;
        }

        if (self.data_len > 0) {
            self.data_start = self.pos;
            self.st = .data;
            self.need = self.data_len;
        } else {
            self.goCrc();
        }
        return true;
    }

    fn goLen(self: *Node) bool {
        if (self.len_size > 0) {
            self.st = .len;
            self.need = self.len_size;
            self.value = 0;
            return true;
        }
        self.data_len = 0;
        return self.goData();
    }

    fn goUser(self: *Node) bool {
        if (self.user_size > 0) {
            self.st = .user;
            self.need = self.user_size;
            self.value = 0;
            return true;
        }
        self.frame.cmd = 0;
        return self.goLen(); // data_len 为 0，但仍可能放不下帧尾 CRC
    }

    fn goSrc(self: *Node) bool {
        if (self.ctrl & ctrl_m_s != 0) {
            self.st = .src;
            self.need = addr_bytes;
            self.value = 0;
            return true;
        }
        self.frame.src = 0;
        return self.goUser();
    }

    /// .more 继续，.frame 收齐一帧，.fail 结构/校验错误，.over 长度或容量越界。
    /// 失败时不复位解析状态（由调用方决定重同步还是彻底复位），
    /// 这样已收字节还能被重新扫描，救出夹在坏帧里的真帧。
    fn rxByte(self: *Node, b: u8) Step {
        if (self.st == .head) {
            if (b != head_flag) return .more;
            self.pos = 0;
            self.cfg.rx_buf[self.pos] = b;
            self.pos += 1;
            self.st = .ctrl;
            return .more;
        }

        if (self.pos >= self.cfg.rx_buf.len) return .over;
        self.cfg.rx_buf[self.pos] = b;
        self.pos += 1;

        // 自检: 除 .ctrl(此时 need 未赋值)外, 进入字段状态时 need 必须 >= 1,
        // 否则 8*(width-need) 会超出移位宽度。正常不可达; 到了就丢弃重同步。
        if (self.st != .ctrl and self.need == 0) {
            self.st = .head;
            return .fail;
        }

        switch (self.st) {
            .ctrl => {
                // 空控制字：地址/指令/长度/校验/回显全关，承载零信息，按噪声丢弃
                if (b == 0) {
                    self.rxReset();
                    return .more;
                }
                // 功能裁剪: 控制字请求了编译期关闭的功能 -> 不支持, 直接丢弃
                if (unsupportedFeature(b)) {
                    self.rxReset();
                    return .unsupported;
                }
                // 严格模式：无校验的候选帧一律不认
                if (self.cfg.require_crc and b & ctrl_crc == 0) return .fail;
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
                } else if (!self.goSrc()) {
                    return .over; // 整帧放不下接收缓冲
                }
            },
            .dst => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (addr_bytes - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    self.frame.dst = self.value;
                    if (!self.goSrc()) return .over;
                }
            },
            .src => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (addr_bytes - self.need)));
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
                    self.frame.cmd = self.value;
                    if (!self.goLen()) return .over;
                }
            },
            .len => {
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (self.len_size - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    self.data_len = self.value;
                    if (!self.goData()) return .over; // 声明的长度超出接收缓冲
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
                const width = rxCrcBytes(self);
                self.value |= @as(u32, b) << @as(u5, @intCast(8 * (width - self.need)));
                self.need -= 1;
                if (self.need == 0) {
                    const crc_len: u32 = self.pos - width; // 校验字段之前的所有字节
                    const ok = if (width == crc32_bytes)
                        crc32(self.cfg.rx_buf[0..crc_len]) == self.value
                    else
                        crc16(self.cfg.rx_buf[0..crc_len]) == @as(u16, @truncate(self.value));
                    if (!ok) return .fail;
                    self.st = .done;
                }
            },
            else => {},
        }

        return if (self.st == .done) .frame else .more;
    }

    /// 坏帧重同步：噪声可能把一帧切开，坏帧的字节里往往藏着真正的帧头。
    /// 从当前帧头之后找下一个 0xAF 重放一遍，救出嵌在里面的合法帧。
    /// 重放次数有上限；源区间在写指针之后，边读边写不会自我覆盖。
    fn rxResync(self: *Node) u32 {
        var end = self.pos;
        var tries: u32 = 0;

        while (tries < self.cfg.resync_tries and end >= 2) : (tries += 1) {
            var start: u32 = 0;
            var k: u32 = 1;
            while (k < end) : (k += 1) {
                if (self.cfg.rx_buf[k] == head_flag) {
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

            switch (r) {
                .frame => { // 夹在坏帧里的合法帧
                    self.handleFrame();
                    self.rxReset();
                    self.stat.frames += 1;
                    return 1;
                },
                .more => return 0, // 半帧：留着等后续字节，静默超时兜底
                else => {
                    end = self.pos; // 又坏一次，用更短的前缀再试
                },
            }
        }

        self.rxReset();
        return 0;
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
            if (bb.f) |fun| {
                self.in_cb = true;
                fun(self, f, resp, bb.user);
                self.in_cb = false;
            }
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
            if (bb.f) |fun| {
                self.in_cb = true;
                fun(self, code, bb.user);
                self.in_cb = false;
            }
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

        if (self.cfg.write) |w| {
            self.in_cb = true; // write 里重入本实例的 feed/poll 会被忽略
            w(self.cfg.ctx, self.cfg.tx_buf[0..total]);
            self.in_cb = false;
        }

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
        const crc_len: u32 = self.pos - rxCrcBytes(self);
        const fp = frameFp(self.cfg.rx_buf[0..crc_len]); // 去重指纹，与帧校验宽度无关

        if (addr_en and f.dst != self.cfg.addr) return;

        if (self.isReplyToMe(&f)) {
            self.pending = false;
            if (self.reply_fn) |cb| {
                self.in_cb = true;
                cb(self, &f, self.reply_user);
                self.in_cb = false;
            }
            return;
        }

        if (f.cmd == cmd_ok or f.cmd == cmd_er) return;
        if (self.pending) return;

        // 去重：窗口内重复请求 -> 重发缓存应答
        if (self.dup_valid and self.cfg.dup_buf != null and fp == self.dup_crc and
            self.dup_len > 0 and (self.tick_ms -% self.dup_tick) < dedup_ms)
        {
            if (self.cfg.write) |w| {
                self.in_cb = true;
                w(self.cfg.ctx, self.cfg.dup_buf.?[0..self.dup_len]);
                self.in_cb = false;
            }
            return;
        }

        if (f.cmd != 0) {
            var resp = Response{};
            self.dispatchCmd(&f, &resp);
            if (!self.pending) self.sendReply(&f, &resp);
        } else {
            if (self.data_fn) |cb| {
                self.in_cb = true;
                cb(self, &f, self.data_user);
                self.in_cb = false;
            }
            if (!self.pending) self.sendReply(&f, null);
        }

        self.dup_crc = fp;
    }

    /// 喂入字节：返回是否收齐一帧
    pub fn feedByte(self: *Node, b: u8) bool {
        if (self.in_cb) return false; // 回调里重入：忽略
        self.rx_dirty = true;
        return switch (self.rxByte(b)) {
            .frame => blk: {
                self.handleFrame();
                self.rxReset();
                self.stat.frames += 1;
                break :blk true;
            },
            .more => false,
            .unsupported => blk: {
                self.stat.unsupported += 1;
                self.emitError(Err.unsupported);
                break :blk false;
            },
            else => |s| blk: {
                if (s == .over) self.stat.drop += 1 else self.stat.bad += 1;
                const rescued = self.rxResync();
                self.emitError(Err.frame);
                break :blk rescued > 0;
            },
        };
    }

    /// 喂入一段字节：返回完成的帧数
    pub fn feed(self: *Node, bytes: []const u8) u32 {
        if (self.in_cb) return 0; // 回调里重入：丢弃这批字节
        var frames: u32 = 0;
        var reported = false;
        if (bytes.len > 0) self.rx_dirty = true;

        for (bytes) |b| {
            switch (self.rxByte(b)) {
                .frame => {
                    self.handleFrame();
                    self.rxReset();
                    self.stat.frames += 1;
                    frames += 1;
                },
                .more => {},
                .unsupported => {
                    self.stat.unsupported += 1;
                    if (!reported) {
                        reported = true;
                        self.emitError(Err.unsupported);
                    }
                },
                else => |s| {
                    if (s == .over) self.stat.drop += 1 else self.stat.bad += 1;
                    frames += self.rxResync();
                    // 一段噪声只上报一次，避免抖动的线路把上层回调刷爆
                    if (!reported) {
                        reported = true;
                        self.emitError(Err.frame);
                    }
                },
            }
        }
        return frames;
    }

    /// 周期驱动（建议 1 ms）：超时重发 / 超时上报 / 半帧静默丢弃
    pub fn poll(self: *Node, now: u32) void {
        if (self.in_cb) return; // 回调里重入：忽略这一拍
        self.tick_ms = now;

        // 静默计时：以"最后一批字节之后的第一次 poll"为起点
        if (self.rx_dirty) {
            self.last_rx_ms = now;
            self.rx_dirty = false;
        }
        if (self.st != .head and self.cfg.frame_idle != 0 and
            now -% self.last_rx_ms >= self.cfg.frame_idle)
        {
            self.rxReset();
            self.stat.drop += 1;
        }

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

        if (self.cfg.write) |w| {
            self.in_cb = true;
            w(self.cfg.ctx, self.cfg.tx_buf[0..self.tx_len]);
            self.in_cb = false;
        }
        self.retry += 1;
        self.timer_ms = now;
    }

    pub fn busy(self: *const Node) bool {
        return self.pending;
    }

    pub fn abort(self: *Node) void {
        self.pending = false;
    }

    /// 抗干扰统计快照
    pub fn stats(self: *const Node) Stats {
        return self.stat;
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

// CRC32 用例：长度字段 4 字节需要 > 65535 字节数据
var big_tx: [65536 + 32]u8 = undefined;
var big_rx: [65536 + 32]u8 = undefined;
var big_src: [65536]u8 = undefined;
var big_out_len: usize = 0;
fn bigWrite(_: ?*anyopaque, data: []const u8) void {
    big_out_len = data.len;
}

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
    var n = try makeNode(0x0001, false, true, false);
    try n.sendCmd(0xA5, 5);
    try expectFrame(Capture.slice(), "AF B4 A5 00 01 00 05");
}

test "编码: 指令 + 数据 + 校验" {
    Capture.clear();
    var n = try makeNode(0, true, true, false);
    try n.sendCmdData(0, 5, &.{0x00});
    try expectFrame(Capture.slice(), "AF 65 05 01 00 FF 45");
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
    _ = n.feed(&[_]u8{ 0xAF, 0x65, 0x05, 0x01, 0x00, 0xFF, 0x45 });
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

test "CRC32: 标准向量" {
    try testing.expectEqual(@as(u32, 0xCBF43926), crc32("123456789"));
    try testing.expectEqual(@as(u32, 0xC622F71D), crc32(&[_]u8{ 0, 0, 0, 0, 0 }));
    try testing.expectEqual(@as(u32, 0x00000000), crc32(&[_]u8{}));
}

test "CRC32: len_size=4 时编码/帧长/解码/坏校验" {
    const pre: usize = 2 + 1 + 4 + 65536; // 帧头+控制字 + 指令 + 4B 长度 + 数据
    const total: usize = pre + 4;
    @memset(&big_src, 0x5A);
    big_out_len = 0;

    var n = try Node.init(.{
        .crc = true,
        .echo = false,
        .tx_buf = &big_tx,
        .rx_buf = &big_rx,
        .write = bigWrite,
    });
    try n.sendCmdData(0, 5, &big_src);
    try testing.expectEqual(total, big_out_len);
    try testing.expectEqual(@as(u8, 0x47), big_tx[1]); // CRC + 1B 指令 + 4B 长度
    try testing.expectEqual(@as(u8, 0x05), big_tx[2]);
    try testing.expectEqual(@as(u8, 0x01), big_tx[5]); // 65536 = 00 00 01 00
    try testing.expectEqual(@as(u32, 0xB8B5E6CC), crc32(big_tx[0..pre]));
    try testing.expectEqual(@as(u8, 0xCC), big_tx[pre]); // 小端低字节先发
    try testing.expectEqual(@as(u8, 0xB8), big_tx[pre + 3]);
    try testing.expectEqual(@as(?usize, total), frameLen(big_tx[0..7]));
    try testing.expectEqual(@as(?usize, total), frameLen(big_tx[0..total]));

    var rx = try Node.init(.{
        .crc = true,
        .echo = false,
        .tx_buf = &tx_buf,
        .rx_buf = &big_rx,
        .write = Capture.write,
    });
    Capture.clear();
    try rx.bindCmdData(5, onCmd, null);
    g_cmd_cnt = 0;
    _ = rx.feed(big_tx[0..total]);
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
    try testing.expectEqual(@as(u32, 65536), g_len);

    big_tx[pre] ^= 1;
    g_cmd_cnt = 0;
    _ = rx.feed(big_tx[0..total]);
    try testing.expectEqual(@as(u32, 0), g_cmd_cnt);
}

// ---- frameLen: 纯函数, 与编解码规则一致 ----

test "frameLen: 各档帧长度" {
    // 指令 5, 无地址无校验
    try testing.expectEqual(@as(?usize, 3), frameLen(&[_]u8{ 0xAF, 0x24, 0x05 }));
    // 回显应答: 指令 + 1 字节数据
    try testing.expectEqual(@as(?usize, 5), frameLen(&[_]u8{ 0xAF, 0x25, 0x05, 0x01, 0x00 }));
    // 带 CRC: AF 65 05 01 00 + 2
    try testing.expectEqual(@as(?usize, 7), frameLen(&[_]u8{ 0xAF, 0x65, 0x05, 0x01, 0x00, 0xFF, 0x45 }));
    // 主从地址: 2 + 2 + 2 + 1
    try testing.expectEqual(
        @as(?usize, 7),
        frameLen(&[_]u8{ 0xAF, 0xB4, 0xA5, 0x00, 0x01, 0x00, 0x05 }),
    );
    // 裸数据帧: 2 + 1 长度 + 4 数据
    try testing.expectEqual(
        @as(?usize, 7),
        frameLen(&[_]u8{ 0xAF, 0x01, 0x04, 0x01, 0x02, 0x03, 0x04 }),
    );
}

test "frameLen: 信息不足或帧头不对返回 null" {
    try testing.expectEqual(@as(?usize, null), frameLen(&[_]u8{}));
    try testing.expectEqual(@as(?usize, null), frameLen(&[_]u8{0xAF}));
    try testing.expectEqual(@as(?usize, null), frameLen(&[_]u8{ 0xAE, 0x24, 0x05 }));
    // ctrl=0x44 声明了 1 字节指令, 但只收到帧头 + ctrl
    try testing.expectEqual(@as(?usize, null), frameLen(&[_]u8{ 0xAF, 0x44 }));
    // ctrl=0x41 声明了长度域, 但长度字节还没到
    try testing.expectEqual(@as(?usize, null), frameLen(&[_]u8{ 0xAF, 0x41 }));
    // 4 字节长度域全 FF -> 超出 int32 可表达范围, 视为非法
    try testing.expectEqual(
        @as(?usize, null),
        frameLen(&[_]u8{ 0xAF, 0x07, 0x01, 0xFF, 0xFF, 0xFF, 0xFF }),
    );
}

test "frameLen: 长度域未收全时能算出目标长度" {
    // ctrl=0x05: 1 字节指令 + 1 字节长度; 长度值 0xFF -> 整帧 2+1+1+255 = 259
    try testing.expectEqual(@as(?usize, 259), frameLen(&[_]u8{ 0xAF, 0x05, 0x01, 0xFF }));
    // 数据还没到, 但目标长度已确定; 收满后长度不变
    var buf: [259]u8 = undefined;
    buf[0] = 0xAF;
    buf[1] = 0x05;
    buf[2] = 0x01;
    buf[3] = 0xFF;
    try testing.expectEqual(@as(?usize, 259), frameLen(buf[0..]));
}

test "frameLen: 与编码器输出一致" {
    Capture.clear();
    var n = try makeNode(0x0000A5, true, true, false);
    try n.sendCmd(0x000001, 5);
    const sent = Capture.slice();
    try testing.expectEqual(@as(?usize, sent.len), frameLen(sent));
    // 截断到任意前缀: 要么信息不足返回 null, 要么等于完整长度
    var i: usize = 0;
    while (i < sent.len) : (i += 1) {
        if (frameLen(sent[0..i])) |len| {
            try testing.expectEqual(@as(usize, sent.len), len);
        }
    }
}

// ---- 抗干扰 / 健壮性：无关数据既不能误开帧，也不能吞掉真帧 ----

fn makeNodeStrict(addr: u32) !Node {
    return Node.init(.{
        .addr = addr,
        .crc = true,
        .echo = true,
        .require_crc = true,
        .tx_buf = &tx_buf,
        .rx_buf = &rx_buf,
        .write = Capture.write,
    });
}

var g_reenter: i64 = -1;
fn onCmdReenter(n: *Node, req: *const Frame, resp: *Response, _: ?*anyopaque) void {
    const junk = [_]u8{ 0xAF, 0xFF, 0x12, 0x34, 0x56, 0x78 };
    g_cmd_cnt += 1;
    g_cmd = req.cmd;
    g_reenter = @intCast(n.feed(&junk));
    resp.code = Err.none;
}

test "抗干扰: 严格模式拒收无 CRC 帧" {
    Capture.clear();
    var n = try makeNodeStrict(0);
    try n.bindCmd(5, onCmd, null);
    g_cmd_cnt = 0;
    try testing.expectEqual(@as(u32, 0), n.feed(&[_]u8{ 0xAF, 0x24, 0x05 }));
    try testing.expectEqual(@as(u32, 0), g_cmd_cnt);
    try testing.expectEqual(@as(usize, 0), Capture.len);
    try testing.expectEqual(@as(u32, 1), n.feed(&[_]u8{ 0xAF, 0x65, 0x05, 0x01, 0x00, 0xFF, 0x45 }));
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
}

test "抗干扰: 坏帧里救出真帧" {
    Capture.clear();
    var n = try makeNode(0, true, true, false);
    try n.bindCmd(5, onCmd, null);
    g_cmd_cnt = 0;
    // 外层假帧 + 内嵌真帧 AF 24 05 + 坏 CRC
    const f = n.feed(&[_]u8{ 0xAF, 0x65, 0x05, 0x05, 0xAF, 0x24, 0x05, 0xAA, 0xBB, 0x00, 0x00 });
    try testing.expectEqual(@as(u32, 1), f);
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
    try expectFrame(Capture.slice(), "AF 65 05 01 00 FF 45");
}

test "抗干扰: 声明长度超缓冲不吞后续真帧" {
    Capture.clear();
    var n = try makeNode(0, true, true, false);
    try n.bindCmd(5, onCmd, null);
    g_cmd_cnt = 0;
    // ctrl=0x05 声明 255 字节数据(缓冲只有 64)，紧跟一个真帧
    const f = n.feed(&[_]u8{ 0xAF, 0x05, 0x05, 0xFF, 0xAF, 0x24, 0x05 });
    try testing.expectEqual(@as(u32, 1), f);
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
    try testing.expectEqual(@as(u32, 1), n.stats().drop);
}

test "抗干扰: 4 KB 噪声不误启动" {
    Capture.clear();
    var n = try makeNodeStrict(0);
    try n.bindCmd(5, onCmd, null);
    n.bindData(onData, null);
    g_cmd_cnt = 0;
    g_data_cnt = 0;

    var seed: u32 = 0x12345678;
    var got: u32 = 0;
    var chunk: [32]u8 = undefined;
    var k: u32 = 0;
    while (k < 128) : (k += 1) {
        for (&chunk) |*p| {
            seed = seed *% 1664525 +% 1013904223;
            p.* = @truncate(seed >> 16);
        }
        got += n.feed(&chunk);
        n.poll(k);
    }
    try testing.expectEqual(@as(u32, 0), got);
    try testing.expectEqual(@as(u32, 0), g_cmd_cnt);
    try testing.expectEqual(@as(u32, 0), g_data_cnt);
    try testing.expectEqual(@as(usize, 0), Capture.len);

    // 噪声之后状态仍然干净
    try testing.expectEqual(@as(u32, 1), n.feed(&[_]u8{ 0xAF, 0x65, 0x05, 0x01, 0x00, 0xFF, 0x45 }));
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
}

test "抗干扰: 半帧静默超时丢弃" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    try n.bindCmd(5, onCmd, null);
    g_cmd_cnt = 0;
    g_len = 99;
    _ = n.feed(&[_]u8{ 0xAF, 0x25, 0x05, 0x01 }); // 还差 1 字节数据
    n.poll(0);
    n.poll(50);
    try testing.expectEqual(@as(u32, 0), g_cmd_cnt);
    n.poll(101); // 静默超过 frame_idle_ms
    try testing.expectEqual(@as(u32, 1), n.stats().drop);

    try testing.expectEqual(@as(u32, 1), n.feed(&[_]u8{ 0xAF, 0x24, 0x05 }));
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
    try testing.expectEqual(@as(u32, 0), g_len); // 没有被残帧污染成"带 1 字节数据"
}

test "抗干扰: 回调里重入 feed 被忽略" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    try n.bindCmd(5, onCmdReenter, null);
    g_cmd_cnt = 0;
    g_reenter = -1;
    try testing.expectEqual(@as(u32, 1), n.feed(&[_]u8{ 0xAF, 0x24, 0x05 }));
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
    try testing.expectEqual(@as(i64, 0), g_reenter);
    try expectFrame(Capture.slice(), "AF 25 05 01 00");
}

test "抗干扰: 一段噪声只上报一次 FRAME" {
    var n = try makeNode(0, true, true, false);
    try n.bindError(Err.frame, onErrFrame, null);
    g_err_frame = 0;
    var junk: [150]u8 = undefined;
    var p: usize = 0;
    for (0..10) |_| {
        junk[p] = 0xAF;
        junk[p + 1] = 0x65;
        junk[p + 2] = 0x05;
        junk[p + 3] = 0x09;
        p += 4;
        for (0..9) |j| {
            junk[p] = @intCast(j + 1);
            p += 1;
        }
        junk[p] = 0x00;
        junk[p + 1] = 0x00;
        p += 2;
    }
    try testing.expectEqual(@as(usize, 150), p);
    try testing.expectEqual(@as(u32, 0), n.feed(&junk));
    try testing.expectEqual(@as(u32, 1), g_err_frame);
    try testing.expectEqual(@as(u32, 10), n.stats().bad);
    try testing.expectEqual(@as(u32, 0), n.stats().resync);
}

// ---- 空控制字与重同步开关 ----

test "AF 00 是空控制字: 静默丢弃, 不触发也不报错" {
    Capture.clear();
    var n = try makeNode(0, false, true, false);
    try n.bindCmd(5, onCmd, null);
    n.bindData(onData, null);
    try n.bindError(err_any, onErrFrame, null);
    g_cmd_cnt = 0;
    g_data_cnt = 0;
    g_err_frame = 0;

    try testing.expectEqual(@as(u32, 0), n.feed(&[_]u8{ 0xAF, 0x00 }));
    try testing.expectEqual(@as(u32, 0), g_cmd_cnt);
    try testing.expectEqual(@as(u32, 0), g_data_cnt);
    try testing.expectEqual(@as(usize, 0), Capture.len); // 不回任何应答
    try testing.expectEqual(@as(u32, 0), g_err_frame); // 不报错
    const st = n.stats();
    try testing.expectEqual(@as(u32, 0), st.frames + st.bad + st.drop);

    // 丢完空控制字, 紧跟的真帧照收
    try testing.expectEqual(@as(u32, 1), n.feed(&[_]u8{ 0xAF, 0x00, 0xAF, 0x24, 0x05 }));
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
    try testing.expectEqual(@as(u32, 5), g_cmd);
}

test "AF 00 在严格模式下同样静默丢弃" {
    Capture.clear();
    var n = try makeNodeStrict(0);
    try n.bindError(err_any, onErrFrame, null);
    g_err_frame = 0;
    try testing.expectEqual(@as(u32, 0), n.feed(&[_]u8{ 0xAF, 0x00 }));
    try testing.expectEqual(@as(u32, 0), g_err_frame);
    try testing.expectEqual(@as(u32, 0), n.stats().bad);
}

test "数据域里的 AF 不切帧" {
    Capture.clear();
    var n = try makeNode(0, true, true, false);
    try n.bindCmdData(5, onCmd, null);
    const payload = [_]u8{ 0xAF, 0xAF, 0x24, 0x05, 0x00, 0xAF };
    try n.sendCmdData(0, 5, &payload);
    const frame = Capture.slice();

    // 换一个干净节点收这一帧
    var m = try makeNode(0, true, true, false);
    try m.bindCmdData(5, onCmd, null);
    g_cmd_cnt = 0;
    g_len = 99;
    try testing.expectEqual(@as(u32, 1), m.feed(frame));
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
    try testing.expectEqual(@as(u32, payload.len), g_len);
}

test "resync_tries = 0 关闭救帧" {
    Capture.clear();
    var n = try Node.init(.{
        .crc = true,
        .echo = true,
        .resync_tries = 0,
        .tx_buf = &tx_buf,
        .rx_buf = &rx_buf,
        .write = Capture.write,
    });
    try n.bindCmd(5, onCmd, null);
    try n.bindError(Err.frame, onErrFrame, null);
    g_cmd_cnt = 0;
    g_err_frame = 0;

    const f = n.feed(&[_]u8{ 0xAF, 0x65, 0x05, 0x05, 0xAF, 0x24, 0x05, 0xAA, 0xBB, 0x00, 0x00 });
    try testing.expectEqual(@as(u32, 0), f);
    try testing.expectEqual(@as(u32, 0), g_cmd_cnt); // 不许凭数据里的 0xAF 起帧
    try testing.expectEqual(@as(u32, 1), g_err_frame); // 坏帧本身照报
}

test "字段收齐但帧尾 CRC 放不下: 整帧作废, 不做越界移位" {
    Capture.clear();
    var small: [11]u8 = undefined;
    var n = try Node.init(.{
        .crc = true,
        .echo = true,
        .tx_buf = &tx_buf,
        .rx_buf = &small,
        .write = Capture.write,
    });
    try n.bindCmd(5, onCmd, null);
    g_cmd_cnt = 0;

    // 1+1+2+2+4 = 10 字节头部, 11 字节缓冲放不下 2 字节 CRC
    const bad = [_]u8{ 0xAF, 0xDC, 1, 1, 1, 1, 5, 0, 0, 0, 0, 0, 0xAF, 0x24, 0x05 };
    try testing.expectEqual(@as(u32, 1), n.feed(&bad)); // 残帧丢弃, 真帧照收
    try testing.expectEqual(@as(u32, 1), g_cmd_cnt);
    const st = n.stats();
    try testing.expectEqual(@as(u32, 1), st.drop);
    try testing.expectEqual(@as(u32, 1), st.frames);
}
