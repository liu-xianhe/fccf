//! FCCF v0.11 协议实现（Zig，单文件、零依赖）
//!
//! 帧头 `AF 55`，其后两个控制字节：
//!   protoCtrl: m_s(单/双地址) | crc | echo | addr_size | 保留
//!   cmdCtrl:   err(错误消息) | rw(读写) | user_size | len_size | 保留
//!
//! **protoCtrl 全程不变**：请求、成功应答、错误帧逐位相同。地址宽度属于链路属性，
//! 它一变帧结构就变，所以放在协议控制里，不能随命令走。命令身份是
//! `cmdCtrl & cmdKeyMask`（去掉 err 位）：rw 参与身份（读写是两条命令），
//! user 不参与——它是逐帧可变的定宽短数据。
//!
//! 拓扑：单主机 + 多从机。addr_size=0 点对点直连；m_s=0 单地址总线
//! （地址即从机身份，不匹配静默丢弃）；m_s=1 双地址交换（目标 + 源）。
//!
//! ## 分层：协议细节不出库
//!
//! 业务代码只接触两样东西——`user` 与数据域。地址、回传值、三种宽度、CRC、
//! 错误帧组包全部由库处理。因此：
//!   * 设备端处理函数是 `(user, in, ctx) -> Result`，返回状态码与应答数据；
//!   * 主机应答回调是 `(user, data, ctx)`，没有帧；
//!   * `Frame` 只出现在可选的 `Config.onRawFrame` 钩子里（桥接、日志、诊断）。
//!
//! ## 回传值（echo）
//!
//! echo 位打开时，cmdCtrl 之后紧跟 2 字节回传值。它属于协议层：**由库从 0 开始
//! 自增分配**，回绕 0xFFFF、跳过在途事务占用的值；调用方既不给也拿不到。
//! 事务配对靠「哪个 request 的回调」，而不是靠数字。应答原样回填不重新分配。
//!
//! ## 读模式（rw=1）
//!
//! 长度字段只声明「要读多少字节」，请求止于长度字段、无数据域；应答按实际字节数
//! 带数据。同一个 `rw=1` 帧在主机侧是应答、在从机侧是请求，纯靠帧内容无法区分，
//! 所以需要 `Config.role` 显式声明角色，`frameLenEx` 也需要方向参数。
//!
//! ## 错误消息
//!
//! 处理函数返回非 0 错误码即自动组错误帧（cmdCtrl = err=1 + rw 继承 + user_size=2
//! + len_size=0，错误码放 2 字节 user）。主机收到错误帧只走本地错误通道，
//! 不进应答回调，也不重传。
//!
//! ## 代码约定
//!
//! * 类型 `TitleCase`，函数 / 字段 / 常量 `camelCase`（与 std 一致）；
//! * 帧的 `protoCtrl` / `cmdCtrl` 是解析状态的唯一真源，宽度按需派生，不另存副本；
//! * 回调签名统一收尾于 `ctx`，不额外塞 `*Node`——需要什么就放进 `ctx`。

const std = @import("std");

// ==================================================================
// 协议常量
// ==================================================================

pub const head1: u8 = 0xAF;
pub const head2: u8 = 0x55;
pub const headBytes: u32 = 2;
pub const ctrlBytes: u32 = 2;

/// 地址保留值，不能作为有效地址
pub const addrReserved: u32 = 0xFFFFFFFF;
pub const addrMax: u32 = 0xFFFFFFFE;

pub const protoMS: u8 = 0x80; // 0=单地址 1=双地址（带源地址）
pub const protoCrc: u8 = 0x40;
pub const protoEcho: u8 = 0x20;
pub const protoAddrPos: u3 = 3;
pub const protoAddrMask: u8 = 3 << protoAddrPos;
pub const protoReservedMask: u8 = 0x07;

pub const cmdErr: u8 = 0x80;
pub const cmdRw: u8 = 0x40;
pub const cmdUserPos: u3 = 4;
pub const cmdUserMask: u8 = 3 << cmdUserPos;
pub const cmdLenPos: u3 = 2;
pub const cmdLenMask: u8 = 3 << cmdLenPos;
pub const cmdReservedMask: u8 = 0x03;
/// 命令身份：去掉 err 位后的 cmdCtrl
pub const cmdKeyMask: u8 = 0x7F;

/// 宽度编码：0/1/2/3 -> 0/1/2/4 字节
pub const sizeNone: u8 = 0;
pub const size1: u8 = 1;
pub const size2: u8 = 2;
pub const size4: u8 = 3;

/// 地址宽度的 protoCtrl 片段，便于组合：
/// `send(0xA5, protoEcho | protoA2, 0x10, ...)`
pub const protoA1: u8 = size1 << protoAddrPos;
pub const protoA2: u8 = size2 << protoAddrPos;
pub const protoA4: u8 = size4 << protoAddrPos;

pub const crc16Bytes: u32 = 2;
pub const crc32Bytes: u32 = 4;

pub const timeoutMs: u32 = 10;
pub const retryBudgetMs: u32 = 50;
/// 首发 + 4 次重传，不超过 5 次
pub const triesMax: u32 = 5;
pub const dedupMs: u32 = retryBudgetMs + timeoutMs;

pub const frameIdleMs: u32 = 100;
pub const resyncTries: u32 = 4;
pub const rxMin: usize = 4;
pub const txMin: usize = 6;

pub const bindSlots: usize = 12;
pub const reqSlots: usize = 8;
pub const errSlots: usize = 6;

// 编译期功能裁剪，与 C 版宏一一对应。改成 false 即关闭，未走到的分支会被
// 编译器剔除；帧格式不变，收到对应控制位报 Err.unsupported。
const featAddr = true;
const featSrc = true;
const featEcho = true;
const featCrc16 = true;
const featCrc32 = true;
const featLong = true;

// ==================================================================
// 错误
// ==================================================================

/// 协议错误码：处理函数返回值，也出现在错误帧的 2 字节 user 里
pub const Err = struct {
    pub const none: u8 = 0x00;
    pub const unknownCmd: u8 = 0x01;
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
    pub const notReady: u8 = 0x23;
    pub const unspec: u8 = 0x7F;
    pub const any: u8 = 0xFF;
};

/// 本地 API 错误。协议错误码走 `Err`，不在这里
pub const Error = error{
    BadArg,
    NoSpace,
    TxBusy,
    NoWrite,
    Disabled,
};

// ==================================================================
// 公开类型
// ==================================================================

/// 节点角色：读方向下「长度字段是声明还是计数」由此决定。
/// master 收到的帧是应答（rw=1 时按长度字段读数据域）；
/// slave / both 收到的帧按请求处理（rw=1 时没有数据域）。
/// 一主多从总线上每个节点只承担一种角色。
pub const Role = enum { both, master, slave };

/// 解码后的一帧。**只出现在 `Config.onRawFrame` 钩子里**：业务回调只收数据，
/// 协议细节不出库。宽度、地址、回传、校验都由库解释。
pub const Frame = struct {
    protoCtrl: u8 = 0,
    cmdCtrl: u8 = 0,
    /// 双地址模式的源地址，否则 0
    src: u32 = 0,
    /// 单地址模式为从机地址；双地址模式为目标地址
    dst: u32 = 0,
    /// 定宽短数据；错误帧里是 2 字节错误码
    user: u32 = 0,
    echoValue: u16 = 0,
    /// 长度字段原值：读请求里是「要读多少字节」的声明，应答里是数据字节数
    lenField: u32 = 0,
    /// 指向 RxBuf，仅在本帧处理期间有效
    data: []const u8 = &.{},

    pub fn hasEcho(self: Frame) bool {
        return (self.protoCtrl & protoEcho) != 0;
    }

    pub fn isRead(self: Frame) bool {
        return (self.cmdCtrl & cmdRw) != 0;
    }

    pub fn isError(self: Frame) bool {
        return (self.cmdCtrl & cmdErr) != 0;
    }

    /// 命令身份：去掉 err 位
    pub fn cmdKey(self: Frame) u8 {
        return self.cmdCtrl & cmdKeyMask;
    }

    pub fn addrWidth(self: Frame) u32 {
        return addrWidthOf(self.protoCtrl);
    }
};

/// 设备端处理函数的返回值：状态码 + 应答数据。
/// 应答沿用请求的 cmdCtrl 与 user，所以这里只管数据域（可以不回）。
pub const Result = struct {
    code: u8 = Err.none,
    data: []const u8 = &.{},
};

pub const Stats = struct {
    /// 收齐并通过校验的帧
    frames: u32 = 0,
    /// 结构 / CRC 错
    bad: u32 = 0,
    /// 超长或半帧断流被丢弃
    drop: u32 = 0,
    /// 坏帧内重同步次数
    resync: u32 = 0,
    /// 命中被裁剪功能
    unsupported: u32 = 0,
};

/// 物理层发送出口
pub const WriteFn = *const fn (ctx: ?*anyopaque, bytes: []const u8) void;

/// 设备端命令处理：`user` 是随帧携带的定宽短数据，`in` 是数据域
/// （读命令没有数据域，`in` 为空）。返回非 0 错误码由库自动组错误帧。
pub const CmdFn = *const fn (user: u32, in: []const u8, ctx: ?*anyopaque) Result;

/// 主机应答回调：成功应答到达（已按回传值配对）
pub const ReplyFn = *const fn (user: u32, data: []const u8, ctx: ?*anyopaque) void;

/// 本地错误回调：坏帧 / 超时 / 收到的错误消息 / 裁剪掉的功能，主从共用一条通道
pub const ErrorFn = *const fn (code: u8, ctx: ?*anyopaque) void;

/// 原始帧钩子（可选）：每收齐一帧、分发之前回调一次。
/// 业务回调看不到地址与回传值，桥接 / 日志 / 诊断需要时挂这里。只读。
pub const RawFn = *const fn (f: *const Frame, ctx: ?*anyopaque) void;

pub const Config = struct {
    /// 本机地址；0 = 不启用地址（点对点直连或主机无地址）
    addr: u32 = 0,
    /// 默认目标地址，send / request 传 0 时用它
    dst: u32 = 0,
    /// 读帧方向判定
    role: Role = .both,
    /// 严格模式：只认带 CRC 的帧
    requireCrc: bool = false,
    /// 单次响应窗口 ms
    timeout: u32 = timeoutMs,
    /// 事务总预算 ms
    retryBudget: u32 = retryBudgetMs,
    /// 半帧静默超时 ms，0 = 关闭
    frameIdle: u32 = frameIdleMs,
    /// 坏帧内最多重同步几次，0 = 关闭救帧
    resyncTries: u32 = resyncTries,
    /// 必填：发送缓冲，同时用作重发副本
    txBuf: []u8,
    /// 必填：接收缓冲
    rxBuf: []u8,
    /// 可选：给了才启用设备端去重
    dupBuf: ?[]u8 = null,
    /// init 时必填
    write: ?WriteFn = null,
    /// 透传给 write
    ctx: ?*anyopaque = null,
    /// 可选原始帧钩子
    onRawFrame: ?RawFn = null,
    rawCtx: ?*anyopaque = null,
};

// ==================================================================
// 内部表
// ==================================================================

/// 绑定项：键是 cmdCtrl 去掉 err 位（rw 参与身份），protoCtrl 与 user 不参与
const Binding = struct {
    cmd: u8 = 0,
    fnPtr: ?CmdFn = null,
    ctx: ?*anyopaque = null,
};

const ErrBinding = struct {
    code: u8 = 0,
    fnPtr: ?ErrorFn = null,
    ctx: ?*anyopaque = null,
};

/// 在途事务：重发时按这些参数重新编码，故 data 须存活到事务结束
const Txn = struct {
    active: bool = false,
    reqProto: u8 = 0,
    reqCmd: u8 = 0,
    reqUser: u32 = 0,
    echoValue: u16 = 0,
    onResp: ?ReplyFn = null,
    ctx: ?*anyopaque = null,
    dst: u32 = 0,
    src: u32 = 0,
    data: []const u8 = &.{},
    len: u32 = 0,
    timerValid: bool = false,
    timerMs: u32 = 0,
    startMs: u32 = 0,
    retry: u32 = 0,
};

const State = enum { h1, h2, proto, cmd, echo, dst, src, user, len, data, crc, done };

/// rxByte / feed 的单字节推进结果
const Step = enum {
    /// 还需要更多字节
    more,
    /// 收齐一帧（状态已置 done）
    frame,
    /// 本帧判坏，丢弃
    fail,
    /// 缓冲装不下这帧
    over,
    /// 帧本身合法，但用了被裁剪掉的功能
    unsupported,
};

// ==================================================================
// 纯函数
// ==================================================================

fn widthBytes(code: u32) u32 {
    return if (code == size4) 4 else code;
}

/// 地址宽度来自协议控制：整套帧结构由它决定，所以它必须全程不变
fn addrWidthOf(proto: u8) u32 {
    return widthBytes((proto & protoAddrMask) >> protoAddrPos);
}

fn userWidth(cmd: u8) u32 {
    return widthBytes((cmd & cmdUserMask) >> cmdUserPos);
}

fn lenWidth(cmd: u8) u32 {
    return widthBytes((cmd & cmdLenMask) >> cmdLenPos);
}

fn crcBytes(lenWidthValue: u32) u32 {
    return if (lenWidthValue == 4) crc32Bytes else crc16Bytes;
}

fn widthMax(w: u32) u32 {
    if (w >= 4) return std.math.maxInt(u32);
    return (@as(u32, 1) << @intCast(8 * w)) - 1;
}

fn valueFits(v: u32, w: u32) bool {
    if (w == 0) return v == 0;
    if (v == addrReserved) return false;
    return v <= widthMax(w);
}

/// usize -> u32，超出饱和。饱和值放不进任何长度域，调用方据此判越界。
fn lenU32(n: usize) u32 {
    return std.math.cast(u32, n) orelse std.math.maxInt(u32);
}

fn writeLe(buf: []u8, value: u32, width: u32) void {
    var v = value;
    var i: usize = 0;
    while (i < width) : (i += 1) {
        buf[i] = @truncate(v);
        v >>= 8;
    }
}

fn readLe(bytes: []const u8, width: u32) u32 {
    var v: u32 = 0;
    var i: usize = 0;
    while (i < width) : (i += 1) {
        v |= @as(u32, bytes[i]) << @intCast(8 * i);
    }
    return v;
}

/// 错误消息命令字：err 置 1、rw 继承请求、user 固定 2 字节、长度域清零。
/// 协议控制不动，所以地址宽度自然与请求一致。
fn errorCmdFor(cmd: u8) u8 {
    return (cmd & cmdRw) | cmdErr | (size2 << cmdUserPos);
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

fn txCrcBytes(lw: u32) u32 {
    if (lw == 4) return if (featCrc32 and featLong) crc32Bytes else 0;
    return if (featCrc16) crc16Bytes else 0;
}

fn frameFingerprint(data: []const u8) u32 {
    if (featCrc32) return crc32(data);
    if (featCrc16) return crc16(data);
    var h: u32 = 2166136261; // FNV-1a：两种 CRC 都裁掉时的去重指纹
    for (data) |b| {
        h ^= b;
        h *%= 16777619;
    }
    return h;
}

fn unsupportedFeature(proto: u8, cmd: u8) bool {
    if (!featAddr and addrWidthOf(proto) != 0) return true;
    if (!featSrc and (proto & protoMS) != 0) return true;
    if (!featEcho and (proto & protoEcho) != 0) return true;
    if (!featLong and lenWidth(cmd) == 4) return true;
    if (!featCrc16 and (proto & protoCrc) != 0 and lenWidth(cmd) != 4) return true;
    if (!featCrc32 and (proto & protoCrc) != 0 and lenWidth(cmd) == 4) return true;
    return false;
}

// ==================================================================
// Node
// ==================================================================

pub const Node = struct {
    cfg: Config,

    // ---- 解析状态。帧的 protoCtrl / cmdCtrl 是唯一真源，宽度按需派生 ----
    st: State = .h1,
    pos: usize = 0,
    need: u32 = 0,
    /// 当前定宽字段的小端累加器
    acc: u32 = 0,
    dataLen: u32 = 0,
    frame: Frame = .{},

    inCb: bool = false,
    rxDirty: bool = false,
    lastRxMs: u32 = 0,
    tickMs: u32 = 0,
    stat: Stats = .{},

    // ---- 设备端 ----
    binds: [bindSlots]Binding = @splat(.{}),
    bindCnt: usize = 0,
    dupValid: bool = false,
    dupCrc: u32 = 0,
    dupTick: u32 = 0,
    dupLen: usize = 0,

    // ---- 错误通道（主从共用） ----
    errBinds: [errSlots]ErrBinding = @splat(.{}),
    errCnt: usize = 0,

    // ---- 主机 ----
    txns: [reqSlots]Txn = @splat(.{}),
    /// 下一个回传值，0 起自增，回绕 0xFFFF
    echoNext: u16 = 0,

    pub fn init(cfg: Config) Error!Node {
        if (cfg.txBuf.len < txMin or cfg.rxBuf.len < rxMin) return Error.BadArg;
        if (cfg.addr > addrMax or cfg.dst > addrMax) return Error.BadArg;
        if (cfg.write == null) return Error.NoWrite;

        var n = Node{ .cfg = cfg };
        if (n.cfg.timeout == 0) n.cfg.timeout = timeoutMs;
        if (n.cfg.retryBudget == 0) n.cfg.retryBudget = retryBudgetMs;
        if (n.cfg.retryBudget < n.cfg.timeout) n.cfg.retryBudget = n.cfg.timeout;
        if (!featCrc16 and !featCrc32) n.cfg.requireCrc = false;
        return n;
    }

    pub fn stats(self: *const Node) Stats {
        return self.stat;
    }

    // ==============================================================
    // 绑定
    // ==============================================================

    /// 绑定一条命令。只按 cmdCtrl 整字节匹配（err 位必须为 0），
    /// 重复绑同一个 cmdCtrl 即覆盖；user 不参与匹配，可逐帧变化。
    pub fn bind(self: *Node, cmd: u8, f: CmdFn, ctx: ?*anyopaque) Error!void {
        // err 是消息性质，不是命令身份
        if ((cmd & (cmdReservedMask | cmdErr)) != 0) return Error.BadArg;

        for (self.binds[0..self.bindCnt]) |*b| {
            if (b.cmd == cmd) {
                b.fnPtr = f;
                b.ctx = ctx;
                return;
            }
        }
        if (self.bindCnt >= bindSlots) return Error.NoSpace;
        self.binds[self.bindCnt] = .{ .cmd = cmd, .fnPtr = f, .ctx = ctx };
        self.bindCnt += 1;
    }

    /// 绑定错误码的处理函数。`Err.any` 是兜底项，精确码优先。
    pub fn bindError(self: *Node, code: u8, f: ErrorFn, ctx: ?*anyopaque) Error!void {
        for (self.errBinds[0..self.errCnt]) |*b| {
            if (b.code == code) {
                b.fnPtr = f;
                b.ctx = ctx;
                return;
            }
        }
        if (self.errCnt >= errSlots) return Error.NoSpace;
        self.errBinds[self.errCnt] = .{ .code = code, .fnPtr = f, .ctx = ctx };
        self.errCnt += 1;
    }

    // ==============================================================
    // 帧长预判（纯函数）
    // ==============================================================

    /// 给定已收到的前缀，返回整帧应有长度；信息不足 / 帧头错 / 字段非法返回 -1。
    /// 读帧（rw=1）的长度字段在请求里是声明、在应答里是计数，所以要给方向：
    /// isReply=false 按请求算（无数据域），true 按应答算（含数据域）。
    pub fn frameLenEx(data: []const u8, isReply: bool) i64 {
        if (data.len < headBytes + ctrlBytes) return -1;
        if (data[0] != head1 or data[1] != head2) return -1;

        const proto = data[2];
        const cmd = data[3];
        if ((proto & protoReservedMask) != 0 or (cmd & cmdReservedMask) != 0) return -1;
        if (unsupportedFeature(proto, cmd)) return -1;

        const aw = addrWidthOf(proto);
        const uw = userWidth(cmd);
        const lw = lenWidth(cmd);
        if ((proto & protoMS) != 0 and aw == 0) return -1;

        var need: u64 = headBytes + ctrlBytes;
        if ((proto & protoEcho) != 0) need += 2;
        if (aw != 0) need += aw;
        if ((proto & protoMS) != 0) need += aw;
        need += uw;
        if (data.len < need + lw) return -1;

        var dlen = readLe(data[@intCast(need)..], lw);
        // 读请求没有数据域：长度字段只是「要读多少字节」的声明
        if ((cmd & cmdRw) != 0 and !isReply) dlen = 0;
        need += lw + dlen;
        if ((proto & protoCrc) != 0) need += crcBytes(lw);
        if (need > 0x7FFFFFFF) return -1;
        return @intCast(need);
    }

    /// 等价于 `frameLenEx(data, false)`：按「收到的请求」解释
    pub fn frameLen(data: []const u8) i64 {
        return frameLenEx(data, false);
    }

    // ==============================================================
    // 编码
    // ==============================================================

    /// 把一帧写进 txBuf，返回帧长。
    /// `lenField` 是长度字段的值，`payload` 是紧随其后的实际数据：
    /// 写方向两者长度相同；读请求 lenField = 要读的字节数、payload 为空；
    /// 读应答 lenField = payload.len = 实际回传字节数。
    fn encode(
        self: *Node,
        protoIn: u8,
        cmd: u8,
        dst: u32,
        src: u32,
        user: u32,
        echoValue: u16,
        lenField: u32,
        payload: []const u8,
    ) Error!usize {
        var proto = protoIn;
        if ((proto & protoReservedMask) != 0 or (cmd & cmdReservedMask) != 0) return Error.BadArg;

        // 被裁剪的功能在发送侧静默降级：地址段、源地址段、回传值都不上线
        if (!featAddr) {
            proto &= ~protoAddrMask;
            proto &= ~protoMS;
        }
        if (!featSrc) proto &= ~protoMS;
        if (!featEcho) proto &= ~protoEcho;
        if (!featLong and lenWidth(cmd) == 4) return Error.Disabled;

        const aw = addrWidthOf(proto);
        const uw = userWidth(cmd);
        const lw = lenWidth(cmd);
        if ((proto & protoMS) != 0 and aw == 0) return Error.BadArg;
        const echoN: u32 = if ((proto & protoEcho) != 0) 2 else 0;

        if (!valueFits(user, uw) or !valueFits(lenField, lw)) return Error.BadArg;
        if (aw != 0 and (!valueFits(dst, aw) or !valueFits(src, aw))) return Error.BadArg;

        var crcN: u32 = 0;
        if ((proto & protoCrc) != 0) {
            crcN = txCrcBytes(lw);
            if (crcN == 0) proto &= ~protoCrc;
        }

        const total: u64 = headBytes + ctrlBytes + echoN + aw +
            (if ((proto & protoMS) != 0) aw else 0) + uw + lw + payload.len + crcN;
        if (total > self.cfg.txBuf.len) return Error.NoSpace;

        const p = self.cfg.txBuf;
        var i: usize = 0;
        p[i] = head1;
        i += 1;
        p[i] = head2;
        i += 1;
        p[i] = proto;
        i += 1;
        p[i] = cmd;
        i += 1;

        if (echoN != 0) {
            writeLe(p[i..], echoValue, 2);
            i += 2;
        }
        if (aw != 0) {
            writeLe(p[i..], dst, aw);
            i += @intCast(aw);
        }
        if ((proto & protoMS) != 0) {
            writeLe(p[i..], src, aw);
            i += @intCast(aw);
        }
        if (uw != 0) {
            writeLe(p[i..], user, uw);
            i += @intCast(uw);
        }
        if (lw != 0) {
            writeLe(p[i..], lenField, lw);
            i += @intCast(lw);
        }
        if (payload.len != 0) {
            @memcpy(p[i .. i + payload.len], payload);
            i += payload.len;
        }
        if (crcN != 0) {
            const crc: u32 = if (lw == 4) crc32(p[0..i]) else crc16(p[0..i]);
            writeLe(p[i..], crc, crcN);
            i += @intCast(crcN);
        }
        return i;
    }

    // ==============================================================
    // 解码状态机
    // ==============================================================

    fn rxReset(self: *Node) void {
        self.st = .h1;
        self.pos = 0;
        self.need = 0;
        self.acc = 0;
    }

    // 宽度一律从帧的控制字节派生，不另存副本——省掉一处可能失同步的状态
    fn addrSize(self: *const Node) u32 {
        return self.frame.addrWidth();
    }

    fn userSize(self: *const Node) u32 {
        return userWidth(self.frame.cmdCtrl);
    }

    fn lenSize(self: *const Node) u32 {
        return lenWidth(self.frame.cmdCtrl);
    }

    fn rxCrcBytes(self: *const Node) u32 {
        return if ((self.frame.protoCtrl & protoCrc) != 0) crcBytes(self.lenSize()) else 0;
    }

    /// 读帧是否带数据域取决于本节点收到的方向：主机收到的是应答（有数据），
    /// 从机与 both 收到的是请求（长度字段只是声明）。
    fn readFrameHasData(self: *const Node) bool {
        return self.cfg.role == .master;
    }

    /// 累加一个字节；返回 true 表示当前字段读满
    fn takeByte(self: *Node, b: u8, width: u32) bool {
        const shift: u5 = @intCast(8 * (width - self.need));
        self.acc |= @as(u32, b) << shift;
        self.need -= 1;
        return self.need == 0;
    }

    fn crcOk(self: *const Node) bool {
        const width = self.rxCrcBytes();
        const body = self.cfg.rxBuf[0 .. self.pos - width];
        return switch (width) {
            crc32Bytes => featCrc32 and crc32(body) == self.acc,
            else => featCrc16 and crc16(body) == @as(u16, @truncate(self.acc)),
        };
    }

    fn goCrc(self: *Node) void {
        if ((self.frame.protoCtrl & protoCrc) != 0) {
            self.st = .crc;
            self.need = self.rxCrcBytes();
            self.acc = 0;
        } else {
            self.st = .done;
        }
    }

    /// 进入数据域。返回 false 表示缓冲装不下这帧，调用方应丢弃
    fn goData(self: *Node) bool {
        const tail = self.rxCrcBytes();
        const room = self.cfg.rxBuf.len - self.pos;
        self.frame.data = &.{};
        if (room < tail or self.dataLen > room - tail) {
            self.st = .h1;
            return false;
        }
        if (self.dataLen != 0) {
            const n: usize = @intCast(self.dataLen);
            self.frame.data = self.cfg.rxBuf[self.pos .. self.pos + n];
            self.st = .data;
            self.need = self.dataLen;
        } else {
            self.goCrc();
        }
        return true;
    }

    fn goLen(self: *Node) bool {
        if (self.lenSize() != 0) {
            self.st = .len;
            self.need = self.lenSize();
            self.acc = 0;
            return true;
        }
        self.dataLen = 0;
        return self.goData();
    }

    fn goUser(self: *Node) bool {
        if (self.userSize() != 0) {
            self.st = .user;
            self.need = self.userSize();
            self.acc = 0;
            return true;
        }
        self.frame.user = 0;
        return self.goLen();
    }

    fn goSrc(self: *Node) bool {
        if ((self.frame.protoCtrl & protoMS) != 0 and self.addrSize() != 0) {
            self.st = .src;
            self.need = self.addrSize();
            self.acc = 0;
            return true;
        }
        self.frame.src = 0;
        return self.goUser();
    }

    fn goDst(self: *Node) bool {
        if (self.addrSize() != 0) {
            self.st = .dst;
            self.need = self.addrSize();
            self.acc = 0;
            return true;
        }
        return self.goSrc();
    }

    fn goEcho(self: *Node) bool {
        if ((self.frame.protoCtrl & protoEcho) != 0) {
            self.st = .echo;
            self.need = 2;
            self.acc = 0;
            return true;
        }
        return self.goDst();
    }

    fn rxByte(self: *Node, b: u8) Step {
        if (self.st == .h1) {
            if (b != head1) return .more;
            if (self.cfg.rxBuf.len < rxMin) return .fail;
            self.pos = 0;
            self.cfg.rxBuf[self.pos] = b;
            self.pos += 1;
            self.st = .h2;
            return .more;
        }

        if (self.pos >= self.cfg.rxBuf.len) return .over;
        self.cfg.rxBuf[self.pos] = b;
        self.pos += 1;

        // 除前四个定长状态外，need 归零就说明状态推进出了错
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
                if ((b & protoReservedMask) != 0) return .fail;
                if (self.cfg.requireCrc and (b & protoCrc) == 0) return .fail;
                // 双地址模式必须有地址：同一个字节内就能判死
                if ((b & protoMS) != 0 and addrWidthOf(b) == 0) return .fail;
                self.frame.protoCtrl = b;
                self.st = .cmd;
            },
            .cmd => {
                if ((b & cmdReservedMask) != 0) return .fail;
                if (unsupportedFeature(self.frame.protoCtrl, b)) return .unsupported;
                self.frame.cmdCtrl = b;
                // 无长度字段的帧不能残留上一帧的声明值
                self.frame.user = 0;
                self.frame.echoValue = 0;
                self.frame.lenField = 0;
                self.frame.dst = 0;
                self.frame.src = 0;
                self.frame.data = &.{};
                self.dataLen = 0;
                if (!self.goEcho()) return .over;
            },
            .echo => if (self.takeByte(b, 2)) {
                self.frame.echoValue = @truncate(self.acc);
                if (!self.goDst()) return .over;
            },
            .dst => if (self.takeByte(b, self.addrSize())) {
                self.frame.dst = self.acc;
                if (!self.goSrc()) return .over;
            },
            .src => if (self.takeByte(b, self.addrSize())) {
                self.frame.src = self.acc;
                if (!self.goUser()) return .over;
            },
            .user => if (self.takeByte(b, self.userSize())) {
                self.frame.user = self.acc;
                if (!self.goLen()) return .over;
            },
            .len => if (self.takeByte(b, self.lenSize())) {
                self.frame.lenField = self.acc; // 原值：读请求里是声明
                self.dataLen = self.acc;
                // 读请求止于长度字段，后面没有数据域
                if ((self.frame.cmdCtrl & cmdRw) != 0 and !self.readFrameHasData())
                    self.dataLen = 0;
                if (!self.goData()) return .over;
            },
            .data => {
                self.need -= 1;
                if (self.need == 0) self.goCrc();
            },
            .crc => if (self.takeByte(b, self.rxCrcBytes())) {
                if (!self.crcOk()) return .fail;
                self.st = .done;
            },
            .done => {},
            .h1 => unreachable,
        }
        return if (self.st == .done) .frame else .more;
    }

    /// 坏帧救帧：从帧头之后找下一个 AF 55 重放。返回救出的帧数（0 或 1）
    fn rxResync(self: *Node) usize {
        var end = self.pos;
        var tries: u32 = 0;

        while (tries < self.cfg.resyncTries and end >= headBytes) {
            var start: usize = 0;
            tries += 1;
            var k: usize = 1;
            while (k + 1 < end) : (k += 1) {
                if (self.cfg.rxBuf[k] == head1 and self.cfg.rxBuf[k + 1] == head2) {
                    start = k;
                    break;
                }
            }
            if (start == 0) break;

            self.rxReset();
            var r: Step = .more;
            k = start;
            while (k < end) : (k += 1) {
                r = self.rxByte(self.cfg.rxBuf[k]);
                if (r != .more) break;
            }
            self.stat.resync += 1;

            if (r == .frame) {
                self.handleFrame();
                self.rxReset();
                self.stat.frames += 1;
                return 1;
            }
            if (r == .more) return 0;
            end = self.pos;
        }
        self.rxReset();
        return 0;
    }

    // ==============================================================
    // 分发
    // ==============================================================

    fn findBind(self: *Node, cmd: u8) ?*Binding {
        for (self.binds[0..self.bindCnt]) |*b| {
            if (b.cmd == cmd) return b;
        }
        return null;
    }

    fn findErr(self: *Node, code: u8) ?*ErrBinding {
        for (self.errBinds[0..self.errCnt]) |*b| {
            if (b.code == code) return b;
        }
        return null;
    }

    fn emitError(self: *Node, code: u8) void {
        const b = self.findErr(code) orelse self.findErr(Err.any) orelse return;
        const f = b.fnPtr orelse return;
        self.inCb = true;
        f(code, b.ctx);
        self.inCb = false;
    }

    fn findTxn(self: *Node, echoValue: u16) ?*Txn {
        for (&self.txns) |*t| {
            if (t.active and t.echoValue == echoValue) return t;
        }
        return null;
    }

    /// 取一个空闲事务槽
    fn freeSlot(self: *Node) ?*Txn {
        for (&self.txns) |*t| {
            if (!t.active) return t;
        }
        return null;
    }

    fn writeFrame(self: *Node, len: usize) void {
        const w = self.cfg.write orelse return;
        self.inCb = true;
        w(self.cfg.ctx, self.cfg.txBuf[0..len]);
        self.inCb = false;
    }

    fn cacheReply(self: *Node, len: usize) void {
        const buf = self.cfg.dupBuf orelse return;
        if (len == 0 or len > buf.len) return;
        @memcpy(buf[0..len], self.cfg.txBuf[0..len]);
        self.dupLen = len;
        self.dupTick = self.tickMs;
        self.dupValid = true;
    }

    /// 应答地址：单地址模式回填本机，双地址模式回到请求源地址
    fn replyDst(self: *const Node, req: *const Frame, proto: u8) u32 {
        if (addrWidthOf(proto) == 0) return 0;
        var d: u32 = if ((proto & protoMS) != 0) req.src else self.cfg.addr;
        if (d == 0) d = req.dst;
        return d;
    }

    /// 成功应答：protoCtrl 逐位继承请求，cmdCtrl 与 user 沿用请求（err 清零），
    /// 回传值原样回填。用户只决定数据域。
    fn sendOkReply(self: *Node, req: *const Frame, data: []const u8) void {
        const proto = req.protoCtrl;
        const cmd = req.cmdKey();
        const dlen = lenU32(data.len);
        const total = self.encode(
            proto,
            cmd,
            self.replyDst(req, proto),
            self.cfg.addr,
            req.user,
            req.echoValue,
            dlen,
            data,
        ) catch return;
        self.writeFrame(total);
        self.cacheReply(total);
    }

    /// 错误消息：err=1，错误码放固定 2 字节 user，无长度 / 数据域；
    /// 协议控制、地址、回传值与请求完全一致。
    fn sendErrorReply(self: *Node, req: *const Frame, code: u8) void {
        const proto = req.protoCtrl;
        const total = self.encode(
            proto,
            errorCmdFor(req.cmdCtrl),
            self.replyDst(req, proto),
            self.cfg.addr,
            code,
            req.echoValue,
            0,
            &.{},
        ) catch return;
        self.writeFrame(total);
        self.cacheReply(total);
    }

    /// 业务回调用例：拿到 Result 后决定发成功应答还是错误帧
    fn dispatch(self: *Node, b: *Binding, f: *const Frame) void {
        const cb = b.fnPtr orelse return;
        self.inCb = true;
        const r = cb(f.user, f.data, b.ctx);
        self.inCb = false;

        if (r.code != Err.none) return self.sendErrorReply(f, r.code);
        const dlen = lenU32(r.data.len);
        // 应答放不进请求声明的长度域 -> LENGTH，不截断
        if (!valueFits(dlen, lenWidth(f.cmdCtrl))) return self.sendErrorReply(f, Err.length);
        // 读命令回传超过主机声明的读取大小 -> PARAM
        if (f.isRead() and dlen > f.lenField) return self.sendErrorReply(f, Err.param);
        self.sendOkReply(f, r.data);
    }

    fn handleFrame(self: *Node) void {
        const f = self.frame;
        const body = self.cfg.rxBuf[0 .. self.pos - self.rxCrcBytes()];
        const fp = frameFingerprint(body);

        // 原始帧钩子：错误帧、应答、请求都会经过这里
        if (self.cfg.onRawFrame) |hook| {
            self.inCb = true;
            hook(&f, self.cfg.rawCtx);
            self.inCb = false;
        }

        // 事务匹配优先于地址过滤：单地址总线模式下应答携带的是从机自身地址，
        // 主机必须按回传值认领，不能拿它和本机地址比较。
        const t: ?*Txn = if (f.hasEcho()) self.findTxn(f.echoValue) else null;

        if (f.isError()) {
            const code: u8 = if (f.user <= 0xFF) @intCast(f.user) else Err.unspec;
            if (t) |tx| {
                tx.active = false;
                self.emitError(code);
                return;
            }
            if (self.addrSize() != 0 and (self.cfg.addr == 0 or f.dst != self.cfg.addr)) return;
            self.emitError(code);
            return;
        }

        if (t) |tx| {
            const cb = tx.onResp;
            const ctx = tx.ctx;
            tx.active = false;
            if (cb) |fnPtr| {
                self.inCb = true;
                fnPtr(f.user, f.data, ctx);
                self.inCb = false;
            }
            return;
        }

        // 地址不匹配静默丢弃：不应答、不回错误帧。addr_size=0 是点对点直连，不筛地址。
        if (self.addrSize() != 0 and (self.cfg.addr == 0 or f.dst != self.cfg.addr)) return;

        // 设备端去重：同一帧的重发直接重放上次应答，不重复执行
        if (self.dupValid and fp == self.dupCrc and self.dupLen != 0 and
            (self.tickMs -% self.dupTick) < dedupMs)
        {
            self.writeFrame(self.dupLen);
            return;
        }

        if (self.findBind(f.cmdKey())) |b| {
            self.dispatch(b, &f);
        } else {
            self.sendErrorReply(&f, Err.unknownCmd);
        }
        self.dupCrc = fp;
    }

    // ==============================================================
    // 发送
    // ==============================================================

    /// 回传值分配：从 echoNext 起找第一个未被在途事务占用的值。
    /// 在用的至多 reqSlots 个，所以 reqSlots + 1 次尝试必有空位。
    fn allocEcho(self: *Node) u16 {
        var tries: usize = 0;
        while (tries <= reqSlots) : (tries += 1) {
            const v = self.echoNext;
            self.echoNext +%= 1;
            if (self.findTxn(v) == null) return v;
        }
        const v = self.echoNext;
        self.echoNext +%= 1;
        return v;
    }

    fn submit(
        self: *Node,
        dst: u32,
        proto: u8,
        cmd: u8,
        user: u32,
        data: []const u8,
        len: u32,
        onResp: ?ReplyFn,
        ctx: ?*anyopaque,
    ) Error!void {
        if (self.cfg.write == null) return Error.NoWrite;
        // 主机不发错误消息，err 位由协议层置
        if ((proto & protoReservedMask) != 0 or (cmd & (cmdReservedMask | cmdErr)) != 0)
            return Error.BadArg;
        if (!featLong and lenWidth(cmd) == 4) return Error.Disabled;
        if (!valueFits(user, userWidth(cmd)) or !valueFits(len, lenWidth(cmd)))
            return Error.BadArg;

        // 读请求：len 是声明，帧内不带数据；写方向：len 必须等于实际字节数
        if ((cmd & cmdRw) != 0) {
            if (data.len != 0) return Error.BadArg;
        } else if (len != lenU32(data.len)) return Error.BadArg;

        // request 必须打开回传位，否则无法配对
        if (onResp != null and (proto & protoEcho) == 0) return Error.BadArg;

        const d: u32 = if (dst != 0) dst else self.cfg.dst;
        if (d > addrMax) return Error.BadArg;

        // 双地址模式必须同时有目标地址和本机源地址
        if (featSrc and (proto & protoMS) != 0 and
            (addrWidthOf(proto) == 0 or self.cfg.addr == 0))
            return Error.BadArg;

        // 单地址总线：多从机可能同时应答，主机必须串行。
        // 双地址交换模式由交换设备串行桥接，允许并行登记。
        if (featAddr and addrWidthOf(proto) != 0 and (proto & protoMS) == 0) {
            if (self.busy()) return Error.TxBusy;
        }

        const slot: ?*Txn = if (onResp != null)
            (self.freeSlot() orelse return Error.NoSpace)
        else
            null;

        // 只有这一帧真的要携带回传值时才消耗序号，纯写帧不推进游标
        const echoValue: u16 = if ((proto & protoEcho) != 0) self.allocEcho() else 0;
        const total = try self.encode(proto, cmd, d, self.cfg.addr, user, echoValue, len, data);

        if (slot) |t| {
            t.* = .{
                .active = true,
                .reqProto = proto,
                .reqCmd = cmd,
                .reqUser = user,
                .echoValue = echoValue,
                .onResp = onResp,
                .ctx = ctx,
                .dst = d,
                .src = self.cfg.addr,
                .data = data,
                .len = len,
            };
        }
        self.writeFrame(total);
    }

    /// 发一帧，不建事务：不重传、不判超时、不收应答回调。
    /// `len` 是长度字段的值：写方向必须等于 data.len；读方向 data 必须为空，
    /// len 表示要读多少字节，0 表示只探活。
    pub fn send(
        self: *Node,
        dst: u32,
        proto: u8,
        cmd: u8,
        user: u32,
        data: []const u8,
        len: u32,
    ) Error!void {
        return self.submit(dst, proto, cmd, user, data, len, null, null);
    }

    /// 发请求并建事务：要求 proto 带 echo 位，否则 BadArg。
    /// 回传值与事务槽都由库分配；成功应答进 onResp，错误消息与超时走错误通道。
    /// 重传会按同样参数重新编码，`data` 须存活到事务结束。
    pub fn request(
        self: *Node,
        dst: u32,
        proto: u8,
        cmd: u8,
        user: u32,
        data: []const u8,
        len: u32,
        onResp: ReplyFn,
        ctx: ?*anyopaque,
    ) Error!void {
        return self.submit(dst, proto, cmd, user, data, len, onResp, ctx);
    }

    // ==============================================================
    // 驱动
    // ==============================================================

    pub fn feed(self: *Node, data: []const u8) usize {
        if (self.inCb) return 0;
        var frames: usize = 0;
        var reported = false;
        self.rxDirty = true;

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
                    if (reported) continue;
                    reported = true;
                    self.emitError(Err.unsupported);
                },
                .fail, .over => |step| {
                    if (step == .fail) self.stat.bad += 1 else self.stat.drop += 1;
                    frames += self.rxResync();
                    if (reported) continue;
                    reported = true;
                    self.emitError(Err.frame);
                },
                .more => {},
            }
        }
        return frames;
    }

    pub fn poll(self: *Node, now: u32) void {
        if (self.inCb) return;
        self.tickMs = now;

        if (self.rxDirty) {
            self.lastRxMs = now;
            self.rxDirty = false;
        }
        if (self.st != .h1 and self.cfg.frameIdle != 0 and
            (now -% self.lastRxMs) >= self.cfg.frameIdle)
        {
            self.rxReset();
            self.stat.drop += 1;
        }

        for (&self.txns) |*t| {
            if (!t.active) continue;

            if (!t.timerValid) {
                t.startMs = now;
                t.timerMs = now;
                t.timerValid = true;
                continue;
            }
            if ((now -% t.timerMs) < self.cfg.timeout) continue;

            // 预算用尽：事务结束并抛错，不再重发
            if ((now -% t.startMs) >= self.cfg.retryBudget) {
                t.active = false;
                self.emitError(Err.timeout);
                continue;
            }
            const total = self.encode(
                t.reqProto,
                t.reqCmd,
                t.dst,
                t.src,
                t.reqUser,
                t.echoValue,
                t.len,
                t.data,
            ) catch continue;
            self.writeFrame(total);
            t.retry += 1;
            t.timerMs = now;
        }
    }

    pub fn busy(self: *const Node) bool {
        for (self.txns) |t| {
            if (t.active) return true;
        }
        return false;
    }

    /// 丢弃全部在途事务，不报错。
    /// 回传值不对外暴露，所以只有「全部取消」，没有按 id 取消。
    pub fn abort(self: *Node) void {
        for (&self.txns) |*t| t.active = false;
    }
};

// ==================================================================
// 测试
// ==================================================================

// 控制字节：proto = m_s|crc|echo|addr_size，cmd = err|rw|user_size|len_size
const pEcho: u8 = protoEcho;
const pA2: u8 = protoA2; // 2 字节地址
const c1u: u8 = 0x10; // 1B user
const c1uD: u8 = 0x14; // 1B user + 1B 长度
const r1u: u8 = 0x50; // rw=1, 1B user
const r1uD: u8 = 0x54; // rw=1, 1B user + 1B 长度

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

    fn init(self: *Fixture, addr: u32, dst: u32, dedup: bool, role: Role) !void {
        var cfg = Config{
            .addr = addr,
            .dst = dst,
            .role = role,
            .txBuf = &self.tx,
            .rxBuf = &self.rx,
            .write = Ctx.write,
            .ctx = @ptrCast(&self.ctx),
            .onRawFrame = onRaw,
        };
        if (dedup) cfg.dupBuf = &self.dup;
        self.node = try Node.init(cfg);
    }

    fn expectOut(self: *const Fixture, hex: []const u8) !void {
        try std.testing.expect(eqHex(self.ctx.out[0..self.ctx.len], hex));
    }
};

// 业务侧观测点：只有 user 与数据域
var gCmdCnt: usize = 0;
var gCmdUser: u32 = 0;
var gInLen: usize = 0;
var gSecond: bool = false;
var gReplyCnt: usize = 0;

// 协议侧观测点：由 raw 钩子填充
var gRawCnt: usize = 0;
var gProto: u8 = 0;
var gEcho: u16 = 0;
var gLenField: u32 = 0;
var gIsRead: bool = false;
var gHasData: bool = false;
var gRawUser: u32 = 0;
var gRawDst: u32 = 0;

var gErrCnt: usize = 0;
var gErrCode: u8 = 0;
var gRet: u8 = Err.none;

fn resetCounters() void {
    gCmdCnt = 0;
    gCmdUser = 0;
    gInLen = 0;
    gSecond = false;
    gReplyCnt = 0;
    gRawCnt = 0;
    gProto = 0;
    gEcho = 0;
    gLenField = 0;
    gIsRead = false;
    gHasData = false;
    gRawUser = 0;
    gRawDst = 0;
    gErrCnt = 0;
    gErrCode = 0;
    gRet = Err.none;
}

fn onRaw(f: *const Frame, _: ?*anyopaque) void {
    gRawCnt += 1;
    gProto = f.protoCtrl;
    gEcho = f.echoValue;
    gLenField = f.lenField;
    gIsRead = f.isRead();
    gHasData = f.data.len != 0;
    gRawUser = f.user;
    gRawDst = f.dst;
}

fn onCmd(user: u32, in: []const u8, _: ?*anyopaque) Result {
    gCmdCnt += 1;
    gCmdUser = user;
    gInLen = in.len;
    return .{ .code = gRet };
}

fn onCmdB(user: u32, _: []const u8, _: ?*anyopaque) Result {
    _ = user;
    gSecond = true;
    return .{};
}

fn onCmdData(_: u32, _: []const u8, _: ?*anyopaque) Result {
    return .{ .data = &[_]u8{0xAA} };
}

fn onCmdBig(_: u32, _: []const u8, _: ?*anyopaque) Result {
    return .{ .data = &[_]u8{ 0xAA, 0xBB } };
}

fn onCmdRead(user: u32, in: []const u8, _: ?*anyopaque) Result {
    gCmdCnt += 1;
    gCmdUser = user;
    gInLen = in.len;
    return .{ .data = &[_]u8{ 0xAA, 0xBB, 0xCC, 0xDD } };
}

fn onCmdReadOver(_: u32, _: []const u8, _: ?*anyopaque) Result {
    return .{ .data = &[_]u8{ 1, 2, 3, 4, 5 } };
}

fn onReply(user: u32, _: []const u8, _: ?*anyopaque) void {
    gReplyCnt += 1;
    gCmdUser = user;
}

fn onReplyData(_: u32, data: []const u8, _: ?*anyopaque) void {
    gReplyCnt += 1;
    gInLen = data.len;
}

fn onError(code: u8, _: ?*anyopaque) void {
    gErrCnt += 1;
    gErrCode = code;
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

test "crc 基准与编码格式" {
    try std.testing.expectEqual(@as(u16, 0x4B37), crc16("123456789"));
    try std.testing.expectEqual(@as(u32, 0xCBF43926), crc32("123456789"));

    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.send(0, pEcho, c1u, 5, &.{}, 0);
    try f.expectOut("AF 55 20 10 00 00 05");

    // 双地址：地址宽度写在协议控制 bit4:3
    f.ctx.clear();
    try f.init(1, 0, false, .both);
    try f.node.send(0xA5, protoMS | pEcho | pA2, c1u, 5, &.{}, 0);
    try f.expectOut("AF 55 B0 10 00 00 A5 00 01 00 05");

    // CRC16：长度字段 1 字节 -> 2 字节校验
    f.ctx.clear();
    const one = [1]u8{0x00};
    try f.init(0, 0, false, .both);
    try f.node.send(0, pEcho | protoCrc, c1uD, 5, &one, 1);
    try f.expectOut("AF 55 60 14 00 00 05 01 00 04 87");

    // 最小帧
    f.ctx.clear();
    try f.init(0, 0, false, .both);
    try f.node.send(0, 0, 0, 0, &.{}, 0);
    try f.expectOut("AF 55 00 00");

    // 写方向声明长度与实际字节数不一致 -> 拒绝
    try std.testing.expectError(Error.BadArg, f.node.send(0, 0, c1uD, 0, &one, 4));
    // 读请求不得携带数据
    try std.testing.expectError(Error.BadArg, f.node.send(0, 0, r1uD, 0, &one, 1));
}

test "帧头 AF 55 与坏帧" {
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try std.testing.expectEqual(@as(usize, 0), f.node.feed("\xAF\x00"));
    try std.testing.expectEqual(@as(usize, 0), f.node.feed("\xAF\x54\x20\x10\x05"));
    const st = f.node.stats();
    try std.testing.expect(st.bad == 2 and st.frames == 0);
}

test "回传值由库从 0 自增，回绕后归零" {
    var f = Fixture{};
    try f.init(0, 0, false, .both);

    // 不回传的帧不消耗序号
    try f.node.send(0, 0, 0, 0, &.{}, 0);
    f.ctx.clear();
    try f.node.send(0, pEcho, c1u, 5, &.{}, 0);
    try f.expectOut("AF 55 20 10 00 00 05");

    f.ctx.clear();
    try f.node.send(0, pEcho, c1u, 5, &.{}, 0);
    try f.expectOut("AF 55 20 10 01 00 05");

    // 0xFFFE -> 0xFFFF -> 0x0000
    f.node.echoNext = 0xFFFE;
    f.ctx.clear();
    try f.node.send(0, pEcho, c1u, 5, &.{}, 0);
    try f.node.send(0, pEcho, c1u, 5, &.{}, 0);
    try f.node.send(0, pEcho, c1u, 5, &.{}, 0);
    try f.expectOut("AF 55 20 10 FE FF 05 AF 55 20 10 FF FF 05 AF 55 20 10 00 00 05");
}

test "命令键是 cmdCtrl 去掉 err；user 是可变定宽数据，回传原样回填" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.bind(c1u, onCmd, null);

    _ = f.node.feed("\xAF\x55\x20\x10\x34\x12\x05");
    try std.testing.expect(gCmdCnt == 1 and gCmdUser == 5 and gRawCnt == 1);
    try f.expectOut("AF 55 20 10 34 12 05"); // 回传值原样回填

    // 同一 cmdCtrl、不同 user：仍命中同一绑定，user 只作为数据下发
    f.ctx.clear();
    _ = f.node.feed("\xAF\x55\x00\x10\x05");
    try std.testing.expect(gCmdCnt == 2 and gCmdUser == 5 and gProto == 0);

    f.ctx.clear();
    _ = f.node.feed("\xAF\x55\x20\x10\x34\x12\xFF");
    try std.testing.expect(gCmdCnt == 3 and gCmdUser == 0xFF);
}

test "读命令与写命令是两条独立命令：rw 参与身份" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.bind(c1u, onCmd, null);
    try f.node.bind(r1u, onCmdB, null);

    _ = f.node.feed("\xAF\x55\x00\x10\x05");
    try std.testing.expect(gCmdCnt == 1 and !gSecond);
    _ = f.node.feed("\xAF\x55\x00\x50\x05");
    try std.testing.expect(gSecond and gCmdCnt == 1);
}

test "未绑定自动生成错误消息，err=1 且协议控制不变" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.bind(c1u, onCmd, null);

    _ = f.node.feed("\xAF\x55\x20\x20\x34\x12\x05\x00");
    try f.expectOut("AF 55 20 A0 34 12 01 00");
}

test "回调返回错误码自动生成错误帧；成功应答沿用请求 user" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    gRet = Err.param;
    try f.node.bind(c1uD, onCmd, null);
    _ = f.node.feed("\xAF\x55\x20\x14\x34\x12\x05\x01\x00");
    try f.expectOut("AF 55 20 A0 34 12 02 00");

    resetCounters();
    var f2 = Fixture{};
    try f2.init(0, 0, false, .both);
    try f2.node.bind(c1uD, onCmdData, null);
    _ = f2.node.feed("\xAF\x55\x20\x14\x34\x12\x05\x01\x00");
    // user 沿用请求的 5，不是回调自己填的
    try f2.expectOut("AF 55 20 14 34 12 05 01 AA");
}

test "应答沿用请求 cmdCtrl：用户改不了命令宽度" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.bind(c1u, onCmdBig, null);

    // 请求没有长度字段（len_size=0）却回 2 字节数据：库回 LENGTH，cmd 沿用 0x10
    _ = f.node.feed("\xAF\x55\x20\x10\x34\x12\x05");
    try f.expectOut("AF 55 20 A0 34 12 11 00");
}

test "读模式：请求止于长度字段，数据由应答带回" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.bind(r1uD, onCmdRead, null);

    const frames = f.node.feed("\xAF\x55\x20\x54\x34\x12\x05\x04");
    try std.testing.expect(frames == 1 and gCmdCnt == 1);
    // 从机侧：没有数据域，长度字段只是声明
    try std.testing.expect(gIsRead and !gHasData and gLenField == 4 and gRawUser == 5);
    try std.testing.expect(gInLen == 0);
    try f.expectOut("AF 55 20 54 34 12 05 04 AA BB CC DD");
}

test "读应答超过声明的读取大小 -> PARAM，错误帧继承 rw" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.bind(r1uD, onCmdReadOver, null);

    _ = f.node.feed("\xAF\x55\x20\x54\x34\x12\x05\x04");
    // 错误帧继承 rw：cmd = err|rw|user 2B = 0xE0
    try f.expectOut("AF 55 20 E0 34 12 02 00");
}

test "读探活：无长度字段，读回零字节" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.bind(r1u, onCmd, null);

    _ = f.node.feed("\xAF\x55\x20\x50\x34\x12\x05");
    try std.testing.expect(gCmdCnt == 1 and gIsRead and gLenField == 0);
    try f.expectOut("AF 55 20 50 34 12 05");
}

test "无长度字段的帧不残留上一帧的声明值" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.bind(r1uD, onCmd, null);
    try f.node.bind(c1u, onCmd, null);

    _ = f.node.feed("\xAF\x55\x20\x54\x34\x12\x05\x04");
    try std.testing.expect(gLenField == 4);
    _ = f.node.feed("\xAF\x55\x20\x10\x34\x12\x05");
    try std.testing.expect(gLenField == 0 and !gIsRead);
}

test "主机读事务：请求只声明大小，应答按方向带数据" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .master);
    try f.node.request(0, pEcho, r1uD, 5, &.{}, 4, onReplyData, null);
    try f.expectOut("AF 55 20 54 00 00 05 04");

    const frames = f.node.feed("\xAF\x55\x20\x54\x00\x00\x05\x04\xAA\xBB\xCC\xDD");
    try std.testing.expect(frames == 1 and gReplyCnt == 1 and gInLen == 4);
    try std.testing.expect(!f.node.busy());
}

test "从机视角同一前缀没有数据域：role 决定读帧方向" {
    resetCounters();
    var s = Fixture{};
    try s.init(0, 0, false, .slave);
    try s.node.bind(r1uD, onCmdRead, null);

    _ = s.node.feed("\xAF\x55\x20\x54\x34\x12\x05\x04");
    try std.testing.expect(gCmdCnt == 1 and !gHasData and gLenField == 4);
}

test "主机 request 成功与错误分流" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.bindError(Err.param, onError, null);

    try f.node.request(0, pEcho, c1u, 5, &.{}, 0, onReply, null);
    _ = f.node.feed("\xAF\x55\x20\x10\x00\x00\x05");
    try std.testing.expect(gReplyCnt == 1 and gCmdUser == 5 and !f.node.busy());

    resetCounters();
    var f2 = Fixture{};
    try f2.init(0, 0, false, .both);
    try f2.node.bindError(Err.param, onError, null);
    try f2.node.request(0, pEcho, c1u, 5, &.{}, 0, onReply, null);
    _ = f2.node.feed("\xAF\x55\x20\xA0\x00\x00\x02\x00");
    try std.testing.expect(gReplyCnt == 0 and gErrCnt == 1 and gErrCode == Err.param);
    try std.testing.expect(!f2.node.busy());
}

test "request 必须开回传位；回传值不符不回调" {
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try std.testing.expectError(Error.BadArg, f.node.request(0, 0, c1u, 5, &.{}, 0, onReply, null));

    try f.node.request(0, pEcho, c1u, 5, &.{}, 0, onReply, null);
    _ = f.node.feed("\xAF\x55\x20\x14\x78\x56\x05\x01\xAA");
    try std.testing.expect(gReplyCnt == 0 and f.node.busy());
}

test "在途事务：重发与 abort" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.request(0, pEcho, c1u, 5, &.{}, 0, onReply, null);

    const before = f.ctx.cnt;
    f.node.poll(10); // 首次计时，不重发
    try std.testing.expect(f.ctx.cnt == before);
    f.node.poll(20); // 10 ms 窗口到期，重发一次
    try std.testing.expect(f.ctx.cnt == before + 1);

    f.node.abort();
    try std.testing.expect(!f.node.busy());
}

test "重传 10 ms 一次、5 次后抛 TIMEOUT" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.bindError(Err.timeout, onError, null);
    try f.node.request(0, pEcho, c1u, 5, &.{}, 0, onReply, null);

    const first = f.ctx.cnt;
    var t: u32 = 0;
    while (t <= 50) : (t += 10) f.node.poll(t);
    // 首发 + t=10/20/30/40 各重传一次 = 5 次，t=50 判超时
    try std.testing.expect(f.ctx.cnt - first == 4);
    try std.testing.expect(gErrCnt == 1 and gErrCode == Err.timeout);
    try std.testing.expect(!f.node.busy());
}

test "帧长预判与数据中的 AF 55" {
    try std.testing.expectEqual(@as(i64, 7), Node.frameLen("\xAF\x55\x20\x10\x34\x12\x05"));
    try std.testing.expectEqual(@as(i64, -1), Node.frameLen("\xAF\x55\x60\x14\x34\x12\x05"));
    try std.testing.expectEqual(@as(i64, 10), Node.frameLen("\xAF\x55\x20\x14\x34\x12\x05\x02"));
    // 读请求止于长度字段；同一前缀按应答算是 12 字节
    try std.testing.expectEqual(@as(i64, 8), Node.frameLen("\xAF\x55\x20\x54\x34\x12\x05\x04"));
    try std.testing.expectEqual(@as(i64, 12), Node.frameLenEx("\xAF\x55\x20\x54\x34\x12\x05\x04", true));
    // 读请求的长度字段不参与写方向的长度预判
    try std.testing.expectEqual(@as(i64, 6), Node.frameLen("\xAF\x55\x00\x54\x05\xFF"));

    var f = Fixture{};
    try f.init(0, 0, false, .both);
    const frames = f.node.feed("\xAF\x55\x00\x04\x04\xAF\x55\x10\x05\xAF");
    try std.testing.expectEqual(@as(usize, 1), frames);
}

test "严格模式拒绝无 CRC 帧" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    f.node.cfg.requireCrc = true;
    try f.node.bind(c1u, onCmd, null);

    _ = f.node.feed("\xAF\x55\x20\x10\x34\x12\x05");
    try std.testing.expect(gCmdCnt == 0);
}

test "从机地址过滤：只响应自身地址，错地址静默丢弃" {
    resetCounters();
    var f = Fixture{};
    try f.init(0xA5, 0, false, .slave);
    try f.node.bind(c1u, onCmd, null);

    _ = f.node.feed("\xAF\x55\x30\x10\x34\x12\xA6\x00\x05");
    try std.testing.expect(gCmdCnt == 0 and f.ctx.cnt == 0);

    _ = f.node.feed("\xAF\x55\x30\x10\x34\x12\xA5\x00\x05");
    try std.testing.expect(gCmdCnt == 1);
    try f.expectOut("AF 55 30 10 34 12 A5 00 05");
}

test "addr=0 的节点丢弃带地址帧" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try f.node.bind(c1u, onCmd, null);

    _ = f.node.feed("\xAF\x55\x30\x10\x34\x12\xA5\x00\x05");
    try std.testing.expect(gCmdCnt == 0 and f.ctx.cnt == 0);
}

test "主机按回传值认领带地址的应答与错误帧" {
    resetCounters();
    var f = Fixture{};
    try f.init(0, 0, false, .master);
    try f.node.bindError(Err.param, onError, null);

    try f.node.request(0xA5, pEcho | pA2, c1u, 5, &.{}, 0, onReply, null);
    _ = f.node.feed("\xAF\x55\x30\x10\x00\x00\xA5\x00\x05");
    try std.testing.expect(gReplyCnt == 1 and !f.node.busy());

    resetCounters();
    try f.node.request(0xA5, pEcho | pA2, c1u, 5, &.{}, 0, onReply, null);
    _ = f.node.feed("\xAF\x55\x30\xA0\x01\x00\xA5\x00\x02\x00");
    try std.testing.expect(gReplyCnt == 0 and gErrCnt == 1 and gErrCode == Err.param);
    try std.testing.expect(!f.node.busy());
}

test "双地址请求与应答" {
    resetCounters();
    var f = Fixture{};
    try f.init(0x0100, 0, false, .both);
    try f.node.send(0xA5, protoMS | pEcho | pA2, c1u, 5, &.{}, 0);
    try f.expectOut("AF 55 B0 10 00 00 A5 00 00 01 05");

    resetCounters();
    var s = Fixture{};
    try s.init(0xA5, 0, false, .slave);
    try s.node.bind(c1u, onCmd, null);
    _ = s.node.feed("\xAF\x55\xB0\x10\x34\x12\xA5\x00\x00\x01\x05");
    try std.testing.expect(gCmdCnt == 1);
    // 目标 = 请求源地址 0x0100，源 = 自身 0xA5
    try s.expectOut("AF 55 B0 10 34 12 00 01 A5 00 05");
}

test "带地址的错误帧固定 2 字节 user，协议控制不变" {
    resetCounters();
    var f = Fixture{};
    try f.init(0xA5, 0, false, .slave);
    gRet = Err.param;
    try f.node.bind(c1u, onCmd, null);

    _ = f.node.feed("\xAF\x55\x30\x10\x34\x12\xA5\x00\x05");
    try f.expectOut("AF 55 30 A0 34 12 A5 00 02 00");
}

test "m_s=1 必须有 addr_size 与本机源地址" {
    // 0x80 = m_s，但 addr_size=0 -> 帧非法
    try std.testing.expectEqual(@as(i64, -1), Node.frameLen("\xAF\x55\x80\x10"));

    var f = Fixture{};
    try f.init(0, 0, false, .both);
    try std.testing.expectError(Error.BadArg, f.node.send(0xA5, protoMS | pEcho, c1u, 5, &.{}, 0));
    // 有 addr_size 但本机没有源地址
    try std.testing.expectError(Error.BadArg, f.node.send(0xA5, protoMS | pEcho | pA2, c1u, 5, &.{}, 0));
}

test "单地址总线串行，双地址交换可并行" {
    var f = Fixture{};
    try f.init(0x0100, 0, false, .both);

    try f.node.request(0xA5, pEcho | pA2, c1u, 5, &.{}, 0, onReply, null);
    try std.testing.expectError(Error.TxBusy, f.node.request(0xA6, pEcho | pA2, c1u, 5, &.{}, 0, onReply, null));

    f.node.abort();
    try f.node.request(0xA5, protoMS | pEcho | pA2, c1u, 5, &.{}, 0, onReply, null);
    try f.node.request(0xA6, protoMS | pEcho | pA2, c1u, 5, &.{}, 0, onReply, null);
    try std.testing.expect(f.node.busy());
}

test "raw 钩子看得到地址与回传值，业务回调只收数据" {
    resetCounters();
    var f = Fixture{};
    try f.init(0xA5, 0, false, .slave);
    try f.node.bind(c1u, onCmd, null);

    _ = f.node.feed("\xAF\x55\x30\x10\x34\x12\xA5\x00\x07");

    // 业务侧：只有 user 与数据域
    try std.testing.expect(gCmdCnt == 1 and gCmdUser == 7 and gInLen == 0);
    // 协议侧：地址、回传值、控制字节都在钩子里
    try std.testing.expect(gRawCnt == 1);
    try std.testing.expect(gProto == 0x30 and gEcho == 0x1234 and gRawDst == 0xA5);
    try std.testing.expect(gRawUser == 7 and !gIsRead and !gHasData);
    // 应答 user 沿用请求，回传值原样回填
    try f.expectOut("AF 55 30 10 34 12 A5 00 07");
}
