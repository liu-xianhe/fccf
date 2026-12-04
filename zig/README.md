# Zig 实现（v0.11）

FCCF v0.11 的 Zig 实现，单文件、零依赖，只需要 Zig 标准库。
帧头 `AF 55`、双控制字节、单/双地址模式，与 C / Rust 版本逐字节兼容。

| 文件 | 作用 |
| --- | --- |
| `fccf.zig` | 协议常量、`Config`、`Node`（编解码 + 节点逻辑）、`crc16` / `crc32`、`frameLen` / `frameLenEx`，以及 28 条测试 |

没有 `build.zig`，直接 `@import` 源文件即可：

```zig
const fccf = @import("path/to/fccf.zig");
```

要求 Zig 0.13 及以上（本仓库在 0.16.0 上验证）。

---

## 分层：协议细节不出库

业务代码只接触两样东西——`user` 与数据域。地址、回传值、三种宽度、CRC、
错误帧组包全部由库处理，所以回调签名里没有帧结构：

| 回调 | 签名 | 谁用 |
| --- | --- | --- |
| `CmdFn` | `(user, in, ctx) -> Result` | 设备端处理请求 |
| `ReplyFn` | `(user, data, ctx)` | 主机收成功应答 |
| `ErrorFn` | `(code, ctx)` | 主从共用：坏帧 / 超时 / 错误消息 |
| `RawFn` | `(f: *const Frame, ctx)` | 可选，桥接 / 日志 / 诊断 |

`Frame` 只出现在 `RawFn` 里。想在回调里知道地址、回传值、控制字节，
就挂 `onRawFrame`，而不是把它们塞进业务接口。

**回传值由库分配**：`send` / `request` 没有 `echo_value` 参数，库从 0 开始自增
（回绕 `0xFFFF`、跳过在途事务占用的值）。事务配对靠「哪个 request 的回调」，
调用方既不给也拿不到这个数字。

---

## 两个控制字节

```
protoCtrl   bit7   m_s        0=单地址  1=双地址（带源地址）
            bit6   crc        0=无校验  1=帧尾校验
            bit5   echo       0=普通    1=cmdCtrl 之后插 2 字节回传值
            bit4:3 addr_size  0/1/2/3 -> 0/1/2/4 字节地址
            bit2:0            保留，必须为 0

cmdCtrl     bit7   err        0=正常  1=错误消息（user 固定 2 字节错误码）
            bit6   rw         0=写    1=读（长度字段只声明读取大小）
            bit5:4 user_size  0/1/2/3 -> 0/1/2/4 字节定宽短数据
            bit3:2 len_size   0/1/2/3 -> 0/1/2/4 字节长度字段
            bit1:0            保留，必须为 0
```

**`protoCtrl` 全程不变**：请求、成功应答、错误帧逐位相同。地址宽度是链路属性，
改了帧结构就变了，所以它放在协议控制里，而不是命令空间。

**`cmdCtrl` 是命令身份**：绑定键是 `cmdCtrl & cmdKeyMask`（去掉 `err` 位）。
`rw` 参与身份——同一个 `user`/`len` 布局，读和写是两条独立命令；
`user` 是随帧携带的定宽可变数据，不参与匹配。

---

## 快速开始

```zig
const fccf = @import("fccf.zig");

var txBuf: [192]u8 = undefined;
var rxBuf: [192]u8 = undefined;
var dupBuf: [64]u8 = undefined;
var node: fccf.Node = undefined;

fn uartWrite(_: ?*anyopaque, bytes: []const u8) void {
    uart.send(bytes);                        // 你的物理层发送
}

// 写命令（rw=0）：in 是主机下发的负载
fn onRegWrite(user: u32, in: []const u8, _: ?*anyopaque) fccf.Result {
    _ = user;                                // 随帧携带的定宽短数据
    for (in) |b| _ = b;                      // 处理负载
    return .{};                              // 不回数据 = 空应答
}

// 读命令（rw=1）：in 为空，长度字段是主机声明的读取大小；
// 回传字节数超过它，库自动改回 Err.param
fn onRegRead(_: u32, _: []const u8, _: ?*anyopaque) fccf.Result {
    return .{ .data = &[_]u8{ 1, 2, 3, 4 } };
}

// 主机应答回调：已经按回传值配对好，只剩数据
fn onReply(user: u32, data: []const u8, _: ?*anyopaque) void {
    _ = user;
    _ = data;
}

fn onError(code: u8, _: ?*anyopaque) void {
    _ = code;                                // 坏帧 / 超时 / 收到的错误帧
}

pub fn init() !void {
    node = try fccf.Node.init(.{
        .addr = 0x00A5,                      // 从机地址；纯主机可保持 0
        .dst = 0x00A5,                       // 默认目标
        .role = .slave,                      // 读帧按“请求”解析：长度字段只是声明
        .txBuf = &txBuf,
        .rxBuf = &rxBuf,
        .dupBuf = &dupBuf,                   // 可选：从机去重
        .write = uartWrite,
    });

    try node.bind(0x10, onRegWrite, null);   // 写：1B user，无长度字段
    try node.bind(0x54, onRegRead, null);    // 读：rw=1，1B user + 1B 长度
    try node.bindError(fccf.Err.any, onError, null);
}

pub fn loop() void {
    var buf: [32]u8 = undefined;
    const n = uart.read(&buf);
    if (n > 0) _ = node.feed(buf[0..n]);
    node.poll(nowMs());                      // 驱动 10 ms 重传与 50 ms 超时
}

// 主机：向总线上的 A5 读 4 字节
pub fn requestRead() !void {
    try node.request(
        0x00A5,
        fccf.protoEcho | fccf.protoA2,       // 回传 + 2 字节地址
        0x54,                                // rw=1, user 1B, len 1B
        5,                                   // user
        &.{},                                // 读请求不带数据
        4,                                   // 长度字段 = 要读 4 字节
        onReply,
        null,
    );
}
```

单地址总线读请求帧（从机地址 `A5 00`，1 字节 user=5，读 4 字节）：

```
AF 55 30 54 00 00 A5 00 05 04
       │  │  │     │     │  └ 长度字段 = 4：只是声明，后面没有数据
       │  │  │     │     └ user = 5
       │  │  │     └ 目标从机地址 0x00A5
       │  │  └ 回传值 0x0000（本进程第一条带 echo 的帧，库从 0 起分配）
       │  └ cmdCtrl=0x54：rw=1 + user 1B + len 1B
       └ protoCtrl=0x30：echo=1 + addr_size=2
```

应答（从机 → 主机，带回 4 字节数据）：

```
AF 55 30 54 00 00 A5 00 05 04 AA BB CC DD
                     │     │  └ 长度字段 = 实际回传字节数
                     │     └ user 沿用请求的 5
                     └ 地址回填从机自身
```

---

## 配置：`fccf.Config`

字段都有默认值，结构体字面量只写需要改的；`txBuf` / `rxBuf` 没有默认值，必须给。

```zig
pub const Config = struct {
    addr: u32 = 0,              // 本机地址 1..0xFFFFFFFE, 0 = 不启用
    dst: u32 = 0,               // 默认目标地址
    role: Role = .both,         // 读帧方向: both / master / slave
    requireCrc: bool = false,   // 严格模式: 只认带 CRC 的帧
    timeout: u32 = 10,          // 单次响应窗口 ms
    retryBudget: u32 = 50,      // 事务总预算 ms（= 5 × 10）
    frameIdle: u32 = 100,       // 半帧静默超时 ms, 0 = 关闭
    resyncTries: u32 = 4,       // 坏帧内最多重同步几次, 0 = 关闭救帧
    txBuf: []u8,                // 必填, 同时用作重发副本, len >= 6
    rxBuf: []u8,                // 必填, len >= 4
    dupBuf: ?[]u8 = null,       // 可选, 给了才启用从机去重
    write: ?WriteFn = null,     // init 时必填
    ctx: ?*anyopaque = null,    // 透传给 write
    onRawFrame: ?RawFn = null,  // 可选原始帧钩子
    rawCtx: ?*anyopaque = null, // 透传给 onRawFrame
};
```

| 字段 | 说明 |
| --- | --- |
| `addr` / `dst` | 地址 `0` 表示不启用；发送时 `dst` 传 0 会用 `cfg.dst` |
| `role` | `master` 收到的读帧是应答（长度字段是计数，后面有数据）；`slave` / `both` 按请求解析（没有数据域） |
| `requireCrc` | 只接受 `protoCtrl.crc=1` 的帧；CRC 全被裁剪时自动关闭 |
| `timeout` / `retryBudget` | 传 0 取默认；`retryBudget < timeout` 会被抬到 `timeout` |
| `frameIdle` | 半帧断流多久丢弃；低波特率要放大到超过一帧传输时间 |
| `resyncTries` | 坏帧里最多找几次 `AF 55` 救帧；`0` = 关闭 |
| `txBuf` | 长度 ≥ 最长帧且 ≥ `txMin`(6)；重发与下次编码都会覆盖内容 |
| `rxBuf` | 长度 ≥ 最长帧且 ≥ `rxMin`(4) |
| `dupBuf` | 不给就不去重，重发会让非幂等命令执行多次 |
| `write` | `fn (?*anyopaque, []const u8) void`；为空时 `init` 返回 `NoWrite` |
| `onRawFrame` | 每收齐一帧、分发之前回调一次；错误帧与应答也会经过 |

`role` 不能靠帧内容推断：同一个 `rw=1` 帧，在主机侧是“应答 + 数据”，
在从机侧是“请求 + 无数据”。一主多从总线上每个节点只承担一种角色，
纯点对点直连且双向读写时才用 `both`（按请求解析）。

最长帧 = `2(帧头) + 2(控制) + 2(回传) + 8(双地址) + 4(user) + 4(长度) + 数据 + 4(CRC32)`，
即数据长度 + 26。

`init` 校验缓冲下限与 `addr` / `dst ≤ addrMax`；失败返回 `BadArg`，不留下半初始化实例。

---

## `Node`

### 初始化

```zig
pub fn init(cfg: Config) Error!Node
```

`Node` 是值类型：`init` 返回结构体本身，调用方法时用 `&node`。
`txBuf` / `rxBuf` / `dupBuf` 必须比 `Node` 活得久。

### 从机绑定

```zig
pub fn bind(self: *Node, cmd: u8, f: CmdFn, ctx: ?*anyopaque) Error!void;
pub fn bindError(self: *Node, code: u8, f: ErrorFn, ctx: ?*anyopaque) Error!void;
```

**绑定键是 `cmdCtrl & cmdKeyMask`（`err` 位之外整字节），精确匹配，没有退路。**
`protoCtrl`、地址、回传、`user` 都不参与匹配：

- `cmdCtrl=0x10`（写）与 `cmdCtrl=0x50`（读）是两条独立命令；
- 同一个 `cmdCtrl` 下，带 CRC / 不带 CRC、带回传 / 不带回传、不同地址、**任意 `user` 值**的帧
  都进同一个处理函数；
- `user` 是由 `cmdCtrl.user_size` 声明宽度的定宽短数据，逐帧可变（序号、子类型、寄存器偏移等），
  处理函数从第一个参数取值自行解释。

绑定前会检查：

- `cmdCtrl` 的保留位（bit1:0）必须为 0，`err` 位（bit7）必须为 0——`err` 是消息性质，不是命令身份；
- `f` 不能为空（类型就是非空函数指针，所以只要写得出来就合法）。

同一个 `cmdCtrl` 重复绑定是覆盖，不占新槽（`user` 不能用来区分命令，想区分就换 `cmdCtrl`）；
槽位满返回 `Error.NoSpace`（`bindSlots=12`）。
错误绑定用 `fccf.Err.any`（`0xFF`）兜底，槽位 `errSlots=6`。

### 帧与结果

```zig
pub const Frame = struct {
    protoCtrl: u8,
    cmdCtrl: u8,
    src: u32,          // 双地址模式的源地址，否则 0
    dst: u32,          // 单地址模式为从机地址；双地址模式为目标地址
    user: u32,         // 定宽短数据；错误帧里是 2 字节错误码
    echoValue: u16,
    lenField: u32,     // 长度字段原值；读请求里是声明值，不是 data.len
    data: []const u8,  // 指向 rxBuf，仅在本帧处理期间有效

    pub fn hasEcho(self: Frame) bool;
    pub fn isRead(self: Frame) bool;
    pub fn isError(self: Frame) bool;
    pub fn cmdKey(self: Frame) u8;
    pub fn addrWidth(self: Frame) u32;
};
```

派生属性做成方法而不是字段：`echo` / `is_read` / `is_error` 本来就能从两个控制字节算出来，
存副本只会增加失同步的机会（解码器里也一样，宽度一律按需派生）。

`Frame` 只在 `onRawFrame` 里可见。业务回调拿到的是拆好的数据：

```zig
pub const Result = struct {
    code: u8 = fccf.Err.none,   // 非 0 -> 库自动组错误帧
    data: []const u8 = &.{},    // 应答数据，可为空
};

pub const CmdFn   = *const fn (user: u32, in: []const u8, ctx: ?*anyopaque) Result;
pub const ReplyFn = *const fn (user: u32, data: []const u8, ctx: ?*anyopaque) void;
pub const ErrorFn = *const fn (code: u8, ctx: ?*anyopaque) void;
pub const RawFn   = *const fn (f: *const Frame, ctx: ?*anyopaque) void;
```

**应答格式不由用户决定**：成功应答沿用请求的 `cmdCtrl`（`err` 清零）与 `user`，
回传值原样回填。用户改不了命令宽度，也就不会出现“应答格式和请求对不上”的情况。

**从机处理函数怎么应答**：

- 返回 `code = Err.none`：库发成功应答，带 `data`；
- 返回非 0：库发错误帧，错误码写进固定 2 字节 `user`，`data` 被忽略；
- 若 `data.len` 放不进请求 `cmdCtrl` 声明的长度域，库自动改发 `Err.length`，不截断；
- 读命令（`rw=1`）回传字节数超过 `lenField`，库自动改发 `Err.param`。

库对每条命中绑定、地址匹配的请求**都会回一帧**，没有“不应答”模式。

### 发送

```zig
pub fn send(
    self: *Node,
    dst: u32, proto: u8, cmd: u8, user: u32,
    data: []const u8,
    len: u32,
) Error!void;

pub fn request(
    self: *Node,
    dst: u32, proto: u8, cmd: u8, user: u32,
    data: []const u8,
    len: u32,
    onResp: ReplyFn, ctx: ?*anyopaque,
) Error!void;
```

| 参数 | 说明 |
| --- | --- |
| `dst` | 目标地址；传 0 用 `cfg.dst` |
| `proto` | 组合 `protoMS` / `protoCrc` / `protoEcho` / `protoA1`/`A2`/`A4`；保留位必须为 0 |
| `cmd` | 命令格式：`err`/`rw`/`user`/`len` 宽度；`err` 位与保留位必须为 0 |
| `user` | 定宽短数据，必须放进 `cmd.user_size` |
| `data` | 数据域；写方向长度必须等于 `len`，读方向必须为空 |
| `len` | 长度字段的值：写方向 = `data.len`；读方向 = 要读多少字节，`0` 只探活 |
| `onResp` | 成功应答回调；**给 `request` 就必须带 `protoEcho`** |

- `send`：只发一帧，不建事务、不重传、不判超时。带 `protoEcho` 时库同样会分配一个回传值，
  只是没人替它配对——对端会原样回填。
- `request`：建事务，必须带 `protoEcho`，否则 `BadArg`。回传值与事务槽都由库分配；
  事务表满返回 `NoSpace`。
- 单地址总线（`addr_size != 0` 且 `m_s=0`）强制串行：只要有在途事务，
  新的发送返回 `TxBusy`，避免多从机同时应答把字节流叠在一起。
- 双地址交换模式（`m_s=1`）允许并行登记多个事务。
- `m_s=1` 要求 `addr_size != 0` 且 `cfg.addr != 0`，否则 `BadArg`。
- `addr_size=0` 的点对点直连不做串行限制，可以并行登记多个事务。
- **重传会按保存的参数重新编码**，`data` 必须在事务结束前保持有效（Zig 版不复制数据）。

帧示例（回传值都是库分配的第一个值 `0x0000`）：

| 场景 | 帧 |
| --- | --- |
| 最小帧（直连） | `AF 55 00 00` |
| 点对点请求（1B user） | `AF 55 20 10 00 00 05` |
| 单地址总线写请求 | `AF 55 30 10 00 00 A5 00 05` |
| 单地址总线写应答 | `AF 55 30 10 00 00 A5 00 05` |
| 读请求（声明 4 字节，无数据） | `AF 55 30 54 00 00 A5 00 05 04` |
| 读应答（4 字节数据） | `AF 55 30 54 00 00 A5 00 05 04 AA BB CC DD` |
| 双地址请求（m_s=1） | `AF 55 B0 10 00 00 A5 00 01 00 05` |
| 未知命令错误帧（写） | `AF 55 30 A0 00 00 A5 00 01 00` |
| 未知命令错误帧（读） | `AF 55 30 E0 00 00 A5 00 01 00` |

### 接收与重传

```zig
pub fn feed(self: *Node, bytes: []const u8) usize;  // 返回本次收齐的帧数
pub fn poll(self: *Node, now: u32) void;            // 建议 1 ms 一次
pub fn busy(self: *const Node) bool;
pub fn abort(self: *Node) void;                     // 丢弃全部在途事务
pub fn stats(self: *const Node) Stats;
```

回传值不对外暴露，就拿不到“事务 id”，所以只有 `abort()` 全部取消，
没有按 id 取消的 `abortReq`。

`poll` 用单调递增毫秒计数，内部用 `-%` 处理回绕。默认参数下 `t=0` 首发、
`t=10/20/30/40` 各重传一次、`t=50` 判超时并触发 `Err.timeout` 绑定。

**只有“没拿到应答”和“拿到的应答是坏的”才重传**：

| 现象 | 处理 |
| --- | --- |
| 10 ms 窗口内没有任何字节 | 重传，次数 +1 |
| 应答 CRC / 结构校验失败 | 丢弃该帧，重传 |
| 应答中途断流（半帧） | 丢弃半帧，重传 |
| 收到 `err=1` 的错误帧 | **不重传**，直接走错误回调 |

5 次（50 ms）仍不成功按最后一次原因抛错：超时 → `Err.timeout`，坏帧 → `Err.frame`。
错误帧是从机的明确结论，重发同一请求只会得到同样结果，白耗一个窗口。

抗干扰行为：

- 长度域一解出来就和 `rxBuf.len` 比对，装不下立刻判坏帧；读请求的长度是声明值，不参与这个比对。
- 坏帧先重同步（从帧头之后找下一个 `AF 55` 重放），救出夹在里面的真帧。
- 一次 `feed` 内最多上报一次 `Err.frame`；`Err.unsupported` 同理。
- 回调（含 `write`）里重入 `feed` / `poll` 会被忽略，解析状态不被改写。
- 数据域里的 `AF 55` 只当数据；只有所在帧已判坏时才可能被当候选帧头重放。
- `poll` 丢弃断流超过 `frameIdle` 的残帧，计入 `drop`。

```zig
const st = node.stats();
// st.frames 收齐的帧; st.bad 结构/CRC 错; st.drop 超长或半帧超时;
// st.resync 重同步次数; st.unsupported 命中被裁剪功能
```

### 帧长预判：`frameLen` / `frameLenEx`

```zig
pub fn frameLen(bytes: []const u8) i64                        // 按“请求”解释
pub fn frameLenEx(bytes: []const u8, isReply: bool) i64      // true 按“应答”解释
```

给定「已经收到了 `bytes` 这一段前缀」，返回整帧一共该有多少字节（含帧头与 CRC）。
信息不足、帧头不对、保留位非 0、命中被裁剪功能、`m_s=1` 但 `addr_size=0`，
都返回 `-1`。

**读帧必须给方向**：`rw=1` 的长度字段在请求里是声明、在应答里是计数，
同一个 8 字节前缀，按请求算是 8 字节（止于长度字段），按应答算是 12 字节。

纯函数，不读也不改 `Node` 的解析状态，适合放在 USART 中断里判断“这帧收完了没有”：

```zig
var buf: [256]u8 = undefined;
var len: usize = 0;

fn onRxByte(b: u8) void {
    buf[len] = b;
    len += 1;

    const total = fccf.Node.frameLen(buf[0..len]);   // 收的是请求
    if (total > 0 and len == @as(usize, @intCast(total))) {
        _ = node.feed(buf[0..len]);
        len = 0;
    } else if (len >= buf.len) {
        len = 0;                        // 缓冲要溢出还没收全，丢弃重来
    }
}
```

- 长度域收全后，即使数据还没到也能给出目标长度，可用来提前拒绝超长帧。
- **`-1` 同时表示“还没收全”和“非法”**，不要拿它判断坏帧——坏帧由 `feed` 上报 `Err.frame`。
- 不做 CRC 校验，也不判断是否发给本机。

```zig
fccf.Node.frameLen(&.{ 0xAF, 0x55, 0x20, 0x14, 0x34, 0x12, 0x05, 0x04 });         // 12（写帧）
fccf.Node.frameLen(&.{ 0xAF, 0x55, 0x20, 0x54, 0x34, 0x12, 0x05, 0x04 });         // 8（读请求）
fccf.Node.frameLenEx(&.{ 0xAF, 0x55, 0x20, 0x54, 0x34, 0x12, 0x05, 0x04 }, true); // 12（读应答）
fccf.Node.frameLen(&.{ 0xAF, 0x55, 0x80, 0x10 });                                 // -1: m_s=1 但无地址
```

---

## 地址模式与角色

| 场景 | `protoCtrl.m_s` | `protoCtrl.addr_size` | 本机 `cfg.addr` | 行为 |
| --- | --- | --- | --- | --- |
| 点对点直连 | 0 | 0 | 任意 | 不做地址过滤，帧内无地址 |
| 单地址总线（从机） | 0 | 1/2/4 | **必须非 0** | `dst != cfg.addr` 静默丢弃 |
| 双地址交换（从机） | 1 | 1/2/4 | **必须非 0** | 同样比较目标地址，防止误桥接 |
| 单地址总线（主机） | 0 | 1/2/4 | 可为 0 | 只按回传值认领应答，不比对地址 |

地址不匹配是“无响应”，不是错误：从机不应答、不回错误帧、不触发错误回调，
主机只能靠 10 ms 窗口重传、5 次（50 ms）用尽后报 `Err.timeout`。

`cfg.addr = 0` 的节点收到带地址的帧会直接丢弃，所以从机要收地址命令，必须配自己的地址。

主机侧事务匹配发生在地址过滤之前——单地址总线模式下应答里的地址是从机自身地址，
不是主机地址，先按 `echoValue` 认领才不会丢应答。

---

## 错误帧

从机只在**整帧校验通过且目标地址匹配**之后才可能回错误帧；CRC / 结构错误只做本地统计与重同步，
不上线——多从机总线上，每台都回 `frame` 会同时驱动总线。

错误帧格式由协议固定：

| 字段 | 取值 |
| --- | --- |
| `protoCtrl` | **逐位继承请求**（`m_s` / `crc` / `echo` / `addr_size` 都不动） |
| `cmdCtrl` | `err=1`，`rw` 继承请求，`user_size=2`，`len_size=0` |
| 回传值 | 请求带 `echo` 时原样回填 |
| 地址 | 单地址模式填应答从机自身；双地址模式目标 = 请求源地址、源 = 应答方 |
| `user` | 2 字节错误码，小端 |
| 长度 / 数据 | 不存在 |

写请求 `AF 55 30 10 00 00 A5 00 05`（`cmdCtrl=0x10` 未绑定）触发错误，从机地址 `A5 00`：

```
AF 55 30 A0 00 00 A5 00 01 00
       │  │  │     │     └ 错误码 0x0001 = unknownCmd
       │  │  │     └ 地址回填从机自身
       │  │  └ 回传原样 0x0000
       │  └ cmdCtrl=0xA0：err=1 + user 2B，len=0
       └ protoCtrl=0x30：与请求逐位相同（echo + addr_size=2）
```

读请求 `cmdCtrl=0x54` 出错时，错误帧 `cmdCtrl=0xE0`——`rw=1` 被继承下来，
主机仍能按回传值认领，也能看出这是一条读命令的失败。

主机收到错误帧后按回传值结束事务，只触发错误回调，不进应答回调。

---

## 错误

### 本地错误集

```zig
pub const Error = error{ BadArg, NoSpace, TxBusy, NoWrite, Disabled };
```

| 错误 | 含义 |
| --- | --- |
| `BadArg` | 保留位非 0、`err` 位被置、`user`/`len` 放不进声明宽度、`request` 未开 echo、`m_s=1` 缺地址、读请求带数据、写方向 `len != data.len` |
| `NoSpace` | `txBuf` 放不下这一帧，或绑定表 / 事务表已满 |
| `TxBusy` | 单地址总线已有在途事务（必须串行） |
| `NoWrite` | `init` 时没给 `write` |
| `Disabled` | 请求了被裁剪且无法降级的功能（典型：`featLong=false` 时用 4 字节长度字段） |

### 协议错误码

放在 `fccf.Err` 命名空间里，作为处理函数返回值：

```zig
return .{};                                    // 0x00 成功（code 默认 none）
return .{ .code = fccf.Err.unknownCmd };       // 0x01 未知命令（库自动使用）
return .{ .code = fccf.Err.param };            // 0x02 参数非法（读应答超出声明大小也用它）
return .{ .code = fccf.Err.busy };             // 0x03 设备忙
// 主机本地：5 次重传无有效应答 -> fccf.Err.timeout
```

完整列表（`frame`、`discard`、`range`、`length`、`unsupported`、`state`、
`storage`、`hardware`、`resource`、`notReady`、`unspec`）见
[../README.md#错误码](../README.md#错误码)。

---

## 常量

功能裁剪开关是 `fccf.zig` 顶部的 **私有 comptime 常量**：
`featAddr` / `featSrc` / `featEcho` / `featCrc16` / `featCrc32` / `featLong`，
默认全 `true`，改为 `false` 即关闭（未走到的分支会被编译器剔除）。

| 常量 | 值 |
| --- | --- |
| `head1` / `head2` / `headBytes` / `ctrlBytes` | `0xAF` / `0x55` / `2` / `2` |
| `protoMS` / `protoCrc` / `protoEcho` | `0x80` / `0x40` / `0x20` |
| `protoAddrPos` / `protoAddrMask` | `3` / `0x18` |
| `protoA1` / `protoA2` / `protoA4` | `0x08` / `0x10` / `0x18` |
| `cmdErr` / `cmdRw` / `cmdKeyMask` | `0x80` / `0x40` / `0x7F` |
| `cmdUserPos` / `cmdLenPos` | `4` / `2` |
| `timeoutMs` / `retryBudgetMs` / `triesMax` / `dedupMs` | `10` / `50` / `5` / `60` |
| `frameIdleMs` / `resyncTries` | `100` / `4` |
| `rxMin` / `txMin` | `4` / `6` |
| `addrMax` / `addrReserved` | `0xFFFFFFFE` / `0xFFFFFFFF` |
| `bindSlots` / `reqSlots` / `errSlots` | `12` / `8` / `6` |
| `Err.any` | `0xFF` |

---

## 测试

```bash
zig test zig/fccf.zig
```

28 条 `test`，覆盖：

- 编解码与 CRC 标准向量；写方向 `len != data.len`、读请求带数据被拒；
- 回传值从 0 自增、不回传的帧不消耗序号、`0xFFFE → 0xFFFF → 0x0000` 回绕；
- 绑定键 `cmdCtrl & cmdKeyMask`、任意 `user` 值同命中、读/写是两条命令；
- 成功应答沿用请求 `cmdCtrl` 与 `user`、宽度放不下回 `LENGTH`；
- 读模式：请求止于长度字段、应答带回数据、超出声明回 `PARAM`、无长度字段探活；
- `role` 决定读帧方向（主机按应答解析、从机按请求解析）；
- 主机 request 的成功与错误分流、回传值配对、重传与 abort；
- 重传 5 次后抛 `TIMEOUT`；
- 从机地址过滤、`addr=0` 丢弃带地址帧、双地址请求与应答、带地址错误帧；
- `raw` 钩子看得到地址与回传值，而业务回调只拿到 `user` 与数据；
- `frameLen` / `frameLenEx` 的方向差异、严格模式、坏帧重同步。

用例清单见 [../docs/TESTING.md](../docs/TESTING.md)。

---

## 集成时注意

1. **`Node` 是值类型**：`init` 返回结构体本身，调用方法时用 `&node`。
   不要把 `node` 赋值给另一个变量后两边混用——状态会分裂成两份。
2. **`txBuf` / `rxBuf` / `dupBuf` 必须比 `Node` 活得久**。
3. **`ctx` 是每条绑定各自的**：处理函数里通过 `ctx` 拿回上下文
   （`@ptrCast(@alignCast(ctx.?))`）。
4. **`txBuf` 会被复用**：重传和下一次编码都会覆盖，DMA 发送需等完成再返回。
5. **`poll` 必须周期性调用**，周期建议 ≤ `timeout / 2`。
6. **`role` 要按实际角色配**：主机配 `.master`，否则读应答会被当成 8 字节的请求丢掉。
7. **单地址总线是串行事务**：有在途请求时再次发送返回 `TxBusy`。
   点对点直连（`addr_size=0`）和双地址交换模式允许并行登记。
8. **请求的 `data` 必须在事务结束前有效**：重传会重新编码，Zig 版不复制数据。
9. **从机的 `cfg.addr` 必须非 0**，否则带地址的请求会被当成“不是给我的”丢弃。
10. 串口波特率建议 ≥ 115200；9600 下单帧传输时间已超过 10 ms 单次窗口，
    5 次重传也会超出 50 ms 预算。
11. 总线上有别的数据时打开 `requireCrc`，并确认 `frameIdle` 大于最长帧的传输时间。
    `resyncTries = 0` 可关掉救帧，坏帧只报一次 `Err.frame` 就丢弃。
12. **要做桥接 / 抓包**时挂 `onRawFrame`：地址、回传值、控制字节都在那里，
    业务回调保持干净。
