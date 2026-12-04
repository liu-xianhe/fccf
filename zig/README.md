# Zig 实现（v0.9）

FCCF v0.9 的 Zig 实现，单文件、零依赖，只需要 Zig 标准库。
帧头 `AF 55`、双控制字节、单/双地址模式，与 C / Rust 版本逐字节兼容。

| 文件 | 作用 |
| --- | --- |
| `fccf.zig` | 协议常量、`Config`、`Node`（编解码 + 节点逻辑）、`crc16` / `crc32`、`frameLen`，以及 19 条测试 |

没有 `build.zig`，直接 `@import` 源文件即可：

```zig
const fccf = @import("path/to/fccf.zig");
```

要求 Zig 0.13 及以上（本仓库在 0.17.1 上验证）。

---

## 快速开始

```zig
const fccf = @import("fccf.zig");

var tx_buf: [192]u8 = undefined;
var rx_buf: [192]u8 = undefined;
var dup_buf: [64]u8 = undefined;
var node: fccf.Node = undefined;

fn uartWrite(_: ?*anyopaque, bytes: []const u8) void {
    uart.send(bytes);                        // 你的物理层发送
}

// 从机处理函数：返回 0 表示成功；非 0 错误码由库自动组错误帧
fn onRead(
    _: *fccf.Node,
    req: *const fccf.Frame,
    resp: *fccf.Response,
    _: ?*anyopaque,
) u8 {
    if (req.data.len != 4) return fccf.Err.length;

    resp.cmd_ctrl = 0x14;                    // 应答格式可不同于请求：1B user + 1B len
    resp.user = req.user;
    resp.data = &[_]u8{ 1, 2, 3, 4 };
    return fccf.Err.none;
}

// 主机应答回调：按回传值配对
fn onReply(_: *fccf.Node, f: *const fccf.Frame, _: ?*anyopaque) void {
    _ = f;                                   // f.echo_value / f.user / f.data
}

fn onError(_: *fccf.Node, code: u8, _: ?*anyopaque) void {
    _ = code;                                // 坏帧 / 超时 / 收到的错误帧
}

pub fn init() !void {
    node = try fccf.Node.init(.{
        .addr = 0x00A5,                      // 从机地址；纯主机可保持 0
        .dst = 0x00A5,                       // 默认目标
        .tx_buf = &tx_buf,
        .rx_buf = &rx_buf,
        .dup_buf = &dup_buf,                 // 可选：从机去重
        .write = uartWrite,
    });

    try node.bind(0x10, onRead, null);       // 键 = cmd_ctrl 整字节
    try node.bind(0x14, onRead, null);
    try node.bindError(fccf.Err.any, onError, null);
}

pub fn loop() void {
    var buf: [32]u8 = undefined;
    const n = uart.read(&buf);
    if (n > 0) _ = node.feed(buf[0..n]);
    node.poll(nowMs());                      // 驱动 10 ms 重发与 50 ms 超时
}

// 主机：向总线上的 A5 发请求，事务键 0x1234
pub fn request() !void {
    try node.request(
        0x00A5,
        fccf.proto_echo,                     // 必须打开回传位
        0x90,                                // 单地址总线：addr 2B + user 1B
        5,                                   // user
        0x1234,                              // 回传值，事务唯一键
        &.{},
        onReply,
        null,
    );
}
```

单地址总线请求帧（从机地址 `A5 00`，1 字节 user=5）：

```
AF 55 20 90 34 12 A5 00 05
       │  │  │     │     └ user = 5
       │  │  │     └ 目标从机地址 0x00A5
       │  │  └ 回传值 0x1234
       │  └ cmd_ctrl=0x90：addr 2B + user 1B
       └ proto_ctrl=0x20：echo=1，单地址模式
```

---

## 配置：`fccf.Config`

字段都有默认值，结构体字面量只写需要改的；`tx_buf` / `rx_buf` 没有默认值，必须给。

```zig
pub const Config = struct {
    addr: u32 = 0,              // 本机地址 1..0xFFFFFFFE, 0 = 不启用
    dst: u32 = 0,               // 默认目标地址
    require_crc: bool = false,  // 严格模式: 只认带 CRC 的帧
    timeout: u32 = 10,          // 单轮超时 ms
    retry_budget: u32 = 50,     // 事务总预算 ms
    frame_idle: u32 = 100,      // 半帧静默超时 ms, 0 = 关闭
    resync_tries: u32 = 4,      // 坏帧内最多重同步几次, 0 = 关闭救帧
    tx_buf: []u8,               // 必填, 同时用作重发副本, len >= 6
    rx_buf: []u8,               // 必填, len >= 4
    dup_buf: ?[]u8 = null,      // 可选, 给了才启用从机去重
    write: ?WriteFn = null,     // init 时必填
    ctx: ?*anyopaque = null,    // 透传给 write
};
```

| 字段 | 说明 |
| --- | --- |
| `addr` / `dst` | 地址 `0` 表示不启用；发送时 `dst` 传 0 会用 `cfg.dst` |
| `require_crc` | 只接受 `proto_ctrl.crc=1` 的帧；CRC 全被裁剪时自动关闭 |
| `timeout` / `retry_budget` | 传 0 取默认；`retry_budget < timeout` 会被抬到 `timeout` |
| `frame_idle` | 半帧断流多久丢弃；低波特率要放大到超过一帧传输时间 |
| `resync_tries` | 坏帧里最多找几次 `AF 55` 救帧；`0` = 关闭 |
| `tx_buf` | 长度 ≥ 最长帧且 ≥ `tx_min`(6)；重发与下次编码都会覆盖内容 |
| `rx_buf` | 长度 ≥ 最长帧且 ≥ `rx_min`(4) |
| `dup_buf` | 不给就不去重，重发会让非幂等命令执行多次 |
| `write` | `fn (?*anyopaque, []const u8) void`；为空时 `init` 返回 `NoWrite` |

最长帧 = `2(帧头) + 2(控制) + 2(回传) + 8(双地址) + 4(user) + 4(长度) + 数据 + 4(CRC32)`，
即数据长度 + 26。

`init` 校验缓冲下限与 `addr` / `dst ≤ addr_max`；失败返回 `BadArg`，不留下半初始化实例。

---

## `Node`

### 初始化

```zig
pub fn init(cfg: Config) Error!Node
```

`Node` 是值类型：`init` 返回结构体本身，调用方法时用 `&node`。
`tx_buf` / `rx_buf` / `dup_buf` 必须比 `Node` 活得久。

### 从机绑定

```zig
pub fn bind(self: *Node, cmd: u8, f: CmdFn, ctx: ?*anyopaque) Error!void;
pub fn bindError(self: *Node, code: u8, f: ErrorFn, ctx: ?*anyopaque) Error!void;
```

**绑定键只有 `cmd_ctrl` 整字节，精确匹配，没有退路。**
`proto_ctrl`、地址、回传、`user` 都不参与匹配：

- `cmd_ctrl=0x10` 与 `cmd_ctrl=0x20` 是两个不同命令；
- 同一个 `cmd_ctrl` 下，带 CRC / 不带 CRC、带回传 / 不带回传、不同地址、**任意 `user` 值**的帧
  都进同一个处理函数；
- `user` 是由 `cmd_ctrl.user_size` 声明宽度的定宽短数据，逐帧可变（序号、子类型、寄存器偏移等），
  处理函数从 `req.user` 取值自行解释。

绑定前会检查：

- `cmd_ctrl` 的保留位（bit1:0）必须为 0；
- `f` 不能为空。

同一个 `cmd_ctrl` 重复绑定是覆盖，不占新槽（`user` 不能用来区分命令，想区分就换 `cmd_ctrl`）；
槽位满返回 `Error.NoSpace`（`bind_slots=12`）。
错误绑定用 `fccf.Err.any`（`0xFF`）兜底，槽位 `err_slots=6`。

**回调类型**：

```zig
pub const CmdFn   = *const fn (n: *Node, req: *const Frame, resp: *Response, ctx: ?*anyopaque) u8;
pub const ReplyFn = *const fn (n: *Node, f: *const Frame, ctx: ?*anyopaque) void;
pub const ErrorFn = *const fn (n: *Node, code: u8, ctx: ?*anyopaque) void;
```

**帧与应答结构**：

```zig
pub const Frame = struct {
    proto_ctrl: u8,
    cmd_ctrl: u8,
    src: u32,          // 双地址模式的源地址，否则 0
    dst: u32,          // 单地址模式为从机地址；双地址模式为目标地址
    user: u32,         // 定宽短数据；错误帧里是 2 字节错误码
    echo_value: u16,   // 回传值，事务键
    echo: bool,
    is_error: bool,
    data: []const u8,  // 指向 rx_buf，仅在回调期间有效
};

pub const Response = struct {
    cmd_ctrl: u8 = 0,  // 0 = 沿用请求的 cmd_ctrl
    user: u32 = 0,
    data: []const u8 = &.{},
};
```

**从机处理函数怎么应答**：

- 返回 `fccf.Err.none`（0）：库发成功应答（`type=0`），使用 `resp` 的内容；
- 返回非 0：库发错误帧（`type=1`），错误码写进固定 2 字节 `user`，`resp` 内容被忽略；
- `resp.cmd_ctrl = 0` 表示沿用请求的 `cmd_ctrl`；非 0 则按新格式决定应答字段宽度；
- 若 `resp.data.len` 或 `resp.user` 放不进应答 `cmd_ctrl` 声明的宽度，
  库自动改发 `Err.length` 错误帧，不会截断。

库对每条命中绑定、地址匹配的请求**都会回一帧**，没有“不应答”模式。

### 发送

```zig
pub fn send(
    self: *Node, dst: u32,
    proto: u8, cmd: u8, user: u32, echo_value: u16,
    data: []const u8,
) Error!void;

pub fn request(
    self: *Node, dst: u32,
    proto: u8, cmd: u8, user: u32, echo_value: u16,
    data: []const u8,
    on_resp: ReplyFn, ctx: ?*anyopaque,
) Error!void;
```

| 参数 | 说明 |
| --- | --- |
| `dst` | 目标地址；传 0 用 `cfg.dst` |
| `proto` | 组合 `proto_m_s` / `proto_crc` / `proto_echo`；`type` 与保留位必须为 0 |
| `cmd` | 完整命令格式：地址 / user / 长度字段宽度，它本身就是绑定键 |
| `user` | 定宽短数据，必须放进 `cmd.user_size` |
| `echo_value` | 2 字节回传值；仅 `proto` 带 `proto_echo` 时上线 |
| `data` | 数据域；长度必须放进 `cmd.len_size`，`len_size=0` 时只能为空 |

- `send`：只发一帧，不建事务、不重发、不判超时。
- `request`：建事务，必须带 `proto_echo`，否则 `BadArg`；回调不能为空。
  事务键是 16 位 `echo_value`，**同一实例内重复的回传值返回 `TxBusy`**。
- 单地址总线（`addr_size != 0` 且 `m_s=0`）强制串行：只要有在途事务，
  新的发送返回 `TxBusy`，避免多从机同时应答把字节流叠在一起。
- 双地址交换模式（`m_s=1`）允许并行登记多个事务。
- `m_s=1` 要求 `addr_size != 0` 且 `cfg.addr != 0`，否则 `BadArg`。
- `addr_size=0` 的点对点直连不做串行限制，可以并行登记多个事务。
- **重发会按保存的参数重新编码**，`data` 必须在事务结束前保持有效（Rust 版会复制，Zig 版不复制）。

帧示例：

| 场景 | 帧 |
| --- | --- |
| 最小帧（直连） | `AF 55 00 00` |
| 点对点请求（1B user） | `AF 55 20 10 34 12 05` |
| 单地址总线请求 | `AF 55 20 90 34 12 A5 00 05` |
| 单地址总线应答 | `AF 55 20 90 34 12 A5 00 00` |
| 双地址请求（m_s=1） | `AF 55 A0 90 34 12 A5 00 01 00 05` |
| 未知命令错误帧 | `AF 55 30 20 34 12 01 00` |
| 带 CRC 错误帧 | `AF 55 70 20 34 12 02 00 2A 94` |

### 接收与驱动

```zig
pub fn feed(self: *Node, bytes: []const u8) usize;  // 返回本次收齐的帧数
pub fn poll(self: *Node, now: u32) void;            // 建议 1 ms 一次
pub fn busy(self: *const Node) bool;
pub fn abort(self: *Node) void;
pub fn abortReq(self: *Node, echo_value: u16) void;
pub fn stats(self: *const Node) Stats;
```

`poll` 用单调递增毫秒计数，内部用 `-%` 处理回绕。默认参数下 `t=0` 首发、
`t=10/20/30/40` 各重发一次、`t=50` 判超时并触发 `Err.timeout` 绑定。

抗干扰行为：

- 长度域一解出来就和 `rx_buf.len` 比对，装不下立刻判坏帧。
- 坏帧先重同步（从帧头之后找下一个 `AF 55` 重放），救出夹在里面的真帧。
- 一次 `feed` 内最多上报一次 `Err.frame`；`Err.unsupported` 同理。
- 回调（含 `write`）里重入 `feed` / `poll` 会被忽略，解析状态不被改写。
- 数据域里的 `AF 55` 只当数据；只有所在帧已判坏时才可能被当候选帧头重放。
- `poll` 丢弃断流超过 `frame_idle` 的残帧，计入 `drop`。

```zig
const st = node.stats();
// st.frames 收齐的帧; st.bad 结构/CRC 错; st.drop 超长或半帧超时;
// st.resync 重同步次数; st.unsupported 命中被裁剪功能
```

### 帧长预判：`fccf.Node.frameLen`

```zig
pub fn frameLen(bytes: []const u8) i64   // 整帧字节数；-1 表示未知或非法
```

给定「已经收到了 `bytes` 这一段前缀」，返回整帧一共该有多少字节（含帧头与 CRC）。
信息不足、帧头不对、保留位非 0、命中被裁剪功能、`m_s=1` 但 `addr_size=0`，
都返回 `-1`。

纯函数，不读也不改 `Node` 的解析状态，适合放在 USART 中断里判断“这帧收完了没有”：

```zig
var buf: [256]u8 = undefined;
var len: usize = 0;

fn onRxByte(b: u8) void {
    buf[len] = b;
    len += 1;

    const total = fccf.Node.frameLen(buf[0..len]);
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
fccf.Node.frameLen(&.{ 0xAF, 0x55, 0x20, 0x14, 0x34, 0x12, 0x05, 0x04 }); // 12
fccf.Node.frameLen(&.{ 0xAF, 0x55, 0x80, 0x10 });                         // -1: m_s=1 但无地址
```

---

## 地址模式与角色

| 场景 | `proto_ctrl.m_s` | `cmd_ctrl.addr_size` | 本机 `cfg.addr` | 行为 |
| --- | --- | --- | --- | --- |
| 点对点直连 | 0 | 0 | 任意 | 不做地址过滤，帧内无地址 |
| 单地址总线（从机） | 0 | 1/2/4 | **必须非 0** | `dst != cfg.addr` 静默丢弃 |
| 双地址交换（从机） | 1 | 1/2/4 | **必须非 0** | 同样比较目标地址，防止误桥接 |
| 单地址总线（主机） | 0 | 1/2/4 | 可为 0 | 只按回传值认领应答，不比对地址 |

地址不匹配是“无响应”，不是错误：从机不应答、不回错误帧、不触发错误回调，
主机只能靠 10 ms 超时重发、50 ms 预算用尽后报 `Err.timeout`。

`cfg.addr = 0` 的节点收到带地址的帧会直接丢弃，所以从机要收地址命令，必须配自己的地址。

主机侧事务匹配发生在地址过滤之前——单地址总线模式下应答里的地址是从机自身地址，
不是主机地址，先按 `echo_value` 认领才不会丢应答。

---

## 错误帧

从机只在**整帧校验通过且目标地址匹配**之后才可能回错误帧；CRC / 结构错误只做本地统计与重同步，
不上线——多从机总线上，每台都回 `frame` 会同时驱动总线。

错误帧格式是协议固定的，不沿用请求的 `cmd_ctrl`：

| 字段 | 取值 |
| --- | --- |
| `proto_ctrl` | 继承请求的 `m_s` / `crc` / `echo`，`type` 置 1 |
| `cmd_ctrl` | 保留请求的 `addr_size`，`user_size=2`，`len_size=0` |
| 回传值 | 请求带 `echo` 时原样回填 |
| 地址 | 单地址模式填应答从机自身；双地址模式目标 = 请求源地址、源 = 应答方 |
| `user` | 2 字节错误码，小端 |
| 长度 / 数据 | 不存在 |

请求 `AF 55 20 90 34 12 A5 00 05`（`cmd_ctrl` 未绑定）触发错误，从机地址 `A5 00`：

```
AF 55 30 A0 34 12 A5 00 01 00
       │  │  │     │     └ 错误码 0x0001 = unknown_cmd
       │  │  │     └ 地址回填从机自身
       │  │  └ 回传原样 0x1234
       │  └ cmd_ctrl=0xA0：addr 2B + user 2B，len=0
       └ proto_ctrl=0x30：type=1 + echo=1
```

主机收到错误帧后按回传值结束事务，只触发错误回调，不进响应回调。

---

## 错误

### 本地错误集

```zig
pub const Error = error{ BadArg, NoSpace, TxBusy, NoWrite, Disabled };
```

| 错误 | 含义 |
| --- | --- |
| `BadArg` | 保留位非 0、`user`/`len` 放不进声明宽度、`request` 未开 echo、`m_s=1` 缺地址 |
| `NoSpace` | `tx_buf` 放不下这一帧，或绑定表 / 事务表已满 |
| `TxBusy` | 同回传值已有在途事务，或单地址总线已有在途事务 |
| `NoWrite` | `init` 时没给 `write` |
| `Disabled` | 请求了被裁剪且无法降级的功能（典型：`feat_long=false` 时用 4 字节长度字段） |

### 协议错误码

放在 `fccf.Err` 命名空间里，作为处理函数返回值：

```zig
return fccf.Err.none;         // 0x00 成功
return fccf.Err.unknown_cmd;  // 0x01 未知命令（库自动使用）
return fccf.Err.param;        // 0x02 参数非法
return fccf.Err.busy;         // 0x03 设备忙
return fccf.Err.timeout;      // 0x05 主机本地：预算用尽
```

完整列表（`frame`、`discard`、`range`、`length`、`unsupported`、`state`、
`storage`、`hardware`、`resource`、`not_ready`、`unspec`）见 [../README.md#错误码](../README.md#错误码)。

---

## 常量

功能裁剪开关是 `fccf.zig` 顶部的 **私有 comptime 常量**：
`feat_addr` / `feat_src` / `feat_echo` / `feat_crc16` / `feat_crc32` / `feat_long`，
默认全 `true`，改为 `false` 即关闭（未走到的分支会被编译器剔除）。

| 常量 | 值 |
| --- | --- |
| `head1` / `head2` / `head_bytes` | `0xAF` / `0x55` / `2` |
| `proto_m_s` / `proto_crc` / `proto_echo` / `proto_type` | `0x80` / `0x40` / `0x20` / `0x10` |
| `cmd_addr_pos` / `cmd_user_pos` / `cmd_len_pos` | `6` / `4` / `2` |
| `timeout_ms` / `retry_budget_ms` / `dedup_ms` | `10` / `50` / `60` |
| `frame_idle_ms` / `resync_tries` | `100` / `4` |
| `rx_min` / `tx_min` | `4` / `6` |
| `addr_max` / `addr_reserved` | `0xFFFFFFFE` / `0xFFFFFFFF` |
| `bind_slots` / `req_slots` / `err_slots` | `12` / `8` / `6` |
| `Err.any` | `0xFF` |

---

## 测试

```bash
zig test zig/fccf.zig
```

19 条 `test`，覆盖：

- 编解码与 CRC 标准向量；
- 绑定键 `cmd_ctrl`、任意 `user` 值同命中、不同 cmd 分流、proto 不参与匹配；
- 成功应答 / 错误帧 / 应答 `cmd_ctrl` 可与请求不同；
- 主机 request 的成功与错误分流、回传值配对、重发与 abort；
- 从机地址过滤、`addr=0` 丢弃带地址帧、双地址请求与应答；
- 带地址错误帧的 2 字节 user、`m_s=1` 缺地址判非法、单地址总线串行；
- `frameLen` 预判、严格模式、坏帧重同步。

用例清单见 [../docs/TESTING.md](../docs/TESTING.md)。

---

## 集成时注意

1. **`Node` 是值类型**：`init` 返回结构体本身，调用方法时用 `&node`。
   不要把 `node` 赋值给另一个变量后两边混用——状态会分裂成两份。
2. **`tx_buf` / `rx_buf` / `dup_buf` 必须比 `Node` 活得久**。
3. **`ctx` 是每条绑定各自的**：处理函数里通过 `ctx` 拿回上下文
   （`@ptrCast(@alignCast(ctx.?))`）。
4. **`tx_buf` 会被复用**：重发和下一次编码都会覆盖，DMA 发送需等完成再返回。
5. **`poll` 必须周期性调用**，周期建议 ≤ `timeout / 2`。
6. **单地址总线是串行事务**：有在途请求时再次发送返回 `TxBusy`。
   点对点直连（`addr_size=0`）和双地址交换模式允许并行登记。
7. **请求的 `data` 必须在事务结束前有效**：重发会重新编码，Zig 版不复制数据。
8. **从机的 `cfg.addr` 必须非 0**，否则带地址的请求会被当成“不是给我的”丢弃。
9. 串口波特率建议 ≥ 115200；9600 下单帧传输时间已超过 10 ms 单轮超时。
10. 总线上有别的数据时打开 `require_crc`，并确认 `frame_idle` 大于最长帧的传输时间。
    `resync_tries = 0` 可关掉救帧，坏帧只报一次 `Err.frame` 就丢弃。
