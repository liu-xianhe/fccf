# Zig 实现

FCCF v0.4 的 Zig 实现，单文件、零依赖，只需要 Zig 标准库。

| 文件 | 作用 |
| --- | --- |
| `fccf.zig` | 协议常量、`Config`、`Node`（编解码 + 节点逻辑）、`crc16`，以及 20 条测试 |

没有 `build.zig`，直接 `@import` 源文件即可：

```zig
const fccf = @import("path/to/fccf.zig");
```

要求 Zig 0.13 及以上（本仓库在 0.17 上验证）。

---

## 快速开始

```zig
const fccf = @import("fccf.zig");

var tx: [64]u8 = undefined;
var rx: [64]u8 = undefined;
var dup: [64]u8 = undefined;
var node: fccf.Node = undefined;

const Ctx = struct { hits: u32 = 0 };
var ctx5 = Ctx{};
var ctx6 = Ctx{};
var ctxd = Ctx{};

fn uartWrite(_: ?*anyopaque, bytes: []const u8) void {
    uart.send(bytes);                       // 你的物理层发送
}

// 指令 5: 不带数据
fn onCmd5(_: *fccf.Node, _: *const fccf.Frame, resp: *fccf.Response, user: ?*anyopaque) void {
    const c: *Ctx = @ptrCast(@alignCast(user.?));
    c.hits += 1;
    resp.code = fccf.Err.none;
}

// 指令 6: 带数据
fn onCmd6(_: *fccf.Node, req: *const fccf.Frame, resp: *fccf.Response, user: ?*anyopaque) void {
    const c: *Ctx = @ptrCast(@alignCast(user.?));
    c.hits += 1;
    if (req.data.len != 4) {
        resp.code = fccf.Err.length;
        return;
    }
    resp.code = fccf.Err.none;
    resp.data = &[_]u8{ 1, 2, 3, 4 };       // 错误码之后的附加数据
}

// 裸数据帧: 不需要指令号
fn onData(_: *fccf.Node, f: *const fccf.Frame, user: ?*anyopaque) void {
    _ = user;
    _ = f;                                  // 记录 / 转存, 应答固定 "OK"
}

// 错误: 按错误码绑定
fn onTimeout(_: *fccf.Node, code: u8, _: ?*anyopaque) void {
    _ = code;                               // fccf.Err.timeout
}

pub fn init() !void {
    node = try fccf.Node.init(.{
        .addr = 0x0000A5,
        .tx_buf = &tx,
        .rx_buf = &rx,
        .dup_buf = &dup,                    // 可选: 重发去重
        .write = uartWrite,
    });

    try node.bindCmd(5, onCmd5, &ctx5);
    try node.bindCmdData(6, onCmd6, &ctx6);
    node.bindData(onData, &ctxd);
    try node.bindError(fccf.Err.timeout, onTimeout, null);
}

pub fn loop() void {
    node.poll(nowMs());
    var buf: [32]u8 = undefined;
    const n = uart.read(&buf);
    if (n > 0) _ = node.feed(buf[0..n]);
}

pub fn send() !void {
    if (node.busy()) return;                // 单工: 上一笔还没完成
    try node.sendCmd(0x000001, 5);          // 只发指令
    // try node.sendCmdData(0x000001, 6, &[_]u8{1, 2, 3, 4});
    // try node.sendData(0x000001, payload);
}
```

---

## 配置：`fccf.Config`

字段都有默认值，结构体字面量只写需要改的：

```zig
pub const Config = struct {
    addr: u32 = 0,              // 本机地址 1..0xFFFFFE, 0 = 不启用
    dst: u32 = 0,               // 默认对端地址
    crc: bool = true,           // 帧尾 CRC16
    echo: bool = true,          // 请求是否要求指令回显
    timeout: u32 = 10,          // 单轮超时 ms
    retry_budget: u32 = 50,     // 事务总预算 ms
    tx_buf: []u8,               // 必填, 同时用作重发副本
    rx_buf: []u8,               // 必填, len >= 2
    dup_buf: ?[]u8 = null,      // 可选, 给了才启用重发去重
    write: ?WriteFn = null,     // 必填
    ctx: ?*anyopaque = null,    // 透传给 write
};
```

| 字段 | 说明 |
| --- | --- |
| `addr` / `dst` | 地址 `0` 表示不启用地址段；`dst` 传 0 的发送会用 `cfg.dst` |
| `crc` / `echo` | 主从两端需一致；混挂老固件时从机可能不支持 `echo` |
| `timeout` / `retry_budget` | 传 0 取默认；`retry_budget < timeout` 会被抬到 `timeout` |
| `tx_buf` | 长度 ≥ 最长帧；重发与下次编码都会覆盖内容 |
| `rx_buf` | 长度 ≥ 最长帧，且至少 2 字节 |
| `dup_buf` | 不给就不去重，重发会让非幂等指令执行多次 |
| `write` | `fn (?*anyopaque, []const u8) void`，为空时 `init` 返回 `NoWrite` |

帧最长 = `2 + 3(目标) + 3(源) + 4(指令) + 4(长度) + 数据 + 2(CRC)`。

---

## `Node`

### 初始化

```zig
pub fn init(cfg: Config) Error!Node
```

校验：`tx_buf.len == 0` 或 `rx_buf.len < 2` → `BadArg`；`addr > 0xFFFFFE` → `BadArg`；
`write == null` → `NoWrite`。

### 接收处理绑定

```zig
pub fn bindCmd    (self: *Node, cmd: u32, f: CmdFn,   user: ?*anyopaque) Error!void;
pub fn bindCmdData(self: *Node, cmd: u32, f: CmdFn,   user: ?*anyopaque) Error!void;
pub fn bindData   (self: *Node, f: DataFn,  user: ?*anyopaque) void;
pub fn bindReply  (self: *Node, f: ReplyFn, user: ?*anyopaque) void;
pub fn bindError  (self: *Node, code: u8,   f: ErrorFn, user: ?*anyopaque) Error!void;
```

| 绑定 | 触发条件 | `user` |
| --- | --- | --- |
| `bindCmd(cmd, …)` | 该指令号，帧内**没有**数据域 | 该指令的上下文 |
| `bindCmdData(cmd, …)` | 该指令号，帧内**有**数据域 | 该指令的上下文（可与上一条不同） |
| `bindData(…)` | 无指令字段的数据帧 | 数据处理的上下文 |
| `bindReply(…)` | 本机事务收到匹配应答 | 应答处理的上下文 |
| `bindError(code, …)` | 指定错误码；`err_any` 兜底 | 错误处理的上下文 |

**查找规则**：有数据先查「指令+数据」表，无数据先查「指令」表，未命中再退回另一张表；
两张都没有 → 自动回 `Err.unknown_cmd`（`0x01`）。所以一条指令只绑一张表也能覆盖两种帧。

**槽位**：两张指令表各 `cmd_slots`（12），错误表 `err_slots`（6），编译期常量。
同号重复绑定是覆盖，不占新槽；表满返回 `Error.NoSpace`。

回调类型：

```zig
pub const CmdFn   = *const fn (n: *Node, req: *const Frame, resp: *Response, user: ?*anyopaque) void;
pub const DataFn  = *const fn (n: *Node, f: *const Frame, user: ?*anyopaque) void;
pub const ReplyFn = *const fn (n: *Node, f: *const Frame, user: ?*anyopaque) void;
pub const ErrorFn = *const fn (n: *Node, code: u8, user: ?*anyopaque) void;
```

### 发送

```zig
pub fn sendCmd    (self: *Node, dst: u32, cmd: u32) Error!void;
pub fn sendCmdData(self: *Node, dst: u32, cmd: u32, data: []const u8) Error!void;
pub fn sendData   (self: *Node, dst: u32, data: []const u8) Error!void;
```

| 接口 | 帧内容 | 编码示例 |
| --- | --- | --- |
| `sendCmd(0, 5)` | 只有指令，不含长度字段 | `AF 24 05` |
| `sendCmdData(0, 5, &.{1,2,3,4})` | 指令 + 数据 | `AF 25 05 04 01 02 03 04` |
| `sendData(0, &.{1,2,3,4})` | 裸数据，无指令字段 | `AF 01 04 01 02 03 04` |

- `sendCmd` / `sendCmdData` 的 `cmd` 必须非 0，否则 `BadArg`。
- 已有在途事务 → `TxBusy`；缓冲不够 → `NoSpace`。
- 成功时立即调用一次 `write` 发出首帧，之后靠 `poll` 重发。

### 接收与驱动

```zig
pub fn feedByte(self: *Node, b: u8) bool;         // 收齐一帧返回 true
pub fn feed(self: *Node, bytes: []const u8) u32;  // 返回完成的帧数
pub fn poll(self: *Node, now: u32) void;          // 建议 1 ms 一次
pub fn busy(self: *const Node) bool;
pub fn abort(self: *Node) void;
```

`poll` 用单调递增毫秒计数，内部用 `-%` 处理回绕。默认参数下 `t=0` 首发、
`t=10/20/30/40` 各重发一次、`t=50` 判超时并触发 `Err.timeout` 绑定。

---

## 错误

### 本地错误集

```zig
pub const Error = error{ BadArg, NoSpace, TxBusy, NoWrite };
```

### 协议错误码

放在 `fccf.Err` 命名空间里，用作 `resp.code`：

```zig
resp.code = fccf.Err.none;         // 0x00 成功
resp.code = fccf.Err.unknown_cmd;  // 0x01 未知指令
resp.code = fccf.Err.busy;         // 0x03 设备忙
resp.code = fccf.Err.timeout;      // 0x05 主机本地: 重发用尽
```

完整列表（`param`、`frame`、`discard`、`range`、`length`、`unsupported`、`state`、
`storage`、`hardware`、`resource`、`not_ready`、`unspec`）见 [../docs/API.md](../docs/API.md)。

---

## 常量

| 常量 | 值 |
| --- | --- |
| `head_flag` / `addr_bytes` | `0xAF` / `3` |
| `ctrl_m_s` / `ctrl_crc` / `ctrl_echo` / `ctrl_addr_en` | `0x80` / `0x40` / `0x20` / `0x10` |
| `user_pos` / `len_pos` | `2` / `0` |
| `timeout_ms` / `retry_budget_ms` / `dedup_ms` | `10` / `50` / `60` |
| `addr_none` / `addr_max` / `addr_reserved` | `0` / `0xFFFFFE` / `0xFFFFFF` |
| `cmd_slots` / `err_slots` / `err_any` | `12` / `6` / `0xFF` |

---

## 测试

```bash
zig test zig/fccf.zig
```

20 个 `test` 块，覆盖编解码、按指令绑定、用户指针、错误按码绑定、地址过滤、应答配对、
超时重发、去重窗口。用例清单见 [../docs/TESTING.md](../docs/TESTING.md)。

---

## 集成时注意

1. **`Node` 是值类型**：`init` 返回结构体本身，调用方法时用 `&node`。
   不要把 `node` 赋值给另一个变量后两边混用——状态会分裂成两份。
2. **`tx_buf` / `rx_buf` / `dup_buf` 必须比 `Node` 活得久**（通常声明为 `var` 全局或放在持久的上下文结构里）。
3. **`user` 是每条绑定各自的**：`bindCmd` / `bindCmdData` / `bindError` 分别保存自己的指针，
   处理函数里通过 `user` 拿回上下文（`@ptrCast(@alignCast(user.?))`）。
4. **`tx_buf` 会被复用**：重发和下一次编码都会覆盖，DMA 发送需等完成再返回。
5. **`poll` 必须周期性调用**，周期建议 ≤ `timeout / 2`。
6. **单工事务**：同一时刻只允许一个在途请求。回调里不要发起新事务。
7. 串口波特率建议 ≥ 115200；9600 下单帧传输时间已超过 10 ms 单轮超时。
8. 绑定表是 `Node` 内的定长数组（`cmd_slots` × 2 + `err_slots`），内存紧时改这两个常量。
