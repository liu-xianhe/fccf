# Rust 实现（v0.11）

FCCF v0.11 的 Rust 实现，单文件 crate、无外部依赖，需要 `std`
（内部用 `Box` 存闭包、`Vec` 存绑定表 / 事务表 / 事务负载）。
帧头 `AF 55`、双控制字节、单/双地址模式，与 C / Zig 版本逐字节兼容。

| 文件 | 作用 |
| --- | --- |
| `src/lib.rs` | 协议常量、`Config`、`Role`、`Node`、`Reply`、`crc16` / `crc32`、`frame_len` / `frame_len_ex`，以及 30 条单元测试 |
| `Cargo.toml` | crate 定义（`name = "fccf"`, `version = "0.11.0"`, `edition = "2021"`，6 个 `feat-*` feature） |

作为依赖引入：

```toml
[dependencies]
fccf = { path = "../fccf/rust" }
```

```rust
use fccf::{err, Config, Error, Node, Reply, Role};
```

---

## 分层：协议细节不出库

业务代码只接触两样东西——`user` 与数据域。地址、回传值、三种宽度、CRC、
应答与错误帧组包全部由库处理，所以回调签名里没有帧结构：

| 回调 | 签名 | 谁用 |
| --- | --- | --- |
| `CmdFn` | `FnMut(u32, &[u8]) -> Reply` | 设备端处理请求 |
| `ReplyFn` | `FnMut(u32, &[u8])` | 主机收成功应答 |
| `ErrorFn` | `FnMut(u8)` | 主从共用：坏帧 / 超时 / 错误消息 |
| `RawFn` | `FnMut(&Frame<'_>)` | 可选，桥接 / 日志 / 诊断 |

`Frame` 只出现在 `RawFn`（即 `Config::on_raw_frame`）里。想在回调里看到地址、
回传值、控制字节，就挂这个钩子，而不是把它们塞回业务接口。

**回传值由库分配**：`send` / `request` 没有 `echo_value` 参数，库从 0 开始自增
（回绕 `0xFFFF`、跳过在途事务占用的值）。事务配对靠"哪个 `request` 的回调"，
调用方既不给也拿不到这个数字，所以也没有按 id 取消事务的 `abort_req`。

**`Reply` 用 `Vec<u8>` 而不是借用切片**：闭包没法把自己内部的缓冲借出来
（`&mut self` 借用与返回的生命周期冲突）。空应答走 `Reply::ok()`，不产生分配；
需要回数据时 `Reply::data(&[..])` 复制一份——这也让处理函数可以直接生成数据。

---

## 两个控制字节

```
proto_ctrl  bit7   m_s        0=单地址  1=双地址（带源地址）
            bit6   crc        0=无校验  1=帧尾校验
            bit5   echo       0=普通    1=cmd_ctrl 之后插 2 字节回传值
            bit4:3 addr_size  0/1/2/3 -> 0/1/2/4 字节地址
            bit2:0            保留，必须为 0

cmd_ctrl    bit7   err        0=正常  1=错误消息（user 固定 2 字节错误码）
            bit6   rw         0=写    1=读（长度字段只声明读取大小）
            bit5:4 user_size  0/1/2/3 -> 0/1/2/4 字节定宽短数据
            bit3:2 len_size   0/1/2/3 -> 0/1/2/4 字节长度字段
            bit1:0            保留，必须为 0
```

**`proto_ctrl` 全程不变**：请求、成功应答、错误帧逐位相同。地址宽度是链路属性，
改了帧结构就变了，所以它放在协议控制里，而不是命令空间。

**`cmd_ctrl` 是命令身份**：绑定键是 `cmd_ctrl & CMD_KEY_MASK`（去掉 `err` 位）。
`rw` 参与身份——同一个 `user`/`len` 布局，读和写是两条独立命令；
`user` 是随帧携带的定宽可变数据，不参与匹配。

---

## 快速开始

```rust
use fccf::{err, Config, Error, Node, Reply, Role};

// 写命令（rw=0）：in 是主机下发的负载
fn on_reg_write(user: u32, data: &[u8]) -> Reply {
    let _ = (user, data);                     // user 是随帧携带的定宽短数据
    Reply::ok()                               // 不回数据 = 空应答
}

// 读命令（rw=1）：in 为空，长度字段是主机声明的读取大小；
// 回传字节数超过它，库自动改回 err::PARAM
fn on_reg_read(_: u32, _: &[u8]) -> Reply {
    Reply::data(&[1, 2, 3, 4])
}

// 主机应答回调：已经按回传值配对好，只剩 user 与数据
fn on_reply(user: u32, data: &[u8]) {
    let _ = (user, data);
}

fn on_error(code: u8) {
    let _ = code;                             // 坏帧 / 超时 / 收到的错误帧
}

fn init(tx: &mut [u8], rx: &mut [u8]) -> Result<Node<'_>, Error> {
    let mut cfg = Config::new(tx, rx);
    cfg.addr = 0x00A5;                        // 从机地址；纯主机可保持 0
    cfg.dst = 0x00A5;                         // 默认目标
    cfg.role = Role::Slave;                   // 读帧按“请求”解析：长度字段只是声明
    cfg.write = Some(Box::new(|bytes: &[u8]| uart_send(bytes)));

    let mut node = Node::new(cfg)?;
    node.bind(0x10, on_reg_write)?;           // 写：1B user，无长度字段
    node.bind(0x54, on_reg_read)?;            // 读：rw=1，1B user + 1B 长度
    node.bind_error(err::ANY, on_error)?;
    Ok(node)
}

fn loop_once(node: &mut Node<'_>, bytes: &[u8], now_ms: u32) {
    node.feed(bytes);
    node.poll(now_ms);                        // 驱动 10 ms 重传与 50 ms 超时
}

// 主机：向总线上的 A5 读 4 字节
fn request_read(node: &mut Node<'_>) -> Result<(), Error> {
    node.request(
        0x00A5,
        fccf::PROTO_ECHO | fccf::PROTO_A2,    // 回传 + 2 字节地址
        0x54,                                 // rw=1, user 1B, len 1B
        5,                                    // user
        &[],                                  // 读请求不带数据
        4,                                    // 长度字段 = 要读 4 字节
        on_reply,
    )
}
```

单地址总线读请求帧（从机地址 `A5 00`，1 字节 user=5，读 4 字节）：

```
AF 55 30 54 00 00 A5 00 05 04
       │  │  │     │     │  └ 长度字段 = 4：只是声明，后面没有数据
       │  │  │     │     └ user = 5
       │  │  │     └ 目标从机地址 0x00A5
       │  │  └ 回传值 0x0000（本进程第一条带 echo 的帧，库从 0 起分配）
       │  └ cmd_ctrl=0x54：rw=1 + user 1B + len 1B
       └ proto_ctrl=0x30：echo=1 + addr_size=2
```

应答（从机 → 主机，带回 4 字节数据）：

```
AF 55 30 54 00 00 A5 00 05 04 AA BB CC DD
                     │     │  └ 长度字段 = 实际回传字节数
                     │     └ user 沿用请求的 5
                     └ 地址回填从机自身
```

---

## 配置：`Config<'a>`

```rust
pub struct Config<'a> {
    pub addr: u32,                     // 本机地址 1..0xFFFFFFFE, 0 = 不启用
    pub dst: u32,                      // 默认目标地址
    pub role: Role,                    // 读帧方向: Both / Master / Slave
    pub require_crc: bool,             // 严格模式: 只认带 CRC 的帧
    pub timeout_ms: u32,               // 单次响应窗口 ms
    pub retry_budget_ms: u32,          // 事务总预算 ms（= 5 × 10）
    pub frame_idle_ms: u32,            // 半帧静默超时 ms, 0 = 关闭
    pub resync_tries: u32,             // 坏帧内最多重同步几次, 0 = 关闭救帧
    pub tx_buf: &'a mut [u8],          // 必填, 同时用作重发副本, len >= 6
    pub rx_buf: &'a mut [u8],          // 必填, len >= 4
    pub dup_buf: Option<&'a mut [u8]>, // 可选, 给了才启用请求去重
    pub write: Option<WriteFn<'a>>,    // 发送出口, init 时必填
    pub on_raw_frame: Option<RawFn<'a>>, // 可选原始帧钩子
}
```

`Config::new(tx_buf, rx_buf)` 给出默认值，其余字段按需改。

| 字段 | 说明 |
| --- | --- |
| `addr` / `dst` | 地址 `0` 表示不启用；发送时 `dst` 传 0 会用 `cfg.dst` |
| `role` | `Master` 收到的读帧是应答（长度字段是计数，后面有数据）；`Slave` / `Both` 按请求解析（没有数据域） |
| `require_crc` | 只接受 `proto_ctrl.crc=1` 的帧；CRC 全被裁剪时自动关闭 |
| `timeout_ms` / `retry_budget_ms` | 传 0 取默认；`retry_budget_ms < timeout_ms` 会被抬到 `timeout_ms` |
| `frame_idle_ms` | 半帧断流多久丢弃；低波特率要放大到超过一帧传输时间 |
| `resync_tries` | 坏帧里最多找几次 `AF 55` 救帧；`0` = 关闭 |
| `tx_buf` | 长度 ≥ 最长帧且 ≥ `TX_MIN`(6)；重发与下次编码都会覆盖内容 |
| `rx_buf` | 长度 ≥ 最长帧且 ≥ `RX_MIN`(4) |
| `dup_buf` | 不给就不去重，重发会让非幂等命令执行多次 |
| `write` | `FnMut(&[u8])`；为空时 `Node::new` 返回 `Err(Error::NoWrite)` |
| `on_raw_frame` | 每收齐一帧、分发之前回调一次；请求、应答、错误帧都会经过 |

`Role` 不能靠帧内容推断：同一个 `rw=1` 帧，在主机侧是"应答 + 数据"，
在从机侧是"请求 + 无数据"。一主多从总线上每个节点只承担一种角色，
纯点对点直连且双向读写时才用 `Both`（按请求解析）。

最长帧 = `2(帧头) + 2(控制) + 2(回传) + 8(双地址) + 4(user) + 4(长度) + 数据 + 4(CRC32)`，
即数据长度 + 26。

`Node::new` 校验缓冲下限与 `addr` / `dst ≤ ADDR_MAX`；失败返回 `Err(Error::BadArg)`。

---

## `Node<'a>`

### 初始化

```rust
pub fn new(cfg: Config<'a>) -> Result<Self>
```

`tx_buf` / `rx_buf` / `dup_buf` 借给 `Node`，所以 `Node<'a>` 不能比它们活得更久。

### 设备端绑定

```rust
pub fn bind<F>(&mut self, cmd: u8, f: F) -> Result<()>
where F: FnMut(u32, &[u8]) -> Reply + 'a;

pub fn bind_error<F>(&mut self, code: u8, f: F) -> Result<()>
where F: FnMut(u8) + 'a;
```

**绑定键是 `cmd_ctrl & CMD_KEY_MASK`（`err` 位之外整字节），精确匹配，没有退路。**
`proto_ctrl`、地址、回传、`user` 都不参与匹配：

- `cmd_ctrl=0x10`（写）与 `cmd_ctrl=0x50`（读）是两条独立命令；
- 同一个 `cmd_ctrl` 下，带 CRC / 不带 CRC、带回传 / 不带回传、不同地址、**任意 `user` 值**的帧
  都进同一个闭包；
- `user` 是由 `cmd_ctrl.user_size` 声明宽度的定宽短数据，逐帧可变（序号、子类型、寄存器偏移等），
  闭包从第一个参数取值自行解释。

绑定前会检查 `cmd_ctrl` 保留位（bit1:0）与 `err` 位（bit7）必须为 0——`err` 是消息性质，
不是命令身份。同一个 `cmd_ctrl` 重复绑定是覆盖，不占新槽；槽位满返回 `Err(Error::NoSpace)`
（`BIND_SLOTS = 12`）。错误绑定用 `err::ANY`（`0xFF`）兜底，槽位 `ERR_SLOTS = 6`。

**`Reply` 与 `Frame`**：

```rust
pub struct Reply {
    pub code: u8,        // 0 = 成功；非 0 由库组装错误帧
    pub data: Vec<u8>,   // 应答数据，可为空
}

pub struct Frame<'a> {
    pub proto_ctrl: u8,
    pub cmd_ctrl: u8,
    pub src: u32,          // 双地址模式的源地址，否则 0
    pub dst: u32,          // 单地址模式为从机地址；双地址模式为目标地址
    pub user: u32,         // 定宽短数据；错误帧里是 2 字节错误码
    pub echo_value: u16,
    pub len: u32,          // 长度字段原值；读请求里是声明值，不是 data.len()
    pub data: &'a [u8],    // 指向 rx_buf，仅在本帧处理期间有效
}

impl Frame<'_> {
    pub fn has_echo(&self) -> bool;
    pub fn is_read(&self) -> bool;
    pub fn is_error(&self) -> bool;
    pub fn addr_size(&self) -> u32;
    pub fn user_size(&self) -> u32;
    pub fn len_size(&self) -> u32;
}
```

派生属性做成方法而不是字段：`echo` / `is_read` / `is_error` 本来就能从两个控制字节
算出来，存副本只会增加失同步的机会（解码器里也一样，宽度一律按需派生）。
`Frame` 只在 `on_raw_frame` 里可见。

**设备端处理函数怎么应答**：

- 返回 `Reply::ok()`：库发成功应答，无数据；
- 返回 `Reply::data(&[..])`：库发成功应答并带上数据；
- 返回 `Reply::err(code)`：库发错误帧，错误码写进固定 2 字节 `user`，数据被忽略；
- 若 `data.len()` 放不进请求 `cmd_ctrl` 声明的长度域，库自动改发 `err::LENGTH`，不截断；
- 读命令（`rw=1`）回传字节数超过声明大小，库自动改发 `err::PARAM`。

`Reply: Default`（等价 `Reply::ok()`），也实现了 `From<&[u8]>`，所以闭包可以直接
`|_, _| (&[1, 2, 3][..]).into()`。

库对每条命中绑定、地址匹配的请求**都会回一帧**，没有"不应答"模式。

### 发送

```rust
pub fn send(&mut self, dst: u32, proto: u8, cmd: u8, user: u32,
            data: &[u8], len: u32) -> Result<()>;

pub fn request<F>(&mut self, dst: u32, proto: u8, cmd: u8, user: u32,
                  data: &[u8], len: u32, on_resp: F) -> Result<()>
where F: FnMut(u32, &[u8]) + 'a;
```

| 参数 | 说明 |
| --- | --- |
| `dst` | 目标地址；传 0 用 `cfg.dst` |
| `proto` | 组合 `PROTO_M_S` / `PROTO_CRC` / `PROTO_ECHO` / `PROTO_A1`/`A2`/`A4`；保留位必须为 0 |
| `cmd` | 命令格式：`err`/`rw`/`user`/`len` 宽度；`err` 位与保留位必须为 0 |
| `user` | 定宽短数据，必须放进 `cmd.user_size` |
| `data` | 数据域；写方向长度必须等于 `len`，读方向必须为空 |
| `len` | 长度字段的值：写方向 = `data.len()`；读方向 = 要读多少字节，`0` 只探活 |

- `send`：只发一帧，不建事务、不重传、不判超时。带 `PROTO_ECHO` 时库同样会分配一个
  回传值，只是没人替它配对——对端会原样回填。
- `request`：建事务，必须带 `PROTO_ECHO`，否则 `Err(Error::BadArg)`。回传值与事务槽
  都由库分配；事务表满返回 `Err(Error::NoSpace)`。
- 单地址总线（`addr_size != 0` 且 `m_s=0`）强制串行：只要有在途事务，
  新的发送返回 `Err(Error::Busy)`，避免多从机同时应答把字节流叠在一起。
- 双地址交换模式（`m_s=1`）允许并行登记多个事务。
- `m_s=1` 要求 `addr_size != 0` 且 `cfg.addr != 0`，否则 `Err(Error::BadArg)`。
- `addr_size=0` 的点对点直连不做串行限制，可以并行登记多个事务。
- **重传会按保存的参数重新编码**，Rust 版把 `data` 复制进事务（`Vec<u8>`），
  调用方不必保活，栈上临时缓冲可以直接传。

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

```rust
pub fn feed(&mut self, bytes: &[u8]) -> usize;  // 返回本次收齐的帧数（含救回的帧）
pub fn poll(&mut self, now_ms: u32);            // 建议 1 ms 一次
pub fn busy(&self) -> bool;
pub fn abort(&mut self);                        // 丢弃全部在途事务，不报错
pub fn stats(&self) -> Stats;
```

回传值不对外暴露，就拿不到"事务 id"，所以只有 `abort()` 全部取消。

`poll` 用单调递增毫秒计数，内部用 `wrapping_sub` 处理回绕。默认参数下 `t=0` 首发、
`t=10/20/30/40` 各重传一次、`t=50` 判超时并触发 `err::TIMEOUT` 绑定。

**只有"没拿到应答"和"拿到的应答是坏的"才重传**：

| 现象 | 处理 |
| --- | --- |
| 10 ms 窗口内没有任何字节 | 重传，次数 +1 |
| 应答 CRC / 结构校验失败 | 丢弃该帧，重传 |
| 应答中途断流（半帧） | 丢弃半帧，重传 |
| 收到 `err=1` 的错误帧 | **不重传**，直接走错误回调 |

5 次（50 ms）仍不成功按最后一次原因抛错：超时 → `err::TIMEOUT`，坏帧 → `err::FRAME`。
错误帧是从机的明确结论，重发同一请求只会得到同样结果，白耗一个窗口。

抗干扰行为：

- 长度域一解出来就和 `rx_buf.len()` 比对，装不下立刻判坏帧；读请求的长度是声明值，不参与这个比对。
- 坏帧先重同步（从帧头之后找下一个 `AF 55` 重放），救出夹在里面的真帧。
- 一次 `feed` 内最多上报一次 `err::FRAME`；`err::UNSUPPORTED` 同理。
- 回调（含 `write`）里重入 `feed` / `poll` 会被忽略，解析状态不被改写。
- 数据域里的 `AF 55` 只当数据；只有所在帧已判坏时才可能被当候选帧头重放。
- `poll` 丢弃断流超过 `frame_idle_ms` 的残帧，计入 `drop`。

```rust
let st = node.stats();
// st.frames 收齐的帧; st.bad 结构/CRC 错; st.drop 超长或半帧超时;
// st.resync 重同步次数; st.unsupported 命中被裁剪功能
```

### 帧长预判：`frame_len` / `frame_len_ex`

```rust
pub fn frame_len(bytes: &[u8]) -> Option<usize>                      // 按"请求"解释
pub fn frame_len_ex(bytes: &[u8], is_reply: bool) -> Option<usize>   // true 按"应答"解释
```

同名的关联函数 `Node::frame_len` / `Node::frame_len_ex` 也在，写起来跟其他实现对齐。

给定「已经收到了 `bytes` 这一段前缀」，返回整帧一共该有多少字节（含帧头与 CRC）。
信息不足、帧头不对、保留位非 0、命中被裁剪功能、`m_s=1` 但 `addr_size=0`，
都返回 `None`。

**读帧必须给方向**：`rw=1` 的长度字段在请求里是声明、在应答里是计数，
同一个 8 字节前缀，按请求算是 8 字节（止于长度字段），按应答算是 12 字节。

纯函数，不读也不改 `Node` 的解析状态，适合放在串口中断里判断"这帧收完了没有"：

```rust
let mut buf = [0u8; 256];
let mut len = 0usize;

fn on_rx_byte(b: u8, node: &mut Node<'_>) {
    buf[len] = b;
    len += 1;
    match frame_len(&buf[..len]) {
        Some(total) if total == len => {
            let _ = node.feed(&buf[..len]);
            len = 0;
        }
        _ if len == buf.len() => len = 0,   // 缓冲要溢出还没收全，丢弃重来
        _ => {}
    }
}
```

- 长度域收全后，即使数据还没到也能给出目标长度，可用来提前拒绝超长帧。
- **`None` 同时表示"还没收全"和"非法"**，不要拿它判断坏帧——坏帧由 `feed` 上报 `err::FRAME`。
- 不做 CRC 校验，也不判断是否发给本机。

```rust
assert_eq!(frame_len(b"\xAF\x55\x20\x14\x34\x12\x05\x04"), Some(12));          // 写帧
assert_eq!(frame_len(b"\xAF\x55\x20\x54\x34\x12\x05\x04"), Some(8));           // 读请求
assert_eq!(frame_len_ex(b"\xAF\x55\x20\x54\x34\x12\x05\x04", true), Some(12)); // 读应答
assert_eq!(frame_len(b"\xAF\x55\x80\x10"), None);                              // m_s=1 但无地址
```

---

## 地址模式与角色

| 场景 | `proto_ctrl.m_s` | `proto_ctrl.addr_size` | 本机 `cfg.addr` | 行为 |
| --- | --- | --- | --- | --- |
| 点对点直连 | 0 | 0 | 任意 | 不做地址过滤，帧内无地址 |
| 单地址总线（从机） | 0 | 1/2/4 | **必须非 0** | `dst != cfg.addr` 静默丢弃 |
| 双地址交换（从机） | 1 | 1/2/4 | **必须非 0** | 同样比较目标地址，防止误桥接 |
| 单地址总线（主机） | 0 | 1/2/4 | 可为 0 | 只按回传值认领应答，不比对地址 |

地址不匹配是"无响应"，不是错误：从机不应答、不回错误帧、不触发错误回调，
主机只能靠 10 ms 窗口重传、5 次（50 ms）用尽后报 `err::TIMEOUT`。

`cfg.addr = 0` 的节点收到带地址的帧会直接丢弃，所以从机要收地址命令，必须配自己的地址。

主机侧事务匹配发生在地址过滤之前——单地址总线模式下应答里的地址是从机自身地址，
不是主机地址，先按 `echo_value` 认领才不会丢应答。

---

## 错误帧

从机只在**整帧校验通过且目标地址匹配**之后才可能回错误帧；CRC / 结构错误只做本地统计与重同步，
不上线——多从机总线上，每台都回 `frame` 会同时驱动总线。

错误帧格式由协议固定：

| 字段 | 取值 |
| --- | --- |
| `proto_ctrl` | **逐位继承请求**（`m_s` / `crc` / `echo` / `addr_size` 都不动） |
| `cmd_ctrl` | `err=1`，`rw` 继承请求，`user_size=2`，`len_size=0` |
| 回传值 | 请求带 `echo` 时原样回填 |
| 地址 | 单地址模式填应答从机自身；双地址模式目标 = 请求源地址、源 = 应答方 |
| `user` | 2 字节错误码，小端 |
| 长度 / 数据 | 不存在 |

写请求 `AF 55 30 10 00 00 A5 00 05`（`cmd_ctrl=0x10` 未绑定）触发错误，从机地址 `A5 00`：

```
AF 55 30 A0 00 00 A5 00 01 00
       │  │  │     │     └ 错误码 0x0001 = UNKNOWN_CMD
       │  │  │     └ 地址回填从机自身
       │  │  └ 回传原样 0x0000
       │  └ cmd_ctrl=0xA0：err=1 + user 2B，len=0
       └ proto_ctrl=0x30：与请求逐位相同（echo + addr_size=2）
```

读请求 `cmd_ctrl=0x54` 出错时，错误帧 `cmd_ctrl=0xE0`——`rw=1` 被继承下来，
主机仍能按回传值认领，也能看出这是一条读命令的失败。

主机收到错误帧后按回传值结束事务，只触发错误回调，不进应答回调。

---

## 错误

### 本地错误集

```rust
pub enum Error { BadArg, NoSpace, Busy, NoWrite, Disabled }
```

实现了 `Display` 与 `std::error::Error`，可以直接 `?` 到 `Box<dyn Error>`。

| 错误 | 含义 |
| --- | --- |
| `BadArg` | 保留位非 0、`err` 位被置、`user`/`len` 放不进声明宽度、`request` 未开 echo、`m_s=1` 缺地址、读请求带数据、写方向 `len != data.len()` |
| `NoSpace` | `tx_buf` 放不下这一帧，或绑定表 / 事务表已满 |
| `Busy` | 单地址总线已有在途事务（必须串行） |
| `NoWrite` | `Node::new` 时没给 `write` |
| `Disabled` | 请求了被裁剪且无法降级的功能（典型：`feat-long` 关闭时用 4 字节长度字段） |

### 协议错误码

放在 `fccf::err` 命名空间里，作为处理函数返回值：

```rust
Reply::ok()                       // 0x00 成功
Reply::err(err::UNKNOWN_CMD)      // 0x01 未知命令（库自动使用）
Reply::err(err::PARAM)            // 0x02 参数非法（读应答超出声明大小也用它）
Reply::err(err::BUSY)             // 0x03 设备忙
// 主机本地：5 次重传无有效应答 -> err::TIMEOUT
// 应答放不进声明宽度 -> err::LENGTH（库自动使用）
```

完整列表（`FRAME`、`DISCARD`、`RANGE`、`UNSUPPORTED`、`STATE`、`STORAGE`、
`HARDWARE`、`RESOURCE`、`NOT_READY`、`UNSPEC`）见 [../README.md#错误码](../README.md#错误码)。

错误绑定的兜底码是 `err::ANY`（`0xFF`），不会出现在帧里。

---

## 常量

功能裁剪走 Cargo features：`feat-addr` / `feat-src` / `feat-echo` / `feat-crc16` /
`feat-crc32` / `feat-long`，`default` 全开。关闭后收到对应控制位上报
`err::UNSUPPORTED`（`0x12`），发送侧自动降级。完整语义见
[../README.md#功能裁剪](../README.md#功能裁剪)。

```bash
cargo build --no-default-features --features feat-crc16,feat-long
cargo test  --no-default-features --features feat-crc16,feat-long
```

| 常量 | 值 |
| --- | --- |
| `HEAD1` / `HEAD2` / `HEAD_BYTES` / `CTRL_BYTES` | `0xAF` / `0x55` / `2` / `2` |
| `PROTO_M_S` / `PROTO_CRC` / `PROTO_ECHO` | `0x80` / `0x40` / `0x20` |
| `PROTO_ADDR_POS` / `PROTO_ADDR_MASK` | `3` / `0x18` |
| `PROTO_A1` / `PROTO_A2` / `PROTO_A4` | `0x08` / `0x10` / `0x18` |
| `CMD_ERR` / `CMD_RW` / `CMD_KEY_MASK` | `0x80` / `0x40` / `0x7F` |
| `CMD_USER_POS` / `CMD_LEN_POS` | `4` / `2` |
| `TIMEOUT_MS` / `RETRY_BUDGET_MS` / `TRIES_MAX` / `DEDUP_MS` | `10` / `50` / `5` / `60` |
| `FRAME_IDLE_MS` / `RESYNC_TRIES` | `100` / `4` |
| `RX_MIN` / `TX_MIN` | `4` / `6` |
| `ADDR_MAX` / `ADDR_RESERVED` | `0xFFFFFFFE` / `0xFFFFFFFF` |
| `BIND_SLOTS` / `REQ_SLOTS` / `ERR_SLOTS` | `12` / `8` / `6` |
| `err::ANY` | `0xFF` |

---

## 测试

```bash
cargo test
cargo test --no-default-features --lib
cargo clippy --all-targets
cargo fmt --check
```

| 命令 | 结果 |
| --- | --- |
| `cargo test`（默认全开） | **30/30 通过** |
| `cargo test --no-default-features --lib` | 3/3 通过（其余用例被 feature 门禁过滤） |
| `--features feat-echo` 单开 / `feat-echo,feat-crc16` 等组合 | 20/20、30/30 通过 |
| `cargo clippy --all-targets` / `cargo fmt --check` | 零警告 / 无差异 |

30 条用例覆盖：

- 编解码与 CRC 标准向量；写方向 `len != data.len`、读请求带数据被拒；
- 回传值从 0 自增、不回传的帧不消耗序号、`0xFFFE → 0xFFFF → 0x0000` 回绕；
- 绑定键 `cmd_ctrl & CMD_KEY_MASK`、任意 `user` 值同命中、读/写是两条命令；
- 成功应答沿用请求 `cmd_ctrl` 与 `user`、宽度放不下回 `LENGTH`；
- 读模式：请求止于长度字段、应答带回数据、超出声明回 `PARAM`、无长度字段探活、
  无长度字段不残留上一帧的声明值；
- `role` 决定读帧方向（主机按应答解析、从机按请求解析）；
- 主机 request 的成功与错误分流、回传值配对、10 ms 重传、abort、5 次后抛 `TIMEOUT`；
- 从机地址过滤、`addr=0` 丢弃带地址帧、双地址请求与应答、带地址错误帧；
- 请求去重直接回放缓存应答，不重复进业务回调；
- `raw` 钩子看得到地址与回传值，而业务回调只拿到 `user` 与数据；
- `frame_len` / `frame_len_ex` 的方向差异、严格模式、坏帧重同步。

用例清单见 [../docs/TESTING.md](../docs/TESTING.md)。

---

## 集成时注意

1. **闭包拿不到 `&mut Node`**：回调在 `Node` 内部执行，此时 `Node` 已被可变借用。
   需要在回调里触发发送时，把待发指令写进捕获的 `Rc<RefCell<Option<..>>>`，在主循环里取出再 `send`。
2. **`Reply::data` 会复制**：回传大块数据时注意一次 `to_vec()` 的开销；
   数据放在闭包捕获的缓冲里也一样要复制——这是借用检查器换来的省心。
3. **`write` 是 `FnMut` 闭包**：捕获串口句柄时注意所有权，`Box::new(move |b| ...)` 常见。
   闭包内部不要阻塞太久，也不要再借用 `Node`。
4. **`tx_buf` 会被复用**：重发与下一次编码都会覆盖，DMA 发送需等完成再返回。
5. **`poll` 必须周期性调用**，周期建议 ≤ `timeout_ms / 2`。
6. **`role` 要按实际角色配**：主机配 `Role::Master`，否则读应答会被当成 8 字节的请求丢掉。
7. **单地址总线是串行事务**：有在途请求时再次发送返回 `Err(Error::Busy)`。
   点对点直连（`addr_size=0`）和双地址交换模式允许并行登记。
8. **事务表上限 `REQ_SLOTS = 8`**：已结束/超时的槽位会在下一次 `request` 时回收。
9. **缓冲生命周期**：`Config` 借用 `tx_buf` / `rx_buf`，`Node<'a>` 不能比它们活得更久。
   `static mut` 只是示例，工程里建议把缓冲放进自己管理的 `struct`，或用 `RefCell` 持有。
10. 串口波特率建议 ≥ 115200；9600 下单帧传输时间已超过 10 ms 单次窗口，
    5 次重传也会超出 50 ms 预算。
11. 总线上有别的数据时打开 `require_crc`，并确认 `frame_idle_ms` 大于最长帧的传输时间。
    `resync_tries = 0` 可关掉救帧，坏帧只报一次 `err::FRAME` 就丢弃。
12. **要做桥接 / 抓包**时挂 `on_raw_frame`：地址、回传值、控制字节都在那里，
    业务回调保持干净。
