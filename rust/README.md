# Rust 实现（v0.9）

FCCF v0.9 的 Rust 实现，单文件 crate、无外部依赖，需要 `std`
（内部用 `Box` 存闭包、`Vec` 存绑定表与事务表）。
帧头 `AF 55`、双控制字节、单/双地址模式，与 C / Zig 版本逐字节兼容。

| 文件 | 作用 |
| --- | --- |
| `src/lib.rs` | 协议常量、`Config`、`Node`、`crc16` / `crc32`、`frame_len`，以及 19 条单元测试 |
| `Cargo.toml` | crate 定义（`name = "fccf"`, `version = "0.9.0"`, `edition = "2021"`） |

作为依赖引入：

```toml
[dependencies]
fccf = { path = "../fccf/rust" }
```

```rust
use fccf::{err, Config, Error, Frame, Node, Response};
```

---

## 快速开始

```rust
use fccf::{err, Config, Error, Node};

fn main() -> Result<(), Error> {
    let mut tx = [0u8; 192];
    let mut rx = [0u8; 192];
    let mut dup = [0u8; 64];

    let mut cfg = Config::new(&mut tx, &mut rx);
    cfg.addr = 0x00A5;                                  // 从机地址；纯主机可保持 0
    cfg.dst = 0x00A5;                                   // 默认目标
    cfg.dup_buf = Some(&mut dup);                       // 可选：从机去重
    cfg.write = Some(Box::new(|bytes: &[u8]| uart_send(bytes)));

    let mut node = Node::new(cfg)?;

    // 从机处理函数：键 = cmd_ctrl 整字节；req.user 是可变的定宽数据
    // 返回 0 成功，非 0 由库自动组错误帧
    node.bind(0x10, |_req, resp| {
        *resp = Response::default();
        err::NONE
    })?;
    node.bind(0x14, |req, resp| {
        if req.data.len() != 4 {
            return err::LENGTH;
        }
        resp.cmd_ctrl = 0x14;                           // 0 = 沿用请求
        resp.user = req.user;
        resp.data = &[1, 2, 3, 4];
        err::NONE
    })?;

    // 错误：坏帧 / 超时 / 收到的错误帧 / 裁剪不支持
    node.bind_error(err::ANY, |_code| {})?;

    // 主机：向总线上的 A5 发请求，事务键 0x1234
    node.request(
        0x00A5,
        fccf::PROTO_ECHO,                               // 必须打开回传位
        0x90,                                           // 单地址总线：addr 2B + user 1B
        5,                                              // user
        0x1234,                                         // 回传值，事务唯一键
        &[],
        |f| {
            let _ = (f.echo_value, f.user, f.data);
        },
    )?;

    loop {
        node.poll(now_ms());

        let mut buf = [0u8; 32];
        let n = uart_read(&mut buf);
        if n > 0 {
            node.feed(&buf[..n]);
        }
    }
}
```

> `loop` 只是示意，实际请放进独立任务/线程；`main` 返回前不要进入死循环。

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

## 配置：`Config<'a>`

`Config::new(tx_buf, rx_buf)` 给出默认值（10 ms / 50 ms / 100 ms、`require_crc = false`、
`resync_tries = 4`），之后按需改字段：

| 字段 | 类型 | 默认 | 说明 |
| --- | --- | --- | --- |
| `addr` | `u32` | `0` | 本机地址 `1..=0xFFFFFFFE`；`0` = 不启用。从机收带地址帧时必须非 0 |
| `dst` | `u32` | `0` | 默认目标；`send` / `request` 传 0 时用它 |
| `require_crc` | `bool` | `false` | 只接受带 CRC 的帧；CRC 全被裁剪时自动关闭 |
| `timeout_ms` | `u32` | `10` | 单轮超时；0 取默认 |
| `retry_budget_ms` | `u32` | `50` | 事务预算；0 取默认，小于 `timeout_ms` 会被抬高 |
| `frame_idle_ms` | `u32` | `100` | 半帧静默超时；0 = 关闭 |
| `resync_tries` | `u32` | `4` | 坏帧内最多重同步几次；0 = 关闭救帧 |
| `tx_buf` | `&'a mut [u8]` | — | 必填；≥ 最长帧且 ≥ `TX_MIN`(6)，同时用作重发副本 |
| `rx_buf` | `&'a mut [u8]` | — | 必填；≥ 最长帧且 ≥ `RX_MIN`(4) |
| `dup_buf` | `Option<&'a mut [u8]>` | `None` | 给了才启用从机去重 |
| `write` | `Option<Box<dyn FnMut(&[u8]) + 'a>>` | `None` | `Node::new` 时必填，否则 `Err(NoWrite)` |

最长帧 = `2(帧头) + 2(控制) + 2(回传) + 8(双地址) + 4(user) + 4(长度) + 数据 + 4(CRC32)`，
即数据长度 + 26。

CRC 与回传不属于配置——它们由每次发送的 `proto` 参数决定。
缓冲以**可变借用**传入，`Node<'a>` 不能比它们活得更久。

---

## `Node<'a>`

### 初始化

```rust
pub fn new(cfg: Config<'a>) -> Result<Self>
```

校验：`tx_buf.len() < TX_MIN` 或 `rx_buf.len() < RX_MIN` → `BadArg`；
`addr` / `dst > ADDR_MAX` → `BadArg`；`write` 为 `None` → `NoWrite`。

### 从机绑定

```rust
pub fn bind<F>(&mut self, cmd: u8, f: F) -> Result<()>
where F: FnMut(&Frame<'_>, &mut Response<'_>) -> u8 + 'a;

pub fn bind_error<F>(&mut self, code: u8, f: F) -> Result<()>
where F: FnMut(u8) + 'a;
```

**绑定键只有 `cmd_ctrl` 整字节，精确匹配，没有退路。**
`proto_ctrl`、地址、回传、`user` 都不参与匹配：

- `cmd_ctrl=0x10` 与 `cmd_ctrl=0x20` 是两个不同命令；
- 同一个 `cmd_ctrl` 下，带 CRC / 不带 CRC、带回传 / 不带回传、不同地址、**任意 `user` 值**的帧
  都进同一个闭包；
- `user` 是由 `cmd_ctrl.user_size` 声明宽度的定宽短数据，逐帧可变（序号、子类型、寄存器偏移等），
  闭包从 `req.user` 取值自行解释。

绑定前只检查 `cmd_ctrl` 保留位；同一个 `cmd_ctrl` 重复绑定是覆盖（`user` 不能用来区分命令，
想区分就换 `cmd_ctrl`）。绑定表是 `Vec`，上限 `BIND_SLOTS = 12`，满返回 `NoSpace`；
错误表上限 `ERR_SLOTS = 6`。

**上下文就是闭包捕获**：用 `move` 捕获 `Rc<RefCell<_>>`、句柄或计数器即可，
每条绑定各持一份。需要共享时把 `Rc` clone 进多个闭包。

**帧与应答结构**：

```rust
pub struct Frame<'a> {
    pub proto_ctrl: u8,
    pub cmd_ctrl: u8,
    pub src: u32,          // 双地址模式的源地址，否则 0
    pub dst: u32,          // 单地址模式为从机地址；双地址模式为目标地址
    pub user: u32,         // 定宽短数据；错误帧里是 2 字节错误码
    pub echo_value: u16,   // 回传值，事务键
    pub echo: bool,
    pub is_error: bool,
    pub data: &'a [u8],    // 指向 rx_buf，仅在闭包调用期间有效
}

pub struct Response<'a> {
    pub cmd_ctrl: u8,      // 0 = 沿用请求的 cmd_ctrl
    pub user: u32,
    pub data: &'a [u8],
}
```

`Response` 实现了 `Default`（`cmd_ctrl=0`、`user=0`、空数据）。

**从机处理闭包怎么应答**：

- 返回 `err::NONE`（0）：库发成功应答（`type=0`），使用 `resp` 的内容；
- 返回非 0：库发错误帧（`type=1`），错误码写进固定 2 字节 `user`，`resp` 内容被忽略；
- `resp.cmd_ctrl = 0` 表示沿用请求的 `cmd_ctrl`；非 0 则按新格式决定应答字段宽度；
- 若 `resp.data.len()` 或 `resp.user` 放不进应答 `cmd_ctrl` 声明的宽度，
  库自动改发 `err::LENGTH` 错误帧，不会截断。

库对每条命中绑定、地址匹配的请求**都会回一帧**，没有“不应答”模式。

### 发送

```rust
pub fn send(
    &mut self, dst: u32,
    proto: u8, cmd: u8, user: u32, echo_value: u16,
    data: &[u8],
) -> Result<()>;

pub fn request<F>(
    &mut self, dst: u32,
    proto: u8, cmd: u8, user: u32, echo_value: u16,
    data: &[u8],
    on_resp: F,
) -> Result<()>
where F: FnMut(&Frame<'_>) + 'a;
```

| 参数 | 说明 |
| --- | --- |
| `dst` | 目标地址；传 0 用 `cfg.dst` |
| `proto` | 组合 `PROTO_M_S` / `PROTO_CRC` / `PROTO_ECHO`；`type` 与保留位必须为 0 |
| `cmd` | 完整命令格式：地址 / user / 长度字段宽度，它本身就是绑定键 |
| `user` | 定宽短数据，必须放进 `cmd.user_size` |
| `echo_value` | 2 字节回传值；仅 `proto` 带 `PROTO_ECHO` 时上线 |
| `data` | 数据域；长度必须放进 `cmd.len_size`，`len_size=0` 时只能为空 |

- `send`：只发一帧，不建事务、不重发、不判超时。
- `request`：建事务，必须带 `PROTO_ECHO`，否则 `BadArg`。
  事务键是 16 位 `echo_value`，**同一实例内重复的回传值返回 `Busy`**。
- 单地址总线（`addr_size != 0` 且 `m_s=0`）强制串行：只要有在途事务，
  新的发送返回 `Busy`，避免多从机同时应答把字节流叠在一起。
- 双地址交换模式（`m_s=1`）允许并行登记多个事务。
- `m_s=1` 要求 `addr_size != 0` 且 `cfg.addr != 0`，否则 `BadArg`。
- `addr_size=0` 的点对点直连不做串行限制，可以并行登记多个事务。
- Rust 版在 `request` 时**复制**请求数据进事务表，`data` 传临时切片也安全；
  C / Zig 版不复制，需要调用方保持数据有效。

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

```rust
pub fn feed_byte(&mut self, b: u8) -> bool;   // 收齐一帧返回 true
pub fn feed(&mut self, bytes: &[u8]) -> u32;  // 返回完成的帧数
pub fn poll(&mut self, now_ms: u32);          // 建议 1 ms 一次
pub fn busy(&self) -> bool;
pub fn abort(&mut self);                      // 放弃全部在途事务
pub fn abort_req(&mut self, echo_value: u16); // 放弃指定回传值的事务
pub fn stats(&self) -> Stats;
```

`poll` 用单调递增的毫秒计数。默认参数下 `t=0` 首发、`t=10/20/30/40` 各重发一次、
`t=50` 判超时并触发 `bind_error(err::TIMEOUT, …)` 的闭包。

抗干扰行为：

- 长度域一解出来就和 `rx_buf.len()` 比对，装不下立刻判坏帧。
- 坏帧先重同步（从帧头之后找下一个 `AF 55` 重放），救出夹在里面的真帧。
- 一次 `feed` 内最多上报一次 `err::FRAME`；`err::UNSUPPORTED` 同理。
- 闭包拿不到 `&mut Node`，天然不会重入 `feed` / `poll`。
- 数据域里的 `AF 55` 只当数据；只有所在帧已判坏时才可能被当候选帧头重放。
- `poll` 丢弃断流超过 `frame_idle_ms` 的残帧，计入 `drop`。

```rust
let st = node.stats();
// st.frames 收齐的帧; st.bad 结构/CRC 错; st.drop 超长或半帧超时;
// st.resync 重同步次数; st.unsupported 命中被裁剪功能
```

### 帧长预判：`fccf::frame_len`

```rust
pub fn frame_len(bytes: &[u8]) -> Option<usize>
```

按「已经收到了 `bytes` 这一段前缀」推算整帧一共该有多少字节（含帧头与 CRC）。
信息不足、帧头不对、保留位非 0、命中被裁剪功能、`m_s=1` 但 `addr_size=0`，都返回 `None`。

纯函数，不读也不改 `Node` 的解析状态，可用于串口中断 / DMA 回调判断“这帧收完没有”：

```rust
fn push_byte(buf: &mut [u8], len: &mut usize, b: u8) -> Option<usize> {
    if *len >= buf.len() {
        *len = 0;                       // 缓冲满仍无完整帧：丢弃重来
    }
    buf[*len] = b;
    *len += 1;

    let total = fccf::frame_len(&buf[..*len])?; // None: 还没收全（或头部非法）
    if *len == total {
        *len = 0;
        return Some(total);
    }
    None
}
```

- 长度域收全后，即使数据还没到也能给出目标长度，可提前拒绝超长帧。
- **`None` 同时表示“还没收全”和“非法”**，别拿它判断坏帧——坏帧由 `feed` 上报 `err::FRAME`。
- 不做 CRC 校验，也不判断是否发给本机。

```rust
assert_eq!(frame_len(&[0xAF, 0x55, 0x20, 0x14, 0x34, 0x12, 0x05, 0x04]), Some(12));
assert_eq!(frame_len(&[0xAF, 0x55, 0x80, 0x10]), None); // m_s=1 但 addr_size=0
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
主机只能靠 10 ms 超时重发、50 ms 预算用尽后报 `err::TIMEOUT`。

`cfg.addr = 0` 的节点收到带地址的帧会直接丢弃，所以从机要收地址命令，必须配自己的地址。

主机侧事务匹配发生在地址过滤之前——单地址总线模式下应答里的地址是从机自身地址，
不是主机地址，先按 `echo_value` 认领才不会丢应答。

---

## 错误帧

从机只在**整帧校验通过且目标地址匹配**之后才可能回错误帧；CRC / 结构错误只做本地统计与重同步，
不上线——多从机总线上，每台都回 `FRAME` 会同时驱动总线。

错误帧格式是协议固定的，不沿用请求的 `cmd_ctrl`：

| 字段 | 取值 |
| --- | --- |
| `proto_ctrl` | 继承请求的 `m_s` / `crc` / `echo`，`type` 置 1 |
| `cmd_ctrl` | 保留请求的 `addr_size`，`user_size=2`，`len_size=0` |
| 回传值 | 请求带 `echo` 时原样回填 |
| 地址 | 单地址模式填应答从机自身；双地址模式目标 = 请求源地址、源 = 应答方 |
| `user` | 2 字节错误码，小端 |
| 长度 / 数据 | 不存在 |

请求 `AF 55 20 90 34 12 A5 00 05`（未绑定）触发错误，从机地址 `A5 00`：

```
AF 55 30 A0 34 12 A5 00 01 00
       │  │  │     │     └ 错误码 0x0001 = UNKNOWN_CMD
       │  │  │     └ 地址回填从机自身
       │  │  └ 回传原样 0x1234
       │  └ cmd_ctrl=0xA0：addr 2B + user 2B，len=0
       └ proto_ctrl=0x30：type=1 + echo=1
```

主机收到错误帧后按回传值结束事务，只触发错误闭包，不进 `request` 的响应闭包。

---

## 错误

### 本地错误

```rust
pub enum Error { BadArg, NoSpace, Busy, NoWrite, Disabled }
pub type Result<T> = core::result::Result<T, Error>;
```

| 错误 | 含义 |
| --- | --- |
| `BadArg` | 保留位非 0、`user`/`len` 放不进声明宽度、`request` 未开 echo、`m_s=1` 缺地址 |
| `NoSpace` | `tx_buf` 放不下这一帧，或绑定表 / 事务表已满 |
| `Busy` | 同回传值已有在途事务，或单地址总线已有在途事务 |
| `NoWrite` | 没配 `write` 闭包 |
| `Disabled` | 请求了被裁剪且无法降级的功能（典型：`feat-long` 关闭时用 4 字节长度字段） |

### 协议错误码

`fccf::err` 模块里的常量，作为处理闭包返回值：

| 常量 | 值 | 常量 | 值 |
| --- | --- | --- | --- |
| `err::NONE` | `0x00` | `err::RANGE` | `0x10` |
| `err::UNKNOWN_CMD` | `0x01` | `err::LENGTH` | `0x11` |
| `err::PARAM` | `0x02` | `err::UNSUPPORTED` | `0x12` |
| `err::BUSY` | `0x03` | `err::STATE` | `0x13` |
| `err::FRAME` | `0x04` | `err::STORAGE` | `0x20` |
| `err::TIMEOUT` | `0x05` | `err::HARDWARE` | `0x21` |
| `err::DISCARD` | `0x06` | `err::RESOURCE` | `0x22` |
| | | `err::NOT_READY` | `0x23` |
| | | `err::UNSPEC` | `0x7F` |

错误绑定的兜底码是 `err::ANY`（`0xFF`），不会出现在帧里。

---

## 功能裁剪（Rust）

6 个 Cargo features：`feat-addr` / `feat-src` / `feat-echo` / `feat-crc16` / `feat-crc32` / `feat-long`，
`default` 全开。关闭后收到对应控制位上报 `err::UNSUPPORTED`（`0x12`），发送侧自动降级。
完整语义见 [../README.md#功能裁剪](../README.md#功能裁剪)。

```bash
cargo build --no-default-features --features feat-crc16,feat-long
cargo test  --no-default-features --features feat-crc16,feat-long
```

---

## 测试

```bash
cd rust
cargo test
```

| 命令 | 结果 |
| --- | --- |
| `cargo test` | 19/19 通过 |
| `cargo test --no-default-features --lib` | 3/3 通过 |
| 逐项关闭单个 feature | 全部编译通过、相关用例通过 |

覆盖编解码与 CRC 向量、`cmd_ctrl` 单键绑定（任意 `user` 同命中）、错误帧固定 2 字节 user、
应答 `cmd_ctrl` 可与请求不同、主机按回传值配对、从机地址过滤、`addr=0` 丢弃带地址帧、
双地址请求/应答、`m_s=1` 缺地址判非法、单地址总线串行、重发与 abort、`frame_len` 预判、
严格模式与坏帧重同步。

用例清单见 [../docs/TESTING.md](../docs/TESTING.md)。

---

## 集成时注意

1. **闭包拿不到 `&mut Node`**：回调在 `Node` 内部执行，此时 `Node` 已被可变借用。
   需要在回调里触发发送时，把待发指令写进捕获的 `Rc<RefCell<Option<..>>>`，在主循环里取出再 `send`。
2. **`resp.data` 不能借用 `req`**：`Response` 与 `Frame` 的生命周期独立，直接写
   `resp.data = req.data` 编不过。用 `&'static` 常量或闭包捕获的缓冲。
3. **`write` 是 `FnMut` 闭包**：捕获串口句柄时注意所有权，`Box::new(move |b| ...)` 常见。
   闭包内部不要阻塞太久，也不要再借用 `Node`。
4. **`tx_buf` 会被复用**：重发与下一次编码都会覆盖，DMA 发送需等完成再返回。
5. **`poll` 必须周期性调用**，周期建议 ≤ `timeout_ms / 2`。
6. **单地址总线是串行事务**：有在途请求时再次发送返回 `Err(Busy)`。
   点对点直连（`addr_size=0`）和双地址交换模式允许并行登记。
7. **事务表上限 `REQ_SLOTS = 8`**：已结束/超时的槽位会在下一次 `request` 时回收。
8. **缓冲生命周期**：`Config` 借用 `tx_buf` / `rx_buf`，`Node<'a>` 不能比它们活得更久。
9. 串口波特率建议 ≥ 115200；9600 下单帧传输时间已超过 10 ms 单轮超时。
10. 总线上有别的数据时打开 `require_crc`，并确认 `frame_idle_ms` 大于最长帧的传输时间。
    `resync_tries = 0` 可关掉救帧，坏帧只报一次 `err::FRAME` 就丢弃。
