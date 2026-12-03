# Rust 实现

FCCF v0.4 的 Rust 实现，单文件 crate、无外部依赖，需要 `std`（内部用 `Box` 存闭包、`Vec` 存绑定表）。

| 文件 | 作用 |
| --- | --- |
| `src/lib.rs` | 协议常量、`Config`、`Node`、`crc16`，以及 18 条测试 + doctest |
| `Cargo.toml` | crate 定义（`name = "fccf"`, `edition = "2021"`） |

作为依赖引入：

```toml
[dependencies]
fccf = { path = "../fccf/rust" }
```

```rust
use fccf::{err, Config, Error, Frame, Node, Response, ERR_ANY};
```

---

## 快速开始

```rust
use fccf::{err, Config, Error, Node};
use core::cell::Cell;
use std::rc::Rc;

fn main() -> Result<(), Error> {
    let mut tx = [0u8; 64];
    let mut rx = [0u8; 64];
    let mut dup = [0u8; 64];

    let mut cfg = Config::new(&mut tx, &mut rx);
    cfg.addr = 0x0000A5;
    cfg.dup_buf = Some(&mut dup);                       // 可选: 重发去重
    cfg.write = Some(Box::new(|bytes: &[u8]| uart_send(bytes)));

    let mut node = Node::new(cfg)?;

    // 指令 5: 不带数据。闭包捕获的数据就是这条指令的上下文。
    let hits5 = Rc::new(Cell::new(0u32));
    let h5 = hits5.clone();
    node.bind_cmd(5, move |_req, resp| {
        h5.set(h5.get() + 1);
        resp.code = err::NONE;
    })?;

    // 指令 6: 带数据
    node.bind_cmd_data(6, |req, resp| {
        if req.data.len() != 4 {
            resp.code = err::LENGTH;
            return;
        }
        resp.code = err::NONE;
        resp.data = &[1, 2, 3, 4];                      // 错误码之后的附加数据
    })?;

    // 裸数据帧: 不需要指令号
    node.bind_data(|_f| { /* 记录 / 转存, 应答固定 "OK" */ });

    // 应答 / 错误按需绑定
    node.bind_reply(|_f| {});
    node.bind_error(err::TIMEOUT, |code| {
        debug_assert_eq!(code, err::TIMEOUT);
    });

    loop {
        node.poll(now_ms());

        let mut buf = [0u8; 32];
        let n = uart_read(&mut buf);
        if n > 0 {
            node.feed(&buf[..n]);
        }

        if !node.busy() {
            node.send_cmd(0x000001, 5)?;                // 只发指令
            // node.send_cmd_data(0x000001, 6, &[1, 2, 3, 4])?;
            // node.send_data(0x000001, payload)?;
        }
    }
}
```

> 上面的 `loop` 永远不会退出，实际使用请放在独立任务/线程里，`main` 返回 `Ok(())` 之前不要进入死循环。

---

## 配置：`Config<'a>`

`Config::new(tx_buf, rx_buf)` 给出默认值（`crc = true`、`echo = true`、10 ms / 50 ms），
之后按需改字段：

| 字段 | 类型 | 默认 | 说明 |
| --- | --- | --- | --- |
| `addr` | `u32` | `0` | 本机地址 `1..=0xFFFFFE`；`0` = 不启用 |
| `dst` | `u32` | `0` | 默认对端；`send_*` 传 0 则用它 |
| `crc` | `bool` | `true` | 帧尾是否带 CRC16 |
| `echo` | `bool` | `true` | 请求是否要求指令回显 |
| `timeout_ms` | `u32` | `10` | 单轮超时；0 取默认 |
| `retry_budget_ms` | `u32` | `50` | 事务预算；0 取默认，小于 `timeout_ms` 会被抬高 |
| `tx_buf` | `&'a mut [u8]` | — | 必填；≥ 最长帧，同时用作重发副本 |
| `rx_buf` | `&'a mut [u8]` | — | 必填；≥ 最长帧且至少 2 字节 |
| `dup_buf` | `Option<&'a mut [u8]>` | `None` | 给了才启用重发去重 |
| `write` | `Option<Box<dyn FnMut(&[u8]) + 'a>>` | `None` | 必填；写物理层 |

帧最长 = `2 + 3(目标) + 3(源) + 4(指令) + 4(长度) + 数据 + 2(CRC)`。

缓冲以**可变借用**传入，`Node<'a>` 的生命周期不会超过它们——把缓冲放在 `main` 的栈上或用 `Box::leak` 都可以，
但不要声明成比 `Node` 先销毁的临时变量。

---

## `Node<'a>`

### 初始化

```rust
pub fn new(cfg: Config<'a>) -> Result<Self>
```

校验：`tx_buf` 为空或 `rx_buf.len() < 2` → `Err(BadArg)`；`addr > ADDR_MAX` → `Err(BadArg)`；
`write` 为 `None` → `Err(NoWrite)`。

### 接收处理绑定

```rust
pub fn bind_cmd<F>(&mut self, cmd: u32, f: F) -> Result<()>
where F: FnMut(&Frame<'_>, &mut Response<'_>) + 'a;

pub fn bind_cmd_data<F>(&mut self, cmd: u32, f: F) -> Result<()>
where F: FnMut(&Frame<'_>, &mut Response<'_>) + 'a;

pub fn bind_data<F>(&mut self, f: F)  where F: FnMut(&Frame<'_>) + 'a;
pub fn bind_reply<F>(&mut self, f: F) where F: FnMut(&Frame<'_>) + 'a;
pub fn bind_error<F>(&mut self, code: u8, f: F) where F: FnMut(u8) + 'a;
```

| 绑定 | 触发条件 |
| --- | --- |
| `bind_cmd(cmd, …)` | 该指令号，帧内**没有**数据域 |
| `bind_cmd_data(cmd, …)` | 该指令号，帧内**有**数据域 |
| `bind_data(…)` | 无指令字段的数据帧 |
| `bind_reply(…)` | 本机事务收到匹配应答 |
| `bind_error(code, …)` | 指定错误码；`ERR_ANY` 兜底 |

**上下文就是闭包捕获**：Rust 没有 `void *user`，用 `move` 捕获 `Rc<RefCell<_>>`、句柄或计数器即可，
每条绑定各持有自己的一份，互不干扰。需要共享时把 `Rc` clone 进多个闭包。

**查找规则**：有数据先查「指令+数据」表，无数据先查「指令」表，未命中再退回另一张表；
两张都没有 → 自动回 `err::UNKNOWN_CMD`（`0x01`）。

Rust 的绑定表是 `Vec`，没有条数上限；同号重复绑定为覆盖。

### 发送

```rust
pub fn send_cmd(&mut self, dst: u32, cmd: u32) -> Result<()>;
pub fn send_cmd_data(&mut self, dst: u32, cmd: u32, data: &[u8]) -> Result<()>;
pub fn send_data(&mut self, dst: u32, data: &[u8]) -> Result<()>;
```

| 接口 | 帧内容 | 编码示例 |
| --- | --- | --- |
| `send_cmd(0, 5)` | 只有指令，不含长度字段 | `AF 24 05` |
| `send_cmd_data(0, 5, &[1,2,3,4])` | 指令 + 数据 | `AF 25 05 04 01 02 03 04` |
| `send_data(0, &[1,2,3,4])` | 裸数据，无指令字段 | `AF 01 04 01 02 03 04` |

- `send_cmd` / `send_cmd_data` 的 `cmd` 必须非 0，否则 `Err(BadArg)`。
- 已有在途事务 → `Err(Busy)`；缓冲不够 → `Err(NoSpace)`。
- 成功时立即调用一次 `write` 发出首帧，之后靠 `poll` 重发。

### 接收与驱动

```rust
pub fn feed_byte(&mut self, b: u8) -> bool;   // 收齐一帧返回 true
pub fn feed(&mut self, bytes: &[u8]) -> u32;  // 返回完成的帧数
pub fn poll(&mut self, now_ms: u32);          // 建议 1 ms 一次
pub fn busy(&self) -> bool;
pub fn abort(&mut self);
```

`poll` 用单调递增的毫秒计数。默认参数下 `t=0` 首发、`t=10/20/30/40` 各重发一次、
`t=50` 判超时并触发 `bind_error(err::TIMEOUT, …)` 的闭包。

---

## 错误

### 本地错误

```rust
pub enum Error { BadArg, NoSpace, Busy, NoWrite }
pub type Result<T> = core::result::Result<T, Error>;
```

### 协议错误码

`fccf::err` 模块里的常量，用作 `Response::code`：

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

错误绑定的兜底码是 `fccf::ERR_ANY`（`0xFF`）。

---

## 数据结构

```rust
pub struct Frame<'a> {
    pub src: u32,       // 源地址, 无地址段时为 0
    pub dst: u32,       // 目标地址
    pub cmd: u32,       // 指令号, 0 表示数据帧
    pub echo: bool,     // 是否回显
    pub data: &'a [u8], // 数据域
}

pub struct Response<'a> {
    pub code: u8,       // 协议错误码, 库写到数据域首字节
    pub data: &'a [u8], // 错误码之后的附加数据
}
```

`Response` 实现了 `Default`（`code = err::NONE`、空数据），需要时可直接 `Response::default()`。

---

## 测试

```bash
cd rust
cargo test
```

18 个单元测试 + 1 个 doctest，覆盖编解码、按指令绑定、闭包上下文、错误按码绑定、
地址过滤、应答配对、超时重发、去重窗口。用例清单见 [../docs/TESTING.md](../docs/TESTING.md)。

---

## 集成时注意

1. **闭包拿不到 `&mut Node`**：回调在 `Node` 内部执行，此时 `Node` 已被可变借用。
   需要在回调里触发发送时，把待发指令写进捕获的 `Rc<RefCell<Option<..>>>`，在主循环里取出再 `send_*`。
2. **`bind_cmd` / `bind_cmd_data` 的两个闭包签名相同**但分表存放：一条指令想同时处理"带数据"和"不带数据"，
   要么两个都绑，要么只绑一张（另一张会兜底查到它）。
3. **`resp.data` 不能借用 `req`**：`Response` 的生命周期与 `Frame` 相互独立，直接写 `resp.data = req.data`
   编不过。用 `&'static` 常量、或闭包捕获的缓冲。
4. **`write` 是 `FnMut` 闭包**：捕获串口句柄时注意所有权，`Box::new(move |b| ...)` 常见。
   闭包内部不要阻塞太久，也不要再借用 `Node`。
5. **`tx_buf` 会被复用**：重发与下一次编码都会覆盖，DMA 发送需等完成再返回。
6. **`poll` 必须周期性调用**，周期建议 ≤ `timeout_ms / 2`，否则不会重发也不会报超时。
7. **单工事务**：同一时刻只允许一个在途请求，第二次发送返回 `Err(Busy)`。
8. **缓冲生命周期**：`Config` 借用 `tx_buf` / `rx_buf`，`Node<'a>` 不能比它们活得更久。
9. 串口波特率建议 ≥ 115200；9600 下单帧传输时间已超过 10 ms 单轮超时。
