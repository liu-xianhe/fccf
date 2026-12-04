# FCCF API 参考

> **版本状态**：**C / Zig / Rust 三套实现已迁移到 v0.11**
> （`cmd_ctrl` 携带 `err` / `rw`、`proto_ctrl` 携带 `addr_size` 且全程不变、读模式长度字段声明读取大小、
> `role` 决定读帧方向、重传 10 ms × 5 = 50 ms），接口分别以
> [../c/README.md](../c/README.md)、[../zig/README.md](../zig/README.md)、[../rust/README.md](../rust/README.md) 为准；
> **Python / Verilog 仍为 v0.5**。
>
> 本文第 5 / 6 节（Zig / Rust）已按 v0.11 重写；**第 4 节（C）与第 7 节（Python）仍是 v0.5 旧签名**，
> 只作对照，不要照抄。

协议 v0.11 的完整定义见 [README](../README.md)。三套 v0.11 实现的线上格式逐字节相同；
Python / Verilog 仍是 v0.5，与它们**不可互通**。
**Verilog IP 核**（[verilog/README.md](../verilog/README.md)）只做帧编解码，不含事务层，接口是 `valid/ready` 字节流。

> C 的 v0.11 接口已按角色拆成三个头文件：`fccf.h`（公共：配置 / 帧 / 初始化 / 喂字节 / 错误通道）、
> `fccf_master.h`（主机：`fccf_send` / `fccf_request` / `fccf_abort` / `fccf_busy`）、
> `fccf_slave.h`（设备端：`fccf_bind`）。`fccf.h` 按 `FCCF_FEAT_MASTER` / `FCCF_FEAT_SLAVE` 自动引入。
> 主机侧 `echo_value` 已从参数里移除，由库从 0 自增分配、应答原样回填，`fccf_abort_req` 随之取消。
> 下面第 4 节的 C 签名是 v0.5 旧接口，**不要照抄**，以 [../c/README.md](../c/README.md) 为准。

- 帧格式、控制位、错误码定义见 [README](../README.md)
- 构建与测试见 [TESTING.md](TESTING.md)
- 按语言分开的接口说明：[c/README.md](../c/README.md) · [zig/README.md](../zig/README.md) ·
  [rust/README.md](../rust/README.md) · [python/README.md](../python/README.md) ·
  [verilog/README.md](../verilog/README.md)

---

## 1. 运行模型

一个 `fccf` / `Node` 实例代表**一个协议端点**（主机或从机，角色由用法决定，不写死在配置里）。

```
                   ┌──────────────── fccf / Node ─────────────────┐
  串口字节 ──feed──▶│ 解码 → 地址过滤 → 去重 → 按指令号查绑定 → 自动应答 │
                   │                          ↑                    │
                   │                  poll(now_ms) 驱动重发/超时     │
  tx_buf ◀──write──│ 编码（首帧只编码一次，重发原样输出）             │
                   └───────────────────────────────────────────────┘
```

调用方只需要做四件事：

| 动作 | 时机 | 说明 |
| --- | --- | --- |
| `init` | 启动时一次 | 绑定地址、缓冲、发送出口 |
| `bind_*` | 启动时一次 | 按指令号绑定处理函数，每条自带上下文 |
| `feed(bytes)` | 串口有数据就调用 | 喂多少都行，库内部按字节推进状态机 |
| `poll(now_ms)` | 建议每 1 ms | 驱动 10 ms 超时重发；不调用则永不重发、也永不报超时 |

其余（组帧、校验、地址过滤、回显应答、去重、重发）都由库完成。

### 接收处理的查找顺序

| 帧 | 先查 | 再查 | 都没有 |
| --- | --- | --- | --- |
| 有数据域 | 「指令 + 数据」表 | 「指令」表 | 回 `0x01` 未知指令 |
| 无数据域 | 「指令」表 | 「指令 + 数据」表 | 回 `0x01` 未知指令 |

所以一条指令只绑一张表也能同时覆盖"带数据"和"不带数据"两种帧；两张都绑则各走各的。

### 线程与上下文

- 库**不含锁**，所有接口应在同一上下文调用（裸机主循环或同一个 RTOS 任务）。
- 若在中断里 `feed`、在主循环里 `poll`，需要调用方自己保证互斥。
- 回调在 `feed` / `poll` 内部同步执行，**不要在回调里做阻塞操作**。

---

## 2. 配置项

| 概念 | C 字段 | Zig 字段 | Rust 字段 | 默认 | 说明 |
| --- | --- | --- | --- | --- | --- |
| 本机地址 | `addr` | `addr` | `addr` | `0` | `1..0xFFFFFFFE`；`0` = 不启用地址 |
| 默认对端 | `dst` | `dst` | `dst` | `0` | 发送时 `dst` 传 0 则用此值 |
| 角色 | `role` | `role` | `role` | `BOTH` | 读帧方向：`MASTER` 按应答解析，其余按请求 |
| 严格模式 | `require_crc` | `requireCrc` | `require_crc` | `false` | 只接受带 CRC 的帧；CRC 全裁剪时强制关闭 |
| 单轮超时 | `timeout_ms` | `timeout` | `timeout_ms` | 10 | 单位 ms，`0` 取默认 |
| 事务预算 | `retry_budget_ms` | `retryBudget` | `retry_budget_ms` | 50 | 单位 ms，`0` 取默认 |
| 半帧静默超时 | `frame_idle_ms` | `frameIdle` | `frame_idle_ms` | 100 | 单位 ms，`0` = 关闭 |
| 救帧次数 | `resync_tries` | `resyncTries` | `resync_tries` | 4 | 坏帧内最多重同步几次，`0` = 关闭救帧 |
| 发送缓冲 | `tx_buf` / `tx_cap` | `txBuf`（切片） | `tx_buf`（切片） | 必填 | 同时用作重发副本，≥ `tx_min` |
| 接收缓冲 | `rx_buf` / `rx_cap` | `rxBuf` | `rx_buf` | 必填 | 需容纳最长一帧，≥ `rx_min` |
| 去重缓冲 | `dup_buf` / `dup_cap` | `dupBuf` | `dup_buf` | 可选 | 不给则不去重 |
| 发送出口 | `write` / `ctx` | `write` / `ctx` | `write`（闭包） | 必填 | 把字节写到物理层 |
| 原始帧钩子 | `on_raw_frame` / `raw_ctx` | `onRawFrame` / `rawCtx` | — | 可选 | 业务回调看不到帧，桥接 / 日志挂这里 |

> **CRC 与回传不是配置项**：v0.11 起它们属于每帧的 `proto_ctrl`，由发送调用显式给；
> 回传值本身由库从 0 自增分配。

**缓冲区尺寸**：一帧最长 = `2 + 3(目标) + 3(源) + 4(指令) + 4(长度) + 数据长 + 2(CRC)`。
实际用到 2 字节指令、≤8 字节数据时，`16` 字节足够；建议按最大数据长度 + 18 预留。
`tx_cap < 6` 或 `rx_cap < 4` 时初始化直接返回 `BadArg`。

**`dst` 传 0 的含义**：不使用地址段（`addr_en = 0`），与本机 `addr` 无关。
多节点总线上必须显式给 `dst`，否则所有节点都会收到。

---

## 3. 返回值

### 本地返回码（API 层）

| 含义 | C `fccf_status` | Zig `Error` | Rust `Error` | Python `Status` |
| --- | --- | --- | --- | --- |
| 成功 | `FCCF_OK` (0) | — | `Ok(())` | `OK` |
| 参数非法 | `FCCF_BAD_ARG` (-1) | `BadArg` | `BadArg` | `BAD_ARG` |
| 缓冲不足 / 绑定表满 | `FCCF_NO_SPACE` (-2) | `NoSpace` | `NoSpace` | `NO_SPACE` |
| 已有在途事务 | `FCCF_TX_BUSY` (-3) | `TxBusy` | `Busy` | `TX_BUSY` |
| 发送出口为空 | `FCCF_NO_WRITE` (-4) | `NoWrite` | `NoWrite` | `NO_WRITE` |
| 请求了被裁剪的功能 | `FCCF_DISABLED` (-5) | `Disabled` | `Disabled` | —（Python 不做裁剪） |

Rust 的绑定表是 `Vec`，不会因条数返回 `NoSpace`（只用于缓冲不足）；C / Zig 是定长表。
`Disabled` 只在发送超长数据而 `LONG` 被裁剪时出现；其它被裁功能在发送侧自动降级，不报错。
Python 版始终启用全部功能、不做裁剪，因此没有 `DISABLED` 返回码。

### 协议错误码（应答里，或错误绑定上报）

见 [README · 错误码](../README.md#错误码)。常用：
`0x00` 成功、`0x01` 未知指令、`0x02` 参数非法、`0x03` 忙、`0x04` 帧/CRC 错、
`0x05` 应答超时（主机本地）、`0x06` 帧被丢弃、`0x10~0x13` 数据类（`0x12` = 不支持的功能）、`0x20~0x23` 资源类、`0x7F` 未指定。

---

## 4. C API

```c
#include "fccf.h"      /* 自动包含 fccf_def.h */
```

### 4.1 `fccf_config fccf_config_default(void)`

返回默认配置：`crc = true`、`echo = true`、`timeout_ms = 10`、`retry_budget_ms = 50`，
其余字段清零。**必须**在使用前填 `tx_buf` / `rx_buf` / `write`。

### 4.2 `fccf_status fccf_init(fccf *n, const fccf_config *cfg)`

初始化实例，会 `memset` 整个结构体（含配置副本与全部绑定）。

| 检查 | 失败返回 |
| --- | --- |
| `n` 或 `cfg` 为 NULL | `FCCF_BAD_ARG` |
| `tx_buf` / `rx_buf` 为空或容量为 0 | `FCCF_BAD_ARG` |
| `addr > 0xFFFE` | `FCCF_BAD_ARG` |
| `timeout_ms` / `retry_budget_ms` 为 0 | 自动填默认值 |
| `retry_budget_ms < timeout_ms` | 抬到 `timeout_ms` |

可重复调用以复位实例（会丢弃在途事务、解码中间态与**所有绑定**，需重新 `bind`）。

### 4.3 接收处理绑定

```c
fccf_status fccf_bind_cmd     (fccf *n, uint32_t cmd, fccf_cmd_fn fn, void *user);
fccf_status fccf_bind_cmd_data(fccf *n, uint32_t cmd, fccf_cmd_fn fn, void *user);
fccf_status fccf_bind_data    (fccf *n, fccf_data_fn fn, void *user);
fccf_status fccf_bind_reply   (fccf *n, fccf_reply_fn fn, void *user);
fccf_status fccf_bind_error   (fccf *n, uint8_t code, fccf_error_fn fn, void *user);
```

| 绑定 | 签名 | 触发 |
| --- | --- | --- |
| `fccf_bind_cmd(cmd, …)` | `void (fccf*, const fccf_frame *req, fccf_response *resp, void *user)` | 该指令号，帧内**无**数据域 |
| `fccf_bind_cmd_data(cmd, …)` | 同上 | 该指令号，帧内**有**数据域 |
| `fccf_bind_data(…)` | `void (fccf*, const fccf_frame *f, void *user)` | 无指令字段的数据帧 |
| `fccf_bind_reply(…)` | `void (fccf*, const fccf_frame *f, void *user)` | 收到的帧匹配当前在途事务 |
| `fccf_bind_error(code, …)` | `void (fccf*, uint8_t code, void *user)` | 该错误码；`FCCF_ERR_ANY` 兜底 |

规则：

1. `cmd == 0` 或 `fn == NULL` → `FCCF_BAD_ARG`。
2. 同号重复绑定为**覆盖**，不占新槽。
3. 指令表各 `FCCF_CMD_SLOTS`（默认 12）槽，错误表 `FCCF_ERR_SLOTS`（默认 6）；满 → `FCCF_NO_SPACE`。
   在 `#include "fccf.h"` 前定义同名宏可调整容量。
4. 错误码先找精确匹配，再找 `FCCF_ERR_ANY`，都没有就静默丢弃。
5. **每条绑定带自己的 `user` 指针**，回调里拿回对应上下文；不同指令可以各用一份。

**应答怎么写**：在指令回调里填 `resp`，函数返回后库自动发出。

```c
static void on_cmd6(fccf *n, const fccf_frame *req, fccf_response *resp, void *user)
{
    struct ctx *c = (struct ctx *)user;
    (void)n;
    c->hits++;
    if (req->len != 4) {
        resp->code = FCCF_ERR_LENGTH;      /* 失败: 只回错误码 */
        return;
    }
    resp->code = FCCF_ERR_NONE;
    resp->data = "\x01\x02\x03\x04";       /* 数据域前 1 字节是错误码, 这里只给附加数据 */
    resp->len  = 4;
}
```

> `resp->data` 是**错误码之后**的附加数据；库会把 `code` 放在数据域首字节。
> `resp` 里的指针只需要在回调返回前有效（库在回调内完成编码）。

**回调里能不能发送？** 不能可靠地发。指令回调返回后库立即组应答，若此时调用 `fccf_send_cmd`，
在途事务状态会与应答流程冲突；需要主动上报时置标志位，回主循环再发。

### 4.4 发送

```c
fccf_status fccf_send_cmd     (fccf *n, uint32_t dst, uint32_t cmd);
fccf_status fccf_send_cmd_data(fccf *n, uint32_t dst, uint32_t cmd, const void *data, uint32_t len);
fccf_status fccf_send_data    (fccf *n, uint32_t dst, const void *data, uint32_t len);
```

| 接口 | 帧内容 | 示例 |
| --- | --- | --- |
| `fccf_send_cmd` | 只有指令，不含长度字段 | `AF 24 05` |
| `fccf_send_cmd_data` | 指令 + 数据 | `AF 25 05 04 01 02 03 04` |
| `fccf_send_data` | 裸数据，无指令字段 | `AF 01 04 01 02 03 04` |

字段宽度由编码器按内容自动选择：

| 字段 | 取值 | 宽度 |
| --- | --- | --- |
| 指令 | `0` | 不出现 |
| | `1..0xFF` | 1 字节 |
| | `0x100..0xFFFF` | 2 字节 |
| | 更大 | 4 字节 |
| 数据长度 | `0` | 不出现 |
| | `1..0xFF` | 1 字节 |
| | `0x100..0xFFFF` | 2 字节 |
| | 更大 | 4 字节 |
| 地址 | `dst`（或 `cfg.dst`）为 0 | 不出现 |
| | 否则 | 2 字节；本机 `addr != 0` 时再加 2 字节源地址 |

行为：

1. `fccf_send_cmd` / `fccf_send_cmd_data` 的 `cmd` 为 0 → `FCCF_BAD_ARG`。
2. `dst` 传 0 → 用配置里的 `dst`；两者都 0 → 帧不带地址段。
3. `len > 0` 且 `data == NULL` → `FCCF_BAD_ARG`。
4. 已有在途事务 → `FCCF_TX_BUSY`（**同一时刻只允许一个在途请求**）。
5. 编码失败（缓冲不够）→ `FCCF_NO_SPACE`。
6. 成功时**立即调用一次 `write`** 发出首帧，并把帧留在 `tx_buf` 里作为重发副本。
7. 发送后必须持续调用 `fccf_poll` 才会重发与判超时。

### 4.5 接收与驱动

```c
int  fccf_feed(fccf *n, const uint8_t *data, uint32_t len);  /* 返回本次收齐的帧数 */
void fccf_poll(fccf *n, uint32_t now_ms);                    /* 建议 1 ms 一次 */
```

`fccf_feed`：

- 可一次喂一帧、半帧、多帧，或把多帧拆开喂。
- 帧外字节（非 `0xAF`）静默丢弃，可自动重新同步。
- **控制字节为 `0x00` 的 `AF 00` 是无效帧**：不触发任何回调、不应答、不报错、不计入统计，
  直接回到找帧头状态（`0x00` 中没有启用任何字段，这帧没有信息量）。
- **长度一解出来就检查能否装进 `rx_cap`**，装不下立刻判坏帧，不再等齐（防止噪声声明的超大长度吞掉后续真帧）。
- 数据域按长度逐字节拷贝，**不做帧头扫描**：数据里出现 `0xAF` 不会切帧、也不会多出帧。
- 坏帧（CRC 错、超长、严格模式下无校验）先做**重同步**：从帧头之后找下一个 `0xAF` 重放，
  能救出夹在坏帧里的合法帧；救不出来才回找帧头状态。`resync_tries = 0` 关闭该行为。
  注意：此时坏帧数据域里的 `0xAF` 会被当作候选帧头重放一次，这是救帧的代价。
- **一次 `feed` 最多上报一次** `0x04`，一段噪声不会刷爆错误回调。
- 回调（指令/数据/应答/错误/`write`）内重入调用本函数会被忽略，返回 `0`，解析状态不受影响。

`fccf_poll`：

| 条件 | 动作 |
| --- | --- |
| 半帧断流超过 `frame_idle_ms` | 丢弃残帧并计入 `drop`（`frame_idle_ms = 0` 时关闭） |
| 无在途事务 | 只更新内部时钟，直接返回 |
| 距上次发送 < `timeout_ms` | 等待 |
| 距上次发送 ≥ `timeout_ms` 且未超预算 | 原样重发 `tx_buf`，`retry++` |
| 距事务开始 ≥ `retry_budget_ms` | 结束事务，上报 `0x05` |

默认参数下：`t=0` 首发，`t=10/20/30/40` 各重发一次（共 5 次发送），`t=50` 判超时。

> `now_ms` 必须是单调递增的毫秒计数（可用 `HAL_GetTick()`）。回绕由无符号差值处理，无需额外处理。
> 半帧静默计时以"最后一批字节后的第一次 `poll`"为起点，`feed` 与 `poll` 的调用次序不会导致误丢。

#### 抗干扰统计 `fccf_stats_get`

```c
void fccf_stats_get(const fccf *n, fccf_stats *out);   /* 只读快照, out 为空则忽略 */
```

| 字段 | 含义 |
| --- | --- |
| `frames` | 成功收齐的帧数 |
| `bad` | 结构或 CRC 错误被丢弃的候选帧 |
| `drop` | 超长（声明长度超出缓冲）/ 半帧静默超时 |
| `resync` | 坏帧内部重新找到帧头的次数 |

计数只增不减，用于判断线路质量：`bad` / `drop` 持续增长通常意味着波特率或校验配置不一致，
或者总线上有别的设备在说话。

#### 帧长预判 `fccf_frame_len`

```c
int fccf_frame_len(const uint8_t *data, uint32_t len);  /* 整帧字节数, -1 表示未知 */
```

按已收到的前缀推算整帧长度（含帧头与 CRC），纯函数，不依赖实例。用于串口中断判断
"这帧收完了没有"，或在数据到达前提前拒绝超长帧。

> **v0.11 起需要方向**：`rw=1` 的长度字段在请求里是声明、在应答里是计数，
> 同一个前缀按请求算和按应答算长度不同，因此新增
> `fccf_frame_len_ex(data, len, is_reply)`；不带方向的那个等价于 `is_reply=false`（按请求）。
> Zig / Rust 对应 `frameLenEx(data, isReply)` / `frame_len_ex(bytes, is_reply)`。
> 下面的示例仍是 v0.5 字节，仅供理解函数语义。

- `-1` 同时表示"还没收全"和"非法"，**不能**用它判断坏帧（坏帧由 `feed` 上报 `0x04`）。
- 不做 CRC 校验，也不判断是否发给本机。
- 与 Zig / Rust 版行为一致，返回值上限 `0x7FFFFFFF`（与 C 的 `int` 对齐）。

```c
fccf_frame_len((const uint8_t *)"\xAF\x05\x01\xFF", 4);  /* 259 */
fccf_frame_len((const uint8_t *)"\xAF\x41", 2);          /* -1: 长度域还没到 */
```

> 纯结构推算：`AF 00`（控制字 `0x00`）会返回 `2`，因为从字节流看它就到第 2 字节为止；
> 但 `feed` 会把它当无效帧丢弃。想判断"这是不是一帧能用的数据"要看回调，不要看 `frame_len`。

### 4.6 事务控制

```c
bool fccf_busy(const fccf *n);   /* 是否有在途事务 */
void fccf_abort(fccf *n);        /* 放弃在途事务, 不触发错误回调 */
```

### 4.7 完整示例

**从机**（被轮询的一端）

```c
#include "fccf.h"

static uint8_t tx_buf[64], rx_buf[64], dup_buf[64];
static fccf node;

static void uart_write(void *ctx, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    uart_send(data, len);
}

/* 指令 5: 不带数据 */
static void on_cmd5(fccf *n, const fccf_frame *req, fccf_response *resp, void *user)
{
    (void)n; (void)req; (void)user;
    resp->code = FCCF_ERR_NONE;
}

/* 指令 6: 带 4 字节参数 */
static void on_cmd6(fccf *n, const fccf_frame *req, fccf_response *resp, void *user)
{
    (void)n; (void)user;
    if (req->len != 4) {
        resp->code = FCCF_ERR_LENGTH;
        return;
    }
    resp->code = FCCF_ERR_NONE;
    resp->data = "\x01\x02\x03\x04";
    resp->len  = 4;
}

/* 裸数据帧 */
static void on_data(fccf *n, const fccf_frame *f, void *user)
{
    (void)n; (void)user; (void)f;
}

static void on_error(fccf *n, uint8_t code, void *user)
{
    (void)n; (void)user;
    (void)code;   /* 0x04 坏帧 / 0x05 超时 */
}

void slave_init(void)
{
    fccf_config cfg = fccf_config_default();
    cfg.addr    = 0x0000A5;
    cfg.tx_buf  = tx_buf;  cfg.tx_cap  = sizeof(tx_buf);
    cfg.rx_buf  = rx_buf;  cfg.rx_cap  = sizeof(rx_buf);
    cfg.dup_buf = dup_buf; cfg.dup_cap = sizeof(dup_buf);  /* 启用重发去重 */
    cfg.write   = uart_write;

    fccf_init(&node, &cfg);

    fccf_bind_cmd(&node, 5, on_cmd5, NULL);
    fccf_bind_cmd_data(&node, 6, on_cmd6, NULL);
    fccf_bind_data(&node, on_data, NULL);
    fccf_bind_error(&node, FCCF_ERR_FRAME, on_error, NULL);
    fccf_bind_error(&node, FCCF_ERR_TIMEOUT, on_error, NULL);
}

void slave_loop(void)               /* 主循环 / 1 ms 定时任务 */
{
    uint8_t buf[32];
    uint32_t n = uart_read(buf, sizeof(buf));
    if (n) fccf_feed(&node, buf, n);
    fccf_poll(&node, now_ms());
}
```

**主机**

```c
static void on_reply(fccf *n, const fccf_frame *f, void *user)
{
    (void)n; (void)user;
    /* f->cmd 即请求的指令号; f->data[0] 是错误码 */
    if (f->len >= 1 && f->data[0] == FCCF_ERR_NONE)
        handle_payload(&f->data[1], f->len - 1);
}

static void on_timeout(fccf *n, uint8_t code, void *user)
{
    (void)n; (void)user; (void)code;   /* 5 次发送都没应答 */
}

void master_init(void)
{
    fccf_bind_reply(&node, on_reply, NULL);
    fccf_bind_error(&node, FCCF_ERR_TIMEOUT, on_timeout, NULL);
}

void master_send(void)
{
    uint8_t arg[4] = {1, 2, 3, 4};
    if (fccf_busy(&node)) return;                         /* 单工: 上一个还没完成 */
    fccf_send_cmd(&node, 0x0000A5, 5);                    /* 只发指令 */
    /* 下一笔: fccf_send_cmd_data(&node, 0x0000A5, 6, arg, 4); */
}
```

---

## 5. Zig API

> 完整说明见 [../zig/README.md](../zig/README.md)。本节只列签名与要点。

```zig
const fccf = @import("fccf.zig");
```

### 5.1 `Config`

```zig
pub const Config = struct {
    addr: u32 = 0,              // 本机地址, 0 = 不启用
    dst: u32 = 0,               // 默认目标地址
    role: Role = .both,         // 读帧方向: both / master / slave
    requireCrc: bool = false,   // 严格模式
    timeout: u32 = 10,          // 单次响应窗口 ms
    retryBudget: u32 = 50,      // 事务总预算 ms
    frameIdle: u32 = 100,       // 半帧静默超时, 0 = 关闭
    resyncTries: u32 = 4,       // 坏帧内重同步次数
    txBuf: []u8,                // 必填, len >= 6
    rxBuf: []u8,                // 必填, len >= 4
    dupBuf: ?[]u8 = null,       // 可选, 给了才去重
    write: ?WriteFn = null,     // init 时必填
    ctx: ?*anyopaque = null,
    onRawFrame: ?RawFn = null,  // 可选原始帧钩子
    rawCtx: ?*anyopaque = null,
};
```

### 5.2 `Node`

| 方法 | 说明 |
| --- | --- |
| `Node.init(cfg) Error!Node` | 校验缓冲与地址；`write` 为空返回 `NoWrite`，缓冲过小返回 `BadArg` |
| `bind(cmd, fn, ctx) Error!void` | 按 `cmdCtrl`（去 `err` 位）绑命令；`user` 不参与匹配 |
| `bindError(code, fn, ctx) Error!void` | 按错误码绑定；`Err.any` 兜底 |
| `send(dst, proto, cmd, user, data, len) Error!void` | 只发一帧，不建事务 |
| `request(dst, proto, cmd, user, data, len, onResp, ctx) Error!void` | 建事务，必须带 `protoEcho` |
| `feed(bytes) usize` | 返回本次收齐的帧数（含坏帧里救回的帧） |
| `poll(now) void` | 驱动 10 ms 重传与 50 ms 超时，建议 1 ms 一次 |
| `busy() bool` / `abort() void` | 是否有在途事务 / 丢弃全部 |
| `stats() Stats` | `frames` / `bad` / `drop` / `resync` / `unsupported` |
| `Node.frameLen(bytes) i64` / `frameLenEx(bytes, isReply) i64` | 纯函数，非法或信息不足返回 `-1` |

**回传值由库从 0 自增分配**，`send` / `request` 都没有 `echo_value` 参数，
应答原样回填；因此也没有按回传值取消事务的接口，只有 `abort()`。

### 5.3 回调

```zig
pub const Result = struct { code: u8 = fccf.Err.none, data: []const u8 = &.{} };

pub const CmdFn   = *const fn (user: u32, in: []const u8, ctx: ?*anyopaque) Result;
pub const ReplyFn = *const fn (user: u32, data: []const u8, ctx: ?*anyopaque) void;
pub const ErrorFn = *const fn (code: u8, ctx: ?*anyopaque) void;
pub const RawFn   = *const fn (f: *const Frame, ctx: ?*anyopaque) void;
```

业务回调只接触 `user` 与数据域；`Frame` 只出现在 `onRawFrame` 里
（地址、回传值、控制字节都在那）。成功应答沿用请求的 `cmdCtrl` 与 `user`，
用户只决定数据域。

### 5.4 示例

```zig
fn onWrite(user: u32, in: []const u8, _: ?*anyopaque) fccf.Result {
    _ = user;
    _ = in;
    return .{};                                  // 空应答
}

fn onRead(_: u32, _: []const u8, _: ?*anyopaque) fccf.Result {
    return .{ .data = &[_]u8{ 1, 2, 3, 4 } };
}

fn onReply(_: u32, data: []const u8, _: ?*anyopaque) void {
    _ = data;
}

fn onErr(code: u8, _: ?*anyopaque) void {
    _ = code;                                    // Err.frame / Err.timeout
}

pub fn init() !void {
    node = try fccf.Node.init(.{
        .addr = 0x0000A5,
        .role = .slave,
        .txBuf = &tx,
        .rxBuf = &rx,
        .dupBuf = &dup,
        .write = uartWrite,
    });
    try node.bind(0x10, onWrite, null);          // 写：1B user
    try node.bind(0x54, onRead, null);           // 读：rw=1，1B user + 1B 长度
    try node.bindError(fccf.Err.any, onErr, null);
}

pub fn requestRead() !void {
    // 读 4 字节：长度字段是声明值，不带数据；回传值由库分配
    try node.request(0x00A5, fccf.protoEcho | fccf.protoA2, 0x54, 5, &.{}, 4, onReply, null);
}
```

---

## 6. Rust API

> 完整说明见 [../rust/README.md](../rust/README.md)。本节只列签名与要点。

```rust
use fccf::{err, Config, Error, Node, Reply, Role};
```

### 6.1 `Config`

```rust
pub struct Config<'a> {
    pub addr: u32,                       // 本机地址, 0 = 不启用
    pub dst: u32,                        // 默认目标地址
    pub role: Role,                      // 读帧方向: Both / Master / Slave
    pub require_crc: bool,               // 严格模式
    pub timeout_ms: u32,                 // 单次响应窗口 ms
    pub retry_budget_ms: u32,            // 事务总预算 ms
    pub frame_idle_ms: u32,              // 半帧静默超时, 0 = 关闭
    pub resync_tries: u32,               // 坏帧内重同步次数
    pub tx_buf: &'a mut [u8],            // 必填, len >= 6
    pub rx_buf: &'a mut [u8],            // 必填, len >= 4
    pub dup_buf: Option<&'a mut [u8]>,   // 可选, 给了才去重
    pub write: Option<WriteFn<'a>>,      // init 时必填
    pub on_raw_frame: Option<RawFn<'a>>, // 可选原始帧钩子
}
```

`Config::new(tx_buf, rx_buf)` 给出默认值（10 ms / 50 ms / 100 ms、`require_crc = false`），
再按需改字段。缓冲以可变借用传入，`Node<'a>` 的生命周期不超过缓冲。

### 6.2 `Node`

| 方法 | 说明 |
| --- | --- |
| `Node::new(cfg) -> Result<Node>` | 校验缓冲（`TX_MIN` / `RX_MIN`）、地址、`write` |
| `bind(cmd, f) -> Result<()>` | 按 `cmd_ctrl`（去 `err` 位）绑命令；`user` 不参与匹配 |
| `bind_error(code, f) -> Result<()>` | 按错误码绑定；`err::ANY` 兜底 |
| `send(dst, proto, cmd, user, data, len) -> Result<()>` | 只发一帧，不建事务 |
| `request(dst, proto, cmd, user, data, len, on_resp) -> Result<()>` | 建事务，必须带 `PROTO_ECHO` |
| `feed(bytes) -> usize` | 返回本次收齐的帧数（含坏帧里救回的帧） |
| `feed_byte(b) -> bool` | 收齐一帧返回 `true` |
| `poll(now_ms)` | 驱动 10 ms 重传与 50 ms 超时，建议 1 ms 一次 |
| `busy() -> bool` / `abort()` | 是否有在途事务 / 丢弃全部 |
| `stats() -> Stats` | `frames` / `bad` / `drop` / `resync` / `unsupported` |
| `frame_len(bytes)` / `frame_len_ex(bytes, is_reply)` | 关联函数，非法或信息不足返回 `None` |

**回传值由库从 0 自增分配**：`send` / `request` 都没有 `echo_value` 参数，应答原样回填；
因此也没有按回传值取消事务的接口，只有 `abort()`。
`Error` 实现了 `Display` 与 `std::error::Error`，可以直接 `?`。绑定表 / 事务表是 `Vec`，
容量仍受 `BIND_SLOTS` / `REQ_SLOTS` 约束。

### 6.3 回调

```rust
pub struct Reply {
    pub code: u8,       // 0 = 成功；非 0 由库组错误帧
    pub data: Vec<u8>,  // 应答数据，可为空
}

pub type CmdFn<'a>   = Box<dyn FnMut(u32, &[u8]) -> Reply + 'a>;
pub type ReplyFn<'a> = Box<dyn FnMut(u32, &[u8]) + 'a>;
pub type ErrorFn<'a> = Box<dyn FnMut(u8) + 'a>;
pub type RawFn<'a>   = Box<dyn FnMut(&Frame<'_>) + 'a>;
```

业务回调只接触 `user` 与数据域；`Frame` 只出现在 `on_raw_frame` 里
（地址、回传值、控制字节都在那）。成功应答沿用请求的 `cmd_ctrl` 与 `user`，
用户只决定数据域与状态码。`Reply::ok()` 不产生分配，`Reply::data(&[..])` 复制一份数据
——闭包没法把内部缓冲借出来，`Vec` 是借用检查器下的取舍。

### 6.4 示例

```rust
use fccf::{err, Config, Error, Node, Reply, Role};

fn on_write(user: u32, data: &[u8]) -> Reply {
    let _ = (user, data);
    Reply::ok()                                  // 空应答
}

fn on_read(_: u32, _: &[u8]) -> Reply {
    Reply::data(&[1, 2, 3, 4])
}

fn on_reply(_: u32, _: &[u8]) {}

fn on_err(_code: u8) {
    // 坏帧 / 超时 / 收到的错误帧
}

fn run(tx: &mut [u8], rx: &mut [u8], dup: &mut [u8]) -> Result<(), Error> {
    let mut cfg = Config::new(tx, rx);
    cfg.addr = 0x0000A5;
    cfg.role = Role::Slave;
    cfg.dup_buf = Some(dup);
    cfg.write = Some(Box::new(|bytes: &[u8]| uart_send(bytes)));

    let mut node = Node::new(cfg)?;
    node.bind(0x10, on_write)?;                  // 写：1B user
    node.bind(0x54, on_read)?;                   // 读：rw=1，1B user + 1B 长度
    node.bind_error(err::ANY, on_err)?;

    loop {
        let mut buf = [0u8; 32];
        let n = uart_read(&mut buf);
        if n > 0 {
            node.feed(&buf[..n]);
        }
        node.poll(now_ms());
    }
}

// 主机：读 4 字节（长度字段是声明值，不带数据；回传值由库分配）
fn request_read(node: &mut Node<'_>) -> Result<(), Error> {
    node.request(0x00A5, fccf::PROTO_ECHO | fccf::PROTO_A2, 0x54, 5, &[], 4, on_reply)
}
```

---

## 7. Python API

实现：`python/fccf.py`（Python 3.9+，仅标准库）。简明版见 [python/README.md](../python/README.md)。

### 7.1 配置与类型

`Config` 字段默认值：`addr=0`、`dst=0`、`crc=True`、`echo=True`、`require_crc=False`、
`timeout_ms=10`、`retry_budget_ms=50`、`frame_idle_ms=100`、`resync_tries=4`、
`tx_cap=64`、`rx_cap=64`、`dup_cap=64`、`write=None`。

与 C/Zig 的差别：**收发缓冲由 Node 按容量自行分配**（`tx_cap` / `rx_cap` 最小 6 / 4，
`dup_cap=0` 关闭去重），`write` 收到的是 `bytes` 副本。配置非法时构造器抛 `FccfError`，
其 `.status` 为 `Status.BAD_ARG`；运行时发送错误仍返回 `Status` 枚举。

| 类型 | 字段 |
| --- | --- |
| `Frame` | `src`、`dst`、`cmd`、`echo: bool`、`data: bytes` |
| `Response` | `code: int`（协议错误码）、`data: bytes` |
| `Stats` | `frames`、`bad`、`drop`、`resync` |

### 7.2 `Node`

| 方法 | 说明 |
| --- | --- |
| `Node(cfg)` | 校验配置并分配缓冲；非法抛 `FccfError` |
| `bind_cmd(cmd, fn) -> Status` | `fn(frame, resp)`；该指令无数据时触发 |
| `bind_cmd_data(cmd, fn) -> Status` | `fn(frame, resp)`；该指令带数据时触发 |
| `bind_data(fn) -> Status` | `fn(frame)`；裸数据帧 |
| `bind_reply(fn) -> Status` | `fn(frame)`；在途事务应答到达 |
| `bind_error(code, fn) -> Status` | `fn(code)`；`ERR_ANY` 兜底 |
| `send_cmd(dst, cmd) -> Status` | 只发指令，`cmd=0` 返回 `BAD_ARG` |
| `send_data(dst, data) -> Status` | 裸数据帧，无指令字段 |
| `send_cmd_data(dst, cmd, data) -> Status` | 指令 + 数据，`cmd=0` 等价于 `send_data` |
| `feed(data) -> int` | 返回完成帧数（含坏帧里救出来的帧）；回调里重入返回 0 |
| `poll(now_ms) -> None` | 驱动重发 / 超时 / 半帧静默丢弃；回调里重入被忽略 |
| `busy() -> bool` / `abort() -> None` | 事务状态 / 放弃事务 |
| `stats() -> Stats` | 抗干扰统计快照 |

`Status`：`OK=0`、`BAD_ARG=-1`、`NO_SPACE=-2`、`TX_BUSY=-3`、`NO_WRITE=-4`。
上下文由闭包捕获（与 Rust 一致），不需要 `user` 指针；同号重复绑定覆盖；绑定表用 `dict`，无槽位上限。

顶层函数：`crc16(data) -> int` / `crc32(data) -> int` 返回标准 CRC 寄存器值（线上小端写出）；
`frame_len(data) -> int` 按前缀推算整帧长度，信息不足 / 非法返回 `-1`。

### 7.3 示例

```python
from fccf import Config, Node, ERR_NONE

sent = []
node = Node(Config(crc=False, write=sent.append))

def on_ping(frame, resp):
    resp.code = ERR_NONE      # 库负责组应答帧

node.bind_cmd(5, on_ping)
node.feed(bytes.fromhex("AF 24 05"))
assert sent[0].hex(" ").upper() == "AF 25 05 01 00"
```

---


## 8. 功能裁剪（编译期）

6 个开关默认全开，帧格式不变；关闭后 RX 收到对应控制位上报 `FCCF_ERR_UNSUPPORTED`，TX 自动降级。
完整语义与依赖关系见 [README · 功能裁剪](../README.md#功能裁剪)。
**Python 版不做裁剪**：解释型语言裁剪不改变产物体积，故始终全功能开启，无开关、无 `Disabled` / `unsupported`。

| 语言 | 开关入口 | 关闭示例 |
| --- | --- | --- |
| C | 编译期 `-D` 宏 | `-DFCCF_FEAT_CRC32=0 -DFCCF_FEAT_LONG=0` |
| Zig | `fccf.zig` 顶部 `const feat*` | `const featCrc32 = false;`（改源码常量，无命令行开关） |
| Rust | Cargo features | `cargo build --no-default-features --features feat-crc16` |
| Verilog | module parameter | `fccf_rx #(.ENABLE_CRC32(0)) u_rx(...)` |

| C 宏 | Zig 常量 | Rust feature | Verilog parameter |
| --- | --- | --- | --- |
| `FCCF_FEAT_ADDR` | `featAddr` | `feat-addr` | `ENABLE_ADDR` |
| `FCCF_FEAT_SRC` | `featSrc` | `feat-src` | `ENABLE_SRC` |
| `FCCF_FEAT_ECHO` | `featEcho` | `feat-echo` | `ENABLE_ECHO` |
| `FCCF_FEAT_CRC16` | `featCrc16` | `feat-crc16` | `ENABLE_CRC16` |
| `FCCF_FEAT_CRC32` | `featCrc32` | `feat-crc32` | `ENABLE_CRC32` |
| `FCCF_FEAT_LONG` | `featLong` | `feat-long` | `ENABLE_LONG` |

接收侧通过 `fccf_bind_error(FCCF_ERR_UNSUPPORTED, …)` 观察；`stats.unsupported` 计数。
Verilog 侧通过 `err_code == 8'h12` 与 `stat_unsupported` 观察。
CRC 累加器按开关条件例化：C 用 `#if` 去掉查表与函数，Verilog 用 `generate if`。

---

## 9. 三语言对照

Python / Verilog 仍停在 v0.5，接口与线上格式都不同，不列入本表（见第 7 节）。

| 能力 | C | Zig | Rust |
| --- | --- | --- | --- |
| 默认配置 | `fccf_config_default()` | `Config{}` 字段默认值 | `Config::new(tx, rx)` |
| 初始化 | `fccf_init(&n, &cfg)` | `Node.init(cfg)!` | `Node::new(cfg)?` |
| 绑定命令 | `fccf_bind(cmd, fn, ctx)` | `bind(cmd, fn, ctx)` | `bind(cmd, closure)` |
| 绑定错误 | `fccf_bind_error` | `bindError` | `bind_error` |
| 单次发送 | `fccf_send(dst,proto,cmd,user,data,len)` | `send(dst,proto,cmd,user,data,len)` | `send(dst,proto,cmd,user,data,len)` |
| 请求（建事务） | `fccf_request(...,data,len,on_resp,ctx)` | `request(...,data,len,onResp,ctx)` | `request(...,data,len,on_resp)` |
| 回传值 | 库自增分配 | 库自增分配 | 库自增分配 |
| 取消事务 | `fccf_abort` | `abort` | `abort` |
| 喂字节 | `fccf_feed` | `feed` | `feed` / `feed_byte` |
| 周期驱动 | `fccf_poll` | `poll` | `poll` |
| 帧长预判 | `fccf_frame_len(_ex)` | `Node.frameLen(-Ex)` | `frame_len(_ex)` |
| 抗干扰统计 | `fccf_stats_get` | `stats` | `stats` |
| 命令处理函数 | `(user,in,in_len,out,out_len,ctx)` | `(user,in,ctx) -> Result` | `FnMut(u32,&[u8]) -> Reply` |
| 应答回调 | `(user,data,len,ctx)` | `(user,data,ctx)` | `FnMut(u32,&[u8])` |
| 原始帧钩子 | `cfg.on_raw_frame` | `cfg.onRawFrame` | `cfg.on_raw_frame` |
| 上下文传递 | `void *ctx` | `?*anyopaque` | 闭包捕获 |
| 绑定表容量 | `FCCF_BIND_SLOTS` | `bindSlots` | `BIND_SLOTS`（`Vec`，堆分配） |
| 角色裁剪 | `FCCF_FEAT_MASTER` / `FCCF_FEAT_SLAVE` | 无（双角色） | 无（双角色） |
| CRC 计算 | `ModBusCRC16` / `Crc32ISOHDLC` | `crc16` / `crc32` | `crc16` / `crc32` |

---

## 10. 典型用法配方

### 10.1 主机请求 → 收应答

```c
if (!fccf_busy(&node))
    fccf_send_cmd_data(&node, target, cmd, arg, arg_len);
/* on_reply 里读 f->data[0] 判错误码, 其余是数据 */
```

不带参数时用 `fccf_send_cmd(&node, target, cmd)`。
重发是自动的：`poll` 每 10 ms 重新发一次原帧，共 5 次，之后上报 `0x05`。

### 10.2 从机应答

在指令回调里填 `resp` 即可，库会按请求的 `echo` 位决定回显应答还是 `"OK"`/`"ER"`。
未绑定的指令号自动回 `0x01`。

### 10.3 多节点轮询

一个主机依次对每个地址调用 `send_cmd`，等 `on_reply` 或超时回调后再发下一个。
不要并发——单工事务模型，第二次发送会返回 `FCCF_TX_BUSY`。

### 10.4 只发一次（关闭重发）

```c
cfg.timeout_ms      = 20;
cfg.retry_budget_ms = 20;   /* 预算 = 单轮超时 → 到点直接判超时, 0 次重发 */
```

`poll` 先判单轮超时、再判预算，两者相等时不会重发，直接上报 `0x05`。
要做到**流水线**则不能靠这个开关，得走应用层 FIFO + 指令号配对。

### 10.5 只在必要时启用去重

不给 `dup_buf` 就不去重：重发会让非幂等指令执行多次。
给了 `dup_buf` 后，60 ms 内逐字节相同的请求只执行一次、直接回缓存应答。

### 10.6 自定义错误码

`resp->code` 直接用协议码（`FCCF_ERR_*`）。应用私有原因用 `0x30~0x6F` 区间，
未知码对端会按 `0x7F` 处理但原样上报。要单独处理某个私有码，`fccf_bind_error(0x30, …)` 即可。

### 10.7 抗干扰调参（总线不干净时）

```c
cfg.crc         = true;   /* 底线：没有 CRC 就没有抗干扰 */
cfg.require_crc = true;   /* 只认带 CRC 的帧, 堵住 AF 24 05 这类噪声短帧 */
cfg.frame_idle_ms = 100;  /* 半帧断流多久丢弃; 低波特率要放大到 > 一帧传输时间 */
cfg.resync_tries  = 4;    /* 坏帧里找 0xAF 救帧; 设为 0 则坏帧直接丢弃 */
```

三步走：先开 `require_crc` 看 `bad` 是否下降；若 `drop` 涨，多半是声明长度和实际不符
（对端缓冲更大或线路错位）；若 `resync` 频繁，说明帧被噪声切开，检查接地、共模与终端电阻。

代价与例外：

- `require_crc = true` 后，对端必须也发带 CRC 的帧；老设备混挂时不要开。
- `frame_idle_ms` 太小会误杀慢速链路的长帧，太大则粘连风险上升；
  取「最长帧传输时间 × 2」比较稳妥。
- `resync_tries = 0` 会让"坏帧前缀 + 真帧"这种形态救不回来，但换来的是**绝不从数据里猜帧头**：
  坏帧只上报一次 `0x04` 就丢弃。线路极脏且不能用 CRC 时可以考虑。

---

## 11. 集成检查清单

- [ ] `poll` 周期 ≤ `timeout_ms / 2`（默认 5 ms 以内，建议 1 ms）
- [ ] `now_ms` 单调递增；回绕安全（无符号差值）
- [ ] `tx_buf` ≥ 最长帧（且 ≥ 6）；`rx_buf` ≥ 最长帧（且 ≥ 4）；用去重时 `dup_buf` ≥ 最长应答
- [ ] `write` 回调不阻塞；若用 DMA，**必须保证 DMA 完成前 `tx_buf` 不被改写**
      （重发与下次编码都会覆盖它，建议 DMA 完成后再返回或做双缓冲）
- [ ] 每条指令都绑上了处理函数，否则对端会收到 `0x01`；`cmd == 0` 不能绑
- [ ] C / Zig 的绑定表槽位够用（默认各 12 条指令、6 条错误），内存紧时调小宏
- [ ] 回调里不做长耗时操作，不在回调里发起新事务；重入 `feed` / `poll` 会被忽略
- [ ] 多节点时每个节点 `addr` 唯一，且都不为 `0`
- [ ] 主从两端 `crc` / `echo` 配置一致；混挂老固件时主机需允许降级到 `"OK"`/`"ER"`
- [ ] 总线上有别的数据时打开 `require_crc`，并确认 `frame_idle_ms` > 最长帧传输时间
- [ ] 不要用 `AF 00` 当空心跳（控制字 `0x00` 是无效帧，会被静默丢弃），改用 1 字节指令帧
- [ ] 明确 `resync_tries` 取舍：要救帧留默认 4；宁可漏收也不猜，设 0
- [ ] 串口波特率 ≥ 115200（9600 下单帧传输时间已超过 10 ms 超时，见 README「超时与重发」）
