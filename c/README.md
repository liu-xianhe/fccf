# C 实现

FCCF v0.4 的 C99 实现，零依赖，可用在任何有 C99 编译器的平台（MCU / Linux / Windows）。

| 文件 | 作用 |
| --- | --- |
| `src/fccf.h` | 对外接口：配置、帧、绑定、发送与接收 |
| `src/fccf.c` | 编码、解码状态机、节点逻辑（地址过滤、应答、去重、重发） |
| `src/fccf_def.h` | 控制位、地址、错误码、超时常量（纯宏，无类型） |
| `src/crc.h` / `src/crc.c` | CRC16-Modbus 查表实现 + CRC32-ISO-HDLC |

加入工程只需要编译 `fccf.c` 和 `crc.c` 两个文件：

```bash
cc -std=c99 -I c/src app.c c/src/fccf.c c/src/crc.c -o app
```

---

## 快速开始

```c
#include "fccf.h"

static uint8_t tx_buf[64], rx_buf[64], dup_buf[64];
static fccf node;

/* 每条绑定各自的上下文 */
struct ctx { int hits; };
static struct ctx ctx5, ctx6;

/* 1. 发送出口: 把字节写到串口 */
static void uart_write(void *ctxp, const uint8_t *data, uint32_t len)
{
    (void)ctxp;
    uart_send(data, len);
}

/* 2. 指令 5: 不带数据 */
static void on_cmd5(fccf *n, const fccf_frame *req, fccf_response *resp, void *user)
{
    struct ctx *c = (struct ctx *)user;
    (void)n; (void)req;
    c->hits++;
    resp->code = FCCF_ERR_NONE;
}

/* 3. 指令 6: 带数据, 填 resp 即自动应答 */
static void on_cmd6(fccf *n, const fccf_frame *req, fccf_response *resp, void *user)
{
    struct ctx *c = (struct ctx *)user;
    (void)n;
    c->hits++;
    if (req->len != 4) {
        resp->code = FCCF_ERR_LENGTH;          /* 长度不符 */
        return;
    }
    resp->code = FCCF_ERR_NONE;
    resp->data = "\x01\x02\x03\x04";           /* 错误码之后的附加数据 */
    resp->len  = 4;
}

/* 4. 裸数据帧: 没有指令号 */
static void on_data(fccf *n, const fccf_frame *f, void *user)
{
    (void)n; (void)user; (void)f;              /* 记录 / 转存, 应答固定回 "OK" */
}

/* 5. 错误: 按错误码绑定 */
static void on_timeout(fccf *n, uint8_t code, void *user)
{
    (void)n; (void)user; (void)code;           /* code == FCCF_ERR_TIMEOUT */
}

void app_init(void)
{
    fccf_config cfg = fccf_config_default();

    cfg.addr    = 0x0000A5;
    cfg.tx_buf  = tx_buf;  cfg.tx_cap  = sizeof(tx_buf);
    cfg.rx_buf  = rx_buf;  cfg.rx_cap  = sizeof(rx_buf);
    cfg.dup_buf = dup_buf; cfg.dup_cap = sizeof(dup_buf);  /* 可选: 重发去重 */
    cfg.write   = uart_write;

    fccf_init(&node, &cfg);

    fccf_bind_cmd(&node, 5, on_cmd5, &ctx5);            /* 指令 5, 无数据 */
    fccf_bind_cmd_data(&node, 6, on_cmd6, &ctx6);       /* 指令 6, 带数据 */
    fccf_bind_data(&node, on_data, NULL);               /* 裸数据帧 */
    fccf_bind_error(&node, FCCF_ERR_TIMEOUT, on_timeout, NULL);
}

void app_loop(void)                          /* 主循环, 或 1 ms 定时任务 */
{
    uint8_t buf[32];
    uint32_t n = uart_read(buf, sizeof(buf));

    if (n) fccf_feed(&node, buf, n);
    fccf_poll(&node, now_ms());              /* 驱动 10 ms 超时重发 */
}

void app_send_cmd(void)
{
    if (fccf_busy(&node)) return;            /* 单工: 上一笔还没完成 */
    fccf_send_cmd(&node, 0x000001, 5);       /* 只发指令 */
}

void app_send_cmd_data(void)
{
    uint8_t payload[4] = {1, 2, 3, 4};
    if (fccf_busy(&node)) return;
    fccf_send_cmd_data(&node, 0x000001, 6, payload, 4);   /* 指令 + 数据 */
}

void app_send_data(void)
{
    uint8_t raw[16] = {0};
    if (fccf_busy(&node)) return;
    fccf_send_data(&node, 0x000001, raw, 16);             /* 裸数据 */
}
```

---

## 配置：`fccf_config`

用 `fccf_config_default()` 拿默认值（`crc = true`、`echo = true`、10 ms / 50 ms / 100 ms），再改需要的字段。

| 字段 | 类型 | 默认 | 说明 |
| --- | --- | --- | --- |
| `addr` | `uint32_t` | `0` | 本机地址 `1..0xFFFE`；`0` = 不启用地址 |
| `dst` | `uint32_t` | `0` | 默认对端地址；发送时 `dst` 传 0 则用它 |
| `crc` | `bool` | `true` | 带校验：`len_size=4` 用 CRC32，否则 CRC16 |
| `echo` | `bool` | `true` | 请求是否要求指令回显 |
| `require_crc` | `bool` | `false` | 严格模式：只接受带 CRC 的帧；`crc = false` 时强制关闭 |
| `timeout_ms` | `uint32_t` | `10` | 单轮超时；`0` 取默认 |
| `retry_budget_ms` | `uint32_t` | `50` | 事务总预算；`0` 取默认，小于 `timeout_ms` 会被抬高 |
| `frame_idle_ms` | `uint32_t` | `100` | 半帧静默超时；`0` = 关闭 |
| `resync_tries` | `uint32_t` | `4` | 坏帧内最多重同步几次；`0` = 关闭救帧 |
| `tx_buf` / `tx_cap` | `uint8_t *` / `uint32_t` | — | **必填**；同时用作重发副本，至少 `FCCF_TX_MIN`(6) |
| `rx_buf` / `rx_cap` | `uint8_t *` / `uint32_t` | — | **必填**；需容纳最长一帧，至少 `FCCF_RX_MIN`(4) |
| `dup_buf` / `dup_cap` | `uint8_t *` / `uint32_t` | `NULL` | 可选；给了才启用重发去重（只配一半视为不去重） |
| `write` | `fccf_write_fn` | `NULL` | **必填**；`void (*)(void *ctx, const uint8_t *data, uint32_t len)` |
| `ctx` | `void *` | `NULL` | 透传给 `write` |

帧最长 = `2 + 3(目标) + 3(源) + 4(指令) + 4(长度) + 数据 + 2(CRC)`，按最大数据长度 + 18 预留即可。

---

## 接口

### 初始化

```c
fccf_status fccf_init(fccf *n, const fccf_config *cfg);
```

`n`、`cfg`、`tx_buf`、`rx_buf` 任一为空返回 `FCCF_BAD_ARG`；`addr > 0xFFFE` 同样；
缓冲小于 `FCCF_TX_MIN` / `FCCF_RX_MIN` 也返回 `FCCF_BAD_ARG`（不留下半初始化的实例）。
会 `memset` 整个实例——**同时清空所有绑定**，可重复调用做复位（丢弃在途事务与半截帧）。

### 接收处理绑定

```c
fccf_status fccf_bind_cmd     (fccf *n, uint32_t cmd, fccf_cmd_fn fn, void *user);
fccf_status fccf_bind_cmd_data(fccf *n, uint32_t cmd, fccf_cmd_fn fn, void *user);
fccf_status fccf_bind_data    (fccf *n, fccf_data_fn fn, void *user);
fccf_status fccf_bind_reply   (fccf *n, fccf_reply_fn fn, void *user);
fccf_status fccf_bind_error   (fccf *n, uint8_t code, fccf_error_fn fn, void *user);
```

| 绑定 | 触发条件 | `user` |
| --- | --- | --- |
| `fccf_bind_cmd(cmd, …)` | 该指令号，帧内**没有**数据域 | 该指令的上下文指针 |
| `fccf_bind_cmd_data(cmd, …)` | 该指令号，帧内**有**数据域 | 该指令的上下文指针（可与上一条不同） |
| `fccf_bind_data(…)` | 无指令字段的数据帧 | 数据处理的上下文 |
| `fccf_bind_reply(…)` | 本机事务收到匹配应答 | 应答处理的上下文 |
| `fccf_bind_error(code, …)` | 指定错误码；`FCCF_ERR_ANY` 兜底 | 错误处理的上下文 |

**查找规则**：有数据先查「指令+数据」表，无数据先查「指令」表，未命中再退回另一张表；
两张都没有 → 自动回 `FCCF_ERR_UNKNOWN_CMD`（`0x01`）。所以一条指令只绑一张表也能覆盖两种帧。

**槽位**：两张指令表各 `FCCF_CMD_SLOTS`（默认 12），错误表 `FCCF_ERR_SLOTS`（默认 6）。
在 `#include "fccf.h"` 之前定义同名宏即可调整。同号重复绑定是覆盖，不占新槽；表满返回 `FCCF_NO_SPACE`。

**回调签名**：

```c
typedef void (*fccf_cmd_fn)  (fccf *n, const fccf_frame *req, fccf_response *resp, void *user);
typedef void (*fccf_data_fn) (fccf *n, const fccf_frame *f, void *user);
typedef void (*fccf_reply_fn)(fccf *n, const fccf_frame *f, void *user);
typedef void (*fccf_error_fn)(fccf *n, uint8_t code, void *user);
```

**指令回调怎么应答**：填 `resp->code`（协议错误码），`resp->data` 放错误码**之后**的附加数据。
库会把 `code` 写在数据域首字节，并按请求的 `echo` 位决定回显应答还是 `"OK"` / `"ER"`。
没有失败原因时保持 `FCCF_ERR_NONE`；库对每条指令都会回一个应答，没有"不应答"模式。

### 发送

```c
fccf_status fccf_send_cmd     (fccf *n, uint32_t dst, uint32_t cmd);
fccf_status fccf_send_cmd_data(fccf *n, uint32_t dst, uint32_t cmd, const void *data, uint32_t len);
fccf_status fccf_send_data    (fccf *n, uint32_t dst, const void *data, uint32_t len);
```

| 接口 | 帧内容 | 编码示例 |
| --- | --- | --- |
| `fccf_send_cmd(n, dst, 5)` | 只有指令，不含长度字段 | `AF 24 05` |
| `fccf_send_cmd_data(n, dst, 5, d, 4)` | 指令 + 数据 | `AF 25 05 04 01 02 03 04` |
| `fccf_send_data(n, dst, d, 4)` | 裸数据，无指令字段 | `AF 01 04 01 02 03 04` |

- `fccf_send_cmd` 的 `cmd` 必须非 0（否则 `FCCF_BAD_ARG`）；要发无指令帧用 `fccf_send_data`。
- `dst` 传 0 → 用 `cfg.dst`；两者都 0 → 帧不带地址段（多节点总线慎用）。
- 字段宽度自动选择：指令 `0`→不出现、`≤0xFF`→1 字节、`≤0xFFFF`→2 字节、否则 4 字节；数据长度同理。
- 成功时**立即调用一次 `write`** 发出首帧。之后必须持续 `fccf_poll` 才会重发与判超时。

### 接收与驱动

```c
int  fccf_feed(fccf *n, const uint8_t *data, uint32_t len);  /* 返回本次收齐的帧数 */
void fccf_poll(fccf *n, uint32_t now_ms);                    /* 建议 1 ms 一次 */
void fccf_stats_get(const fccf *n, fccf_stats *out);         /* 抗干扰统计快照 */
```

- `feed` 可以喂半帧、多帧、拆开喂；帧外字节自动丢弃并重新同步。
- 长度一解出来就检查能否装进 `rx_cap`，装不下立刻判坏帧——不会被噪声声明的超大长度吞掉后续真帧。
- 坏帧先尝试**重同步**：从帧头之后找下一个 `0xAF` 重放，救出夹在坏帧里的真帧。
- 一次 `feed` 内最多上报一次 `FCCF_ERR_FRAME`，噪声不会刷爆回调。
- 回调（含 `write`）里重入 `feed` / `poll` 会被忽略，返回 0，解析状态不受影响。
- `poll` 用单调递增的毫秒计数（`HAL_GetTick()` 即可），回绕由无符号差值处理。
- 控制字节为 `0x00` 的 `AF 00` 是无效帧：不触发回调、不应答、不报错、不计数，直接丢弃。
- 数据域按长度拷贝，不做帧头扫描；数据里的 `0xAF` 不会切帧。
- `poll` 还负责丢弃半帧：断流超过 `frame_idle_ms` 的残帧会被清掉并计入 `drop`。
- 默认参数：`t=0` 首发，`t=10/20/30/40` 各重发一次，`t=50` 判超时并触发 `FCCF_ERR_TIMEOUT` 绑定。

```c
fccf_stats st;
fccf_stats_get(&node, &st);
/* st.frames 收齐的帧; st.bad 结构/CRC 错; st.drop 超长或半帧超时; st.resync 重同步次数 */
```

### 帧长预判

```c
int fccf_frame_len(const uint8_t *data, uint32_t len);  /* 整帧字节数, -1 表示未知 */
```

按「已经收到了 `data` 这 `len` 个字节的前缀」推算整帧一共该有多少字节（含帧头与 CRC）。
纯函数，不依赖 `fccf` 实例、不读也不改解析状态，适合在串口中断里判断"这帧收完没有"。

```c
static uint8_t rx[256];
static uint32_t rx_len;

/* USART 中断: 只判断"收满了没有", 解析留给主循环 */
void USART1_IRQHandler(void)
{
    if (rx_len >= sizeof(rx)) rx_len = 0;   /* 缓冲满仍无完整帧: 丢弃重来 */
    rx[rx_len++] = uart_read_byte();

    int total = fccf_frame_len(rx, rx_len);
    if (total > 0 && rx_len == (uint32_t)total) {
        fccf_feed(&node, rx, rx_len);       /* 也可只置标志, 主循环里 feed */
        rx_len = 0;
    }
}
```

- 长度域收全后，即使数据还没到也能给出目标长度，可用来提前拒绝超长帧。
- **`-1` 同时表示"还没收全"和"非法"**，不要拿它判断坏帧——坏帧由 `feed` 通过错误绑定上报 `FCCF_ERR_FRAME`。
- 不做 CRC 校验，也不判断是否发给本机。

```c
fccf_frame_len((const uint8_t *)"\xAF\x05\x01\xFF", 4);  /* 259: 2+1指令+1长度+255数据 */
fccf_frame_len((const uint8_t *)"\xAF\x41", 2);          /* -1: 声明了长度域但还没收到 */
```

### 事务

```c
bool fccf_busy(const fccf *n);   /* 是否有在途事务 */
void fccf_abort(fccf *n);        /* 放弃在途事务, 不触发错误回调 */
```

---

## 返回值

| 值 | 含义 |
| --- | --- |
| `FCCF_OK` (0) | 成功 |
| `FCCF_BAD_ARG` (-1) | 参数非法（`cmd == 0`、`data` 为空但 `len > 0`、地址越界、空回调） |
| `FCCF_NO_SPACE` (-2) | `tx_buf` 放不下这一帧，或绑定表已满 |
| `FCCF_TX_BUSY` (-3) | 已有在途事务 |
| `FCCF_NO_WRITE` (-4) | 没配 `write` 回调 |
| `FCCF_DISABLED` (-5) | 请求了被编译期裁剪掉的功能（`LONG=0` 且数据 > 65535） |

协议错误码（`FCCF_ERR_*`，见 `src/fccf_def.h`）走应答数据域或错误绑定，不占用上面的返回码。

---

## 常量（`src/fccf_def.h`）

| 宏 | 值 | 说明 |
| --- | --- | --- |
| `FCCF_HEAD_FLAG` | `0xAF` | 帧头 |
| `FCCF_CTRL_M_S` / `FCCF_CTRL_CRC` / `FCCF_CTRL_ECHO` / `FCCF_CTRL_ADDR_EN` | bit7 / 6 / 5 / 4 | 控制字节标志位 |
| `FCCF_USER_POS` / `FCCF_LEN_POS` | 2 / 0 | 指令宽度、长度宽度的位置 |
| `FCCF_ADDR_BYTES` / `FCCF_ADDR_MAX` / `FCCF_ADDR_RESERVED` | 2 / `0xFFFE` / `0xFFFF` | 地址固定 2 字节小端 |
| `FCCF_TIMEOUT_MS` / `FCCF_RETRY_BUDGET_MS` / `FCCF_RETRY_MAX` / `FCCF_DEDUP_MS` | 10 / 50 / 4 / 60 | 超时与去重 |
| `FCCF_FRAME_IDLE_MS` / `FCCF_RESYNC_TRIES` / `FCCF_RX_MIN` / `FCCF_TX_MIN` | 100 / 4 / 4 / 6 | 抗干扰：半帧超时 / 重同步上限 / 缓冲下限 |
| `FCCF_ERR_*` / `FCCF_ERR_ANY` | — | 应答错误码 / 错误兜底绑定 |
| `FCCF_FEAT_ADDR` / `SRC` / `ECHO` / `CRC16` / `CRC32` / `LONG` | 全 1 | 功能裁剪开关，编译期 `-D` 覆盖为 0 |

`fccf.h` 里另有绑定表容量：`FCCF_CMD_SLOTS`（12）、`FCCF_ERR_SLOTS`（6）。


## 功能裁剪（C）

6 个开关默认全开，帧格式不变；关闭后收到对应控制位上报 `FCCF_ERR_UNSUPPORTED`（`0x12`），
发送侧自动降级（仅超长数据被裁时返回硬错误）。完整语义见 [../README.md#功能裁剪](../README.md#功能裁剪)。

开关是 `fccf_def.h` 里的 `#ifndef` 宏，编译前用 `-D` 覆盖：`FCCF_FEAT_ADDR` / `FCCF_FEAT_SRC` / `FCCF_FEAT_ECHO` / `FCCF_FEAT_CRC16` / `FCCF_FEAT_CRC32` / `FCCF_FEAT_LONG`。关闭 CRC 的模块用 `#if` 去掉查表与函数，确实减小产物。

```bash
cc -std=c99 -Wall -Wextra -DFCCF_FEAT_CRC32=0 -DFCCF_FEAT_LONG=0 -I../src trim_test.c ../src/fccf.c ../src/crc.c -o trim_test
./trim_test
```


---

## 测试

```bash
make -C c/test run        # 编译并运行
```

或不用 make：

```bash
cd c/test
cc -std=c99 -Wall -Wextra -I../src crc_test.c ../src/crc.c -o crc_test && ./crc_test
cc -std=c99 -Wall -Wextra -I../src fccf_test.c ../src/fccf.c ../src/crc.c -o fccf_test && ./fccf_test
```

用例清单与排错见 [../docs/TESTING.md](../docs/TESTING.md)。

---

## 集成时注意

1. **`tx_buf` 会被复用**：重发、下一次编码都会覆盖它。用 DMA 发送时必须等 DMA 完成再返回，
   或改用双缓冲，否则线上会出现半截帧。
2. **`poll` 必须周期性调用**，否则不会重发、也不会报超时。周期建议 ≤ `timeout_ms / 2`。
3. **单工事务**：同一时刻只允许一个在途请求，第二次发送返回 `FCCF_TX_BUSY`。
4. **回调里可以发帧**（会独占 `pending`，库会跳过自动应答），但**不要重入 `feed` / `poll`**：
   重入会被忽略（返回 0），不会改写解析状态。需要主动上报时也可以置标志，回主循环再发。
5. **`addr = 0` 的节点不做地址过滤**，会接收所有无地址帧；多节点总线上每个节点地址必须唯一且非 0。
6. 主从两端 `crc` / `echo` 配置要一致；混挂老固件时主机需能接受 `"OK"` / `"ER"` 应答。
7. 串口波特率建议 ≥ 115200。9600 下单帧传输时间已超过 10 ms 单轮超时。
8. **总线上有别的数据时打开 `cfg.require_crc`**：否则 `AF 24 05` 这类 3 字节组合会被当成合法帧。
   同时确认 `frame_idle_ms` 大于最长帧的传输时间（低波特率要放大）。
   `resync_tries = 0` 可关掉"从坏帧里找 `0xAF` 救帧"，代价是救不回夹在坏帧里的真帧。
9. **绑定表是实例内的静态数组**：`fccf` 结构体会因此变大（默认约 12×2 条指令绑定 + 6 条错误绑定），
   内存紧的 MCU 可以把 `FCCF_CMD_SLOTS` / `FCCF_ERR_SLOTS` 调小。
