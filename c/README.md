# C 实现（v0.9）

FCCF v0.9 的 C99 实现，零依赖，可用在任何有 C99 编译器的平台（MCU / Linux / Windows）。
帧头 `AF 55`，双控制字节（`proto_ctrl` / `cmd_ctrl`），支持一对一链路、单地址多从机总线、
双地址交换设备三种用法。完整协议语义见 [../README.md](../README.md)。

| 文件 | 作用 |
| --- | --- |
| `src/fccf.h` | 对外接口：配置、帧、绑定、事务、发送与接收 |
| `src/fccf.c` | 编码、解码状态机、地址过滤、应答、去重、重发 |
| `src/fccf_def.h` | 控制位、错误码、超时与裁剪宏（纯宏，无类型） |
| `src/crc.h` / `src/crc.c` | CRC16-Modbus 查表实现 + CRC32-ISO-HDLC |

加入工程只需要编译 `fccf.c` 和 `crc.c` 两个文件：

```bash
cc -std=c99 -I c/src app.c c/src/fccf.c c/src/crc.c -o app
```

---

## 快速开始

同一份代码既可以从机也可以主机，角色由调用哪些 API 决定。

```c
#include <stddef.h>   /* NULL */
#include "fccf.h"

static uint8_t tx_buf[192], rx_buf[192], dup_buf[64];
static fccf node;

/* 1. 发送出口：把字节写到串口 */
static void uart_write(void *ctx, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    uart_send(data, len);
}

/* 2. 从机处理函数：键 = cmd_ctrl 整字节；req->user 是可变定宽数据
 *    返回 0 表示成功；返回非 0 错误码由库自动组错误帧。 */
static uint8_t on_read(fccf *n, const fccf_frame *req,
                       fccf_response *resp, void *ctx)
{
    (void)n; (void)ctx;
    if (req->len != 4)
        return FCCF_ERR_LENGTH;

    resp->cmd_ctrl = 0x14;          /* 应答格式可与请求不同：1B user + 1B len */
    resp->user     = req->user;
    resp->data     = "\x01\x02\x03\x04";
    resp->len      = 4;
    return FCCF_ERR_NONE;
}

/* 3. 主机应答回调：按回传值配对，f->echo_value 是本事务的键 */
static void on_reply(fccf *n, const fccf_frame *f, void *ctx)
{
    (void)n; (void)ctx;
    /* f->user / f->data / f->len 是应答内容 */
}

/* 4. 本地错误：坏帧 / 超时 / 收到的错误帧 / 裁剪不支持 */
static void on_error(fccf *n, uint8_t code, void *ctx)
{
    (void)n; (void)ctx; (void)code;
}

void app_init(void)
{
    fccf_config cfg = fccf_config_default();

    cfg.addr    = 0x00A5;           /* 从机地址；纯主机可保持 0 */
    cfg.dst     = 0x00A5;           /* 默认目标，发送时 dst 传 0 用它 */
    cfg.tx_buf  = tx_buf;  cfg.tx_cap  = sizeof(tx_buf);
    cfg.rx_buf  = rx_buf;  cfg.rx_cap  = sizeof(rx_buf);
    cfg.dup_buf = dup_buf; cfg.dup_cap = sizeof(dup_buf);   /* 可选：从机去重 */
    cfg.write   = uart_write;

    fccf_init(&node, &cfg);

    fccf_bind(&node, 0x10, on_read, NULL);           /* 1B user、无数据 */
    fccf_bind(&node, 0x14, on_read, NULL);           /* 1B user、带数据 */
    fccf_bind_error(&node, FCCF_ERR_ANY, on_error, NULL);
}

void app_loop(void)                     /* 主循环，或 1 ms 定时任务 */
{
    uint8_t buf[32];
    uint32_t n = uart_read(buf, sizeof(buf));

    if (n) fccf_feed(&node, buf, n);
    fccf_poll(&node, now_ms());         /* 驱动 10 ms 重发与 50 ms 超时 */
}

/* 主机：向总线上的 A5 发请求，事务键 0x1234 */
void app_request(void)
{
    fccf_request(&node, 0x00A5,
                 FCCF_PROTO_ECHO,       /* 必须打开回传位 */
                 0x90, 5,               /* 单地址总线：addr 2B + user 1B */
                 0x1234,                /* 回传值，事务唯一键 */
                 NULL, 0, on_reply, NULL);
}

/* 从机/主机都可以发一次性帧：不建事务、不重发 */
void app_send_once(void)
{
    fccf_send(&node, 0x00A5, FCCF_PROTO_ECHO, 0x10, 5, 0x1235, NULL, 0);
}
```

单地址总线上的最小请求帧（从机地址 `A5 00`，1 字节 user=5）：

```
AF 55 20 90 34 12 A5 00 05
       │  │  │     │     └ user = 5
       │  │  │     └ 目标从机地址 0x00A5
       │  │  └ 回传值 0x1234
       │  └ cmd_ctrl=0x90：addr 2B + user 1B
       └ proto_ctrl=0x20：echo=1，单地址模式
```

---

## 配置：`fccf_config`

`fccf_config_default()` 只填超时相关默认值，其余字段为 0，**缓冲必须自己填**；
`write` 未配置也能初始化，但发送会返回 `FCCF_NO_WRITE`。
CRC 与回传不在这里配置——它们属于每帧的 `proto_ctrl`，由发送调用显式指定。

| 字段 | 类型 | 默认 | 说明 |
| --- | --- | --- | --- |
| `addr` | `uint32_t` | `0` | 本机地址 `1..0xFFFFFFFE`；`0` = 不启用地址。从机收带地址帧时必须非 0 |
| `dst` | `uint32_t` | `0` | 默认目标地址；`send` / `request` 的 `dst` 传 0 时用它 |
| `require_crc` | `bool` | `false` | 严格模式：只接受带 CRC 的帧，无 CRC 的候选帧直接判坏 |
| `timeout_ms` | `uint32_t` | `10` | 单轮超时；`0` 取默认 |
| `retry_budget_ms` | `uint32_t` | `50` | 事务总预算；`0` 取默认，小于 `timeout_ms` 会被抬高 |
| `frame_idle_ms` | `uint32_t` | `100` | 半帧静默超时；`0` = 关闭 |
| `resync_tries` | `uint32_t` | `4` | 单个坏帧内最多重同步几次；`0` = 关闭救帧 |
| `tx_buf` / `tx_cap` | `uint8_t *` / `uint32_t` | — | **必填**；同时用作重发副本，至少 `FCCF_TX_MIN`(6) |
| `rx_buf` / `rx_cap` | `uint8_t *` / `uint32_t` | — | **必填**；需容纳最长一帧，至少 `FCCF_RX_MIN`(4) |
| `dup_buf` / `dup_cap` | `uint8_t *` / `uint32_t` | `NULL` | 可选；给了才启用从机重发去重（只配一半视为不去重） |
| `write` | `fccf_write_fn` | `NULL` | 发送必填；未配时发送返回 `FCCF_NO_WRITE`。签名 `void (*)(void *ctx, const uint8_t *data, uint32_t len)` |
| `ctx` | `void *` | `NULL` | 透传给 `write` |

最长帧 = `2(帧头) + 2(控制) + 2(回传) + 8(双地址) + 4(user) + 4(长度) + 数据 + 4(CRC32)`，
即数据长度 + 26。按实际最大数据长度预留即可。

`fccf_init` 会校验 `addr` / `dst ≤ 0xFFFFFFFE`、`tx_buf` / `rx_buf` 指针与容量下限；
不要求 `write` 已配置（未配置时发送返回 `FCCF_NO_WRITE`）。
校验失败直接返回 `FCCF_BAD_ARG`，不会留下半初始化实例。成功后整个实例被 `memset`，
**绑定表与在途事务一并清空**，可重复调用做复位。

---

## 接口

### 初始化

```c
fccf_config fccf_config_default(void);
fccf_status fccf_init(fccf *n, const fccf_config *cfg);
```

### 从机绑定

```c
fccf_status fccf_bind(fccf *n, uint8_t cmd_ctrl, fccf_cmd_fn fn, void *ctx);
fccf_status fccf_bind_error(fccf *n, uint8_t code, fccf_error_fn fn, void *ctx);
```

**绑定键只有 `cmd_ctrl` 整字节，精确匹配，没有退路。**
`proto_ctrl`、地址、回传、`user` 都不参与匹配：

- `cmd_ctrl=0x10` 与 `cmd_ctrl=0x20` 是两个不同命令；
- 同一个 `cmd_ctrl` 下，带 CRC / 不带 CRC、带回传 / 不带回传、不同地址、**任意 `user` 值**的帧
  都进同一个处理函数；
- `user` 是由 `cmd_ctrl.user_size` 声明宽度的定宽短数据，逐帧可变（序号、子类型、寄存器偏移等），
  处理函数从 `req->user` 取值自行解释。

绑定前会检查：

- `cmd_ctrl` 的保留位（bit1:0）必须为 0；
- `fn` 不能为空。

同一个 `cmd_ctrl` 重复绑定是覆盖，不占新槽（因此 `user` 不能用来区分命令——想区分就换 `cmd_ctrl`）；
槽位满返回 `FCCF_NO_SPACE`（默认 `FCCF_BIND_SLOTS=12`）。
错误绑定用 `FCCF_ERR_ANY`（`0xFF`）兜底，槽位 `FCCF_ERR_SLOTS=6`。

**回调签名**：

```c
typedef uint8_t (*fccf_cmd_fn)  (fccf *n, const fccf_frame *req,
                                 fccf_response *resp, void *ctx);
typedef void    (*fccf_reply_fn)(fccf *n, const fccf_frame *f, void *ctx);
typedef void    (*fccf_error_fn)(fccf *n, uint8_t code, void *ctx);
```

**收到的帧与应答结构**：

```c
typedef struct {
    uint8_t  proto_ctrl;   /* 协议公共位：m_s / crc / echo / type */
    uint8_t  cmd_ctrl;     /* 命令身份：addr/user/len 宽度，全字节精确匹配 */
    uint32_t src;          /* 双地址模式的源地址，否则 0 */
    uint32_t dst;          /* 单地址模式为从机地址；双地址模式为目标地址 */
    uint32_t user;         /* 定宽短数据，可逐帧变化，不参与匹配；错误帧里是 2 字节错误码 */
    uint16_t echo_value;   /* 回传值，事务键 */
    bool     echo;         /* 帧内是否带回传字段 */
    bool     is_error;     /* type=1 */
    const uint8_t *data;   /* 指向 rx_buf，仅在回调期间有效 */
    uint32_t len;          /* 数据域字节数 */
} fccf_frame;

typedef struct {
    uint8_t     cmd_ctrl;  /* 0 = 沿用请求的 cmd_ctrl */
    uint32_t    user;
    const void *data;
    uint32_t    len;
} fccf_response;
```

`req->data` 指进 `rx_buf`，回调返回后即失效；需要保留请自行拷贝。

**从机处理函数怎么应答**：

- 返回 `FCCF_ERR_NONE`（0）：库发成功应答（`type=0`），使用 `resp` 里的内容；
- 返回非 0：库发错误帧（`type=1`），错误码写进固定 2 字节 `user`，`resp` 内容被忽略；
- `resp->cmd_ctrl = 0` 表示沿用请求的 `cmd_ctrl`；非 0 则按新格式决定应答字段宽度；
- `resp->data` / `resp->len` 是数据域，`resp->user` 是应答定宽短数据；
- 若 `resp->len` 或 `resp->user` 放不进应答 `cmd_ctrl` 声明的宽度，库自动改发
  `FCCF_ERR_LENGTH` 错误帧，不会截断。

库对每条命中绑定、地址匹配的请求**都会回一帧**，没有“不应答”模式。

### 发送

```c
fccf_status fccf_send(fccf *n, uint32_t dst,
                      uint8_t proto_ctrl, uint8_t cmd_ctrl, uint32_t user,
                      uint16_t echo_value,
                      const void *data, uint32_t len);

fccf_status fccf_request(fccf *n, uint32_t dst,
                         uint8_t proto_ctrl, uint8_t cmd_ctrl, uint32_t user,
                         uint16_t echo_value,
                         const void *data, uint32_t len,
                         fccf_reply_fn on_resp, void *ctx);
```

| 参数 | 说明 |
| --- | --- |
| `dst` | 目标地址；传 0 用 `cfg.dst` |
| `proto_ctrl` | 由调用方组合 `FCCF_PROTO_M_S` / `FCCF_PROTO_CRC` / `FCCF_PROTO_ECHO`；`type` 与保留位必须为 0 |
| `cmd_ctrl` | 完整命令格式：地址 / user / 长度字段宽度，它本身就是绑定键 |
| `user` | 定宽可变的短数据，必须放进 `cmd_ctrl.user_size`；不参与绑定，收方从 `req->user` 取 |
| `echo_value` | 2 字节回传值；仅 `proto_ctrl` 带 `ECHO` 时上线 |
| `data` / `len` | 数据域；`len` 必须放进 `cmd_ctrl.len_size`，`len_size=0` 时只能为 0 |

- `fccf_send`：只发一帧，不建事务、不重发、不判超时。可以带 `ECHO` 位，但没人替它配对。
- `fccf_request`：建事务，必须带 `FCCF_PROTO_ECHO` 且 `on_resp` 非空，否则 `FCCF_BAD_ARG`。
  事务键是 16 位 `echo_value`，**同一实例内重复的回传值返回 `FCCF_TX_BUSY`**。
- 单地址总线（`addr_size != 0` 且 `m_s=0`）强制串行：只要有在途事务，新的发送返回 `FCCF_TX_BUSY`，
  避免多从机同时应答把字节流叠在一起。
- 双地址交换模式（`m_s=1`）允许并行登记多个事务，由交换设备保证同一时刻只桥接一条从机链路。
- `m_s=1` 要求 `addr_size != 0` 且 `cfg.addr != 0`（要有源地址），否则 `FCCF_BAD_ARG`。
- `addr_size=0` 的点对点直连不做串行限制，可以并行登记多个事务（保持原一对一用法）。
- **重发会按保存的参数重新编码**，所以 `data` 必须在事务结束前保持有效，不能传栈上临时缓冲。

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

常用 `proto_ctrl` 组合：

| 组合 | 值 | 用途 |
| --- | --- | --- |
| `FCCF_PROTO_ECHO` | `0x20` | 点对点 / 单地址总线，带回传 |
| `FCCF_PROTO_ECHO \| FCCF_PROTO_CRC` | `0x60` | 同上，加 CRC16 |
| `FCCF_PROTO_M_S \| FCCF_PROTO_ECHO` | `0xA0` | 双地址交换设备，带回传 |
| `FCCF_PROTO_M_S \| FCCF_PROTO_ECHO \| FCCF_PROTO_CRC` | `0xE0` | 双地址 + 回传 + CRC |

### 接收与驱动

```c
int  fccf_feed(fccf *n, const uint8_t *data, uint32_t len);  /* 返回本次收齐的帧数 */
void fccf_poll(fccf *n, uint32_t now_ms);                    /* 建议 1 ms 一次 */
void fccf_stats_get(const fccf *n, fccf_stats *out);
```

- `feed` 可以喂半帧、多帧、拆开喂；帧外字节自动丢弃并重新搜索 `AF 55`。
- 长度域一解出就检查能否装进 `rx_cap`，装不下立刻判坏帧，不会被噪声声明的超大长度吞掉后续真帧。
- 坏帧先尝试重同步：从帧头之后找下一个 `AF 55` 重放，救出夹在坏帧里的真帧。
- 一次 `feed` 内最多上报一次 `FCCF_ERR_FRAME`；`FCCF_ERR_UNSUPPORTED` 同理。
- 回调（含 `write`）里重入 `feed` / `poll` 会被忽略，解析状态不被改写。
- `poll` 用单调递增的毫秒计数（`HAL_GetTick()` 即可），回绕由无符号差值处理。
- `poll` 还负责丢弃半帧：断流超过 `frame_idle_ms` 的残帧被清掉并计入 `drop`。
- 默认参数：`t=0` 首发，`t=10/20/30/40` 各重发一次，`t=50` 判超时并触发 `FCCF_ERR_TIMEOUT`。

```c
typedef struct {
    uint32_t frames;      /* 收齐的帧 */
    uint32_t bad;         /* 结构 / CRC 错 */
    uint32_t drop;        /* 超长或半帧超时 */
    uint32_t resync;      /* 重同步次数 */
    uint32_t unsupported; /* 命中被裁剪功能 */
} fccf_stats;
```

### 帧长预判

```c
int fccf_frame_len(const uint8_t *data, uint32_t len);  /* 整帧字节数，-1 表示未知 */
```

按“已经收到了这 `len` 个字节的前缀”推算整帧长度（含帧头与 CRC）。纯函数，不依赖实例，
适合在串口中断里判断“这帧收完没有”。

```c
static uint8_t rx[256];
static uint32_t rx_len;

void USART1_IRQHandler(void)
{
    rx[rx_len++] = uart_read_byte();
    int total = fccf_frame_len(rx, rx_len);
    if (total > 0 && rx_len == (uint32_t)total) {
        fccf_feed(&node, rx, rx_len);   /* 也可只置标志，主循环里 feed */
        rx_len = 0;
    }
    if (rx_len >= sizeof(rx)) rx_len = 0;
}
```

- 长度域收全后，即使数据还没到也能给出目标长度，可用来提前拒绝超长帧。
- **`-1` 同时表示“还没收全”和“非法”**，不要拿它判断坏帧；坏帧由 `feed` 通过错误绑定上报。
- 会检查保留位、被裁剪功能、`m_s=1` 但 `addr_size=0` 等非法组合，但不校验 CRC，也不判断是否发给本机。

```c
fccf_frame_len((const uint8_t *)"\xAF\x55\x20\x14\x34\x12\x05\x04", 8);  /* 12: 2+2+2+1+1+4 */
fccf_frame_len((const uint8_t *)"\xAF\x55\x80\x10", 4);                  /* -1: m_s=1 但 addr_size=0 */
```

### 事务

```c
bool fccf_busy(const fccf *n);                     /* 是否有在途事务 */
void fccf_abort(fccf *n);                          /* 放弃全部在途事务，不报错 */
void fccf_abort_req(fccf *n, uint16_t echo_value); /* 放弃指定回传值的事务 */
```

事务由回传值唯一标识。应答到达时库先按 `echo_value` 认领事务，再决定走响应回调还是错误回调。
**这一步发生在从机地址过滤之前**——单地址总线模式下，应答里的地址是从机自身地址，
不是主机地址，主机不能拿它做地址过滤。

### 地址模式与角色

| 场景 | `proto_ctrl.m_s` | `cmd_ctrl.addr_size` | 本机 `cfg.addr` | 行为 |
| --- | --- | --- | --- | --- |
| 点对点直连 | 0 | 0 | 任意 | 不做地址过滤，帧内无地址 |
| 单地址总线（从机） | 0 | 1/2/4 | **必须非 0** | `dst != cfg.addr` 静默丢弃 |
| 双地址交换（从机） | 1 | 1/2/4 | **必须非 0** | 同样比较目标地址，防止误桥接 |
| 单地址总线（主机） | 0 | 1/2/4 | 可为 0 | 只按回传值认领应答，不比对地址 |

地址不匹配是“无响应”，不是错误：从机不应答、不回错误帧、不触发错误回调，
主机只能靠 10 ms 超时重发、50 ms 预算用尽后报 `FCCF_ERR_TIMEOUT`。

`cfg.addr = 0` 的节点收到带地址的帧会直接丢弃（`n->addr_size && cfg.addr == 0` 分支），
所以从机要收地址命令，必须配自己的地址。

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

主机收到错误帧后按回传值结束事务，只触发错误回调，不进 `fccf_reply_fn`。
错误码清单见 [../README.md#错误码](../README.md#错误码)；C 侧宏在 `src/fccf_def.h`。

---

## 返回值

| 值 | 含义 |
| --- | --- |
| `FCCF_OK` (0) | 成功 |
| `FCCF_BAD_ARG` (-1) | 参数非法（保留位非 0、`user`/`len` 放不进声明宽度、`request` 未开 echo、`m_s=1` 缺地址等） |
| `FCCF_NO_SPACE` (-2) | `tx_buf` 放不下这一帧，或绑定表 / 事务表已满 |
| `FCCF_TX_BUSY` (-3) | 同回传值已有在途事务，或单地址总线已有在途事务 |
| `FCCF_NO_WRITE` (-4) | 没配 `write` 回调 |
| `FCCF_DISABLED` (-5) | 请求了被编译期裁剪掉且无法降级的功能（典型：`LONG=0` 时用 4 字节长度字段） |

协议错误码（`FCCF_ERR_*`）走错误帧或错误绑定，不占用上面的返回码。

---

## 常量与容量（`src/fccf_def.h` / `src/fccf.h`）

| 宏 | 值 | 说明 |
| --- | --- | --- |
| `FCCF_HEAD1` / `FCCF_HEAD2` | `0xAF` / `0x55` | 双字节帧头 |
| `FCCF_PROTO_M_S` / `CRC` / `ECHO` / `TYPE` | bit7 / 6 / 5 / 4 | `proto_ctrl` 标志位 |
| `FCCF_CMD_ADDR_POS` / `USER_POS` / `LEN_POS` | 6 / 4 / 2 | `cmd_ctrl` 三个宽度字段的位置 |
| `FCCF_ADDR_MAX` / `FCCF_ADDR_RESERVED` | `0xFFFFFFFE` / `0xFFFFFFFF` | 可分配地址上限 / 保留值 |
| `FCCF_TIMEOUT_MS` / `RETRY_BUDGET_MS` / `RETRY_MAX` / `DEDUP_MS` | 10 / 50 / 4 / 60 | 超时、预算、重发次数、去重窗口 |
| `FCCF_FRAME_IDLE_MS` / `RESYNC_TRIES` / `RX_MIN` / `TX_MIN` | 100 / 4 / 4 / 6 | 抗干扰参数与缓冲下限 |
| `FCCF_ERR_*` / `FCCF_ERR_ANY` | — | 应答错误码 / 错误绑定兜底 |
| `FCCF_FEAT_ADDR` / `SRC` / `ECHO` / `CRC16` / `CRC32` / `LONG` | 全 1 | 编译期裁剪开关 |
| `FCCF_BIND_SLOTS` | 12 | 从机绑定表槽位 |
| `FCCF_REQ_SLOTS` | 8 | 主机在途事务表槽位 |
| `FCCF_ERR_SLOTS` | 6 | 错误绑定表槽位 |

后三个在 `fccf.h` 里用 `#ifndef` 定义，在 `#include "fccf.h"` 之前定义同名宏即可调整。
表容量直接决定 `fccf` 结构体大小，内存紧的 MCU 可以调小。

---

## 功能裁剪（C）

6 个开关默认全开，帧格式不变；关闭后收到对应控制位上报 `FCCF_ERR_UNSUPPORTED`（`0x12`），
发送侧自动降级。完整语义见 [../README.md#功能裁剪](../README.md#功能裁剪)。

| 开关 | 关闭后发送侧 | 关闭后接收侧 |
| --- | --- | --- |
| `FCCF_FEAT_ADDR` | 清掉 `addr_size`，同时清 `m_s` | 带地址的帧判不支持 |
| `FCCF_FEAT_SRC` | 清 `m_s`，不发源地址 | `m_s=1` 的帧判不支持 |
| `FCCF_FEAT_ECHO` | 清 `echo`，不发回传值 | 带回传的帧判不支持 |
| `FCCF_FEAT_CRC16` | 改用 CRC32，否则去掉 CRC | 带 CRC 且 `len_size≠4` 判不支持 |
| `FCCF_FEAT_CRC32` | 改用 CRC16，否则去掉 CRC | 带 CRC 且 `len_size=4` 判不支持 |
| `FCCF_FEAT_LONG` | 4 字节长度字段直接返回 `FCCF_DISABLED` | 4 字节长度字段判不支持 |

```bash
cc -std=c99 -Wall -Wextra -DFCCF_FEAT_CRC32=0 -DFCCF_FEAT_LONG=0 \
   -I../src trim_test.c ../src/fccf.c ../src/crc.c -o trim_test
./trim_test
```

关闭 CRC 的模块用 `#if` 去掉查表与函数，确实减小产物。

---

## 测试

```bash
make -C c/test run        # 编译并运行 crc_test + fccf_test
```

或不用 make：

```bash
cd c/test
cc -std=c99 -Wall -Wextra -I../src crc_test.c ../src/crc.c -o crc_test && ./crc_test
cc -std=c99 -Wall -Wextra -I../src fccf_test.c ../src/fccf.c ../src/crc.c -o fccf_test && ./fccf_test
```

| 测试 | 覆盖 | 结果 |
| --- | --- | --- |
| `crc_test` | CRC16 / CRC32 标准向量与小端上线 | 6/6 |
| `fccf_test` | 编码、解码、绑定、事务、地址过滤、错误帧、重发、去重、裁剪 | **185/185** |
| `trim_test` | 9 组 `FCCF_FEAT_*` 组合，零警告 | 全通过 |

用例清单与排错见 [../docs/TESTING.md](../docs/TESTING.md)。

---

## 集成时注意

1. **`tx_buf` 会被复用**：重发、下一次编码都会覆盖它。用 DMA 发送时必须等 DMA 完成再返回，
   或改用双缓冲，否则线上会出现半截帧。
2. **`poll` 必须周期性调用**，否则不会重发、也不会报超时。周期建议 ≤ `timeout_ms / 2`。
3. **单地址总线是串行事务**：有在途请求时再次发送返回 `FCCF_TX_BUSY`。
   点对点直连（`addr_size=0`）和双地址交换模式允许并行登记。
4. **请求的 `data` 必须在事务结束前有效**：重发会重新编码，库不复制数据。
5. **回调里可以发帧**，但不要重入 `feed` / `poll`：重入会被静默忽略，不会改写解析状态。
   需要异步上报时置标志，回主循环再发。
6. **从机的 `cfg.addr` 必须非 0**，否则带地址的请求会被当成“不是给我的”丢弃。
   主机在单地址总线上可以保持 `addr=0`。
7. **`addr_size=0` 只用于点对点直连**。多从机总线必须让请求带地址，否则所有从机都会响应。
8. 收发双方 `proto_ctrl` 的 `crc` 配置要一致：对端不开 CRC 时，本机 `require_crc` 会拒收。
9. 串口波特率建议 ≥ 115200。9600 下单帧传输时间已超过 10 ms 单轮超时。
10. **总线上有别的数据时打开 `cfg.require_crc`**：否则 `AF 55 20 10 34 12 05` 这类短组合
    可能被噪声碰巧命中。同时确认 `frame_idle_ms` 大于最长帧传输时间（低波特率要放大）。
11. **去重只缓存最近一帧应答**：`dup_buf` 只保留最后一次应答，60 ms 窗口内收到逐字节相同的请求
    会直接重放它。需要连续发同一命令时，让回传值或参数带序号。
