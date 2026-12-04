# C 实现（v0.11）

FCCF v0.11 的 C99 实现，零依赖，可用在任何有 C99 编译器的平台（MCU / Linux / Windows）。
帧头 `AF 55`，双控制字节（`proto_ctrl` / `cmd_ctrl`），支持一对一链路、单地址多从机总线、
双地址交换设备三种用法。完整协议语义见 [../README.md](../README.md)。

| 文件 | 作用 |
| --- | --- |
| `src/fccf.h` | **公共层**接口：配置、帧描述、初始化、喂字节、轮询、错误通道 |
| `src/fccf_master.h` | **主机端**接口：`send` / `request` / `abort` / `busy`、应答回调 |
| `src/fccf_slave.h` | **设备端**接口：`bind` 命令回调、应答返回 |
| `src/fccf.c` | 编码、解码状态机、地址过滤、应答、去重、重传 |
| `src/fccf_def.h` | 控制位、错误码、超时与裁剪宏（纯宏，无类型） |
| `src/crc.h` / `src/crc.c` | CRC16-Modbus 查表实现 + CRC32-ISO-HDLC |

加入工程只需要编译 `fccf.c` 和 `crc.c` 两个文件：

```bash
cc -std=c99 -I c/src app.c c/src/fccf.c c/src/crc.c -o app
```

`fccf.h` 会按 `FCCF_FEAT_MASTER` / `FCCF_FEAT_SLAVE` 自动引入两张角色头，
所以 `#include "fccf.h"` 一条就够；也可以直接包含角色头（它自己会带上 `fccf.h`）。

---

## 两个控制字节

```
proto_ctrl   bit7 m_s | bit6 crc | bit5 echo | bit4:3 addr_size | bit2:0 保留
cmd_ctrl     bit7 err | bit6 rw  | bit5:4 user_size | bit3:2 len_size | bit1:0 保留
```

`proto_ctrl` 描述“帧怎么走”，**全程不变**（请求、成功应答、错误帧逐位相同）；
`cmd_ctrl` 描述“这条命令是什么”，**随请求变化**，并且是命令身份。

---

## 快速开始

一个节点只承担一种角色：设备端调 `fccf_bind` 收请求、发应答；主机调 `fccf_request`
发请求、收应答。两侧共用同一套初始化、喂字节和错误通道，读帧的解析方向由 `cfg.role` 指定。

下面把两侧调用写在一起（`FCCF_ROLE_BOTH` 的单节点演示）；实际固件按角色二选一，
关掉的那一半 API 根本不存在，误调会直接编译失败。

```c
#include <stddef.h>   /* NULL */
#include "fccf.h"     /* 公共层，自动带入主机与设备端两个头 */

static uint8_t regs[256];

/* 1. 发送出口：把字节写到串口 */
static void uart_write(void *ctx, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    uart_send(data, len);
}

/* 2. 写命令：键 = cmd_ctrl(0x10) = 1B user 的写
 *    返回 0 表示成功；返回非 0 错误码由库自动组错误帧。 */
static uint8_t on_reg_write(uint32_t user, const uint8_t *in, uint32_t in_len,
                            const uint8_t **out, uint32_t *out_len, void *ctx)
{
    (void)ctx;
    if (in_len >= 1)
        regs[user & 0x3F] = in[0];
    *out = NULL;
    *out_len = 0;
    return FCCF_ERR_NONE;
}

/* 3. 读命令：键 = cmd_ctrl(0x54) = rw=1 + 1B user + 1B 长度
 *    in 为 NULL，in_len 是主机声明的读取大小；
 *    *out_len 不得超过它，否则库回 PARAM。 */
static uint8_t on_reg_read(uint32_t user, const uint8_t *in, uint32_t in_len,
                           const uint8_t **out, uint32_t *out_len, void *ctx)
{
    (void)in; (void)in_len; (void)ctx;
    *out = &regs[user & 0x3F];
    *out_len = 4;
    return FCCF_ERR_NONE;
}

/* 4. 主机应答回调：回调本身就是事务身份，不需要再比对回传值 */
static void on_reply(uint32_t user, const uint8_t *data, uint32_t len, void *ctx)
{
    (void)ctx;
    /* user / data / len 就是应答内容 */
}

static uint8_t tx[256], rx[256], dup[64];
static fccf node;

void app_init(void)
{
    fccf_config cfg = fccf_config_default();
    cfg.addr = 0x00A5;                       /* 从机要收地址命令就必须配地址 */
    cfg.role = FCCF_ROLE_SLAVE;              /* 从机：读请求不带数据域 */
    cfg.tx_buf = tx; cfg.tx_cap = sizeof(tx);
    cfg.rx_buf = rx; cfg.rx_cap = sizeof(rx);
    cfg.dup_buf = dup; cfg.dup_cap = sizeof(dup);   /* 可选：去重 */
    cfg.write = uart_write;
    fccf_init(&node, &cfg);

    fccf_bind(&node, 0x10, on_reg_write, NULL);   /* cmd_ctrl 整字节即键 */
    fccf_bind(&node, 0x54, on_reg_read, NULL);
    fccf_bind_error(&node, FCCF_ERR_ANY, on_error, NULL);
}

/* 主机：读 4 字节。长度字段是声明值，帧内不带数据。
 * 回传值不传——库自己分配，配对靠这个回调。 */
void app_read(void)
{
    fccf_request(&node, 0x00A5,
                 FCCF_PROTO_ECHO | FCCF_PROTO_A2,   /* 回传 + 2B 地址 */
                 0x54, 5,                           /* 读 + 1B user(偏移 5) + 1B 长度 */
                 NULL, 4,                           /* 声明读 4 字节，不带数据 */
                 on_reply, NULL);
}

/* 从机/主机都可以发一次性帧：不建事务、不重传 */
void app_send_once(void)
{
    fccf_send(&node, 0x00A5, FCCF_PROTO_ECHO | FCCF_PROTO_A2,
              0x10, 5, NULL, 0);
}
```

单地址总线上的最小请求帧（从机地址 `A5 00`，1 字节 user=5；这是该实例的第一帧，回传值从 0 开始）：

```
AF 55 30 10 00 00 A5 00 05
       │  │  │     │     └ user = 5
       │  │  │     └ 目标从机地址 0x00A5
       │  │  └ 回传值 0x0000（库分配，之后逐帧 +1）
       │  └ cmd_ctrl=0x10：rw=0 写，user 1B，len 0B
       └ proto_ctrl=0x30：echo=1 + addr_size=2
```

读同一寄存器的 4 字节（请求止于长度字段，应答才带数据）：

```
请求  AF 55 30 54 00 01 A5 00 05 04
应答  AF 55 30 54 00 01 A5 00 00 04 AA BB CC DD
                          │        └ len=4，后跟 4 字节数据
                          └ 应答 user=0
```

> 示例里请求回传值是 `00 01`（这个实例的第二帧）；应答原样回填，不重新分配。

---

## 配置：`fccf_config`

`fccf_config_default()` 只填超时相关默认值，其余字段为 0，**缓冲必须自己填**；
`write` 未配置也能初始化，但发送会返回 `FCCF_NO_WRITE`。
CRC 与回传**开关**不在这里配置——它们属于每帧的 `proto_ctrl`，由发送调用显式指定；
回传值本身由库分配，不在任何配置项里。

| 字段 | 类型 | 默认 | 说明 |
| --- | --- | --- | --- |
| `addr` | `uint32_t` | `0` | 本机地址 `1..0xFFFFFFFE`；`0` = 不启用地址。从机收带地址帧时必须非 0 |
| `role` | `fccf_role` | `FCCF_ROLE_BOTH` | 读帧方向：`MASTER` 收到的 `rw=1` 帧按应答解析（带数据域）；`SLAVE` / `BOTH` 按请求解析（无数据域） |
| `dst` | `uint32_t` | `0` | 默认目标地址；`send` / `request` 的 `dst` 传 0 时用它 |
| `require_crc` | `bool` | `false` | 严格模式：只接受带 CRC 的帧，无 CRC 的候选帧直接判坏 |
| `timeout_ms` | `uint32_t` | `10` | 单次响应窗口；`0` 取默认 |
| `retry_budget_ms` | `uint32_t` | `50` | 事务总预算（5 次 × 10 ms）；`0` 取默认，小于 `timeout_ms` 会被抬高 |
| `frame_idle_ms` | `uint32_t` | `100` | 半帧静默超时；`0` = 关闭 |
| `resync_tries` | `uint32_t` | `4` | 单个坏帧内最多重同步几次；`0` = 关闭救帧 |
| `tx_buf` / `tx_cap` | `uint8_t *` / `uint32_t` | — | **必填**；同时用作重传副本，至少 `FCCF_TX_MIN`(6) |
| `rx_buf` / `rx_cap` | `uint8_t *` / `uint32_t` | — | **必填**；需容纳最长一帧，至少 `FCCF_RX_MIN`(4) |
| `dup_buf` / `dup_cap` | `uint8_t *` / `uint32_t` | `NULL` | 可选；给了才启用从机重传去重（只配一半视为不去重） |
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

接口按角色分在三个头文件里，公共部分两边共用：

| 头文件 | 内容 | 谁用 |
| --- | --- | --- |
| `fccf.h` | `fccf_config` / `fccf_frame` / `fccf_init` / `fccf_feed` / `fccf_poll` / `fccf_bind_error` / `fccf_frame_len` | 主机与设备端 |
| `fccf_slave.h` | `fccf_bind`、`fccf_cmd_fn` | 只做设备端的固件 |
| `fccf_master.h` | `fccf_send` / `fccf_request` / `fccf_busy` / `fccf_abort`、`fccf_reply_fn` | 只做主机的固件 |

`fccf.h` 末尾按开关自动包含后两个，所以业务只写 `#include "fccf.h"`；
`-DFCCF_FEAT_MASTER=0` 后主机 API 与事务表一起消失，`-DFCCF_FEAT_SLAVE=0` 后绑定 API 与绑定表一起消失。

### 公共：初始化与驱动

```c
fccf_config fccf_config_default(void);
fccf_status fccf_init(fccf *n, const fccf_config *cfg);
int  fccf_feed(fccf *n, const uint8_t *data, uint32_t len);   /* 收到字节就喂 */
void fccf_poll(fccf *n, uint32_t now_ms);                     /* 驱动超时/重传/半帧复位 */
void fccf_stats_get(const fccf *n, fccf_stats *out);
```

### 公共：错误通道

```c
fccf_status fccf_bind_error(fccf *n, uint8_t code, fccf_error_fn fn, void *ctx);
```

坏帧、超时、收到的错误消息、被裁剪掉的功能都从这一条通道出，`FCCF_ERR_ANY` 是兜底项。
主机用它收超时，设备端用它收坏帧，是两侧唯一共用的“上报”出口。

### 设备端：命令绑定（`fccf_slave.h`）

```c
fccf_status fccf_bind(fccf *n, uint8_t cmd_ctrl, fccf_cmd_fn fn, void *ctx);
```

**绑定键是 `cmd_ctrl` 的 `err=0` 形式（`cmd_ctrl & 0x7F`），精确匹配，没有退路。**

- `cmd_ctrl=0x10`（写）与 `cmd_ctrl=0x50`（读）是两条不同命令，`rw` 参与身份；
- 同一个 `cmd_ctrl` 下，带 CRC / 不带 CRC、带回传 / 不带回传、不同地址、**任意 `user` 值**的帧
  都命中同一条绑定；
- `user` 是由 `cmd_ctrl.user_size` 声明宽度的定宽短数据，逐帧可变（序号、子类型、寄存器偏移等），
  由处理函数自行解释，**不参与匹配**；
- `err` 位不参与身份：`err=1` 的帧不进绑定表，直接走错误回调；
- `cmd_ctrl` 的保留位（bit1:0）必须为 0，带 `err` 位绑定返回 `FCCF_BAD_ARG`；
- 同一个 `cmd_ctrl` 重复绑定是覆盖，不占新槽；绑定表满返回 `FCCF_NO_SPACE`。

**回调签名**：

```c
typedef uint8_t (*fccf_cmd_fn)  (uint32_t user,
                                 const uint8_t *in, uint32_t in_len,
                                 const uint8_t **out, uint32_t *out_len,
                                 void *ctx);
typedef void    (*fccf_reply_fn)(uint32_t user, const uint8_t *data, uint32_t len,
                                 void *ctx);
typedef void    (*fccf_error_fn)(fccf *n, uint8_t code, void *ctx);
```

**业务回调只有数据，没有帧**：

- `user` —— 命令自带的定宽短数据（`cmd_ctrl.user_size` 决定宽度）；
- `in` / `in_len` —— 请求数据域；读命令 `in == NULL`，`in_len` 是声明要读多少字节；
- `out` / `out_len` —— 应答数据，`*out` 指向调用方自己的缓冲区，库不拷贝也不释放。

地址、回传值、`cmd_ctrl`、三种宽度、CRC、错误帧全部在库内处理，用户碰不到也不需要判断。

**完整帧只出现在原始帧钩子里**：`cfg.on_raw_frame` 可选挂载，每收齐一帧回调一次
（错误帧与应答也经过），供桥接 / 诊断读取 `src` / `dst` / `echo_value` 这类业务用不到的字段：

```c
typedef struct {
    uint8_t  proto_ctrl;   /* 协议公共位：m_s / crc / echo / addr_size，全程不变 */
    uint8_t  cmd_ctrl;     /* 命令身份：err/rw/user/len，全字节匹配（err 位除外） */
    uint32_t src;          /* 双地址模式的源地址，否则 0 */
    uint32_t dst;          /* 单地址模式为从机地址；双地址模式为目标地址 */
    uint32_t user;         /* 定宽短数据；错误帧里是 2 字节错误码 */
    uint16_t echo_value;   /* 回传值，事务键（库分配，应答原样回填） */
    bool     echo;         /* 帧内是否带回传字段 */
    bool     is_read;      /* cmd_ctrl.rw：1=读 */
    bool     is_error;     /* cmd_ctrl.err：1=错误消息 */
    const uint8_t *data;   /* 指向 rx_buf，仅在回调期间有效 */
    uint32_t len;          /* 长度字段值：写=数据字节数，读请求=声明要读多少字节 */
} fccf_frame;
```

> 它留在头文件里只因为 `fccf` 是栈上分配的完整结构；**任何业务回调都不会收到它**。

`in` 与 `f->data` 指进 `rx_buf`，回调返回后即失效；需要保留请自行拷贝。`*out` 指向调用方自己的缓冲区，库不拷贝也不释放。

**从机处理函数怎么应答**：

- 返回 `FCCF_ERR_NONE`（0）：库发成功应答，`cmd_ctrl` 与 `user` **都沿用请求**（`err` 清零）；
- 返回非 0：库发错误帧（`err=1`），错误码写进固定 2 字节 `user`，`out` / `out_len` 被忽略；
- 用户只决定数据域（`*out` / `*out_len`）与状态码；地址、回传值、`cmd_ctrl`、`user` 都由库回填；
- `*out_len` 放不进请求声明的长度域 → 库改发 `FCCF_ERR_LENGTH`；
- `*out_len > 0` 但 `*out == NULL` → 库改发 `FCCF_ERR_PARAM`；
- 读命令 `*out_len > in_len`（超过声明值）→ 库改发 `FCCF_ERR_PARAM`；
- 回应答不能改命令宽度——要回不同类型的数据，请换一条 `cmd_ctrl`（比如 `len_size` 不同的读命令）。

库对每条命中绑定、地址匹配的请求**都会回一帧**，没有“不应答”模式。

### 主机：发送（`fccf_master.h`）

```c
fccf_status fccf_send(fccf *n, uint32_t dst,
                      uint8_t proto_ctrl, uint8_t cmd_ctrl, uint32_t user,
                      const void *data, uint32_t len);

fccf_status fccf_request(fccf *n, uint32_t dst,
                         uint8_t proto_ctrl, uint8_t cmd_ctrl, uint32_t user,
                         const void *data, uint32_t len,
                         fccf_reply_fn on_resp, void *ctx);
```

| 参数 | 说明 |
| --- | --- |
| `dst` | 目标地址；传 0 用 `cfg.dst` |
| `proto_ctrl` | 组合 `FCCF_PROTO_M_S` / `FCCF_PROTO_CRC` / `FCCF_PROTO_ECHO` / `FCCF_PROTO_A1`…`A4`；保留位必须为 0 |
| `cmd_ctrl` | 命令格式：`rw` + user / 长度宽度，它本身就是绑定键；`err` 位必须为 0 |
| `user` | 定宽可变的短数据，必须放进 `cmd_ctrl.user_size`；不参与绑定，收方从回调参数 `user` 取 |
| `data` / `len` | 写命令：`len` 是数据字节数，`data` 必须给出；读命令（`rw=1`）：`len` 是**声明要读多少字节**，`data` 忽略、帧内不带数据 |

**回传值不在参数里**：`echo_value` 是协议层事务键，由库从 0 开始自增分配（回绕 `0xFFFF`、
跳过在途事务占用的值），调用方既不需要给也拿不到。配对靠「哪个 `request` 的回调」，
不靠数字。需要自己的序号请放进 `user` 或数据域。

- `fccf_send`：只发一帧，不建事务、不重传、不判超时。可以带 `ECHO` 位（回传值同样由库分配），
  但没有事务，对端的回填没人配对。
- `fccf_request`：建事务，必须带 `FCCF_PROTO_ECHO` 且 `on_resp` 非空，否则 `FCCF_BAD_ARG`。
  事务表满返回 `FCCF_NO_SPACE`。
- 单地址总线（`addr_size != 0` 且 `m_s=0`）强制串行：只要有在途事务，新的发送返回 `FCCF_TX_BUSY`，
  避免多从机同时应答把字节流叠在一起。
- 双地址交换模式（`m_s=1`）允许并行登记多个事务，由交换设备保证同一时刻只桥接一条从机链路。
- `m_s=1` 要求 `addr_size != 0` 且 `cfg.addr != 0`（要有源地址），否则 `FCCF_BAD_ARG`。
- `addr_size=0` 的点对点直连不做串行限制，可以并行登记多个事务（保持原一对一用法）。
- **重传会按保存的参数重新编码**，所以 `data` 必须在事务结束前保持有效，不能传栈上临时缓冲。

帧示例（主机发第一帧时回传值是 `00 00`，之后逐帧 +1）：

| 场景 | 帧 |
| --- | --- |
| 最小帧（直连） | `AF 55 00 00` |
| 点对点请求（1B user） | `AF 55 20 10 00 00 05` |
| 单地址总线请求 | `AF 55 30 10 00 00 A5 00 05` |
| 单地址总线应答 | `AF 55 30 10 00 00 A5 00 00` |
| 双地址请求（m_s=1） | `AF 55 B0 10 00 00 A5 00 01 00 05` |
| 读请求（声明 4 字节） | `AF 55 30 54 00 00 A5 00 05 04` |
| 读应答（4 字节） | `AF 55 30 54 00 00 A5 00 00 04 AA BB CC DD` |
| 未知命令错误帧 | `AF 55 30 A0 00 00 A5 00 01 00` |
| 读命令错误帧 | `AF 55 30 E0 00 00 A5 00 02 00` |

> 应答与错误帧的回传值是**原样回填请求**的值，不是重新分配。

常用 `proto_ctrl` 组合（地址宽度按需或上 `FCCF_PROTO_A1/A2/A4`）：

| 组合 | 值 | 用途 |
| --- | --- | --- |
| `FCCF_PROTO_ECHO` | `0x20` | 点对点 / 单地址总线，带回传 |
| `FCCF_PROTO_ECHO \| FCCF_PROTO_CRC` | `0x60` | 同上，加 CRC16 |
| `FCCF_PROTO_ECHO \| FCCF_PROTO_A2` | `0x30` | 单地址总线，2 字节地址 |
| `FCCF_PROTO_M_S \| FCCF_PROTO_ECHO \| FCCF_PROTO_A2` | `0xB0` | 双地址交换设备，2 字节地址 |

### 公共：接收与驱动

```c
int  fccf_feed(fccf *n, const uint8_t *data, uint32_t len);  /* 返回本次收齐的帧数 */
void fccf_poll(fccf *n, uint32_t now_ms);                    /* 建议 1 ms 一次 */
void fccf_stats_get(const fccf *n, fccf_stats *out);
```

- `feed` 可以喂半帧、多帧、拆开喂；帧外字节自动丢弃并重新搜索 `AF 55`。
- 长度字段一解出就检查能否装进 `rx_cap`（**只对写方向**；读请求的长度是声明值，不参与预判），
  装不下立刻判坏帧，不会被噪声声明的超大长度吞掉后续真帧。
- 坏帧先尝试重同步：从帧头之后找下一个 `AF 55` 重放，救出夹在坏帧里的真帧。
- 一次 `feed` 内最多上报一次 `FCCF_ERR_FRAME`；`FCCF_ERR_UNSUPPORTED` 同理。
- 回调（含 `write`）里重入 `feed` / `poll` 会被忽略，解析状态不被改写。
- `poll` 用单调递增的毫秒计数（`HAL_GetTick()` 即可），回绕由无符号差值处理。
- `poll` 还负责丢弃半帧：断流超过 `frame_idle_ms` 的残帧被清掉并计入 `drop`。
- 默认参数：`t=0` 首发，`t=10/20/30/40` 各重传一次（**共 5 次**），`t=50` 判超时并触发
  `FCCF_ERR_TIMEOUT`。收到 `err=1` 的错误帧**不重传**，直接走错误回调。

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
int fccf_frame_len_ex(const uint8_t *data, uint32_t len, bool is_reply);
int fccf_frame_len(const uint8_t *data, uint32_t len);   /* = is_reply=false */
```

按“已经收到了这 `len` 个字节的前缀”推算整帧长度（含帧头与 CRC）。纯函数，不依赖实例，
适合在串口中断里判断“这帧收完没有”。

读帧（`rw=1`）的长度字段在请求里是声明、在应答里是计数，所以必须给方向：
`is_reply=true` 表示“这是我要收的应答”，按数据域累加；`false` 表示“这是我收到的请求”，
读完长度字段即结束。`fccf_frame_len` 等价于请求视角。

```c
static uint8_t rx[256];
static uint32_t rx_len;

void USART1_IRQHandler(void)
{
    rx[rx_len++] = uart_read_byte();
    int total = fccf_frame_len_ex(rx, rx_len, is_master);   /* 主机按应答算 */
    if (total > 0 && rx_len == (uint32_t)total) {
        fccf_feed(&node, rx, rx_len);   /* 也可只置标志，主循环里 feed */
        rx_len = 0;
    }
    if (rx_len >= sizeof(rx)) rx_len = 0;
}
```

- 长度字段收全后，即使数据还没到也能给出目标长度，可用来提前拒绝超长帧。
- **`-1` 同时表示“还没收全”和“非法”**，不要拿它判断坏帧；坏帧由 `feed` 通过错误绑定上报。
- 会检查保留位、被裁剪功能、`m_s=1` 但 `addr_size=0` 等非法组合，但不校验 CRC，也不判断是否发给本机。

```c
fccf_frame_len((const uint8_t *)"\xAF\x55\x20\x14\x34\x12\x05\x04", 8);          /* 12: 写帧带 4B 数据 */
fccf_frame_len((const uint8_t *)"\xAF\x55\x20\x54\x34\x12\x05\x04", 8);          /* 8:  读请求无数据域 */
fccf_frame_len_ex((const uint8_t *)"\xAF\x55\x20\x54\x34\x12\x05\x04", 8, true); /* 12: 读应答 */
fccf_frame_len((const uint8_t *)"\xAF\x55\x80\x10", 4);                          /* -1: m_s=1 但 addr_size=0 */
```

### 主机：事务（`fccf_master.h`）

```c
bool fccf_busy(const fccf *n);   /* 是否有在途事务 */
void fccf_abort(fccf *n);        /* 放弃全部在途事务，不报错 */
```

事务由回传值在库内唯一标识，但这个值不对外暴露，因此**只有“全部取消”，没有按 id 取消**。
应答到达时库先按 `echo_value` 认领事务，再决定走响应回调还是错误回调。
**这一步发生在从机地址过滤之前**——单地址总线模式下，应答里的地址是从机自身地址，
不是主机地址，主机不能拿它做地址过滤。

### 地址模式与角色

| 场景 | `proto_ctrl.m_s` | `proto_ctrl.addr_size` | 本机 `cfg.addr` | 行为 |
| --- | --- | --- | --- | --- |
| 点对点直连 | 0 | 0 | 任意 | 不做地址过滤，帧内无地址 |
| 单地址总线（从机） | 0 | 1/2/4 | **必须非 0** | `dst != cfg.addr` 静默丢弃 |
| 双地址交换（从机） | 1 | 1/2/4 | **必须非 0** | 同样比较目标地址，防止误桥接 |
| 单地址总线（主机） | 0 | 1/2/4 | 可为 0 | 只按回传值认领应答，不比对地址 |

地址不匹配是“无响应”，不是错误：从机不应答、不回错误帧、不触发错误回调，
主机只能靠 10 ms 窗口重传、5 次（50 ms）用尽后报 `FCCF_ERR_TIMEOUT`。

`cfg.addr = 0` 的节点收到带地址的帧会直接丢弃（`n->addr_size && cfg.addr == 0` 分支），
所以从机要收地址命令，必须配自己的地址。

`cfg.role` 只影响**收到的读帧**：`FCCF_ROLE_MASTER` 把它当应答（长度字段是计数，后面有数据），
`FCCF_ROLE_SLAVE` / `FCCF_ROLE_BOTH` 把它当请求（长度字段是声明，没有数据域）。
一主多从总线上每个节点只承担一种角色；`BOTH` 留给单节点环回测试。

---

## 错误帧

从机只在**整帧校验通过且目标地址匹配**之后才可能回错误帧；CRC / 结构错误只做本地统计与重同步，
不上线——多从机总线上，每台都回 `FRAME` 会同时驱动总线。

错误帧格式是协议固定的，协议控制不动，只换用户控制：

| 字段 | 取值 |
| --- | --- |
| `proto_ctrl` | **与请求逐位相同**（`m_s` / `crc` / `echo` / `addr_size`） |
| `cmd_ctrl` | `err=1`，`rw` 继承请求，`user_size=2`，`len_size=0` |
| 回传值 | 请求带 `echo` 时原样回填 |
| 地址 | 单地址模式填应答从机自身；双地址模式目标 = 请求源地址、源 = 应答方 |
| `user` | 2 字节错误码，小端 |
| 长度 / 数据 | 不存在 |

请求 `AF 55 30 10 00 00 A5 00 05`（未绑定）触发错误，从机地址 `A5 00`：

```
AF 55 30 A0 00 00 A5 00 01 00
       │  │  │     │     └ 错误码 0x0001 = UNKNOWN_CMD
       │  │  │     └ 地址回填从机自身
       │  │  └ 回传原样 0x0000
       │  └ cmd_ctrl=0xA0：err=1 + user 2B，len=0
       └ proto_ctrl=0x30：与请求一致（echo=1 + addr_size=2）
```

读命令的错误帧把 `rw` 一起继承，所以 `cmd_ctrl` 是 `0xE0` 而不是 `0xA0`。
主机收到错误帧后按回传值结束事务，只触发错误回调，不进 `fccf_reply_fn`，也**不重传**。
错误码清单见 [../README.md#错误码](../README.md#错误码)；C 侧宏在 `src/fccf_def.h`。

---

## 返回值

| 值 | 含义 |
| --- | --- |
| `FCCF_OK` (0) | 成功 |
| `FCCF_BAD_ARG` (-1) | 参数非法（保留位非 0、`user`/`len` 放不进声明宽度、`request` 未开 echo、`m_s=1` 缺地址、`cmd_ctrl` 带 `err` 等） |
| `FCCF_NO_SPACE` (-2) | `tx_buf` 放不下这一帧，或绑定表 / 事务表已满 |
| `FCCF_TX_BUSY` (-3) | 单地址总线已有在途事务（必须串行） |
| `FCCF_NO_WRITE` (-4) | 没配 `write` 回调 |
| `FCCF_DISABLED` (-5) | 请求了被编译期裁剪掉且无法降级的功能（典型：`LONG=0` 时用 4 字节长度字段） |

协议错误码（`FCCF_ERR_*`）走错误帧或错误绑定，不占用上面的返回码。

---

## 常量与容量（`src/fccf_def.h` / `src/fccf.h`）

| 宏 | 值 | 说明 |
| --- | --- | --- |
| `FCCF_HEAD1` / `FCCF_HEAD2` | `0xAF` / `0x55` | 双字节帧头 |
| `FCCF_PROTO_M_S` / `CRC` / `ECHO` | bit7 / 6 / 5 | `proto_ctrl` 标志位 |
| `FCCF_PROTO_ADDR_POS` / `ADDR_MASK` | 3 / `0x18` | `proto_ctrl` 地址宽度（bit4:3） |
| `FCCF_PROTO_A1` / `A2` / `A4` | `0x08` / `0x10` / `0x18` | 1 / 2 / 4 字节地址宽度片段 |
| `FCCF_CMD_ERR` / `RW` | bit7 / bit6 | 错误标志 / 读写标志 |
| `FCCF_CMD_USER_POS` / `LEN_POS` | 4 / 2 | `cmd_ctrl` 两个宽度字段的位置 |
| `FCCF_CMD_KEY_MASK` | `0x7F` | 绑定键掩码（去掉 `err`） |
| `FCCF_ADDR_MAX` / `FCCF_ADDR_RESERVED` | `0xFFFFFFFE` / `0xFFFFFFFF` | 可分配地址上限 / 保留值 |
| `FCCF_TIMEOUT_MS` / `RETRY_BUDGET_MS` / `TRIES_MAX` / `DEDUP_MS` | 10 / 50 / 5 / 60 | 单次窗口、总预算、最多次数、去重窗口 |
| `FCCF_FRAME_IDLE_MS` / `RESYNC_TRIES` / `RX_MIN` / `TX_MIN` | 100 / 4 / 4 / 6 | 抗干扰参数与缓冲下限 |
| `FCCF_ERR_*` / `FCCF_ERR_ANY` | — | 应答错误码 / 错误绑定兜底 |
| `FCCF_FEAT_ADDR` / `SRC` / `ECHO` / `CRC16` / `CRC32` / `LONG` | 全 1 | 编译期裁剪开关 |
| `FCCF_FEAT_MASTER` / `FCCF_FEAT_SLAVE` | 全 1 | 角色裁剪：关掉一半，那半的 API 与表一起消失 |
| `FCCF_BIND_SLOTS` | 12 | 设备端绑定表槽位（`FCCF_FEAT_SLAVE=0` 时不存在） |
| `FCCF_REQ_SLOTS` | 8 | 主机在途事务表槽位（`FCCF_FEAT_MASTER=0` 时不存在） |
| `FCCF_ERR_SLOTS` | 6 | 错误绑定表槽位（主从共用） |

后三个在 `fccf.h` 里用 `#ifndef` 定义，在 `#include "fccf.h"` 之前定义同名宏即可调整。
表容量直接决定 `fccf` 结构体大小，内存紧的 MCU 可以调小。

---

## 功能裁剪（C）

### 角色裁剪：主机 / 设备端

一个节点只承担一种角色，编译期就能把另一半彻底去掉：

| 开关 | 关闭后 |
| --- | --- |
| `FCCF_FEAT_SLAVE=0` | 只做主机。`fccf_bind` / `fccf_cmd_fn` 不声明，`binds[]` 与去重缓冲不占内存 |
| `FCCF_FEAT_MASTER=0` | 只做设备端。`send` / `request` / `abort` / `busy` 不声明，`txns[]` 不占内存 |

两个都关会在 `fccf_def.h` 里直接 `#error`。两者都开（默认）等于 `FCCF_ROLE_BOTH`，用于网关 / 环回测试。

```bash
# 只做设备端的固件
cc -std=c99 -DFCCF_FEAT_MASTER=0 -I c/src app.c c/src/fccf.c c/src/crc.c -o app
```

`fccf.h` 仍可直接包含；它按开关只引入存在的那个角色头。

### 功能裁剪

6 个功能开关默认全开，帧格式不变；关闭后收到对应控制位上报 `FCCF_ERR_UNSUPPORTED`（`0x12`），
发送侧自动降级。完整语义见 [../README.md#功能裁剪](../README.md#功能裁剪)。

| 开关 | 关闭后发送侧 | 关闭后接收侧 |
| --- | --- | --- |
| `FCCF_FEAT_ADDR` | 清 `proto_ctrl` 的 `addr_size`，同时清 `m_s` | 带地址的帧判不支持 |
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
make -C c/test roles      # 角色拆分：只从机 / 只主机 各编一次并运行
```

或不用 make：

```bash
cd c/test
cc -std=c99 -Wall -Wextra -I../src crc_test.c ../src/crc.c -o crc_test && ./crc_test
cc -std=c99 -Wall -Wextra -I../src fccf_test.c ../src/fccf.c ../src/crc.c -o fccf_test && ./fccf_test
cc -std=c99 -Wall -Wextra -I../src -DFCCF_FEAT_MASTER=0 role_test.c ../src/fccf.c ../src/crc.c -o role_slave && ./role_slave
cc -std=c99 -Wall -Wextra -I../src -DFCCF_FEAT_SLAVE=0  role_test.c ../src/fccf.c ../src/crc.c -o role_master && ./role_master
```

| 测试 | 覆盖 | 结果 |
| --- | --- | --- |
| `crc_test` | CRC16 / CRC32 标准向量与小端上线 | 6/6 |
| `fccf_test` | 编码、解码、绑定、读模式、事务、地址过滤、错误帧、重传、去重、纯数据回调、回传值自增与回绕 | **217/217** |
| `trim_test` | 7 组 `FCCF_FEAT_*` 组合，零警告 | 全通过 |
| `role_test` | 只从机 17/17、只主机 21/21，角色裁剪后收发闭环 | 全通过 |

用例清单与排错见 [../docs/TESTING.md](../docs/TESTING.md)。

---

## 集成时注意

0. **按角色选头文件**：设备端固件 `-DFCCF_FEAT_MASTER=0`，主机固件 `-DFCCF_FEAT_SLAVE=0`，
   编出来的产物体积和 RAM 都更小；只用 `#include "fccf.h"` 也够，它会自动带入存在的角色头。
   网关 / 环回测试两个都开着即可（默认）。
1. **`tx_buf` 会被复用**：重传、下一次编码都会覆盖它。用 DMA 发送时必须等 DMA 完成再返回，
   或改用双缓冲，否则线上会出现半截帧。
2. **`poll` 必须周期性调用**，否则不会重传、也不会报超时。周期建议 ≤ `timeout_ms / 2`（5 ms）。
3. **单地址总线是串行事务**：有在途请求时再次发送返回 `FCCF_TX_BUSY`。
   点对点直连（`addr_size=0`）和双地址交换模式允许并行登记。
4. **请求的 `data` 必须在事务结束前有效**：重传会重新编码，库不复制数据。
   读请求的 `data` 不参与编码，可以传 `NULL`。
5. **回调里可以发帧**，但不要重入 `feed` / `poll`：重入会被静默忽略，不会改写解析状态。
   需要异步上报时置标志，回主循环再发。
6. **从机的 `cfg.addr` 必须非 0**，否则带地址的请求会被当成“不是给我的”丢弃。
   主机在单地址总线上可以保持 `addr=0`。
7. **`addr_size=0` 只用于点对点直连**。多从机总线必须让请求带地址，否则所有从机都会响应。
8. **主机一定设 `cfg.role = FCCF_ROLE_MASTER`**，否则读应答会被当成“没有数据域的请求”解析，
   后面的数据会被当作新帧头搜索。从机保持 `SLAVE`。
9. 收发双方 `proto_ctrl` 的 `crc` 配置要一致：对端不开 CRC 时，本机 `require_crc` 会拒收。
10. 串口波特率建议 ≥ 115200。9600 下单帧传输时间已超过 10 ms 单次窗口，5 次也超出 50 ms 预算。
11. **总线上有别的数据时打开 `cfg.require_crc`**：否则 `AF 55 20 10 00 00 05` 这类短组合
    可能被噪声碰巧命中。同时确认 `frame_idle_ms` 大于最长帧传输时间（低波特率要放大）。
12. **去重只缓存最近一帧应答**：`dup_buf` 只保留最后一次应答，60 ms 窗口内收到逐字节相同的请求
    会直接重放它。需要连续发同一命令时，让 `user` 或数据域带序号。
