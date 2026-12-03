#ifndef FCCF_H
#define FCCF_H

#include <stdbool.h>
#include <stdint.h>

#include "fccf_def.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------
 * 绑定表容量: 在包含本头文件前定义同名宏即可调整(编译期, 无动态分配)
 *   FCCF_CMD_SLOTS  指令绑定表槽位(纯指令表、指令+数据表各一份)
 *   FCCF_ERR_SLOTS  错误码绑定表槽位
 * ------------------------------------------------------------------ */
#ifndef FCCF_CMD_SLOTS
#define FCCF_CMD_SLOTS 12u
#endif
#ifndef FCCF_ERR_SLOTS
#define FCCF_ERR_SLOTS 6u
#endif

/* 错误绑定的兜底码: 没有精确匹配时用这一条 */
#define FCCF_ERR_ANY 0xFFu

/* 返回码。协议错误码(0x01..0x7F)在应答数据域, 这里的值只用于本地 API */
typedef enum {
    FCCF_OK = 0,
    FCCF_BAD_ARG = -1,   /* 参数非法 */
    FCCF_NO_SPACE = -2,  /* 缓冲/绑定表不够 */
    FCCF_TX_BUSY = -3,   /* 已有在途事务 */
    FCCF_NO_WRITE = -4,  /* write 回调为空 */
    FCCF_DISABLED = -5,  /* 请求了被编译期裁剪掉的功能 */
} fccf_status;

/* 发送出口: 把一段字节写到串口/SPI 等物理层 */
typedef void (*fccf_write_fn)(void *ctx, const uint8_t *data, uint32_t len);

typedef struct {
    uint32_t addr; /* 本机地址 1..0xFFFE, 0 = 不启用地址 */
    uint32_t dst;  /* 默认对端地址, 0 = 不启用地址 */
    bool crc;      /* 带校验: len_size=4 用 CRC32-ISO-HDLC, 否则 CRC16-Modbus */
    bool echo;     /* 请求是否要求指令回显 */
    bool require_crc; /* 严格模式: 只接受控制字节带 CRC 的帧(需 crc=true) */
    uint32_t timeout_ms;      /* 单轮超时, 默认 FCCF_TIMEOUT_MS */
    uint32_t retry_budget_ms; /* 事务总预算, 默认 FCCF_RETRY_BUDGET_MS */
    uint32_t frame_idle_ms;   /* 半帧静默超时, 默认 FCCF_FRAME_IDLE_MS, 0 = 关闭 */
    uint32_t resync_tries;    /* 坏帧内最多重同步几次, 默认 FCCF_RESYNC_TRIES, 0 = 关闭救帧 */
    uint8_t *tx_buf;          /* 发送缓冲(含重发副本), 必填, 至少 FCCF_TX_MIN 字节 */
    uint32_t tx_cap;
    uint8_t *rx_buf;          /* 接收缓冲(一整帧), 必填, 至少 FCCF_RX_MIN 字节 */
    uint32_t rx_cap;
    uint8_t *dup_buf;         /* 可选: 重发去重缓存, NULL 表示不去重 */
    uint32_t dup_cap;
    fccf_write_fn write;      /* 发送出口, 必填 */
    void *ctx;                /* 透传给 write */
} fccf_config;

typedef struct {
    uint32_t src; /* 源地址, 未启用地址时为 0 */
    uint32_t dst; /* 目标地址, 未启用地址时为 0 */
    uint32_t cmd; /* 指令号, 0 表示无指令(裸数据帧) */
    bool echo;    /* 是否要求回显 */
    const uint8_t *data;
    uint32_t len;
} fccf_frame;

/* 从机应答内容: code 为协议错误码, data 为用户附加数据(错误码之后) */
typedef struct {
    uint8_t code;
    const void *data;
    uint32_t len;
} fccf_response;

/* 抗干扰统计: 只增不减, 用 fccf_stats_get 拷出来看.
 * frames 正常增长, bad/drop 长时间不涨说明线路干净; 涨得快多半是
 * 波特率/校验配置不一致或有别的设备在总线上说话。 */
typedef struct {
    uint32_t frames; /* 成功收齐的帧数 */
    uint32_t bad;    /* 结构或 CRC 错误被丢弃的候选帧 */
    uint32_t drop;   /* 超长(声明长度超出接收缓冲) / 半帧静默超时 */
    uint32_t resync; /* 坏帧内部重新找到帧头的次数 */
    uint32_t unsupported; /* 收到被裁剪掉功能的控制位而丢弃的帧 */
} fccf_stats;

struct fccf;

/* 指令处理: 填 resp 即可, 库负责组应答帧 */
typedef void (*fccf_cmd_fn)(struct fccf *n, const fccf_frame *req, fccf_response *resp, void *user);
/* 裸数据帧处理(无指令), 只能观察, 应答固定为 "OK" */
typedef void (*fccf_data_fn)(struct fccf *n, const fccf_frame *f, void *user);
/* 应答到达 */
typedef void (*fccf_reply_fn)(struct fccf *n, const fccf_frame *f, void *user);
/* 本地错误: 坏帧 / 超时, code 为 FCCF_ERR_* */
typedef void (*fccf_error_fn)(struct fccf *n, uint8_t code, void *user);

typedef struct {
    uint32_t cmd;
    fccf_cmd_fn fn;
    void *user;
} fccf_cmd_bind;

typedef struct {
    uint8_t code; /* FCCF_ERR_ANY 表示兜底 */
    fccf_error_fn fn;
    void *user;
} fccf_err_bind;

typedef struct fccf {
    fccf_config cfg;

    /* 解码状态 */
    uint8_t st;
    uint32_t pos;
    uint32_t need;
    uint32_t value;
    uint32_t data_len;
    uint32_t user_size;
    uint32_t len_size;
    uint8_t ctrl;
    fccf_frame frame;
    bool in_cb;      /* 正在用户回调里: 重入的 feed/poll 直接忽略 */
    bool rx_dirty;   /* 上一拍 poll 之后收到过字节 */
    uint32_t last_rx_ms; /* 静默计时起点(第一次安静的 poll) */
    fccf_stats stat;

    /* 在途事务 */
    bool pending;
    bool timer_valid;
    bool pend_echo;
    uint32_t timer_ms; /* 上次发送时刻 */
    uint32_t start_ms; /* 事务起始时刻, 用于预算判定 */
    uint32_t retry;
    uint32_t tx_len;
    uint32_t tick_ms;
    uint32_t pend_cmd;
    uint32_t pend_dst;

    /* 重发去重 */
    bool dup_valid;
    uint32_t dup_crc;
    uint32_t dup_tick;
    uint32_t dup_len;

    /* 接收处理绑定 */
    fccf_cmd_bind cmd_binds[FCCF_CMD_SLOTS];      /* 纯指令 */
    fccf_cmd_bind cmd_data_binds[FCCF_CMD_SLOTS]; /* 指令 + 数据 */
    uint8_t cmd_cnt;
    uint8_t cmd_data_cnt;
    fccf_data_fn on_data;
    void *data_user;
    fccf_reply_fn on_reply;
    void *reply_user;
    fccf_err_bind err_binds[FCCF_ERR_SLOTS];
    uint8_t err_cnt;
} fccf;

/* 默认配置: 10 ms 单轮超时, 50 ms 预算, 带校验与回显 */
fccf_config fccf_config_default(void);

/* 初始化: 绑定缓冲、地址与发送出口; 同时清空全部处理绑定 */
fccf_status fccf_init(fccf *n, const fccf_config *cfg);

/* ---------------- 接收处理绑定 ----------------
 * 指令按指令号绑定, 每条指令带自己的用户指针:
 *   fccf_bind_cmd      该指令不带数据时触发
 *   fccf_bind_cmd_data 该指令带数据时触发
 * 查找时先找精确表, 找不到再退回另一张表, 都找不到回 FCCF_ERR_UNKNOWN_CMD。
 * 同一指令号重复绑定即覆盖。表满返回 FCCF_NO_SPACE。
 */
fccf_status fccf_bind_cmd(fccf *n, uint32_t cmd, fccf_cmd_fn fn, void *user);
fccf_status fccf_bind_cmd_data(fccf *n, uint32_t cmd, fccf_cmd_fn fn, void *user);

/* 裸数据帧(无指令)绑定: 不绑定指令号 */
fccf_status fccf_bind_data(fccf *n, fccf_data_fn fn, void *user);

/* 应答绑定 */
fccf_status fccf_bind_reply(fccf *n, fccf_reply_fn fn, void *user);

/* 错误绑定: 按错误码; code = FCCF_ERR_ANY 为兜底 */
fccf_status fccf_bind_error(fccf *n, uint8_t code, fccf_error_fn fn, void *user);

/* ---------------- 发送 (异步, 需 fccf_poll 驱动重发) ----------------
 * 三档各用最小帧格式, 宽度自动选择(见 README「发送格式选择」):
 *   fccf_send_cmd       只发指令, 不带长度字段
 *   fccf_send_data      裸数据, 无指令字段
 *   fccf_send_cmd_data  指令 + 数据
 */
fccf_status fccf_send_cmd(fccf *n, uint32_t dst, uint32_t cmd);
fccf_status fccf_send_data(fccf *n, uint32_t dst, const void *data, uint32_t len);
fccf_status fccf_send_cmd_data(fccf *n, uint32_t dst, uint32_t cmd, const void *data, uint32_t len);

/* ---------------- 帧长预判 ----------------
 * 按「已经收到了 data 这 len 个字节的前缀」推算整帧长度(含帧头与 CRC)。
 * 返回整帧字节数; 信息不足(长度域都没收全)、帧头不对或字段非法时返回 -1。
 *
 * 纯函数, 不依赖 fccf 实例、不读也不改解析状态, 适合在串口中断里
 * 判断"这帧收完没有", 或提前拒绝超长帧。规则与编解码完全一致:
 * 多字节字段小端, ctrl 的宽度编码决定指令 / 长度字段大小;
 * 帧尾校验宽度由长度字段决定: 4 字节长度 -> 4 字节 CRC32, 否则 2 字节 CRC16。
 * 注意: 不做 CRC 校验, 也不判断是否发给本机。
 */
int fccf_frame_len(const uint8_t *data, uint32_t len);

/* 喂入接收字节: 返回本次收齐的帧数(含坏帧里重同步救出来的帧).
 * 坏帧会先尝试重同步, 救不出来才丢弃; 一次调用最多上报一次 FCCF_ERR_FRAME.
 * 在回调里重入调用会被忽略(返回 0), 不改变解析状态. */
int fccf_feed(fccf *n, const uint8_t *data, uint32_t len);

/* 周期驱动(建议 1 ms): 处理超时重发、超时上报、半帧静默丢弃 */
void fccf_poll(fccf *n, uint32_t now_ms);

bool fccf_busy(const fccf *n); /* 是否有在途事务 */
void fccf_abort(fccf *n);      /* 放弃在途事务 */

/* 拷出抗干扰统计(只读快照); out 为空则什么都不做 */
void fccf_stats_get(const fccf *n, fccf_stats *out);

#ifdef __cplusplus
}
#endif

#endif /* FCCF_H */
