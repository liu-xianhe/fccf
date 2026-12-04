#ifndef FCCF_H
#define FCCF_H

#include <stdbool.h>
#include <stdint.h>

#include "fccf_def.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------
 * 编译期容量（无动态分配，在包含本头文件前定义同名宏即可调整）
 *   FCCF_BIND_SLOTS  从机绑定表槽位，键为 cmd_ctrl（user 不参与匹配）
 *   FCCF_REQ_SLOTS   主机在途事务表槽位
 *   FCCF_ERR_SLOTS   错误码绑定表槽位
 * ------------------------------------------------------------------ */
#ifndef FCCF_BIND_SLOTS
#define FCCF_BIND_SLOTS 12u
#endif
#ifndef FCCF_REQ_SLOTS
#define FCCF_REQ_SLOTS 8u
#endif
#ifndef FCCF_ERR_SLOTS
#define FCCF_ERR_SLOTS 6u
#endif

/* 错误绑定的兜底码 */
#define FCCF_ERR_ANY 0xFFu

/* 返回码。协议错误码(0x01..0x7F)在错误消息数据域，这里只用于本地 API */
typedef enum {
    FCCF_OK = 0,
    FCCF_BAD_ARG = -1,   /* 参数非法 */
    FCCF_NO_SPACE = -2,  /* 缓冲/绑定表/事务表不够 */
    FCCF_TX_BUSY = -3,   /* 同键已有在途事务 */
    FCCF_NO_WRITE = -4,  /* write 回调为空 */
    FCCF_DISABLED = -5,  /* 请求了被编译期裁剪掉的功能 */
} fccf_status;

/* 发送出口 */
typedef void (*fccf_write_fn)(void *ctx, const uint8_t *data, uint32_t len);

typedef struct {
    uint32_t addr; /* 本机地址；0 = 不启用地址（点对点直连或主机无地址） */
    uint32_t dst;  /* 默认目标地址，send/request 传 0 时用这个 */
    bool require_crc; /* 严格模式: 只认带 CRC 的帧 */
    uint32_t timeout_ms;
    uint32_t retry_budget_ms;
    uint32_t frame_idle_ms;
    uint32_t resync_tries;
    uint8_t *tx_buf;
    uint32_t tx_cap;
    uint8_t *rx_buf;
    uint32_t rx_cap;
    uint8_t *dup_buf;
    uint32_t dup_cap;
    fccf_write_fn write;
    void *ctx;
} fccf_config;

/* 收到的帧。
 * proto_ctrl 是协议公共位；cmd_ctrl 单独构成命令身份。
 * user 是由 cmd_ctrl.user_size 声明的定宽短数据，可携带可变内容，
 * 因此**不参与命令匹配**，只由用户处理函数自行解释。
 * m_s=0 为单地址（总线：地址是从机身份），m_s=1 为双地址（目标 + 源，供交换设备）。
 * echo 位打开时，帧内紧跟 cmd_ctrl 之后有 2 字节回传值 echo_value，
 * 它属于协议层，不参与命令匹配，仅用于事务配对；应答必须原样回填。
 * 错误帧（is_error）的 user 字段固定 2 字节，承载错误码；不再使用数据域。 */
typedef struct {
    uint8_t proto_ctrl;
    uint8_t cmd_ctrl;
    uint32_t src;
    uint32_t dst;
    uint32_t user;
    uint16_t echo_value;
    bool echo;
    bool is_error;
    const uint8_t *data;
    uint32_t len;
} fccf_frame;

/* 从机成功应答内容。错误消息由库自动生成，不经过这里。
 * 回传值由库从请求帧原样回填，不在此结构里指定。
 * 应答 cmd_ctrl 可以与请求不同；0 表示沿用请求的 cmd_ctrl。 */
typedef struct {
    uint8_t cmd_ctrl;       /* 0 = 沿用请求的 cmd_ctrl */
    uint32_t user;          /* 应答 user，须符合应答 cmd_ctrl 的 user_size */
    const void *data;
    uint32_t len;
} fccf_response;

typedef struct {
    uint32_t frames;
    uint32_t bad;
    uint32_t drop;
    uint32_t resync;
    uint32_t unsupported;
} fccf_stats;

struct fccf;

/* 从机：按 cmd_ctrl 命中；req->user 是定宽可变数据，由回调自行解释。
 * 返回 0=成功并可填 resp，非 0=库自动组错误消息 */
typedef uint8_t (*fccf_cmd_fn)(struct fccf *n, const fccf_frame *req,
                               fccf_response *resp, void *ctx);
/* 主机：成功应答到达回调（按回传值配对） */
typedef void (*fccf_reply_fn)(struct fccf *n, const fccf_frame *f, void *ctx);
/* 本地错误回调：坏帧 / 超时 / 收到的错误消息 / 不支持功能 */
typedef void (*fccf_error_fn)(struct fccf *n, uint8_t code, void *ctx);

/* 绑定项：键 = cmd_ctrl 整字节，proto_ctrl 与 user 都不参与，无退路。
 * 一个 cmd_ctrl 只有一条绑定；user 的取值在运行时才由帧携带。 */
typedef struct {
    uint8_t cmd_ctrl;
    fccf_cmd_fn fn;
    void *ctx;
} fccf_binding;

typedef struct {
    uint8_t code; /* FCCF_ERR_ANY 表示兜底 */
    fccf_error_fn fn;
    void *ctx;
} fccf_err_bind;

/* 在途事务：主机 send / request 各占一槽。
 * 事务键是 16 位回传值 echo_value（协议层），与 cmd_ctrl / user 无关。
 * 重发时按这些参数重新编码，故调用者须保持 data 有效至事务结束。 */
typedef struct {
    bool active;
    uint8_t req_proto;
    uint8_t req_cmd;
    uint32_t req_user;
    uint16_t echo_value;
    fccf_reply_fn on_resp;
    void *ctx;
    uint32_t dst;
    uint32_t src;
    const uint8_t *data;
    uint32_t len;
    bool timer_valid;
    uint32_t timer_ms;
    uint32_t start_ms;
    uint32_t retry;
} fccf_txn;

typedef struct fccf {
    fccf_config cfg;

    uint8_t st;
    uint32_t pos, need, value, data_len;
    uint32_t addr_size, user_size, len_size;
    uint8_t proto_ctrl, cmd_ctrl;
    fccf_frame frame;
    bool in_cb;
    bool rx_dirty;
    uint32_t last_rx_ms;
    uint32_t tick_ms;
    fccf_stats stat;

    /* 从机绑定表 */
    fccf_binding binds[FCCF_BIND_SLOTS];
    uint8_t bind_cnt;
    fccf_err_bind err_binds[FCCF_ERR_SLOTS];
    uint8_t err_cnt;

    /* 主机在途事务表 */
    fccf_txn txns[FCCF_REQ_SLOTS];

    /* 重发去重（最近一次从机应答） */
    bool dup_valid;
    uint32_t dup_crc;
    uint32_t dup_tick;
    uint32_t dup_len;
} fccf;

fccf_config fccf_config_default(void);
fccf_status fccf_init(fccf *n, const fccf_config *cfg);

/* 从机绑定：只按 cmd_ctrl 整字节精确匹配，重复绑定同 cmd_ctrl 即覆盖；满返回 NO_SPACE。
 * user 不参与绑定：同一条命令的 user 字段允许逐帧变化（序号、子类型、参数标签等）。 */
fccf_status fccf_bind(fccf *n, uint8_t cmd_ctrl,
                      fccf_cmd_fn fn, void *ctx);
fccf_status fccf_bind_error(fccf *n, uint8_t code, fccf_error_fn fn, void *ctx);

/* 主机发送。
 * proto_ctrl 指定协议公共位（地址模式/CRC/回传/正常消息）；type 位由库管理。
 * cmd_ctrl 完整指定命令字段格式（地址/user/长度宽度），它本身就是命令键。
 * user 是随帧携带的定宽数据，发送时显式给值，但不受绑定约束。
 * echo_value 在 proto_ctrl 的 ECHO 位打开时写到 cmd_ctrl 之后；
 * request 要求 ECHO 位打开，回传值是事务唯一键，应答必须原样回填。
 * m_s=1 时必须同时提供非 0 的目标地址和本机源地址（cfg.addr != 0）。
 */
fccf_status fccf_send(fccf *n, uint32_t dst,
                      uint8_t proto_ctrl, uint8_t cmd_ctrl, uint32_t user,
                      uint16_t echo_value,
                      const void *data, uint32_t len);
fccf_status fccf_request(fccf *n, uint32_t dst,
                         uint8_t proto_ctrl, uint8_t cmd_ctrl, uint32_t user,
                         uint16_t echo_value,
                         const void *data, uint32_t len,
                         fccf_reply_fn on_resp, void *ctx);

/* 帧长预判：纯函数，信息不足/帧头错/字段非法返回 -1 */
int fccf_frame_len(const uint8_t *data, uint32_t len);

int fccf_feed(fccf *n, const uint8_t *data, uint32_t len);
void fccf_poll(fccf *n, uint32_t now_ms);

bool fccf_busy(const fccf *n);
void fccf_abort(fccf *n);
void fccf_abort_req(fccf *n, uint16_t echo_value);
void fccf_stats_get(const fccf *n, fccf_stats *out);

#ifdef __cplusplus
}
#endif

#endif /* FCCF_H */
