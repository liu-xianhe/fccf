#ifndef FCCF_H
#define FCCF_H

#include <stdbool.h>
#include <stdint.h>

#include "fccf_def.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==================================================================
 * 头文件分层
 *
 *   fccf.h         公共层——配置、帧描述、生命周期、字节流、错误通道。
 *                  主从两侧都要用，不含任何角色专属 API。
 *   fccf_master.h  主机接口——send / request / abort / busy，
 *                  以及在途事务表（FCCF_REQ_SLOTS）。
 *   fccf_slave.h   设备端接口——bind（命令回调）/ 命令绑定表
 *                  （FCCF_BIND_SLOTS）。
 *
 * 本文件按编译期开关自动包含对应的角色头：
 *   FCCF_FEAT_MASTER=1  引入 fccf_master.h
 *   FCCF_FEAT_SLAVE=1   引入 fccf_slave.h
 * 两者默认都开。只做从机的固件用 -DFCCF_FEAT_MASTER=0 编译，
 * 主机 API 与事务表一起消失，不占 RAM。
 * ================================================================== */

/* ------------------------------------------------------------------
 * 编译期容量（无动态分配，在包含本头文件前定义同名宏即可调整）
 *   FCCF_BIND_SLOTS  设备端绑定表槽位，键为 cmd_ctrl（user 不参与匹配）
 *   FCCF_REQ_SLOTS   主机在途事务表槽位
 *   FCCF_ERR_SLOTS   错误码绑定表槽位（主从共用）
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

/* 节点角色：读方向下“长度字段是声明还是计数”由此决定。
 * MASTER 收到的帧是应答（rw=1 时按长度字段读数据域）；
 * SLAVE / BOTH 收到的帧按请求处理（rw=1 时没有数据域）。
 * 一主多从总线上每个节点只承担一种角色。 */
typedef enum {
    FCCF_ROLE_BOTH = 0,
    FCCF_ROLE_MASTER = 1,
    FCCF_ROLE_SLAVE = 2,
} fccf_role;

struct fccf;
struct fccf_frame;

typedef struct fccf fccf;
typedef struct fccf_frame fccf_frame;

/* 原始帧钩子（可选）：每收齐一帧、分发之前回调一次。
 * 业务回调看不到地址与回传值，桥接/诊断/日志需要时挂这里。
 * 只读，不要在钩子里修改帧；要发帧请用 fccf_send（主机）。
 * 主从两侧都可以挂。 */
typedef void (*fccf_raw_fn)(void *ctx, const fccf_frame *f);

/* 本地错误回调：坏帧 / 超时 / 收到的错误消息 / 不支持功能。
 * 主从共用同一条通道，用 fccf_bind_error 按错误码分派。 */
typedef void (*fccf_error_fn)(fccf *n, uint8_t code, void *ctx);

typedef struct {
    uint32_t addr; /* 本机地址；0 = 不启用地址（点对点直连或主机无地址） */
    fccf_role role; /* 读帧方向判定，默认 BOTH（按请求解析） */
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
    fccf_raw_fn on_raw_frame; /* 可选原始帧钩子，NULL = 不启用 */
    void *raw_ctx;
} fccf_config;

/* 解码后的完整帧。**只出现在 on_raw_frame 钩子里**，业务回调看不到它：
 * 那两个回调只收 user 与数据域，协议细节留在库内。
 * proto_ctrl 是协议公共位（全程不变）；cmd_ctrl 单独构成命令身份。
 * user 是由 cmd_ctrl.user_size 声明的定宽短数据，可携带可变内容，
 * 因此**不参与命令匹配**，只由用户处理函数自行解释。
 * m_s=0 为单地址（总线：地址是从机身份），m_s=1 为双地址（目标 + 源，供交换设备）。
 * echo 位打开时，帧内紧跟 cmd_ctrl 之后有 2 字节回传值 echo_value，
 * 它属于协议层，不参与命令匹配，仅用于事务配对；应答必须原样回填。
 * 读请求（is_read）的长度字段是“要读多少字节”的声明，data 为 NULL、len 即声明值；
 * 写请求与应答的 len 是数据域字节数。
 * 错误帧（is_error）的 user 字段固定 2 字节，承载错误码；不再使用数据域。 */
struct fccf_frame {
    uint8_t proto_ctrl;
    uint8_t cmd_ctrl;
    uint32_t src;
    uint32_t dst;
    uint32_t user;
    uint16_t echo_value;
    bool echo;
    bool is_read;   /* cmd_ctrl.rw：1=读 */
    bool is_error;  /* cmd_ctrl.err：1=错误消息 */
    const uint8_t *data;
    uint32_t len;
};

typedef struct {
    uint32_t frames;
    uint32_t bad;
    uint32_t drop;
    uint32_t resync;
    uint32_t unsupported;
} fccf_stats;

/* ==================================================================
 * 角色相关类型
 * 这些类型只服务于对应角色的 API，但 fccf 结构体要内联存放它们的表，
 * 所以定义留在这里；函数声明在各自的角色头文件里。
 * ================================================================== */

#if FCCF_FEAT_MASTER
/* 主机：成功应答到达（按回传值配对，回调本身即事务身份，不需要 frame）。
 * user 是应答 user（= 请求 user），data / len 是应答数据域。 */
typedef void (*fccf_reply_fn)(uint32_t user, const uint8_t *data, uint32_t len,
                              void *ctx);

/* 在途事务：主机 send / request 各占一槽。
 * 事务键是 16 位回传值 echo_value（协议层，由库从 0 自增分配），与 cmd_ctrl / user 无关。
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
#endif /* FCCF_FEAT_MASTER */

#if FCCF_FEAT_SLAVE
/* 设备端：用户视角只有数据。入参是请求里的 user 与数据域，出参是应答数据。
 * 地址、回传值、cmd_ctrl、三种宽度、CRC、错误帧全部由库处理，用户碰不到。
 *
 * user         命令携带的定宽短数据（宽度由 cmd_ctrl.user_size 决定）
 * in / in_len  请求数据域；读命令（rw=1）没有数据域，in=NULL，
 *              in_len 是主机声明的读取大小
 * out / out_len 应答数据：*out 指向调用方自己的缓冲区（库不拷贝也不释放），
 *              *out_len 是应答字节数，0 表示不带数据
 *
 * 返回 FCCF_ERR_NONE 表示成功；其它值由库自动组错误帧（cmd_ctrl.err=1），值即错误码。
 * 应答的 cmd_ctrl 与 user 都沿用请求，回传值原样回填——用户只决定数据域与状态。 */
typedef uint8_t (*fccf_cmd_fn)(uint32_t user,
                               const uint8_t *in, uint32_t in_len,
                               const uint8_t **out, uint32_t *out_len,
                               void *ctx);

/* 绑定项：键 = cmd_ctrl 去掉 err 位（rw 参与身份），proto_ctrl 与 user 都不参与。
 * 一个 cmd_ctrl 只有一条绑定；user 的取值在运行时才由帧携带。 */
typedef struct {
    uint8_t cmd_ctrl;
    fccf_cmd_fn fn;
    void *ctx;
} fccf_binding;
#endif /* FCCF_FEAT_SLAVE */

typedef struct {
    uint8_t code; /* FCCF_ERR_ANY 表示兜底 */
    fccf_error_fn fn;
    void *ctx;
} fccf_err_bind;

/* ==================================================================
 * 实例。字段全部由库维护，业务代码不应直接访问；
 * 按角色裁剪后，无关的表整个消失。
 * ================================================================== */
struct fccf {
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

#if FCCF_FEAT_SLAVE
    /* 设备端：命令绑定表 */
    fccf_binding binds[FCCF_BIND_SLOTS];
    uint8_t bind_cnt;
    /* 重发去重（最近一次设备端应答） */
    bool dup_valid;
    uint32_t dup_crc;
    uint32_t dup_tick;
    uint32_t dup_len;
#endif

    /* 错误通道：主从共用 */
    fccf_err_bind err_binds[FCCF_ERR_SLOTS];
    uint8_t err_cnt;

#if FCCF_FEAT_MASTER
    /* 主机：在途事务表 + 回传值分配游标 */
    fccf_txn txns[FCCF_REQ_SLOTS];
    uint16_t echo_next; /* 下一个回传值，0 起自增，回绕 0xFFFF */
#endif
};

/* ==================================================================
 * 公共接口（主从通用）
 * ================================================================== */
fccf_config fccf_config_default(void);
fccf_status fccf_init(fccf *n, const fccf_config *cfg);

/* 错误码绑定，主从共用：坏帧、超时、收到的错误消息、裁剪掉的功能都从这里出。
 * FCCF_ERR_ANY 是兜底项，精确码优先。 */
fccf_status fccf_bind_error(fccf *n, uint8_t code, fccf_error_fn fn, void *ctx);

/* 帧长预判：纯函数，信息不足/帧头错/字段非法返回 -1。
 * 读帧（rw=1）的长度字段在请求里是声明、在应答里是计数，故需给出方向：
 * is_reply=false 按请求算（无数据域），true 按应答算（含数据域）。
 * fccf_frame_len 等价于 is_reply=false。 */
int fccf_frame_len_ex(const uint8_t *data, uint32_t len, bool is_reply);
int fccf_frame_len(const uint8_t *data, uint32_t len);

int fccf_feed(fccf *n, const uint8_t *data, uint32_t len);
void fccf_poll(fccf *n, uint32_t now_ms);
void fccf_stats_get(const fccf *n, fccf_stats *out);

/* ==================================================================
 * 角色接口（按 FCCF_FEAT_MASTER / FCCF_FEAT_SLAVE 引入）
 * ================================================================== */
#if FCCF_FEAT_MASTER
#include "fccf_master.h"
#endif

#if FCCF_FEAT_SLAVE
#include "fccf_slave.h"
#endif

#ifdef __cplusplus
}
#endif

#endif /* FCCF_H */
