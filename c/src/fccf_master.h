#ifndef FCCF_MASTER_H
#define FCCF_MASTER_H

/* ==================================================================
 * fccf_master.h —— 主机端接口
 *
 * 主机做的事：发请求（request）、收应答（reply 回调）、超时重传、
 * 事务配对。它不该调用 bind —— 那个方向是设备端的事。
 *
 * 前置条件：
 *   cfg.role = FCCF_ROLE_MASTER
 *   cfg.dst  = 默认目标地址（或每帧显式给 dst）
 *
 * 典型流程：
 *   1. fccf_init(&node, &cfg)
 *   2. fccf_bind_error(&node, FCCF_ERR_ANY, on_error, NULL)   // 公共接口
 *   3. 定时 fccf_poll(&node, now_ms)                          // 驱动超时重传
 *   4. fccf_feed(&node, buf, len)                             // 收到字节就喂
 *   5. fccf_request(...) 发起事务 → 应答 / 错误从回调出
 *
 * 回传值 echo_value 属于协议层：库从 0 开始自增分配（回绕 0xFFFF，
 * 跳过在途事务占用的值）。调用方既不需要给、也拿不到它，
 * 事务配对靠「哪个 request 的回调」而不是靠数字。
 *
 * 编译期：FCCF_FEAT_MASTER=0 时本文件不会被 fccf.h 引入，
 * 事务表（FCCF_REQ_SLOTS）也不进 fccf 结构体。
 * ================================================================== */

#include "fccf.h"

#if !FCCF_FEAT_MASTER
#error "fccf_master.h: 本次构建已关闭 FCCF_FEAT_MASTER，主机接口不可用"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* 发送、不作事务登记：只出一帧，不重传、不判超时、不收应答回调。
 * proto_ctrl 指定协议公共位（地址模式/CRC/回传）；type 位由库管理。
 * cmd_ctrl 完整指定命令字段格式（user/长度宽度），它本身就是命令键。
 * user 是随帧携带的定宽数据，发送时显式给值。
 * 打开 ECHO 位时回传值同样由库分配——没有事务，它只是让对端原样回填。
 * m_s=1 时必须同时提供非 0 的目标地址和本机源地址（cfg.addr != 0）。 */
fccf_status fccf_send(fccf *n, uint32_t dst,
                      uint8_t proto_ctrl, uint8_t cmd_ctrl, uint32_t user,
                      const void *data, uint32_t len);

/* 发送并建事务：要求 proto_ctrl 打开 ECHO 位、on_resp 非空，否则 BAD_ARG。
 * 回传值与事务槽位都由库分配；成功应答进 on_resp，错误消息与超时进错误通道。
 * 事务表满返回 FCCF_NO_SPACE；单地址总线已有在途事务返回 FCCF_TX_BUSY。
 * 重传期间会按同样的参数重新编码，调用者须保持 data 有效至事务结束。 */
fccf_status fccf_request(fccf *n, uint32_t dst,
                         uint8_t proto_ctrl, uint8_t cmd_ctrl, uint32_t user,
                         const void *data, uint32_t len,
                         fccf_reply_fn on_resp, void *ctx);

/* 是否有在途事务 */
bool fccf_busy(const fccf *n);

/* 丢弃全部在途事务（不等应答、不报错）。
 * 事务标识不对外暴露，所以只有“全部取消”，没有按 id 取消。 */
void fccf_abort(fccf *n);

#ifdef __cplusplus
}
#endif

#endif /* FCCF_MASTER_H */
