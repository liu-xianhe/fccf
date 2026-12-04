#ifndef FCCF_SLAVE_H
#define FCCF_SLAVE_H

/* ==================================================================
 * fccf_slave.h —— 设备端（从机）接口
 *
 * 设备端做的事：收请求、按 cmd_ctrl 找到处理函数、把应答交回库。
 * 地址回填、回传值回填、错误帧组包、重发去重全在库里，设备端只给数据。
 *
 * 前置条件：
 *   cfg.role = FCCF_ROLE_SLAVE
 *   cfg.addr = 本机地址（总线模式必须非 0）
 *
 * 典型流程：
 *   1. fccf_init(&node, &cfg)
 *   2. fccf_bind(&node, 0x10, on_write, NULL)        // 按 cmd_ctrl 绑命令
 *      fccf_bind(&node, 0x54, on_read,  NULL)        // rw 位参与身份
 *   3. fccf_bind_error(&node, FCCF_ERR_ANY, on_error, NULL)   // 公共接口
 *   4. fccf_feed(&node, buf, len)                    // 收到字节就喂
 *      fccf_poll(&node, now_ms)                      // 半帧超时复位
 *
 * 编译期：FCCF_FEAT_SLAVE=0 时本文件不会被 fccf.h 引入，
 * 绑定表（FCCF_BIND_SLOTS）也不进 fccf 结构体。
 * ================================================================== */

#include "fccf.h"

#if !FCCF_FEAT_SLAVE
#error "fccf_slave.h: 本次构建已关闭 FCCF_FEAT_SLAVE，设备端接口不可用"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* 绑定一条命令。只按 cmd_ctrl 整字节精确匹配（err 位必须为 0），
 * 重复绑同一个 cmd_ctrl 即覆盖；表满返回 FCCF_NO_SPACE。
 * user 不参与绑定：同一条命令的 user 字段允许逐帧变化（序号、子类型、参数标签等）。
 * 回调签名见 fccf_cmd_fn：只收 user 与数据域，返回状态码或应答数据。 */
fccf_status fccf_bind(fccf *n, uint8_t cmd_ctrl, fccf_cmd_fn fn, void *ctx);

#ifdef __cplusplus
}
#endif

#endif /* FCCF_SLAVE_H */
