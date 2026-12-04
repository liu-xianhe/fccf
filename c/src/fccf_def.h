#ifndef FCCF_DEF_H
#define FCCF_DEF_H

#include <stdint.h>

/* ---------------- 帧头 ----------------
 * v0.7 起帧头固定为两字节 AF 55。AF 之后必须是 55，
 * 单个 AF 只是噪声，不启动解析。
 */
#define FCCF_HEAD1 0xAFu
#define FCCF_HEAD2 0x55u
#define FCCF_HEADER_BYTES 2u

/* ---------------- 协议控制字节 proto_ctrl ----------------
 * bit7   m_s       0=单地址  1=双地址（带源地址）
 * bit6   crc       0=无校验  1=帧尾校验
 * bit5   echo      0=普通    1=cmd_ctrl 之后插入 2 字节回传值，应答原样回填
 * bit4:3 addr_size 0/1/2/3 -> 0/1/2/4 字节地址；0 = 点对点直连无地址
 * bit2:0           保留，必须为 0
 *
 * 这些位属于协议公共层，**全程不变**：请求、成功应答、错误帧逐位相同。
 * 地址宽度是链路属性，因此放在这里而不是命令空间。
 */
#define FCCF_PROTO_M_S       (1u << 7)
#define FCCF_PROTO_CRC       (1u << 6)
#define FCCF_PROTO_ECHO      (1u << 5)
#define FCCF_PROTO_ADDR_POS  3u
#define FCCF_PROTO_ADDR_MASK (3u << FCCF_PROTO_ADDR_POS)
#define FCCF_PROTO_RESERVED_MASK 0x07u

/* ---------------- 用户控制字节 cmd_ctrl ----------------
 * bit7   err       0=正常消息  1=错误消息（错误码固定 2 字节 user）
 * bit6   rw        0=写  1=读（长度字段只声明读取大小，请求不带数据）
 * bit5:4 user_size 0/1/2/3 -> 0/1/2/4 字节定宽短数据
 * bit3:2 len_size  0/1/2/3 -> 0/1/2/4 字节长度字段
 * bit1:0           保留，必须为 0
 *
 * cmd_ctrl 单独构成命令身份，随请求变化：
 * 绑定键为 cmd_ctrl 的 err=0 形式（FCCF_CMD_KEY_MASK），rw 参与身份，user 不参与。
 */
#define FCCF_CMD_ERR        (1u << 7)
#define FCCF_CMD_RW         (1u << 6)
#define FCCF_CMD_USER_POS   4u
#define FCCF_CMD_USER_MASK  (3u << FCCF_CMD_USER_POS)
#define FCCF_CMD_LEN_POS    2u
#define FCCF_CMD_LEN_MASK   (3u << FCCF_CMD_LEN_POS)
#define FCCF_CMD_RESERVED_MASK 0x03u
#define FCCF_CMD_KEY_MASK   0x7Fu

/* 字段宽度编码 */
#define FCCF_SIZE_NONE 0u
#define FCCF_SIZE_1    1u
#define FCCF_SIZE_2    2u
#define FCCF_SIZE_4    3u

/* 地址宽度的 proto_ctrl 片段，便于组合：
 * 例如 fccf_send(n, 0xA5, FCCF_PROTO_ECHO | FCCF_PROTO_A2, ...) */
#define FCCF_PROTO_A1 ((uint8_t)(FCCF_SIZE_1 << FCCF_PROTO_ADDR_POS))
#define FCCF_PROTO_A2 ((uint8_t)(FCCF_SIZE_2 << FCCF_PROTO_ADDR_POS))
#define FCCF_PROTO_A4 ((uint8_t)(FCCF_SIZE_4 << FCCF_PROTO_ADDR_POS))

/* 地址字段：由 proto_ctrl.addr_size 决定宽度，小端；0 保留为无地址。 */
#define FCCF_ADDR_NONE     0x00000000u
#define FCCF_ADDR_MAX      0xFFFFFFFEu
#define FCCF_ADDR_RESERVED 0xFFFFFFFFu

/* CRC 宽度：len_size=4 时用 4 字节 CRC32，否则 2 字节 CRC16-Modbus。 */
#define FCCF_CRC16_BYTES 2u
#define FCCF_CRC32_BYTES 4u

/* ---------------- 应答错误码（错误消息固定 2 字节 user） ---------------- */
#define FCCF_ERR_NONE        0x00u
#define FCCF_ERR_UNKNOWN_CMD 0x01u
#define FCCF_ERR_PARAM       0x02u
#define FCCF_ERR_BUSY        0x03u
#define FCCF_ERR_FRAME       0x04u
#define FCCF_ERR_TIMEOUT     0x05u
#define FCCF_ERR_DISCARD     0x06u
#define FCCF_ERR_RANGE       0x10u
#define FCCF_ERR_LENGTH      0x11u
#define FCCF_ERR_UNSUPPORTED 0x12u
#define FCCF_ERR_STATE       0x13u
#define FCCF_ERR_STORAGE     0x20u
#define FCCF_ERR_HARDWARE    0x21u
#define FCCF_ERR_RESOURCE    0x22u
#define FCCF_ERR_NOT_READY   0x23u
#define FCCF_ERR_UNSPEC      0x7Fu

/* ---------------- 超时与重发 ---------------- */
#define FCCF_TIMEOUT_MS      10u
#define FCCF_RETRY_BUDGET_MS 50u
#define FCCF_TRIES_MAX       5u   /* 首发 + 4 次重传，不超过 5 次 */
#define FCCF_RETRY_MAX       (FCCF_TRIES_MAX - 1u)
#define FCCF_DEDUP_MS        (FCCF_RETRY_BUDGET_MS + FCCF_TIMEOUT_MS)

/* ---------------- 抗干扰参数 ---------------- */
#define FCCF_FRAME_IDLE_MS 100u
#define FCCF_RESYNC_TRIES  4u
#define FCCF_RX_MIN        4u
#define FCCF_TX_MIN        6u

/* ---------------- 编译期裁剪 ----------------
 * 关闭某功能后：发送侧自动降级，接收侧收到置位对应控制位的帧
 * 上报 FCCF_ERR_UNSUPPORTED 并丢弃。
 */
#ifndef FCCF_FEAT_ADDR
#define FCCF_FEAT_ADDR  1u
#endif
#ifndef FCCF_FEAT_SRC
#define FCCF_FEAT_SRC   1u
#endif
#ifndef FCCF_FEAT_ECHO
#define FCCF_FEAT_ECHO  1u
#endif
#ifndef FCCF_FEAT_CRC16
#define FCCF_FEAT_CRC16 1u
#endif
#ifndef FCCF_FEAT_CRC32
#define FCCF_FEAT_CRC32 1u
#endif
#ifndef FCCF_FEAT_LONG
#define FCCF_FEAT_LONG  1u
#endif

/* ---------------- 角色裁剪 ----------------
 * 一个节点只承担一种角色，两套接口互斥：
 *   FCCF_FEAT_MASTER  主机接口（fccf_master.h）：发请求、收应答、事务与重传
 *   FCCF_FEAT_SLAVE   设备端接口（fccf_slave.h）：收请求、发应答、命令绑定
 * 关掉哪一半，哪一半的 API 就完全不声明，对应的表（在途事务 / 命令绑定）
 * 也不进 fccf 结构体——只做从机的固件不为事务表付内存。
 * 两个都开等于 FCCF_ROLE_BOTH（网关/桥接），默认如此。
 * 两个都关没有意义，编译期直接报错。
 */
#ifndef FCCF_FEAT_MASTER
#define FCCF_FEAT_MASTER 1u
#endif
#ifndef FCCF_FEAT_SLAVE
#define FCCF_FEAT_SLAVE  1u
#endif
#if !FCCF_FEAT_MASTER && !FCCF_FEAT_SLAVE
#error "FCCF: 至少需要一种角色（FCCF_FEAT_MASTER / FCCF_FEAT_SLAVE 不能同时为 0）"
#endif

#endif /* FCCF_DEF_H */
