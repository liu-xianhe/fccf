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
 * bit7 m_s      0=单地址  1=双地址（带源地址）
 * bit6 crc      0=无校验  1=帧尾校验
 * bit5 echo     0=普通    1=cmd_ctrl 之后插入 2 字节回传值，应答原样回填
 * bit4 type     0=正常消息 1=错误消息（协议层闭环，不进用户回调）
 * bit3:0        保留，必须为 0
 *
 * 这些位属于协议公共层，不参与命令空间匹配，也不由用户处理函数直接处理。
 */
#define FCCF_PROTO_M_S    (1u << 7)
#define FCCF_PROTO_CRC    (1u << 6)
#define FCCF_PROTO_ECHO   (1u << 5)
#define FCCF_PROTO_TYPE   (1u << 4)
#define FCCF_PROTO_TYPE_NORMAL 0u
#define FCCF_PROTO_TYPE_ERROR  FCCF_PROTO_TYPE
#define FCCF_PROTO_RESERVED_MASK 0x0Fu

/* ---------------- 命令控制字节 cmd_ctrl ----------------
 * bit7:6 addr_size  0/1/2/3 -> 0/1/2/4 字节目标地址
 * bit5:4 user_size  0/1/2/3 -> 0/1/2/4 字节定宽短数据
 * bit3:2 len_size   0/1/2/3 -> 0/1/2/4 字节数据长度
 * bit1:0            保留，必须为 0
 *
 * cmd_ctrl 单独构成命令身份：
 * 绑定只看 cmd_ctrl 整字节；user 是定宽可变数据，不参与匹配。
 * 事务匹配只看 proto 层的 16 位回传值，proto_ctrl 不影响命令分发。
 */
#define FCCF_CMD_ADDR_POS 6u
#define FCCF_CMD_ADDR_MASK (3u << FCCF_CMD_ADDR_POS)
#define FCCF_CMD_USER_POS 4u
#define FCCF_CMD_USER_MASK (3u << FCCF_CMD_USER_POS)
#define FCCF_CMD_LEN_POS  2u
#define FCCF_CMD_LEN_MASK (3u << FCCF_CMD_LEN_POS)
#define FCCF_CMD_RESERVED_MASK 0x03u

/* 字段宽度编码 */
#define FCCF_SIZE_NONE 0u
#define FCCF_SIZE_1    1u
#define FCCF_SIZE_2    2u
#define FCCF_SIZE_4    3u

/* 地址字段：由 cmd_ctrl.addr_size 决定宽度，小端；0 保留为无地址。 */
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
#define FCCF_RETRY_MAX       (FCCF_RETRY_BUDGET_MS / FCCF_TIMEOUT_MS - 1u)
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

#endif /* FCCF_DEF_H */
