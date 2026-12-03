#ifndef FCCF_DEF_H
#define FCCF_DEF_H

#include <stdint.h>

#define FCCF_HEAD_FLAG 0xAF

/* ---------------- 控制字节 (bit7 -> bit0) ----------------
 *
 *  bit7   m_s      0=单地址  1=主从模式(额外带 3 字节源地址)
 *  bit6   crc      0=无校验  1=帧尾 2 字节 CRC16-Modbus
 *  bit5   echo     0=普通应答 1=指令回显(应答回填请求指令号)
 *  bit4   addr_en  0=无地址段 1=携带 3 字节目标地址
 *  bit3:2 user_size  0/1/2/3 -> 无 / 1 / 2 / 4 字节
 *  bit1:0 len_size   0/1/2/3 -> 无 / 1 / 2 / 4 字节
 */
#define FCCF_CTRL_M_S     (1u << 7)
#define FCCF_CTRL_CRC     (1u << 6)
#define FCCF_CTRL_ECHO    (1u << 5)
#define FCCF_CTRL_ADDR_EN (1u << 4)

#define FCCF_USER_POS 2u
#define FCCF_USER_MASK (3u << FCCF_USER_POS)
#define FCCF_LEN_POS  0u
#define FCCF_LEN_MASK (3u << FCCF_LEN_POS)

/* 字段宽度编码 */
#define FCCF_SIZE_NONE 0u
#define FCCF_SIZE_1    1u
#define FCCF_SIZE_2    2u
#define FCCF_SIZE_4    3u

/* 地址 */
#define FCCF_ADDR_BYTES    3u          /* 地址固定 3 字节, 小端 */
#define FCCF_ADDR_NONE     0x000000ul  /* 保留: 无地址, 不可分配 */
#define FCCF_ADDR_MAX      0xFFFFFEul  /* 可分配上限 */
#define FCCF_ADDR_RESERVED 0xFFFFFFul  /* 保留: v0.1 广播值, 不再分配 */

/* ---------------- 应答错误码 (数据域首字节) ----------------
 * 0x00 成功; 0x01-0x0F 传输/指令层; 0x10-0x1F 数据/参数层;
 * 0x20-0x2F 资源/设备层; 0x7F 未指定。详见 README「错误码」。
 */
#define FCCF_ERR_NONE        0x00u
#define FCCF_ERR_UNKNOWN_CMD 0x01u
#define FCCF_ERR_PARAM       0x02u
#define FCCF_ERR_BUSY        0x03u
#define FCCF_ERR_FRAME       0x04u
#define FCCF_ERR_TIMEOUT     0x05u /* 主机本地: 50 ms 重发预算用尽 */
#define FCCF_ERR_DISCARD     0x06u /* 主机/从机本地: 超长或缓冲不足 */
#define FCCF_ERR_RANGE       0x10u
#define FCCF_ERR_LENGTH      0x11u
#define FCCF_ERR_UNSUPPORTED 0x12u
#define FCCF_ERR_STATE       0x13u
#define FCCF_ERR_STORAGE     0x20u
#define FCCF_ERR_HARDWARE    0x21u
#define FCCF_ERR_RESOURCE    0x22u
#define FCCF_ERR_NOT_READY   0x23u
#define FCCF_ERR_UNSPEC      0x7Fu

/* ---------------- 超时与重发 ----------------
 * 每 10 ms 一轮超时, 整个事务最多占用 50 ms:
 *   首发 t=0, 重发 t=10/20/30/40 (共 5 次发送), t=50 判超时。
 * 重发次数由预算推导, 改预算即可, 不要再单独改次数。
 */
#define FCCF_TIMEOUT_MS      10u                                         /* 单轮超时 */
#define FCCF_RETRY_BUDGET_MS 50u                                         /* 事务总预算 */
#define FCCF_RETRY_MAX       (FCCF_RETRY_BUDGET_MS / FCCF_TIMEOUT_MS - 1u) /* = 4 次重发 */
#define FCCF_DEDUP_MS        (FCCF_RETRY_BUDGET_MS + FCCF_TIMEOUT_MS)     /* = 60 ms */

#endif /* FCCF_DEF_H */
