#ifndef FCCF_DEF_H
#define FCCF_DEF_H

#include <stdint.h>

#define FCCF_HEAD_FLAG 0xAF

/* ---------------- 控制字节 (bit7 -> bit0) ----------------
 *
 *  bit7   m_s      0=单地址  1=主从模式(额外带 2 字节源地址)
 *  bit6   crc      0=无校验  1=帧尾带校验: len_size=4 时 4 字节 CRC32,
 *                                        否则 2 字节 CRC16-Modbus
 *  bit5   echo     0=普通应答 1=指令回显(应答回填请求指令号)
 *  bit4   addr_en  0=无地址段 1=携带 2 字节目标地址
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

/* 地址: addr_en=1 时固定 2 字节小端; 目标/源地址同宽 */
#define FCCF_ADDR_BYTES    2u          /* 地址固定 2 字节, 小端 */
#define FCCF_ADDR_NONE     0x0000ul    /* 保留: 无地址, 不可分配 */
#define FCCF_ADDR_MAX      0xFFFEul    /* 可分配上限 */
#define FCCF_ADDR_RESERVED 0xFFFFul    /* 保留: v0.1 广播值, 不再分配 */

/* CRC 宽度: 由长度字段宽度决定 (len_size 编码 3 = 4 字节长度) */
#define FCCF_CRC16_BYTES   2u
#define FCCF_CRC32_BYTES   4u

/* ---------------- 功能裁剪 (编译期, 在包含本头文件前 -D 覆盖) ----------------
 * 每个开关 0=关闭/1=开启, 默认全开以保持完整协议行为。
 * 关闭某功能后: 发送侧不再生成对应字段(自动降级), 接收侧若收到置位了
 * 对应控制位的帧, 立即上报 FCCF_ERR_UNSUPPORTED 并丢弃, 相关编解码代码
 * 被 #if 编译掉, 不占 flash / RAM。
 *
 *   FCCF_FEAT_ADDR   目标/源地址段 (bit4 addr_en, bit7 m_s 的地址部分)
 *   FCCF_FEAT_SRC    主从源地址 (bit7 m_s)
 *   FCCF_FEAT_ECHO   指令回显 (bit5 echo)
 *   FCCF_FEAT_CRC16  CRC16 校验 (len_size != 4 时的校验)
 *   FCCF_FEAT_CRC32  CRC32 校验 (len_size == 4 时的校验)
 *   FCCF_FEAT_LONG   4 字节长度字段 + CRC32 触发条件 (len_size = 4)
 *
 * 依赖约束: CRC32 只在 LONG 开启时有意义; 单独关闭 CRC32 时, 带 4 字节
 * 长度字段的帧仍会被 CRC16 校验(宽度按 crc_bytes 退化为 2)? 不会 —— 为
 * 保持线上格式唯一, LONG=1 且 CRC32=0 时, 收到 len_size=4 的校验帧直接
 * 上报 UNSUPPORTED。发送侧 len>0xFFFF 且 LONG=0 时返回 FCCF_DISABLED。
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

/* ---------------- 抗干扰参数 (无关数据/噪声防护) ----------------
 * 串口上可能挂着别的设备、上电毛刺、拔插抖动。以下参数保证这些字节
 * 既不会"误开一帧", 也不会把真帧吞掉或撑爆缓冲:
 *
 *   FCCF_FRAME_IDLE_MS  半帧静默超时: 收到一半就断流超过该时间即丢弃残帧,
 *                       防止它和后面无关的数据粘成一帧。0 = 关闭。
 *                       低波特率(9600)要把一帧的传输时间算进来, 见 README。
 *   FCCF_RESYNC_TRIES   一个坏帧内部最多重同步几次(防止对抗性数据造成平方开销)
 *   FCCF_RX_MIN         接收缓冲最小字节数(必须能装下最短合法帧)
 *   FCCF_TX_MIN         发送缓冲最小字节数(必须能装下最短应答帧)
 */
#define FCCF_FRAME_IDLE_MS 100u
#define FCCF_RESYNC_TRIES  4u
#define FCCF_RX_MIN        4u
#define FCCF_TX_MIN        6u

#endif /* FCCF_DEF_H */
