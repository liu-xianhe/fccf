#ifndef CRC_H
#define CRC_H

#include <stdint.h>

#include "fccf_def.h" /* 功能裁剪开关 */

#ifdef __cplusplus
extern "C" {
#endif

/* CRC16-Modbus: poly 0xA001, init 0xFFFF, 不反射输出。
 * 返回标准 CRC 寄存器值; 编码处按低字节先写, 线上即为小端(低字节先发)。
 * 与 Modbus RTU 的发送顺序一致, 详见 crc.c 文件头。 */
#if FCCF_FEAT_CRC16
uint16_t ModBusCRC16(const uint8_t *data, uint32_t len);
#endif

/* CRC-32/ISO-HDLC: poly 0xEDB88320 (反射), init/xorout 0xFFFFFFFF.
 * 与 zlib.crc32 一致: "123456789" -> 0xCBF43926。
 * 返回标准寄存器值; 编码处按低字节先写, 线上为小端(低字节先发)。 */
#if FCCF_FEAT_CRC32
uint32_t Crc32ISOHDLC(const uint8_t *data, uint32_t len);
#endif

#ifdef __cplusplus
}
#endif

#endif /* CRC_H */
