#ifndef CRC_H
#define CRC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CRC16-Modbus: poly 0xA001, init 0xFFFF, 不反射输出。
 * 返回值高字节先发: 编码处按低字节先写, 线上即为高字节在前。
 * 与 Modbus RTU 的发送顺序相反, 详见 crc.c 文件头。 */
uint16_t ModBusCRC16(const uint8_t *data, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* CRC_H */
