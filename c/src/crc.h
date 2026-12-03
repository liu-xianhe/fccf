#ifndef CRC_H
#define CRC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CRC16-Modbus: poly 0xA001, init 0xFFFF, 不反射输出。
 * 返回标准 CRC 寄存器值; 编码处按低字节先写, 线上即为小端(低字节先发)。
 * 与 Modbus RTU 的发送顺序一致, 详见 crc.c 文件头。 */
uint16_t ModBusCRC16(const uint8_t *data, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* CRC_H */
