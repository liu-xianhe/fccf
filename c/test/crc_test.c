#include "../src/crc.h"
#include "test.h"

int main(void)
{
    static const uint8_t zeros[5] = {0};

    /* 原工程基准: 5 个 0x00 -> 0x2400 (标准 CRC 值 0x0024 的字节交换形式) */
    TEST(ModBusCRC16(zeros, 5) == 0x2400);

    /* "123456789" 标准 CRC-16/MODBUS 值 0x4B37 -> 本实现返回 0x374B */
    TEST(ModBusCRC16((const uint8_t *)"123456789", 9) == 0x374B);

    /* 空输入: 初值原样返回 */
    TEST(ModBusCRC16(zeros, 0) == 0xFFFF);

    return TEST_REPORT();
}
