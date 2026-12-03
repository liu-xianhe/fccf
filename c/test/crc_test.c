#include "../src/crc.h"
#include "test.h"

int main(void)
{
    static const uint8_t zeros[5] = {0};
    (void)zeros; /* 两种 CRC 都被裁剪时避免未使用警告 */

#if FCCF_FEAT_CRC16
    /* 原工程基准: 5 个 0x00 -> 标准 CRC 值 0x0024 (线上小端 24 00) */
    TEST(ModBusCRC16(zeros, 5) == 0x0024);

    /* "123456789" 标准 CRC-16/MODBUS 值 0x4B37 (线上小端 37 4B) */
    TEST(ModBusCRC16((const uint8_t *)"123456789", 9) == 0x4B37);

    /* 空输入: 初值原样返回 */
    TEST(ModBusCRC16(zeros, 0) == 0xFFFF);
#endif /* FCCF_FEAT_CRC16 */

#if FCCF_FEAT_CRC32
    /* CRC-32/ISO-HDLC (zlib 兼容): "123456789" -> 0xCBF43926 */
    TEST(Crc32ISOHDLC((const uint8_t *)"123456789", 9) == 0xCBF43926u);
    /* 5 个 0x00 -> 0xC622F71D */
    TEST(Crc32ISOHDLC(zeros, 5) == 0xC622F71Du);
    /* 空输入: init ^ xorout = 0 (与 zlib.crc32(b"") 一致) */
    TEST(Crc32ISOHDLC(zeros, 0) == 0x00000000u);
#endif /* FCCF_FEAT_CRC32 */

    return TEST_REPORT();
}
