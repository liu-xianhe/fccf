/* 功能裁剪专项测试。
 *
 * 本文件用 -D 覆盖裁剪开关编译多次, 验证:
 *   1. 被裁剪的功能收到对应控制位 -> FCCF_ERR_UNSUPPORTED 错误回调 + 统计
 *   2. 被裁剪的功能不会生成对应发送字段
 *   3. 关闭 CRC 时整帧按无校验解析
 * 默认全开时退化为"全部功能都支持"的基线检查。
 */
#include <string.h>

#include "../src/crc.h"
#include "../src/fccf.h"
#include "test.h"

static uint8_t tx_buf[256], rx_buf[256], dup_buf[64];
static uint8_t out[256];
static uint32_t out_len, out_cnt;
static uint8_t err_seen[16];
static uint32_t err_cnt;
static fccf *g_node;

static void fake_write(void *ctx, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    memcpy(&out[out_len], data, len);
    out_len += len;
    out_cnt++;
}

static void on_err(fccf *n, uint8_t code, void *user)
{
    (void)n;
    (void)user;
    if (err_cnt < sizeof(err_seen))
        err_seen[err_cnt++] = code;
}

static void clear(void)
{
    out_len = out_cnt = err_cnt = 0;
    memset(err_seen, 0, sizeof(err_seen));
}

static void setup(fccf *n, bool crc, bool echo, uint32_t addr)
{
    fccf_config cfg = fccf_config_default();
    cfg.addr = addr;
    cfg.dst = 0xA5;
    cfg.crc = crc;
    cfg.echo = echo;
    cfg.tx_buf = tx_buf;
    cfg.tx_cap = sizeof(tx_buf);
    cfg.rx_buf = rx_buf;
    cfg.rx_cap = sizeof(rx_buf);
    cfg.dup_buf = dup_buf;
    cfg.dup_cap = sizeof(dup_buf);
    cfg.write = fake_write;
    TEST(fccf_init(n, &cfg) == FCCF_OK);
    TEST(fccf_bind_error(n, FCCF_ERR_UNSUPPORTED, on_err, NULL) == FCCF_OK);
    g_node = n;
}

/* 喂一帧并期望 UNSUPPORTED 错误回调(计数 1) */
static void expect_unsupported(fccf *n, const char *hex)
{
    uint8_t f[64];
    uint32_t n2 = 0;
    const char *s = hex;
    clear();
    while (*s) {
        unsigned v = 0;
        int i;
        while (*s == ' ')
            s++;
        if (!*s)
            break;
        for (i = 0; i < 2; i++) {
            char c = *s++;
            v <<= 4;
            v |= (unsigned)(c <= '9' ? c - '0' : c - 'A' + 10);
        }
        f[n2++] = (uint8_t)v;
    }
    TEST(fccf_feed(n, f, n2) == 0);
    TEST(err_cnt == 1);
    TEST(err_seen[0] == FCCF_ERR_UNSUPPORTED);
    fccf_stats st;
    fccf_stats_get(n, &st);
    TEST(st.unsupported >= 1);
}

int main(void)
{
    fccf n;
    static uint8_t one[1] = {0x5A};
    (void)g_node;
    (void)one;

    /* ---- 基线: 全开时所有功能都支持 ---- */
#if FCCF_FEAT_ADDR && FCCF_FEAT_SRC && FCCF_FEAT_ECHO && FCCF_FEAT_CRC16
    setup(&n, true, true, 1);
    clear();
    TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x24\x05", 3) == 1);
    TEST(out_cnt == 1); /* 收到纯指令帧正常应答 */
    TEST(err_cnt == 0);
#endif

    /* ---- ADDR 关闭: 收到 addr_en 帧 -> UNSUPPORTED; 发送不带地址 ---- */
#if !FCCF_FEAT_ADDR
    setup(&n, false, false, 0);
    expect_unsupported(&n, "AF 14 A5 00 05");
    clear();
    TEST(fccf_send_cmd(&n, 0xA5, 5) == FCCF_OK);
    TEST(out_cnt == 1);
    TEST(out[0] == 0xAF && (out[1] & 0x10) == 0); /* addr_en 位没置 */
#endif

    /* ---- SRC 关闭: 收到 m_s 帧 -> UNSUPPORTED; 发送不带源地址 ---- */
#if !FCCF_FEAT_SRC
    setup(&n, false, false, 1);
    expect_unsupported(&n, "AF 84 05");
    clear();
    TEST(fccf_send_cmd(&n, 0xA5, 5) == FCCF_OK);
    TEST(out_cnt == 1);
    TEST((out[1] & 0x80) == 0); /* m_s 位没置 */
#endif

    /* ---- ECHO 关闭: 收到 echo 帧 -> UNSUPPORTED; 发送不置 echo 位 ---- */
#if !FCCF_FEAT_ECHO
    setup(&n, false, true, 0);
    expect_unsupported(&n, "AF 24 05"); /* 0x24 = echo + 1B 指令 */
    clear();
    TEST(fccf_send_cmd(&n, 0, 5) == FCCF_OK);
    TEST(out_cnt == 1);
    TEST((out[1] & 0x20) == 0); /* echo 位没置 */
#endif

    /* ---- CRC16 关闭: 收到带 CRC16 的短帧 -> UNSUPPORTED; 发送不带 CRC ---- */
#if !FCCF_FEAT_CRC16
    setup(&n, true, false, 0);
    expect_unsupported(&n, "AF 65 05 01 00 FF 45");
    clear();
    TEST(fccf_send_cmd_data(&n, 0, 5, one, 1) == FCCF_OK);
    TEST(out_cnt == 1);
    TEST((out[1] & 0x40) == 0); /* crc 位没置 */
#endif

    /* ---- CRC32 关闭: 收到 4 字节长度 + CRC32 的帧 -> UNSUPPORTED ---- */
#if !FCCF_FEAT_CRC32 && FCCF_FEAT_LONG
    setup(&n, true, false, 0);
    expect_unsupported(&n, "AF 47 05 01 00 00 00 5A 57 61 F0 71");
#endif

    /* ---- LONG 关闭: 收到 4 字节长度字段帧 -> UNSUPPORTED; 长数据发送被拒 ---- */
#if !FCCF_FEAT_LONG
    {
        static uint8_t big[65536];
        setup(&n, true, false, 0);
        expect_unsupported(&n, "AF 47 05 01 00 00 00 5A 57 61 F0 71");
        clear();
        TEST(fccf_send_data(&n, 0, big, sizeof(big)) == FCCF_DISABLED);
    }
#endif

    /* ---- 两种 CRC 都关: 配置里的 crc 被强制清零, 收发都无校验 ---- */
#if !FCCF_FEAT_CRC16 && !FCCF_FEAT_CRC32
    setup(&n, true, false, 0);
    clear();
    /* 用 0x04（仅 1 字节指令、无 echo/地址/CRC），避免触碰被裁功能 */
    TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x04\x05", 3) == 1);
    TEST(err_cnt == 0);
    clear();
    TEST(fccf_send_cmd(&n, 0, 5) == FCCF_OK);
    TEST((out[1] & 0x40) == 0);
#endif

    return TEST_REPORT();
}
