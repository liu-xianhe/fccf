/* 功能裁剪专项测试。
 *
 * 1. 被裁剪的功能收到对应控制位 -> FCCF_ERR_UNSUPPORTED 错误回调 + 统计
 * 2. 被裁剪的功能在发送侧自动降级（清掉对应控制位/字段）
 * 3. LONG 关闭时长数据发送返回 FCCF_DISABLED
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

static void fake_write(void *ctx, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    if (out_len + len <= sizeof(out))
        memcpy(&out[out_len], data, len);
    out_len += len;
    out_cnt++;
}

static void on_err(fccf *n, uint8_t code, void *user)
{
    (void)n; (void)user;
    if (err_cnt < sizeof(err_seen))
        err_seen[err_cnt++] = code;
}

static void clear(void)
{
    out_len = out_cnt = err_cnt = 0;
    memset(err_seen, 0, sizeof(err_seen));
}

static void setup(fccf *n, uint32_t addr)
{
    fccf_config cfg = fccf_config_default();
    cfg.addr = addr;
    cfg.dst = 0xA5;
    cfg.tx_buf = tx_buf; cfg.tx_cap = sizeof(tx_buf);
    cfg.rx_buf = rx_buf; cfg.rx_cap = sizeof(rx_buf);
    cfg.dup_buf = dup_buf; cfg.dup_cap = sizeof(dup_buf);
    cfg.write = fake_write;
    TEST(fccf_init(n, &cfg) == FCCF_OK);
    TEST(fccf_bind_error(n, FCCF_ERR_UNSUPPORTED, on_err, NULL) == FCCF_OK);
}

#if !FCCF_FEAT_ADDR || !FCCF_FEAT_SRC || !FCCF_FEAT_ECHO || !FCCF_FEAT_CRC16 || !FCCF_FEAT_CRC32 || !FCCF_FEAT_LONG
static uint32_t parse_hex(const char *hex, uint8_t *f, uint32_t cap)
{
    uint32_t n = 0;
    const char *s = hex;
    while (*s && n < cap) {
        unsigned v = 0; int i;
        while (*s == ' ') s++;
        if (!*s) break;
        for (i = 0; i < 2; i++) {
            char c = *s++;
            v <<= 4;
            v |= (unsigned)(c <= '9' ? c - '0' : c - 'A' + 10);
        }
        f[n++] = (uint8_t)v;
    }
    return n;
}

static void expect_unsupported(fccf *n, const char *hex)
{
    uint8_t f[64];
    uint32_t n2 = parse_hex(hex, f, sizeof(f));
    clear();
    TEST(fccf_feed(n, f, n2) == 0);
    TEST(err_cnt == 1);
    TEST(err_seen[0] == FCCF_ERR_UNSUPPORTED);
    {
        fccf_stats st; fccf_stats_get(n, &st);
        TEST(st.unsupported >= 1);
    }
}

#endif
int main(void)
{
    fccf n;
#if !FCCF_FEAT_CRC16 || !FCCF_FEAT_CRC32
    static uint8_t one[1] = {0x5A};
#endif
#if !FCCF_FEAT_LONG
    static uint8_t big[65536];
#endif

    /* ---- 基线: 全开（echo 帧含 2 字节回传） ---- */
#if FCCF_FEAT_ADDR && FCCF_FEAT_SRC && FCCF_FEAT_ECHO && FCCF_FEAT_CRC16
    setup(&n, 1);
    clear();
    TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x34\x12\x05", 7) == 1);
    TEST(out_cnt == 1);
    TEST(err_cnt == 0);
#endif

    /* ---- ADDR 关闭 ---- */
#if !FCCF_FEAT_ADDR
    setup(&n, 0);
    /* 地址宽度在协议控制 bit4:3 */
    expect_unsupported(&n, "AF 55 08 10 A5 05");
    clear();
    TEST(fccf_send(&n, 0xA5, FCCF_PROTO_ADDR_MASK, 0x10, 5, NULL, 0) == FCCF_OK);
    TEST(out_cnt == 1 && (out[2] & FCCF_PROTO_ADDR_MASK) == 0);
#endif

    /* ---- SRC 关闭 ---- */
#if !FCCF_FEAT_SRC
    setup(&n, 1);
    expect_unsupported(&n, "AF 55 88 10 A5 05");
    clear();
    TEST(fccf_send(&n, 0xA5, (uint8_t)(FCCF_PROTO_M_S | FCCF_PROTO_ADDR_MASK), 0x10,
                   5, NULL, 0) == FCCF_OK);
    TEST(out_cnt == 1 && (out[2] & FCCF_PROTO_M_S) == 0);
#endif

    /* ---- ECHO 关闭（收到 echo 位即不支持；发送侧清位不写回传） ---- */
#if !FCCF_FEAT_ECHO
    setup(&n, 0);
    expect_unsupported(&n, "AF 55 20 10 34 12 05");
    clear();
    TEST(fccf_send(&n, 0, 0x20, 0x10, 5, NULL, 0) == FCCF_OK);
    TEST(out_cnt == 1 && (out[2] & FCCF_PROTO_ECHO) == 0);
    TEST(out[4] == 5); /* 回传字段被降级掉，第 4 字节就是 user */
#endif

    /* ---- CRC16 关闭 ---- */
#if !FCCF_FEAT_CRC16
    setup(&n, 0);
    expect_unsupported(&n, "AF 55 40 14 05 01 00 00 00");
    clear();
    TEST(fccf_send(&n, 0, 0x40, 0x14, 5, one, 1) == FCCF_OK);
    TEST(out_cnt == 1 && (out[2] & FCCF_PROTO_CRC) == 0);
#endif

    /* ---- CRC32 关闭（LONG 仍开） ---- */
#if !FCCF_FEAT_CRC32 && FCCF_FEAT_LONG
    setup(&n, 0);
    expect_unsupported(&n, "AF 55 40 3C 05 00 00 00 01 00 00 00 5A");
    clear();
    TEST(fccf_send(&n, 0, 0x40, 0x3C, 5, one, 1) == FCCF_OK);
    TEST(out_cnt == 1 && (out[2] & FCCF_PROTO_CRC) == 0);
#endif

    /* ---- LONG 关闭 ---- */
#if !FCCF_FEAT_LONG
    setup(&n, 0);
    expect_unsupported(&n, "AF 55 00 1C 05 00 00 00 01 00 00 00 5A");
    clear();
    TEST(fccf_send(&n, 0, 0x00, 0x1C, 5, big, sizeof(big)) == FCCF_DISABLED);
#endif

    /* ---- 两种 CRC 都关 ---- */
#if !FCCF_FEAT_CRC16 && !FCCF_FEAT_CRC32
    setup(&n, 0);
    clear();
    TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x55\x00\x10\x05", 5) == 1);
    TEST(err_cnt == 0);
    clear();
    TEST(fccf_send(&n, 0, 0x40, 0x10, 5, NULL, 0) == FCCF_OK);
    TEST(out_cnt == 1 && (out[2] & FCCF_PROTO_CRC) == 0);
#endif

    return TEST_REPORT();
}
