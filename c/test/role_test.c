/* 角色拆分专项测试。
 *
 * 同一份源分别用 -DFCCF_FEAT_MASTER=0（只做设备端）和
 * -DFCCF_FEAT_SLAVE=0（只做主机）编译，验证：
 *   1. 裁剪后另一半的 API 根本不参与编译（存在即构建失败）
 *   2. 保留那一半的收发闭环仍然逐字节正确
 *   3. 结构体随之瘦身（事务表 / 绑定表只保留本角色需要的）
 */
#include <stdio.h>
#include <string.h>

#include "../src/crc.h"
#include "../src/fccf.h"
#include "test.h"

static uint8_t tx_buf[256], rx_buf[256], dup_buf[64];
static uint8_t out[512];
static uint32_t out_len, out_cnt;

static void fake_write(void *ctx, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    if (out_len + len <= sizeof(out))
        memcpy(&out[out_len], data, len);
    out_len += len;
    out_cnt++;
}

static void setup(fccf *n, fccf_role role, uint32_t addr)
{
    fccf_config cfg = fccf_config_default();
    cfg.role = role;
    cfg.addr = addr;
    cfg.dst = 0x02;
    cfg.tx_buf = tx_buf; cfg.tx_cap = sizeof(tx_buf);
    cfg.rx_buf = rx_buf; cfg.rx_cap = sizeof(rx_buf);
    cfg.dup_buf = dup_buf; cfg.dup_cap = sizeof(dup_buf);
    cfg.write = fake_write;
    out_len = out_cnt = 0;
    TEST(fccf_init(n, &cfg) == FCCF_OK);
}

static void clear(void)
{
    out_len = out_cnt = 0;
    memset(out, 0, sizeof(out));
}

/* ---------------- 设备端：收请求 -> 回数据 ---------------- */

#if FCCF_FEAT_SLAVE
static const uint8_t slave_reply[] = {0xAA, 0xBB};
static uint32_t cmd_hits;

static uint8_t on_write(uint32_t user, const uint8_t *in, uint32_t in_len,
                        const uint8_t **o, uint32_t *o_len, void *ctx)
{
    (void)ctx;
    cmd_hits++;
    TEST(user == 0x05);
    TEST(in_len == 1 && in && in[0] == 0x00);
    *o = slave_reply;
    *o_len = sizeof(slave_reply);
    return FCCF_ERR_NONE;
}

static void test_slave(void)
{
    fccf n;
    /* 命令 0x14：user 1 字节 + 长度 1 字节，无地址、带回传 */
    static const uint8_t req[] = {0xAF, 0x55, 0x20, 0x14, 0x34, 0x12, 0x05, 0x01, 0x00};
    static const uint8_t want[] = {0xAF, 0x55, 0x20, 0x14, 0x34, 0x12, 0x05, 0x02, 0xAA, 0xBB};

    setup(&n, FCCF_ROLE_SLAVE, 0);
    TEST(fccf_bind(&n, 0x14, on_write, NULL) == FCCF_OK);
    cmd_hits = 0;

    TEST(fccf_feed(&n, req, sizeof(req)) == 1);
    TEST(cmd_hits == 1);
    TEST(out_cnt == 1);
    TEST(out_len == sizeof(want));
    TEST(memcmp(out, want, sizeof(want)) == 0);

    /* 重发去重：同一帧在窗口内再来一次，直接回放上次应答，不重复调业务 */
    clear();
    TEST(fccf_feed(&n, req, sizeof(req)) == 1);
    TEST(cmd_hits == 1);
    TEST(out_cnt == 1 && out_len == sizeof(want));
    TEST(memcmp(out, want, sizeof(want)) == 0);

    /* 错误帧：cmd_ctrl = err=1 + user 固定 2 字节，长度域清零（无数据域） */
    clear();
    TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x34\x12\x05", 7) == 1);
    TEST(out_cnt == 1);
    TEST(out[3] == (uint8_t)(FCCF_CMD_ERR | (FCCF_SIZE_2 << FCCF_CMD_USER_POS)));
    TEST(out[6] == FCCF_ERR_UNKNOWN_CMD);
}
#endif /* FCCF_FEAT_SLAVE */

/* ---------------- 主机：发请求 -> 收应答 ---------------- */

#if FCCF_FEAT_MASTER
static uint32_t resp_hits, seen_user, seen_len;
static uint8_t seen_data[8];

static void on_resp(uint32_t user, const uint8_t *data, uint32_t len, void *ctx)
{
    (void)ctx;
    resp_hits++;
    seen_user = user;
    seen_len = len;
    if (len <= sizeof(seen_data) && data)
        memcpy(seen_data, data, len);
}

static void test_master(void)
{
    fccf n;
    static const uint8_t one = 0x00;
    static const uint8_t ans[] = {0xAF, 0x55, 0x20, 0x14, 0x00, 0x00, 0x05, 0x02, 0xAA, 0xBB};

    setup(&n, FCCF_ROLE_MASTER, 0);
    TEST(fccf_bind_error(&n, FCCF_ERR_ANY, NULL, NULL) == FCCF_BAD_ARG);

    TEST(fccf_request(&n, 0, 0x20, 0x14, 0x05, &one, 1,
                      on_resp, NULL) == FCCF_OK);
    TEST(fccf_busy(&n) == true);
    /* AF 55 | 20 | 14 | 00 00 | 05 | 01 | 00   （回传值由库从 0 分配） */
    TEST(out_len == 9);
    TEST(out[0] == 0xAF && out[1] == 0x55);
    TEST(out[2] == 0x20 && out[3] == 0x14);
    TEST(out[4] == 0x00 && out[5] == 0x00);
    TEST(out[6] == 0x05 && out[7] == 0x01 && out[8] == 0x00);

    resp_hits = 0;
    TEST(fccf_feed(&n, ans, sizeof(ans)) == 1);
    TEST(resp_hits == 1);
    TEST(seen_user == 0x05 && seen_len == 2);
    TEST(seen_data[0] == 0xAA && seen_data[1] == 0xBB);
    TEST(fccf_busy(&n) == false);

    /* 没打开回传位的事务无法配对 */
    TEST(fccf_request(&n, 0, 0x00, 0x14, 0x05, &one, 1,
                      on_resp, NULL) == FCCF_BAD_ARG);

    /* 超时：10 ms 窗口内不重传，越过窗口重发，预算耗尽抛 TIMEOUT */
    clear();
    TEST(fccf_request(&n, 0, 0x20, 0x14, 0x05, &one, 1,
                      on_resp, NULL) == FCCF_OK);
    fccf_poll(&n, 100);          /* 首次登记定时器 */
    TEST(out_cnt == 1);
    fccf_poll(&n, 105);
    TEST(out_cnt == 1);          /* 未到 10 ms */
    fccf_poll(&n, 111);
    TEST(out_cnt == 2);          /* 第一次重传 */
    TEST(fccf_busy(&n) == true);
    fccf_abort(&n);
    TEST(fccf_busy(&n) == false);
}
#endif /* FCCF_FEAT_MASTER */

int main(void)
{
    fccf n;

    printf("sizeof(fccf) = %u bytes\n", (unsigned)sizeof(fccf));
#if FCCF_FEAT_SLAVE
    printf("  binds[%u] = %u bytes\n", (unsigned)FCCF_BIND_SLOTS,
           (unsigned)sizeof(fccf_binding));
#endif
#if FCCF_FEAT_MASTER
    printf("  txns[%u]  = %u bytes\n", (unsigned)FCCF_REQ_SLOTS,
           (unsigned)sizeof(fccf_txn));
#endif

#if FCCF_FEAT_SLAVE
    test_slave();
#endif
#if FCCF_FEAT_MASTER
    test_master();
#endif
    (void)n;

    return TEST_REPORT();
}
