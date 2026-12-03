#include <string.h>

#include "../src/fccf.h"
#include "test.h"

/* ---------------- 测试脚手架 ---------------- */

static uint8_t tx_buf[64];
static uint8_t rx_buf[64];
static uint8_t dup_buf[64];

static uint8_t out[256];
static uint32_t out_len;
static uint32_t out_cnt;

static void fake_write(void *ctx, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    memcpy(&out[out_len], data, len);
    out_len += len;
    out_cnt++;
}

static void out_clear(void)
{
    out_len = 0;
    out_cnt = 0;
}

static int eq_hex(const uint8_t *p, uint32_t len, const char *hex)
{
    uint8_t want[64];
    uint32_t n = 0;
    const char *s = hex;
    while (*s && n < sizeof(want)) {
        while (*s == ' ')
            s++;
        if (!*s)
            break;
        unsigned v = 0;
        int i;
        for (i = 0; i < 2; i++) {
            char c = *s++;
            v <<= 4;
            if (c >= '0' && c <= '9')
                v |= (unsigned)(c - '0');
            else if (c >= 'A' && c <= 'F')
                v |= (unsigned)(c - 'A' + 10);
            else
                return 0;
        }
        want[n++] = (uint8_t)v;
    }
    return n == len && memcmp(want, p, len) == 0;
}

static void setup(fccf *n, uint32_t addr, uint32_t dst, bool crc, bool echo, bool dedup)
{
    fccf_config cfg = fccf_config_default();
    cfg.addr = addr;
    cfg.dst = dst;
    cfg.crc = crc;
    cfg.echo = echo;
    cfg.tx_buf = tx_buf;
    cfg.tx_cap = sizeof(tx_buf);
    cfg.rx_buf = rx_buf;
    cfg.rx_cap = sizeof(rx_buf);
    if (dedup) {
        cfg.dup_buf = dup_buf;
        cfg.dup_cap = sizeof(dup_buf);
    }
    cfg.write = fake_write;
    fccf_init(n, &cfg);
}

/* ---------------- 回调记录 ---------------- */

static int cmd_cnt;
static uint32_t last_cmd;
static uint32_t last_len;
static uint8_t last_code;
static int reply_cnt;
static uint32_t reply_cmd;
static int data_cnt;
static int err_frame_cnt;
static int err_any_cnt;
static uint8_t last_err;

/* 绑定时传进来的用户指针, 用来验证"每个绑定各自带上下文" */
struct marker {
    int id;
    int hits;
};
static struct marker mk_a = {1, 0};
static struct marker mk_b = {2, 0};
static int seen_id;

static void on_cmd(fccf *n, const fccf_frame *req, fccf_response *resp, void *user)
{
    struct marker *m = (struct marker *)user;
    (void)n;
    cmd_cnt++;
    last_cmd = req->cmd;
    last_len = req->len;
    if (m)
        m->hits++;
    resp->code = last_code;
}

static void on_cmd_user(fccf *n, const fccf_frame *req, fccf_response *resp, void *user)
{
    struct marker *m = (struct marker *)user;
    (void)n;
    (void)resp;
    seen_id = m ? m->id : -1;
    if (m)
        m->hits++;
    last_cmd = req->cmd;
}

static void on_data(fccf *n, const fccf_frame *f, void *user)
{
    (void)n;
    (void)user;
    data_cnt++;
    last_len = f->len;
}

static void on_reply(fccf *n, const fccf_frame *f, void *user)
{
    (void)n;
    (void)user;
    reply_cnt++;
    reply_cmd = f->cmd;
}

static void on_err_frame(fccf *n, uint8_t code, void *user)
{
    (void)n;
    (void)user;
    err_frame_cnt++;
    last_err = code;
}

static void on_err_any(fccf *n, uint8_t code, void *user)
{
    (void)n;
    (void)user;
    err_any_cnt++;
    last_err = code;
}

static void reset_counters(void)
{
    cmd_cnt = 0;
    data_cnt = 0;
    reply_cnt = 0;
    err_frame_cnt = 0;
    err_any_cnt = 0;
    last_err = 0;
    last_cmd = 0;
    last_len = 0;
    mk_a.hits = 0;
    mk_b.hits = 0;
    seen_id = -1;
}

/* ---------------- 用例 ---------------- */

int main(void)
{
    fccf n;
    int frames;
    uint32_t i;

    /* 1. 编码: 点对点 + 回显 + 无校验 -> AF 24 05 */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    TEST(fccf_send_cmd(&n, 0, 5) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF 24 05"));

    /* 2. 编码: 主从地址 + 回显 -> AF B4 A5 00 00 01 00 00 05 */
    out_clear();
    setup(&n, 0x000001, 0x0000A5, false, true, false);
    TEST(fccf_send_cmd(&n, 0, 5) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF B4 A5 00 00 01 00 00 05"));

    /* 3. 编码: 指令 + 数据 + 校验 -> AF 65 05 01 00 45 FF */
    out_clear();
    setup(&n, 0, 0, true, true, false);
    {
        uint8_t d = 0x00;
        TEST(fccf_send_cmd_data(&n, 0, 5, &d, 1) == FCCF_OK);
    }
    TEST(eq_hex(out, out_len, "AF 65 05 01 00 45 FF"));

    /* 4. 解码: AF 25 05 01 03 */
    setup(&n, 0, 0, true, true, false);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x25\x05\x01\x03", 5);
    TEST(frames == 1);

    /* 5. 解码: 带校验 AF 65 05 01 00 45 FF -> 校验通过 */
    setup(&n, 0, 0, true, true, false);
    reset_counters();
    fccf_bind_error(&n, FCCF_ERR_ANY, on_err_any, NULL);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x65\x05\x01\x00\x45\xFF", 7);
    TEST(frames == 1);
    TEST(last_err == 0);

    /* 6. 解码: 校验错误 -> 丢弃并上报 FRAME */
    setup(&n, 0, 0, true, true, false);
    reset_counters();
    fccf_bind_error(&n, FCCF_ERR_FRAME, on_err_frame, NULL);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x65\x05\x01\x00\x45\x00", 7);
    TEST(frames == 0);
    TEST(last_err == FCCF_ERR_FRAME && err_frame_cnt == 1);

    /* 7. 从机回显应答: 绑了指令 5, 收到 AF 24 05 -> 回 AF 25 05 01 00 */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    last_code = FCCF_ERR_NONE;
    TEST(fccf_bind_cmd(&n, 5, on_cmd, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x24\x05", 3);
    TEST(cmd_cnt == 1 && last_cmd == 5);
    TEST(eq_hex(out, out_len, "AF 25 05 01 00"));

    /* 8. 从机老式应答: 收到 AF 04 07 -> 回 "OK" */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    last_code = FCCF_ERR_NONE;
    fccf_bind_cmd(&n, 7, on_cmd, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\x04\x07", 3);
    TEST(eq_hex(out, out_len, "AF 08 4F 4B"));

    /* 9. 从机老式失败应答: 错误码 3 -> "ER" + 0x03 */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    last_code = FCCF_ERR_BUSY;
    fccf_bind_cmd(&n, 7, on_cmd, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\x04\x07", 3);
    TEST(eq_hex(out, out_len, "AF 09 45 52 01 03"));

    /* 10. 地址过滤: 目标地址不是本机 -> 静默丢弃 */
    out_clear();
    setup(&n, 0x000001, 0, false, true, false);
    reset_counters();
    fccf_bind_cmd(&n, 5, on_cmd, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\xB4\xA5\x00\x00\x01\x00\x00\x05", 9);
    TEST(cmd_cnt == 0);
    TEST(out_cnt == 0);

    /* 11. 主机配对: 发送后收到回显应答 */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    fccf_bind_reply(&n, on_reply, NULL);
    TEST(fccf_send_cmd(&n, 0, 5) == FCCF_OK);
    TEST(fccf_busy(&n));
    fccf_feed(&n, (const uint8_t *)"\xAF\x25\x05\x01\x00", 5);
    TEST(reply_cnt == 1 && reply_cmd == 5);
    TEST(!fccf_busy(&n));

    /* 12. 超时重发: 10 ms 一轮, 50 ms 预算 -> 共 5 次发送后报错 */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    fccf_bind_error(&n, FCCF_ERR_TIMEOUT, on_err_frame, NULL);
    TEST(fccf_send_cmd(&n, 0, 5) == FCCF_OK);
    for (i = 0; i <= 60; i++)
        fccf_poll(&n, i);
    TEST(out_cnt == 5);
    TEST(last_err == FCCF_ERR_TIMEOUT && err_frame_cnt == 1);
    TEST(!fccf_busy(&n));

    /* 13. 重发帧逐字节一致 */
    TEST(out_len == 3u * 5u);
    TEST(memcmp(&out[0], &out[3], 3) == 0 && memcmp(&out[3], &out[6], 3) == 0);

    /* 14. 去重: 窗口内重复请求只执行一次, 应答重发 */
    out_clear();
    setup(&n, 0, 0, false, true, true);
    reset_counters();
    last_code = FCCF_ERR_NONE;
    fccf_bind_cmd(&n, 5, on_cmd, NULL);
    fccf_poll(&n, 100);
    fccf_feed(&n, (const uint8_t *)"\xAF\x24\x05", 3);
    fccf_feed(&n, (const uint8_t *)"\xAF\x24\x05", 3);
    TEST(cmd_cnt == 1);
    TEST(out_cnt == 2);

    /* 15. 去重窗口外: 重新执行 */
    fccf_poll(&n, 100 + FCCF_DEDUP_MS + 1);
    fccf_feed(&n, (const uint8_t *)"\xAF\x24\x05", 3);
    TEST(cmd_cnt == 2);

    /* 16. 一包两帧 */
    setup(&n, 0, 0, false, true, false);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x00\xAF\x00", 4);
    TEST(frames == 2);

    /* 17. 坏校验后重新同步: 同一包内的后续好帧仍能被解析 */
    setup(&n, 0, 0, true, true, false);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x65\x05\x01\x00\x00\x00"
                                         "\xAF\x65\x05\x01\x00\x45\xFF", 14);
    TEST(frames == 1);

    /* 18. 纯数据帧: 无指令, 数据 4 字节 */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    {
        uint8_t d[4] = {1, 2, 3, 4};
        TEST(fccf_send_data(&n, 0, d, 4) == FCCF_OK);
    }
    TEST(eq_hex(out, out_len, "AF 01 04 01 02 03 04"));

    /* 19. 无地址帧接收: 目标地址为 0 时不参与过滤 */
    setup(&n, 0x0000A5, 0, false, true, false);
    reset_counters();
    last_code = FCCF_ERR_NONE;
    fccf_bind_cmd(&n, 5, on_cmd, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\x04\x05", 3);
    TEST(cmd_cnt == 1 && last_cmd == 5);

    /* 20. 未绑定的指令号 -> 回 UNKNOWN_CMD(AF 25 07 01 01) */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    fccf_bind_cmd(&n, 5, on_cmd, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\x24\x07", 3);
    TEST(cmd_cnt == 0);
    TEST(eq_hex(out, out_len, "AF 25 07 01 01"));

    /* 21. 指令数据绑定: 带数据的指令走 cmd_data 表 */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    last_code = FCCF_ERR_NONE;
    TEST(fccf_bind_cmd_data(&n, 10, on_cmd, &mk_a) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x25\x0A\x02\xAA\xBB", 6);
    TEST(cmd_cnt == 1 && last_cmd == 10 && last_len == 2);
    TEST(eq_hex(out, out_len, "AF 25 0A 01 00"));

    /* 22. 两张表互为退路: 只绑纯指令, 带数据也照样能收到 */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    last_code = FCCF_ERR_NONE;
    fccf_bind_cmd(&n, 11, on_cmd, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\x25\x0B\x01\x01", 5);
    TEST(cmd_cnt == 1 && last_cmd == 11 && last_len == 1);

    /* 23. 用户指针按绑定区分: 指令 5 -> mk_a, 指令 6 -> mk_b */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    fccf_bind_cmd(&n, 5, on_cmd_user, &mk_a);
    fccf_bind_cmd(&n, 6, on_cmd_user, &mk_b);
    fccf_feed(&n, (const uint8_t *)"\xAF\x04\x05", 3);
    TEST(seen_id == 1 && mk_a.hits == 1 && mk_b.hits == 0);
    fccf_feed(&n, (const uint8_t *)"\xAF\x04\x06", 3);
    TEST(seen_id == 2 && mk_b.hits == 1);

    /* 24. 裸数据绑定: 不带指令号, 收到数据帧后回 "OK" */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    fccf_bind_data(&n, on_data, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\x01\x04\x01\x02\x03\x04", 7);
    TEST(data_cnt == 1 && last_len == 4);
    TEST(eq_hex(out, out_len, "AF 08 4F 4B"));

    /* 25. 错误按码绑定: 只绑 FRAME 时, 超时不回调 */
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    fccf_bind_error(&n, FCCF_ERR_FRAME, on_err_frame, NULL);
    fccf_send_cmd(&n, 0, 5);
    for (i = 0; i <= 60; i++)
        fccf_poll(&n, i);
    TEST(err_frame_cnt == 0);

    /* 26. 错误兜底绑定 FCCF_ERR_ANY: 未精确匹配的错误落到兜底 */
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    fccf_bind_error(&n, FCCF_ERR_FRAME, on_err_frame, NULL);
    fccf_bind_error(&n, FCCF_ERR_ANY, on_err_any, NULL);
    fccf_send_cmd(&n, 0, 5);
    for (i = 0; i <= 60; i++)
        fccf_poll(&n, i);
    TEST(err_frame_cnt == 0 && err_any_cnt == 1 && last_err == FCCF_ERR_TIMEOUT);
    fccf_feed(&n, (const uint8_t *)"\xAF\x65\x05\x01\x00\x45\x00", 7);
    TEST(err_frame_cnt == 1 && err_any_cnt == 1);

    /* 27. 绑定表: 同号重复绑定只覆盖不占槽, 槽位用尽返回 NO_SPACE */
    setup(&n, 0, 0, false, true, false);
    TEST(fccf_bind_cmd(&n, 1, on_cmd, NULL) == FCCF_OK);
    TEST(fccf_bind_cmd(&n, 1, on_cmd, NULL) == FCCF_OK);
    for (i = 2; i <= FCCF_CMD_SLOTS; i++)
        TEST(fccf_bind_cmd(&n, i, on_cmd, NULL) == FCCF_OK);
    TEST(fccf_bind_cmd(&n, 200, on_cmd, NULL) == FCCF_NO_SPACE);

    /* 28. 发送参数校验: 指令 0 走 send_cmd 不合法, 空指针带长度不合法 */
    setup(&n, 0, 0, false, true, false);
    TEST(fccf_send_cmd(&n, 0, 0) == FCCF_BAD_ARG);
    TEST(fccf_send_cmd_data(&n, 0, 5, NULL, 4) == FCCF_BAD_ARG);
    TEST(fccf_bind_cmd(&n, 0, on_cmd, NULL) == FCCF_BAD_ARG);

    return TEST_REPORT();
}
