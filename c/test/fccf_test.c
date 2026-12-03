#include <string.h>

#include "../src/crc.h"
#include "../src/fccf.h"
#include "test.h"

/* ---------------- 测试脚手架 ---------------- */

static uint8_t tx_buf[64];
static uint8_t rx_buf[64];
static uint8_t dup_buf[64];

static uint8_t out[256];
static uint32_t out_len;
static uint32_t out_cnt;

/* CRC32 用例: 长度字段 4 字节需要 > 65535 字节数据 */
static uint8_t big_tx[65536u + 32u];
static uint8_t big_rx[65536u + 32u];
static uint8_t big_src[65536u];
static uint32_t big_out_len;

static void big_write(void *ctx, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    (void)data;
    big_out_len = len;
}

/* 严格模式开关: setup() 会把它写进配置, 用例用完记得清掉 */
static bool g_strict;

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
    cfg.require_crc = g_strict;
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

/* 回调里重入 feed: 必须被忽略, 不能打乱正在处理的帧 */
static int reenter_ret;
static void on_cmd_reenter(fccf *n, const fccf_frame *req, fccf_response *resp, void *user)
{
    static const uint8_t junk[6] = {0xAF, 0xFF, 0x12, 0x34, 0x56, 0x78};
    (void)user;
    cmd_cnt++;
    last_cmd = req->cmd;
    last_len = req->len;
    reenter_ret = fccf_feed(n, junk, sizeof(junk));
    resp->code = FCCF_ERR_NONE;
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

    /* 2. 编码: 主从地址 + 回显 -> AF B4 A5 00 01 00 05 (地址各 2 字节) */
    out_clear();
    setup(&n, 0x0001, 0x00A5, false, true, false);
    TEST(fccf_send_cmd(&n, 0, 5) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF B4 A5 00 01 00 05"));

    /* 3. 编码: 指令 + 数据 + 校验 -> AF 65 05 01 00 FF 45 */
    out_clear();
    setup(&n, 0, 0, true, true, false);
    {
        uint8_t d = 0x00;
        TEST(fccf_send_cmd_data(&n, 0, 5, &d, 1) == FCCF_OK);
    }
    TEST(eq_hex(out, out_len, "AF 65 05 01 00 FF 45"));

    /* 4. 解码: AF 25 05 01 03 */
    setup(&n, 0, 0, true, true, false);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x25\x05\x01\x03", 5);
    TEST(frames == 1);

    /* 5. 解码: 带校验 AF 65 05 01 00 FF 45 -> 校验通过 */
    setup(&n, 0, 0, true, true, false);
    reset_counters();
    fccf_bind_error(&n, FCCF_ERR_ANY, on_err_any, NULL);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x65\x05\x01\x00\xFF\x45", 7);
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
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x24\x05\xAF\x24\x05", 6);
    TEST(frames == 2);

    /* 17. 坏校验后重新同步: 同一包内的后续好帧仍能被解析 */
    setup(&n, 0, 0, true, true, false);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x65\x05\x01\x00\x00\x00"
                                         "\xAF\x65\x05\x01\x00\xFF\x45", 14);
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

    /* 29. 帧长预判: 各档帧 (与 Zig / Rust 版同一组向量) */
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x24\x05", 3) == 3);
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x25\x05\x01\x00", 5) == 5);
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x65\x05\x01\x00\xFF\x45", 7) == 7);
    TEST(fccf_frame_len((const uint8_t *)"\xAF\xB4\xA5\x00\x01\x00\x05", 7) == 7);
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x01\x04\x01\x02\x03\x04", 7) == 7);

    /* 30. 帧长预判: 信息不足 / 帧头不对 / 字段非法返回 -1 */
    TEST(fccf_frame_len(NULL, 3) == -1);
    TEST(fccf_frame_len((const uint8_t *)"\xAF", 1) == -1);
    TEST(fccf_frame_len((const uint8_t *)"\xAE\x24\x05", 3) == -1);
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x44", 2) == -1); /* 声明指令域但没收全 */
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x41", 2) == -1); /* 声明长度域但没收全 */

    /* 31. 帧长预判: 数据未到也能给出目标长度 (1 字节指令 + 1 字节长度 = 255) */
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x05\x01\xFF", 4) == 259);

    /* 32. 帧长预判: 长度域 4 字节但超长 -> 溢出判定为非法 */
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x07\x01\xFF\xFF\xFF\xFF", 7) == -1);

    /* 33. 帧长预判与编码器一致: 编码出的每一段前缀, 要么 -1 要么等于整帧长 */
    {
        uint32_t total, k;

        setup(&n, 0x0000A5, 0x000001, true, true, false);
        out_clear();
        TEST(fccf_send_cmd(&n, 0x000001, 5) == FCCF_OK);
        total = out_len;
        for (k = 0; k < total; k++)
            TEST(fccf_frame_len(out, k) == -1 || fccf_frame_len(out, k) == (int)total);
        TEST(fccf_frame_len(out, total) == (int)total);
    }

    /* ================= 抗干扰 / 健壮性 =================
     * 目标: 串口上跑着无关的数据、上电毛刺、别的设备在乱讲话时,
     * 既不能"凭空开一帧", 也不能把紧随其后的真帧吞掉或撑爆缓冲。 */

    /* 34. 严格模式: 无 CRC 的候选帧一律不认, 带 CRC 的正常收 */
    g_strict = true;
    setup(&n, 0, 0, true, true, false);
    reset_counters();
    out_clear();
    last_code = FCCF_ERR_NONE;
    fccf_bind_cmd(&n, 5, on_cmd, NULL);
    TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x24\x05", 3) == 0);
    TEST(cmd_cnt == 0 && out_cnt == 0);
    TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x65\x05\x01\x00\xFF\x45", 7) == 1);
    TEST(cmd_cnt == 1 && last_cmd == 5);
    g_strict = false;

    /* 35. 坏帧里嵌着真帧: 重同步把它救出来 */
    out_clear();
    setup(&n, 0, 0, true, true, false);
    reset_counters();
    last_code = FCCF_ERR_NONE;
    fccf_bind_cmd(&n, 5, on_cmd, NULL);
    /* 外层假帧 AF 65 05 05 + 5 字节数据(含真帧 AF 24 05) + 2 字节坏 CRC */
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x65\x05\x05\xAF\x24\x05\xAA\xBB\x00\x00", 11);
    TEST(frames == 1 && cmd_cnt == 1 && last_cmd == 5);
    /* 救出来的内层帧没带 CRC, 但本机配置了 crc, 应答按本机配置出帧 */
    TEST(eq_hex(out, out_len, "AF 65 05 01 00 FF 45"));

    /* 36. 声明长度超出接收缓冲: 立刻判坏帧, 不吞掉后面的真帧 */
    out_clear();
    setup(&n, 0, 0, true, true, false);
    reset_counters();
    last_code = FCCF_ERR_NONE;
    fccf_bind_cmd(&n, 5, on_cmd, NULL);
    /* ctrl=0x05 声明 255 字节数据(缓冲只有 64), 紧跟一个真帧 */
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x05\x05\xFF\xAF\x24\x05", 7);
    TEST(frames == 1 && cmd_cnt == 1 && last_cmd == 5);

    /* 37. 4 KB 伪随机噪声: 严格模式下不产生任何帧, 之后仍能正常收帧 */
    {
        uint32_t seed = 0x12345678u;
        uint8_t chunk[32];
        int got = 0, k, j;

        out_clear();
        reset_counters();
        g_strict = true;
        setup(&n, 0, 0, true, true, false);
        fccf_bind_cmd(&n, 5, on_cmd, NULL);
        fccf_bind_data(&n, on_data, NULL);
        for (k = 0; k < 128; k++) {
            for (j = 0; j < 32; j++) {
                seed = seed * 1664525u + 1013904223u;
                chunk[j] = (uint8_t)(seed >> 16);
            }
            got += fccf_feed(&n, chunk, 32);
            fccf_poll(&n, (uint32_t)k);
        }
        TEST(got == 0);
        TEST(cmd_cnt == 0 && data_cnt == 0 && out_cnt == 0);

        /* 噪声之后状态仍是干净的 */
        TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x65\x05\x01\x00\xFF\x45", 7) == 1);
        TEST(cmd_cnt == 1);
        g_strict = false;
    }

    /* 38. 半帧静默超时: 丢掉残帧, 不和后面的数据粘成一帧 */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    last_code = FCCF_ERR_NONE;
    fccf_bind_cmd(&n, 5, on_cmd, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\x25\x05\x01", 4); /* 还差 1 字节数据 */
    fccf_poll(&n, 0);
    fccf_poll(&n, 50);
    TEST(cmd_cnt == 0);
    fccf_poll(&n, 101); /* 静默超过 FCCF_FRAME_IDLE_MS */
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x24\x05", 3);
    TEST(frames == 1 && cmd_cnt == 1);
    TEST(last_len == 0); /* 没有被残帧污染成"带 1 字节数据" */

    /* 39. 回调里重入 feed: 被忽略, 正在处理的帧不受影响 */
    out_clear();
    setup(&n, 0, 0, false, true, false);
    reset_counters();
    reenter_ret = -1;
    fccf_bind_cmd(&n, 5, on_cmd_reenter, NULL);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x24\x05", 3);
    TEST(frames == 1 && cmd_cnt == 1);
    TEST(reenter_ret == 0);
    TEST(eq_hex(out, out_len, "AF 25 05 01 00"));

    /* 40. 一段噪声只上报一次 FRAME, 不刷爆上层回调 */
    setup(&n, 0, 0, true, true, false);
    reset_counters();
    fccf_bind_error(&n, FCCF_ERR_FRAME, on_err_frame, NULL);
    {
        uint8_t junk[150];
        uint32_t p = 0, k, j;

        for (k = 0; k < 10; k++) { /* 10 个 CRC 错误的候选帧 */
            junk[p++] = 0xAF;
            junk[p++] = 0x65;
            junk[p++] = 0x05;
            junk[p++] = 0x09;
            for (j = 0; j < 9; j++)
                junk[p++] = (uint8_t)(j + 1);
            junk[p++] = 0x00;
            junk[p++] = 0x00;
        }
        TEST(p == sizeof(junk));
        TEST(fccf_feed(&n, junk, p) == 0);
        TEST(err_frame_cnt == 1);
    }

    /* 41. 抗干扰统计: 坏帧数 / 丢弃数 / 重同步次数都对得上 */
    {
        fccf_stats st;

        fccf_stats_get(&n, &st);
        TEST(st.bad == 10 && st.frames == 0 && st.resync == 0);
        fccf_stats_get(&n, NULL); /* 空指针不崩 */
        fccf_stats_get(NULL, &st);
        TEST(st.frames == 0);
    }

    /* 42. 数据长度恰好填满接收缓冲: 边界不能差一 */
    {
        uint8_t payload[58];
        uint32_t k;

        for (k = 0; k < sizeof(payload); k++)
            payload[k] = (uint8_t)k;
        setup(&n, 0, 0, true, true, false); /* tx/rx 均 64 字节 */
        out_clear();
        TEST(fccf_send_cmd_data(&n, 0, 5, payload, sizeof(payload)) == FCCF_OK);
        TEST(out_len == 64); /* 2 + 1 + 1 + 58 + 2 */

        setup(&n, 0, 0, true, true, false);
        reset_counters();
        last_code = FCCF_ERR_NONE;
        fccf_bind_cmd_data(&n, 5, on_cmd, NULL);
        TEST(fccf_feed(&n, out, out_len) == 1);
        TEST(cmd_cnt == 1 && last_len == sizeof(payload));
    }

    /* 43. 缓冲太小: 拒绝初始化, 不留半初始化的实例 */
    {
        fccf_config cfg = fccf_config_default();
        uint8_t tiny[2];

        cfg.tx_buf = tiny;
        cfg.tx_cap = sizeof(tiny);
        cfg.rx_buf = tiny;
        cfg.rx_cap = sizeof(tiny);
        cfg.write = fake_write;
        TEST(fccf_init(&n, &cfg) == FCCF_BAD_ARG);
    }

    /* 44. AF 00 = 空控制字: 地址/指令/长度/校验/回显全关, 零信息 -> 静默丢弃 */
    {
        fccf_stats st;

        g_strict = false;
        setup(&n, 0, 0, false, true, false);
        reset_counters();
        out_clear();
        fccf_bind_cmd(&n, 5, on_cmd, NULL);
        fccf_bind_data(&n, on_data, NULL);
        fccf_bind_error(&n, FCCF_ERR_ANY, on_err_any, NULL);

        TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x00", 2) == 0);
        TEST(cmd_cnt == 0 && data_cnt == 0); /* 不触发任何事件 */
        TEST(out_cnt == 0);                  /* 不回任何应答 */
        TEST(err_frame_cnt == 0);            /* 不报错 */
        fccf_stats_get(&n, &st);
        TEST(st.frames == 0 && st.bad == 0 && st.drop == 0);

        /* 丢掉空控制字后, 紧跟着的真帧照收 */
        TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x00\xAF\x24\x05", 5) == 1);
        TEST(cmd_cnt == 1 && last_cmd == 5);

        /* 严格模式(require_crc)下同样是静默丢弃, 不升级成 FRAME 错 */
        g_strict = true;
        setup(&n, 0, 0, true, true, false);
        reset_counters();
        fccf_bind_error(&n, FCCF_ERR_ANY, on_err_any, NULL);
        TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x00", 2) == 0);
        TEST(err_frame_cnt == 0 && err_any_cnt == 0);
        fccf_stats_get(&n, &st);
        TEST(st.bad == 0);
        g_strict = false;
    }

    /* 45. 数据域里的 AF 只当数据: 正常解析时不做帧头扫描, 不切帧 */
    {
        uint8_t payload[6] = {0xAF, 0xAF, 0x24, 0x05, 0x00, 0xAF};

        setup(&n, 0, 0, true, true, false);
        out_clear();
        TEST(fccf_send_cmd_data(&n, 0, 5, payload, sizeof(payload)) == FCCF_OK);

        setup(&n, 0, 0, true, true, false); /* 重新初始化, 清掉在途事务 */
        reset_counters();
        last_code = FCCF_ERR_NONE;
        fccf_bind_cmd_data(&n, 5, on_cmd, NULL);
        TEST(fccf_feed(&n, out, out_len) == 1); /* 一整帧, 不是 3 帧 */
        TEST(cmd_cnt == 1 && last_len == sizeof(payload));
        TEST(err_frame_cnt == 0);
    }

    /* 46. resync_tries = 0: 关闭救帧, 坏帧里的 0xAF 不再被重扫成帧头 */
    {
        fccf_config cfg = fccf_config_default();

        TEST(cfg.resync_tries == FCCF_RESYNC_TRIES);
        cfg.crc = true;
        cfg.echo = true;
        cfg.resync_tries = 0;
        cfg.tx_buf = tx_buf;
        cfg.tx_cap = sizeof(tx_buf);
        cfg.rx_buf = rx_buf;
        cfg.rx_cap = sizeof(rx_buf);
        cfg.write = fake_write;
        TEST(fccf_init(&n, &cfg) == FCCF_OK);

        reset_counters();
        out_clear();
        fccf_bind_cmd(&n, 5, on_cmd, NULL);
        fccf_bind_error(&n, FCCF_ERR_FRAME, on_err_frame, NULL);
        TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x65\x05\x05\xAF\x24\x05\xAA\xBB\x00\x00",
                       11) == 0);
        TEST(cmd_cnt == 0);       /* 关掉救帧就不许凭数据里的 0xAF 起帧 */
        TEST(err_frame_cnt == 1); /* 但坏帧本身仍要上报 */
    }

    /* 47. 字段收齐但帧尾 CRC 放不下: 必须整体作废, 不能带病继续移位
     *     (旧实现里 need 已归零, 下一字节会做 8*4=32 位左移, 属 UB) */
    {
        fccf_config cfg = fccf_config_default();
        uint8_t small_rx[11];
        static const uint8_t bad[] = {
            0xAF, 0xDC, 0x01, 0x01, 0x01, 0x01, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00,
            0xAF, 0x24, 0x05,
        };
        fccf_stats st;

        cfg.crc = true;
        cfg.echo = true;
        cfg.tx_buf = tx_buf;
        cfg.tx_cap = sizeof(tx_buf);
        cfg.rx_buf = small_rx;
        cfg.rx_cap = sizeof(small_rx); /* 11 字节: 放得下 4 字节指令头部, 放不下 2 字节 CRC */
        cfg.write = fake_write;
        TEST(fccf_init(&n, &cfg) == FCCF_OK);

        reset_counters();
        out_clear();
        fccf_bind_cmd(&n, 5, on_cmd, NULL);
        fccf_bind_error(&n, FCCF_ERR_FRAME, on_err_frame, NULL);

        TEST(fccf_feed(&n, bad, sizeof(bad)) == 1); /* 残帧丢弃, 后面的真帧照收 */
        TEST(cmd_cnt == 1 && last_cmd == 5);
        fccf_stats_get(&n, &st);
        TEST(st.drop == 1 && st.frames == 1);
    }

    /* 48. len_size=4 -> 4 字节 CRC32-ISO-HDLC: 编码 / 帧长 / 解码 / 坏校验 */
    {
        fccf_config cfg = fccf_config_default();
        fccf n, rx;
        fccf_stats st;
        uint32_t i;
        uint32_t pre = 2u + 1u + 4u + 65536u; /* 帧头+控制字 + 1B 指令 + 4B 长度 + 数据 */
        uint32_t total = pre + 4u;

        for (i = 0; i < 65536u; i++)
            big_src[i] = 0x5A;
        big_out_len = 0;

        cfg.addr = 0;
        cfg.dst = 0;
        cfg.crc = true;
        cfg.echo = false;
        cfg.tx_buf = big_tx;
        cfg.tx_cap = sizeof(big_tx);
        cfg.rx_buf = big_rx;
        cfg.rx_cap = sizeof(big_rx);
        cfg.write = big_write;
        TEST(fccf_init(&n, &cfg) == FCCF_OK);
        TEST(fccf_send_cmd_data(&n, 0, 5, big_src, 65536u) == FCCF_OK);
        TEST(big_out_len == total);
        TEST(big_tx[1] == 0x47); /* CRC + 1B 指令 + 4B 长度 */
        TEST(big_tx[2] == 0x05 && big_tx[3] == 0x00 &&
             big_tx[4] == 0x00 && big_tx[5] == 0x01 &&
             big_tx[6] == 0x00); /* 指令 5 + 长度 65536 小端 */
        TEST(Crc32ISOHDLC(big_tx, pre) == 0xB8B5E6CCu); /* 覆盖校验字段前全部字节 */
        TEST(big_tx[pre] == 0xCC && big_tx[pre + 1] == 0xE6 &&
             big_tx[pre + 2] == 0xB5 && big_tx[pre + 3] == 0xB8);
        TEST(fccf_frame_len(big_tx, 6) == -1); /* 长度域还没收全 */
        TEST(fccf_frame_len(big_tx, 7) == (int)total);
        TEST(fccf_frame_len(big_tx, pre + 4u) == (int)total);

        /* 解码: CRC32 通过, 数据长度正确 */
        cfg.tx_buf = tx_buf;
        cfg.tx_cap = sizeof(tx_buf);
        cfg.write = fake_write;
        TEST(fccf_init(&rx, &cfg) == FCCF_OK);
        reset_counters();
        out_clear();
        fccf_bind_cmd_data(&rx, 5, on_cmd, NULL);
        fccf_bind_error(&rx, FCCF_ERR_FRAME, on_err_frame, NULL);
        TEST(fccf_feed(&rx, big_tx, total) == 1);
        TEST(cmd_cnt == 1 && last_cmd == 5 && last_len == 65536u);
        TEST(err_frame_cnt == 0);

        /* 破坏 CRC 低字节: 必须整帧丢弃并上报一次 ERR_FRAME */
        reset_counters();
        big_tx[pre] ^= 0x01;
        TEST(fccf_feed(&rx, big_tx, total) == 0);
        TEST(cmd_cnt == 0 && err_frame_cnt == 1);
        fccf_stats_get(&rx, &st);
        TEST(st.bad == 1 && st.frames == 1);
    }

    return TEST_REPORT();
}
