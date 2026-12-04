#include <string.h>

#include "../src/crc.h"
#include "../src/fccf.h"
#include "test.h"

/* ---------------- 测试脚手架 ---------------- */

static uint8_t tx_buf[64];
static uint8_t rx_buf[64];
static uint8_t dup_buf[64];
static uint8_t out[256];
static uint32_t out_len, out_cnt;

static uint8_t big_tx[65536u + 64u];
static uint8_t big_rx[65536u + 64u];
static uint8_t big_src[65536u];
static uint32_t big_out_len;

static void big_write(void *ctx, const uint8_t *data, uint32_t len)
{
    (void)ctx; (void)data; big_out_len = len;
}

static void fake_write(void *ctx, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    memcpy(&out[out_len], data, len);
    out_len += len;
    out_cnt++;
}

static void out_clear(void) { out_len = 0; out_cnt = 0; }

static int eq_hex(const uint8_t *p, uint32_t len, const char *hex)
{
    uint8_t want[80];
    uint32_t n = 0;
    const char *s = hex;
    while (*s && n < sizeof(want)) {
        while (*s == ' ') s++;
        if (!*s) break;
        unsigned v = 0; int i;
        for (i = 0; i < 2; i++) {
            char c = *s++;
            v <<= 4;
            if (c >= '0' && c <= '9') v |= (unsigned)(c - '0');
            else if (c >= 'A' && c <= 'F') v |= (unsigned)(c - 'A' + 10);
            else return 0;
        }
        want[n++] = (uint8_t)v;
    }
    return n == len && memcmp(want, p, len) == 0;
}

static void on_raw(void *ctx, const fccf_frame *f);
static fccf *g_node;

static void setup_role(fccf *n, uint32_t addr, uint32_t dst, bool dedup, fccf_role role)
{
    fccf_config cfg = fccf_config_default();
    cfg.addr = addr;
    cfg.dst = dst;
    cfg.role = role;
    cfg.tx_buf = tx_buf; cfg.tx_cap = sizeof(tx_buf);
    cfg.rx_buf = rx_buf; cfg.rx_cap = sizeof(rx_buf);
    if (dedup) { cfg.dup_buf = dup_buf; cfg.dup_cap = sizeof(dup_buf); }
    cfg.write = fake_write;
    cfg.on_raw_frame = on_raw;
    g_node = n;
    TEST(fccf_init(n, &cfg) == FCCF_OK);
}

static void setup(fccf *n, uint32_t addr, uint32_t dst, bool dedup)
{
    setup_role(n, addr, dst, dedup, FCCF_ROLE_BOTH);
}

/* proto_ctrl: m_s(bit7) crc(bit6) echo(bit5) addr_size(bit4:3) */
#define P_NONE     0x00u
#define P_ECHO     0x20u
#define P_CRC      0x40u
#define P_EC       0x60u
#define P_ME       0xA0u   /* m_s + echo */
#define P_A1       0x08u
#define P_A2       0x10u
#define P_A4       0x18u

/* cmd_ctrl: err(bit7) rw(bit6) user_size(bit5:4) len_size(bit3:2) */
#define C_1U       0x10u
#define C_1U_D     0x14u
#define C_2U       0x20u
#define C_2U_D     0x24u
#define C_4U       0x30u
#define C_4U_D4    0x3Cu
#define C_0U_D     0x04u
#define C_ERR      0x80u
/* 读命令：rw=1 */
#define R_0U       0x40u
#define R_1U       0x50u
#define R_1U_D     0x54u

/* 测试用回传值 0x1234，线上小端 34 12 */
#define EV         0x1234u

/* ---------------- 回调记录 ---------------- */

static int cmd_cnt, data_cnt, reply_cnt, err_frame_cnt, err_any_cnt;
static uint32_t last_user, last_len, last_req_user, last_echo;
static uint8_t last_code, last_err, last_proto;
static bool last_is_read, last_has_data;
static uint8_t last_resp_data[8];
static uint32_t last_resp_len;
static int seen_id;
struct marker { int id; int hits; };
static struct marker mk_a = {1, 0};
static struct marker mk_b = {2, 0};

/* 业务回调只拿到 user 与数据域，协议细节改由原始帧钩子观察 */
static int raw_cnt;

static void on_raw(void *ctx, const fccf_frame *f)
{
    (void)ctx;
    raw_cnt++;
    last_proto = f->proto_ctrl;
    last_echo = f->echo_value;
    last_is_read = f->is_read;
}

static uint8_t on_cmd(uint32_t user, const uint8_t *in, uint32_t in_len,
                      const uint8_t **out, uint32_t *out_len, void *ctx)
{
    struct marker *m = (struct marker *)ctx;
    cmd_cnt++;
    last_user = user;
    last_len = in_len;
    last_has_data = in != NULL;
    if (m) m->hits++;
    *out = NULL;
    *out_len = 0;
    return last_code;
}

static uint8_t on_cmd_b(uint32_t user, const uint8_t *in, uint32_t in_len,
                        const uint8_t **out, uint32_t *out_len, void *ctx)
{
    (void)in; (void)in_len; (void)ctx;
    seen_id = 42;
    last_req_user = user;
    *out = NULL;
    *out_len = 0;
    return FCCF_ERR_NONE;
}

static uint8_t on_cmd_data(uint32_t user, const uint8_t *in, uint32_t in_len,
                           const uint8_t **out, uint32_t *out_len, void *ctx)
{
    static const uint8_t one = 0xAA;
    (void)in; (void)in_len; (void)ctx;
    cmd_cnt++;
    last_user = user;
    last_req_user = user;
    *out = &one;
    *out_len = 1;
    return FCCF_ERR_NONE;
}

/* 读应答：按请求声明的长度返回 4 字节 */
static uint8_t on_cmd_read(uint32_t user, const uint8_t *in, uint32_t in_len,
                           const uint8_t **out, uint32_t *out_len, void *ctx)
{
    static const uint8_t four[4] = {0xAA, 0xBB, 0xCC, 0xDD};
    (void)ctx;
    cmd_cnt++;
    last_user = user;
    last_len = in_len;
    last_has_data = in != NULL;
    *out = four;
    *out_len = 4;
    return FCCF_ERR_NONE;
}

/* 读应答超出声明长度 -> 库回 PARAM */
static uint8_t on_cmd_read_over(uint32_t user, const uint8_t *in, uint32_t in_len,
                                const uint8_t **out, uint32_t *out_len, void *ctx)
{
    static const uint8_t five[5] = {1, 2, 3, 4, 5};
    (void)user; (void)in; (void)in_len; (void)ctx;
    *out = five;
    *out_len = 5;
    return FCCF_ERR_NONE;
}

/* 声明了长度却不给指针 -> 库回 PARAM */
static uint8_t on_cmd_bad_out(uint32_t user, const uint8_t *in, uint32_t in_len,
                              const uint8_t **out, uint32_t *out_len, void *ctx)
{
    (void)user; (void)in; (void)in_len; (void)ctx;
    *out = NULL;
    *out_len = 3;
    return FCCF_ERR_NONE;
}

static uint8_t on_cmd_reenter(uint32_t user, const uint8_t *in, uint32_t in_len,
                              const uint8_t **out, uint32_t *out_len, void *ctx)
{
    static const uint8_t junk[8] = {0xAF, 0x55, 0xFF, 0x12, 0x34, 0x56, 0x78, 0x90};
    (void)in; (void)in_len; (void)ctx;
    cmd_cnt++;
    last_user = user;
    *out = NULL;
    *out_len = 0;
    (void)fccf_feed(g_node, junk, sizeof(junk)); /* 必须被忽略 */
    return FCCF_ERR_NONE;
}

static void on_reply(uint32_t user, const uint8_t *data, uint32_t len, void *ctx)
{
    int i = (int)(intptr_t)ctx;
    reply_cnt++;
    last_req_user = user;
    last_resp_len = len;
    if (len && data) {
        uint32_t k;
        for (k = 0; k < len && k < sizeof(last_resp_data); k++)
            last_resp_data[k] = data[k];
    }
    if (i >= 0 && i < 8) seen_id = i;
}

static void on_err_frame(fccf *n, uint8_t code, void *user)
{ (void)n; (void)user; err_frame_cnt++; last_err = code; }
static void on_err_any(fccf *n, uint8_t code, void *user)
{ (void)n; (void)user; err_any_cnt++; last_err = code; }

static void reset_counters(void)
{
    cmd_cnt = data_cnt = reply_cnt = err_frame_cnt = err_any_cnt = 0;
    last_user = last_len = last_req_user = last_err = last_echo = 0;
    last_code = FCCF_ERR_NONE;
    last_proto = 0;
    last_resp_len = 0;
    last_is_read = last_has_data = false;
    seen_id = 0;
    raw_cnt = 0;
    mk_a.hits = mk_b.hits = 0;
    memset(last_resp_data, 0, sizeof(last_resp_data));
}

int main(void)
{
    fccf n;
    int frames;
    uint32_t i;
    static const uint8_t one[1] = {0x00};

    /* 1. 编码: 1B user + 回传 -> AF 55 20 10 34 12 05 */
    out_clear(); setup(&n, 0, 0, false);
    TEST(fccf_send(&n, 0, P_ECHO, C_1U, 5, NULL, 0) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF 55 20 10 00 00 05"));

    /* 2. 编码: 双地址 + 2B 地址 + 回传 -> 回传在地址之前，地址宽度在协议控制里 */
    out_clear(); setup(&n, 1, 0, false);
    TEST(fccf_send(&n, 0xA5, P_ME | P_A2, C_1U, 5, NULL, 0) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF 55 B0 10 00 00 A5 00 01 00 05"));

    /* 3. 编码: 1B / 4B 地址（小端），无回传时不占位 */
    out_clear(); setup(&n, 1, 0, false);
    TEST(fccf_send(&n, 0x34, P_A1, C_1U, 5, NULL, 0) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF 55 08 10 34 05"));
    out_clear(); setup(&n, 1, 0, false);
    TEST(fccf_send(&n, 0x01020304, P_A4, C_1U, 5, NULL, 0) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF 55 18 10 04 03 02 01 05"));

    /* 4. 编码: CRC16 覆盖 AF 55 起全部字节（含回传），小端 */
    out_clear(); setup(&n, 0, 0, false);
    TEST(fccf_send(&n, 0, P_EC, C_1U_D, 5, one, 1) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF 55 60 14 00 00 05 01 00 04 87"));

    /* 5. 编码: 2B user 小端，回传在 user 之前 */
    out_clear(); setup(&n, 0, 0, false);
    TEST(fccf_send(&n, 0, P_ECHO, C_2U, 0x0102, NULL, 0) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF 55 20 20 00 00 02 01"));

    /* 6. 最小帧 AF 55 00 00 */
    out_clear(); setup(&n, 0, 0, false);
    TEST(fccf_send(&n, 0, P_NONE, 0, 0, NULL, 0) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF 55 00 00"));

    /* 7. 编码拒绝: user 越界 / 主机不许置 err / 保留位 */
    out_clear(); setup(&n, 0, 0, false);
    TEST(fccf_send(&n, 0, P_ECHO, C_1U, 0x100, NULL, 0) == FCCF_BAD_ARG);
    TEST(fccf_send(&n, 0, P_ECHO, C_1U | C_ERR, 5, NULL, 0) == FCCF_BAD_ARG);
    TEST(fccf_send(&n, 0, 0x01, C_1U, 5, NULL, 0) == FCCF_BAD_ARG);
    TEST(fccf_send(&n, 0, P_ECHO, C_1U | 0x01, 5, NULL, 0) == FCCF_BAD_ARG);

    /* 8. 解码: 单个 AF 不启动，AF+错字节算坏帧 */
    setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x00", 2) == 0);
    TEST(fccf_feed(&n, (const uint8_t *)"\xAF\x54\x20\x10\x05", 5) == 0);
    {
        fccf_stats st; fccf_stats_get(&n, &st);
        TEST(st.bad == 2 && st.frames == 0);
    }

    /* 9. 解码: CRC 正确通过 / 错误丢弃 */
    setup(&n, 0, 0, false); reset_counters();
    fccf_bind_error(&n, FCCF_ERR_ANY, on_err_any, NULL);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x60\x14\x34\x12\x05\x01\x00\xB0\x3B", 11);
    TEST(frames == 1 && err_any_cnt == 0);
    setup(&n, 0, 0, false); reset_counters();
    fccf_bind_error(&n, FCCF_ERR_FRAME, on_err_frame, NULL);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x60\x14\x34\x12\x05\x01\x00\x00\x00", 11);
    TEST(frames == 0 && last_err == FCCF_ERR_FRAME && err_frame_cnt == 1);

    /* 10. 从机分发: 只按 cmd_ctrl 命中，proto_ctrl 不影响，回传原样回填 */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U, on_cmd, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x34\x12\x05", 7);
    TEST(cmd_cnt == 1 && last_user == 5 && last_proto == P_ECHO && last_echo == EV);
    TEST(eq_hex(out, out_len, "AF 55 20 10 34 12 05"));

    out_clear(); reset_counters();
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x00\x10\x05", 5);
    TEST(cmd_cnt == 1 && last_proto == P_NONE);
    TEST(eq_hex(out, out_len, "AF 55 00 10 05"));

    /* 10b. user 是可变定宽数据：同一 cmd_ctrl 下任意 user 都命中同一绑定 */
    out_clear(); reset_counters();
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x34\x12\xFF", 7);
    TEST(cmd_cnt == 1 && last_user == 0xFF);
    TEST(eq_hex(out, out_len, "AF 55 20 10 34 12 FF"));

    /* 11. 不同 cmd_ctrl -> 不同处理（user 数据相同也不影响分流） */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U, on_cmd, &mk_a) == FCCF_OK);
    TEST(fccf_bind(&n, C_2U, on_cmd_b, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x34\x12\x05", 7);
    TEST(cmd_cnt == 1 && mk_a.hits == 1 && seen_id == 0);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x20\x34\x12\x05\x00", 8);
    TEST(seen_id == 42 && cmd_cnt == 1 && last_req_user == 5);

    /* 12. 无退路: 未绑定 -> 自动错误消息（err=1，协议控制与请求逐位相同） */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U, on_cmd, NULL) == FCCF_OK);
    last_code = FCCF_ERR_NONE;
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x20\x34\x12\x05\x00", 8);
    TEST(cmd_cnt == 0);
    TEST(eq_hex(out, out_len, "AF 55 20 A0 34 12 01 00"));

    /* 13. 覆盖: 同 cmd_ctrl 重复绑定 -> 后者覆盖（user 不参与区分） */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    fccf_bind(&n, C_1U, on_cmd, NULL);
    fccf_bind(&n, C_1U, on_cmd_b, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x34\x12\x05", 7);
    TEST(seen_id == 42 && cmd_cnt == 0);

    /* 14. 绑定表满 / 参数校验：一个 cmd_ctrl 只占一槽；err 位不是命令身份 */
    setup(&n, 0, 0, false);
    for (i = 0; i < FCCF_BIND_SLOTS; i++)
        TEST(fccf_bind(&n, (uint8_t)(i << 2), on_cmd, NULL) == FCCF_OK);
    TEST(fccf_bind(&n, 0x7C, on_cmd, NULL) == FCCF_NO_SPACE);
    TEST(fccf_bind(&n, 0x02, on_cmd, NULL) == FCCF_BAD_ARG);
    TEST(fccf_bind(&n, (uint8_t)(C_1U | C_ERR), on_cmd, NULL) == FCCF_BAD_ARG);

    /* 15. 裸数据帧：user_size=0 也是普通命令，键为 cmd_ctrl */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_0U_D, on_cmd, NULL) == FCCF_OK);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x00\x04\x04\x01\x02\x03\x04", 9);
    TEST(frames == 1 && cmd_cnt == 1 && last_len == 4);

    /* 16. 成功应答: 回传原样回填，user 沿用请求（=5） */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U_D, on_cmd_data, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x14\x34\x12\x05\x01\x00", 9);
    TEST(eq_hex(out, out_len, "AF 55 20 14 34 12 05 01 AA"));

    /* 17. 无回传位时同样沿用请求 user */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U_D, on_cmd_data, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x00\x14\x05\x01\x00", 7);
    TEST(eq_hex(out, out_len, "AF 55 00 14 05 01 AA"));

    /* 18. 读模式: 请求止于长度字段，数据由应答带回 */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, R_1U_D, on_cmd_read, NULL) == FCCF_OK);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x54\x34\x12\x05\x04", 8);
    TEST(frames == 1 && cmd_cnt == 1);
    TEST(last_is_read && !last_has_data && last_len == 4 && last_user == 5);
    TEST(eq_hex(out, out_len, "AF 55 20 54 34 12 05 04 AA BB CC DD"));

    /* 18b. 读应答超过声明的读取大小 -> PARAM */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, R_1U_D, on_cmd_read_over, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x54\x34\x12\x05\x04", 8);
    /* 错误帧继承 rw，读命令的错误帧 cmd = err|rw|user2 = E0 */
    TEST(eq_hex(out, out_len, "AF 55 20 E0 34 12 02 00"));

    /* 18c. 读探活: 无长度字段 -> 读回零字节 */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, R_1U, on_cmd, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x50\x34\x12\x05", 7);
    TEST(cmd_cnt == 1 && last_is_read && last_len == 0 && last_has_data == false);
    TEST(eq_hex(out, out_len, "AF 55 20 50 34 12 05"));

    /* 18d. 声明了长度却没给指针 -> PARAM */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U_D, on_cmd_bad_out, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x14\x34\x12\x05\x01\x00", 9);
    TEST(eq_hex(out, out_len, "AF 55 20 A0 34 12 02 00"));

    /* 18e. 原始帧钩子每收齐一帧回调一次，业务回调拿不到的东西由它补 */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U, on_cmd, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x34\x12\x05", 7);
    TEST(raw_cnt == 1 && cmd_cnt == 1);

    /* 19. 回调返回非零 -> 库自动生成错误消息 */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    last_code = FCCF_ERR_PARAM;
    TEST(fccf_bind(&n, C_1U_D, on_cmd, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x14\x34\x12\x05\x01\x00", 9);
    TEST(eq_hex(out, out_len, "AF 55 20 A0 34 12 02 00"));

    /* 20. 应答数据超出请求 len_size -> 自动 LENGTH 错误 */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U, on_cmd_data, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x34\x12\x05", 7);
    TEST(eq_hex(out, out_len, "AF 55 20 A0 34 12 11 00"));

    /* 21. 主机读事务: 请求只声明大小，应答带数据；主机侧按应答解析 */
    setup_role(&n, 0, 0, false, FCCF_ROLE_MASTER); reset_counters(); out_clear();
    TEST(fccf_request(&n, 0, P_ECHO, R_1U_D, 5, NULL, 4,
                      on_reply, (void *)(intptr_t)0) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF 55 20 54 00 00 05 04"));
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x54\x00\x00\x00\x04\xAA\xBB\xCC\xDD", 12);
    TEST(frames == 1 && reply_cnt == 1 && last_resp_len == 4 && last_resp_data[0] == 0xAA);
    TEST(last_is_read && last_echo == 0 && !fccf_busy(&n));

    /* 21b. 主机写事务: 应答沿用请求 cmd_ctrl */
    setup(&n, 0, 0, false); reset_counters(); out_clear();
    TEST(fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0,
                      on_reply, (void *)(intptr_t)0) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF 55 20 10 00 00 05"));
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x00\x00\x00", 7);
    TEST(frames == 1 && reply_cnt == 1 && last_req_user == 0 && last_echo == 0);
    TEST(!fccf_busy(&n));

    /* 22. 主机 request: 请求未开回传位 -> 拒绝登记 */
    setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_request(&n, 0, P_NONE, C_1U, 5, NULL, 0,
                      on_reply, NULL) == FCCF_BAD_ARG);

    /* 23. 回传值不匹配不回调 */
    setup(&n, 0, 0, false); reset_counters();
    fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0, on_reply, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x14\x78\x56\x05\x01\xAA", 9);
    TEST(reply_cnt == 0 && fccf_busy(&n));

    /* 24. 无回传位的帧不参与事务匹配 */
    setup(&n, 0, 0, false); reset_counters();
    fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0, on_reply, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x00\x14\x05\x01\xAA", 7);
    TEST(reply_cnt == 0 && fccf_busy(&n));

    /* 25. 主机 request: 错误消息只走本地错误回调 */
    setup(&n, 0, 0, false); reset_counters();
    fccf_bind_error(&n, FCCF_ERR_PARAM, on_err_frame, NULL);
    fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0, on_reply, NULL);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\xA0\x00\x00\x02\x00", 8);
    TEST(frames == 1 && reply_cnt == 0 && err_frame_cnt == 1 && last_err == FCCF_ERR_PARAM);
    TEST(!fccf_busy(&n));

    /* 26. 错误帧的 rw 继承请求：读命令的错误帧仍带 rw=1 */
    setup(&n, 0, 0, false); reset_counters();
    fccf_bind_error(&n, FCCF_ERR_PARAM, on_err_frame, NULL);
    fccf_request(&n, 0, P_ECHO, R_1U_D, 5, NULL, 4, on_reply, NULL);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\xE0\x00\x00\x02\x00", 8);
    TEST(frames == 1 && err_frame_cnt == 1 && !fccf_busy(&n));

    /* 27. 回传值由库分配: 0 起自增, 两条在途事务拿到不同的键 */
    setup(&n, 0, 0, false); out_clear();
    TEST(fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0, on_reply, NULL) == FCCF_OK);
    TEST(fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0, on_reply, NULL) == FCCF_OK);
    TEST(eq_hex(out, out_len,
        "AF 55 20 10 00 00 05 AF 55 20 10 01 00 05"));

    /* 27b. 回传值回绕: 0xFFFF 之后回到 0，不跳过 */
    setup(&n, 0, 0, false); out_clear();
    n.echo_next = 0xFFFE;
    fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0, on_reply, NULL);
    fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0, on_reply, NULL);
    fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0, on_reply, NULL);
    TEST(eq_hex(out, out_len,
        "AF 55 20 10 FE FF 05 AF 55 20 10 FF FF 05 AF 55 20 10 00 00 05"));

    /* 28. 多在途事务：各自由分配到的回传值认领 */
    setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0, on_reply, (void *)(intptr_t)0) == FCCF_OK);
    TEST(fccf_request(&n, 0, P_ECHO, C_1U, 6, NULL, 0, on_reply, (void *)(intptr_t)1) == FCCF_OK);
    TEST(fccf_busy(&n));
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x14\x01\x00\x06\x01\xAA", 9);
    TEST(reply_cnt == 1 && seen_id == 1);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x14\x00\x00\x05\x01\xAA", 9);
    TEST(reply_cnt == 2 && seen_id == 0 && !fccf_busy(&n));

    /* 29. 事务表满 */
    setup(&n, 0, 0, false);
    for (i = 0; i < FCCF_REQ_SLOTS; i++)
        TEST(fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0,
                          on_reply, NULL) == FCCF_OK);
    TEST(fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0,
                      on_reply, NULL) == FCCF_NO_SPACE);

    /* 30. abort 清空全部在途事务（事务标识不对外暴露，没有按 id 取消） */
    setup(&n, 0, 0, false);
    fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0, on_reply, NULL);
    fccf_request(&n, 0, P_ECHO, C_1U, 6, NULL, 0, on_reply, NULL);
    TEST(fccf_busy(&n));
    fccf_abort(&n);
    TEST(!fccf_busy(&n));

    /* 31. 超时: 首发 t=0，10 ms 一次共 5 次，50 ms 预算用尽抛错 */
    setup(&n, 0, 0, false); reset_counters(); out_clear();
    fccf_bind_error(&n, FCCF_ERR_TIMEOUT, on_err_any, NULL);
    fccf_request(&n, 0, P_ECHO, C_1U, 5, NULL, 0, on_reply, NULL);
    TEST(out_cnt == 1);
    for (i = 1; i <= 5; i++) fccf_poll(&n, (uint32_t)i * 10);
    TEST(out_cnt == 5);              /* 首发 + 4 次重传，不超过 5 次 */
    fccf_poll(&n, 60);
    TEST(err_any_cnt == 1 && last_err == FCCF_ERR_TIMEOUT && !fccf_busy(&n));

    /* 32. 重发逐字节一致（含回传与 CRC） */
    setup(&n, 0, 0, false); out_clear();
    fccf_request(&n, 0, P_EC, C_1U_D, 5, one, 1, on_reply, NULL);
    fccf_poll(&n, 10);
    fccf_poll(&n, 20);
    TEST(eq_hex(out, out_len,
        "AF 55 60 14 00 00 05 01 00 04 87 AF 55 60 14 00 00 05 01 00 04 87"));

    /* 33. 去重: 窗口内重复请求只执行一次业务 */
    setup(&n, 0, 0, true); reset_counters(); out_clear();
    TEST(fccf_bind(&n, C_1U, on_cmd, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x34\x12\x05", 7);
    out_clear();
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x34\x12\x05", 7);
    TEST(cmd_cnt == 1 && out_len > 0);

    /* 34. 错误回调兜底 */
    setup(&n, 0, 0, false); reset_counters();
    fccf_bind_error(&n, FCCF_ERR_ANY, on_err_any, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x60\x14\x34\x12\x05\x01\x00\x00\x00", 11);
    TEST(err_any_cnt == 1 && last_err == FCCF_ERR_FRAME);

    /* 35. 帧长预判（含回传字段；读帧需区分请求/应答） */
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x55\x20\x10\x34\x12\x05", 7) == 7);
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x55\x60\x14\x34\x12\x05", 7) == -1);
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x55\x20\x14\x34\x12\x05\x02\xAA\xBB", 10) == 10);
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x55\x20\x14\x34\x12\x05\x02", 8) == 10);
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x55\x00\x10\x05", 5) == 5);
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x00\x20\x10\x05", 5) == -1);
    /* 读请求只有 8 字节；同一前缀按应答算则是 12 字节 */
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x55\x20\x54\x34\x12\x05\x04", 8) == 8);
    TEST(fccf_frame_len_ex((const uint8_t *)"\xAF\x55\x20\x54\x34\x12\x05\x04", 8, true) == 12);

    /* 36. 数据域含 AF 55 不误判 */
    setup(&n, 0, 0, false); reset_counters();
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x00\x04\x04\xAF\x55\x10\x05\xAF", 10);
    TEST(frames == 1);

    /* 37. 半帧静默超时 */
    setup(&n, 0, 0, false); reset_counters();
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x14\x34\x12\x05", 7);
    fccf_poll(&n, 0);
    fccf_poll(&n, 101);
    {
        fccf_stats st; fccf_stats_get(&n, &st);
        TEST(st.drop == 1);
    }

    /* 38. 回调重入保护 */
    setup(&n, 0, 0, false); reset_counters();
    fccf_bind(&n, C_1U, on_cmd_reenter, NULL);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x34\x12\x05", 7);
    TEST(frames == 1 && cmd_cnt == 1);

    /* 39. 严格模式: 无 CRC 帧被拒 */
    {
        fccf_config cfg = fccf_config_default();
        cfg.addr = 0; cfg.dst = 0; cfg.require_crc = true;
        cfg.tx_buf = tx_buf; cfg.tx_cap = sizeof(tx_buf);
        cfg.rx_buf = rx_buf; cfg.rx_cap = sizeof(rx_buf);
        cfg.write = fake_write;
        TEST(fccf_init(&n, &cfg) == FCCF_OK);
    }
    reset_counters();
    fccf_bind_error(&n, FCCF_ERR_ANY, on_err_any, NULL);
    fccf_bind(&n, C_1U, on_cmd, NULL);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x20\x10\x34\x12\x05", 7);
    TEST(cmd_cnt == 0);

    /* 40. CRC 基准 */
    TEST(ModBusCRC16((const uint8_t *)"123456789", 9) == 0x4B37);
    TEST(Crc32ISOHDLC((const uint8_t *)"123456789", 9) == 0xCBF43926u);

    /* 41. 大帧 CRC32: 65536 字节，4B user + 4B len */
    {
        fccf_config cfg = fccf_config_default();
        memset(big_src, 0x5A, sizeof(big_src));
        cfg.addr = 0; cfg.dst = 0;
        cfg.tx_buf = big_tx; cfg.tx_cap = sizeof(big_tx);
        cfg.rx_buf = big_rx; cfg.rx_cap = sizeof(big_rx);
        cfg.write = big_write;
        TEST(fccf_init(&n, &cfg) == FCCF_OK);
        out_clear();
        TEST(fccf_send(&n, 0, P_CRC, C_4U_D4, 5, big_src, 65536u) == FCCF_OK);
        TEST(big_out_len == 4u + 4u + 4u + 65536u + 4u);
    }

    /* 42. 一主多从: 从机只处理目标地址等于自身地址的请求 */
    out_clear(); setup(&n, 0x00A5, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U, on_cmd, NULL) == FCCF_OK);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x30\x10\x34\x12\xA5\x00\x05", 9);
    TEST(frames == 1 && cmd_cnt == 1);
    TEST(eq_hex(out, out_len, "AF 55 30 10 34 12 A5 00 05"));

    /* 43. 一主多从: 地址不匹配静默丢弃，不应答、不回错误 */
    out_clear(); setup(&n, 0x00A5, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U, on_cmd, NULL) == FCCF_OK);
    fccf_bind_error(&n, FCCF_ERR_ANY, on_err_any, NULL);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x30\x10\x34\x12\xA6\x00\x05", 9);
    TEST(frames == 1 && cmd_cnt == 0 && out_len == 0 && err_any_cnt == 0);

    /* 44. 一主多从: 主机按回传值认领应答，应答地址是从机自身地址 */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_request(&n, 0x00A5, P_ECHO | P_A2, C_1U, 5, NULL, 0,
                      on_reply, NULL) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF 55 30 10 00 00 A5 00 05"));
    out_clear();
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x30\x10\x00\x00\xA5\x00\x00", 10);
    TEST(frames == 1 && reply_cnt == 1 && last_echo == 0 && !fccf_busy(&n));

    /* 45. 双地址模式: 请求带目标从机 + 源主机，应答反向回填 */
    out_clear(); setup(&n, 0x0001, 0, false); reset_counters();
    TEST(fccf_request(&n, 0x00A5, P_ME | P_A2, C_1U, 5, NULL, 0,
                      on_reply, NULL) == FCCF_OK);
    TEST(eq_hex(out, out_len, "AF 55 B0 10 00 00 A5 00 01 00 05"));
    out_clear();
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\xB0\x10\x00\x00\x01\x00\xA5\x00\x00", 11);
    TEST(frames == 1 && reply_cnt == 1 && last_echo == 0 && !fccf_busy(&n));

    /* 46. 双地址模式: 从机应答以请求源地址为目标，以自身地址为源 */
    out_clear(); setup(&n, 0x00A5, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U, on_cmd, NULL) == FCCF_OK);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\xB0\x10\x34\x12\xA5\x00\x01\x00\x05", 11);
    TEST(frames == 1 && cmd_cnt == 1);
    TEST(eq_hex(out, out_len, "AF 55 B0 10 34 12 01 00 A5 00 05"));

    /* 47. 带地址的错误帧: user 固定 2 字节错误码，无长度/数据
     * 用另一个未绑定的 cmd_ctrl 触发（err 位不参与命令匹配） */
    out_clear(); setup(&n, 0x00A5, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U, on_cmd, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x30\x20\x34\x12\xA5\x00\x05\x00", 10);
    TEST(eq_hex(out, out_len, "AF 55 30 A0 34 12 A5 00 01 00"));

    /* 48. m_s=1 但 addr_size=0 -> 非法帧/非法发送 */
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x55\x80\x10\x05", 5) == -1);
    out_clear(); setup(&n, 0, 0, false);
    TEST(fccf_send(&n, 0, P_ME, C_1U, 5, NULL, 0) == FCCF_BAD_ARG);

    /* 49. 主机按回传值认领带地址的错误帧，错误码取自 2B user */
    out_clear(); setup(&n, 0, 0, false); reset_counters();
    fccf_bind_error(&n, FCCF_ERR_PARAM, on_err_frame, NULL);
    TEST(fccf_request(&n, 0x00A5, P_ECHO | P_A2, C_1U, 5, NULL, 0,
                      on_reply, NULL) == FCCF_OK);
    frames = fccf_feed(&n, (const uint8_t *)"\xAF\x55\x30\xA0\x00\x00\xA5\x00\x02\x00", 10);
    TEST(frames == 1 && reply_cnt == 0 && err_frame_cnt == 1 &&
         last_err == FCCF_ERR_PARAM && !fccf_busy(&n));

    /* 50. 单地址总线模式必须串行：有在途事务时第二个请求返回 TX_BUSY */
    setup(&n, 0, 0, false);
    TEST(fccf_request(&n, 0x00A5, P_ECHO | P_A2, C_1U, 5, NULL, 0,
                      on_reply, NULL) == FCCF_OK);
    TEST(fccf_request(&n, 0x00A6, P_ECHO | P_A2, C_1U, 5, NULL, 0,
                      on_reply, NULL) == FCCF_TX_BUSY);
    fccf_abort(&n);

    /* 51. 读命令与写命令是两条独立命令（rw 参与身份） */
    setup(&n, 0, 0, false); reset_counters();
    TEST(fccf_bind(&n, C_1U, on_cmd, &mk_a) == FCCF_OK);
    TEST(fccf_bind(&n, R_1U, on_cmd_b, NULL) == FCCF_OK);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x00\x10\x05", 5);
    TEST(mk_a.hits == 1 && seen_id == 0);
    fccf_feed(&n, (const uint8_t *)"\xAF\x55\x00\x50\x05", 5);
    TEST(seen_id == 42);

    /* 52. 读命令的长度字段不影响写方向的长度预判 */
    TEST(fccf_frame_len((const uint8_t *)"\xAF\x55\x00\x54\x05\xFF", 6) == 6);

    return TEST_REPORT();
}
