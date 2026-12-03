#include <string.h>

#include "crc.h"
#include "fccf.h"

/* 解码状态 */
enum {
    ST_HEAD = 0,
    ST_CTRL,
    ST_DST,
    ST_SRC,
    ST_USER,
    ST_LEN,
    ST_DATA,
    ST_CRC,
    ST_DONE,
};

#define FCCF_CMD_OK 0x4B4Fu /* "OK" 小端 */
#define FCCF_CMD_ER 0x5245u /* "ER" 小端 */

/* ---------------- 小工具 ---------------- */

static void put_le(uint8_t *p, uint32_t v, uint32_t n)
{
    uint32_t i;
    for (i = 0; i < n; i++)
        p[i] = (uint8_t)(v >> (8u * i));
}

/* 值 -> 宽度编码(0/1/2/3), 编码 3 表示 4 字节 */
static uint32_t width_code(uint32_t v)
{
    if (v == 0)
        return FCCF_SIZE_NONE;
    if (v <= 0xFFu)
        return FCCF_SIZE_1;
    if (v <= 0xFFFFu)
        return FCCF_SIZE_2;
    return FCCF_SIZE_4;
}

static uint32_t width_bytes(uint32_t code)
{
    return code == FCCF_SIZE_4 ? 4u : code;
}

/* 帧尾校验宽度: 长度字段 4 字节 -> 4 字节 CRC32, 否则 2 字节 CRC16.
 * 入参是长度字段的实际字节数(0/1/2/4), 不是宽度编码。 */
static uint32_t crc_bytes(uint32_t len_size)
{
    return len_size == 4u ? FCCF_CRC32_BYTES : FCCF_CRC16_BYTES;
}

/* 当前接收帧期望的校验字节数(0 = 无校验) */
static uint32_t rx_crc_bytes(const fccf *n)
{
    return (n->ctrl & FCCF_CTRL_CRC) ? crc_bytes(n->len_size) : 0u;
}

/* 发送侧实际可用的校验字节数: 被裁剪的校验模式降级为 0(不带校验) */
static uint32_t tx_crc_bytes(uint32_t ls)
{
    if (ls == 4u) {
#if (FCCF_FEAT_CRC32 && FCCF_FEAT_LONG)
        return FCCF_CRC32_BYTES;
#else
        return 0u;
#endif
    }
#if FCCF_FEAT_CRC16
    return FCCF_CRC16_BYTES;
#else
    return 0u;
#endif
}

/* 去重指纹: 按编译进去的校验函数选, 都不在时用 FNV-1a */
static uint32_t frame_fp(const uint8_t *p, uint32_t n)
{
#if FCCF_FEAT_CRC32
    return Crc32ISOHDLC(p, n);
#elif FCCF_FEAT_CRC16
    return (uint32_t)ModBusCRC16(p, n);
#else
    uint32_t h = 2166136261u, i;
    for (i = 0; i < n; i++) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
#endif
}

/* 控制字是否触碰了被裁剪掉的功能: 是则返回 FCCF_ERR_UNSUPPORTED, 否则 0.
 * 全部开关打开时整函数编译为空壳, 优化后无开销。 */
static uint8_t unsupported_feature(uint8_t cb)
{
    uint32_t ls = 0u;
#if (!FCCF_FEAT_ADDR) || (!FCCF_FEAT_SRC) || (!FCCF_FEAT_ECHO) || \
    (!FCCF_FEAT_CRC16) || (!FCCF_FEAT_CRC32) || (!FCCF_FEAT_LONG)
    ls = width_bytes((uint32_t)((cb & FCCF_LEN_MASK) >> FCCF_LEN_POS));
#else
    (void)cb;
#endif
#if !FCCF_FEAT_ADDR
    if (cb & FCCF_CTRL_ADDR_EN)
        return FCCF_ERR_UNSUPPORTED;
#endif
#if !FCCF_FEAT_SRC
    if (cb & FCCF_CTRL_M_S)
        return FCCF_ERR_UNSUPPORTED;
#endif
#if !FCCF_FEAT_ECHO
    if (cb & FCCF_CTRL_ECHO)
        return FCCF_ERR_UNSUPPORTED;
#endif
#if !FCCF_FEAT_LONG
    if (ls == 4u)
        return FCCF_ERR_UNSUPPORTED;
#endif
#if !FCCF_FEAT_CRC16
    if ((cb & FCCF_CTRL_CRC) && ls != 4u)
        return FCCF_ERR_UNSUPPORTED;
#endif
#if !FCCF_FEAT_CRC32
    if ((cb & FCCF_CTRL_CRC) && ls == 4u)
        return FCCF_ERR_UNSUPPORTED;
#endif
    (void)ls;
    return 0u;
}

/* ---------------- 帧长预判 ---------------- */

int fccf_frame_len(const uint8_t *data, uint32_t len)
{
    uint32_t us, ls, need, ulen, i;
    uint8_t cb;

    if (data == NULL || len < 2u || data[0] != FCCF_HEAD_FLAG)
        return -1;

    cb = data[1];
    if (unsupported_feature(cb))
        return -1; /* 控制字触碰了被裁剪掉的功能 */
    us = width_bytes((uint32_t)((cb & FCCF_USER_MASK) >> FCCF_USER_POS));
    ls = width_bytes((uint32_t)((cb & FCCF_LEN_MASK) >> FCCF_LEN_POS));

    need = 2u;
    if (cb & FCCF_CTRL_ADDR_EN)
        need += FCCF_ADDR_BYTES;
    if (cb & FCCF_CTRL_M_S)
        need += FCCF_ADDR_BYTES;
    need += us; /* 指令字段 */

    if (len < need + ls) /* 长度域还没收全, 算不出来 */
        return -1;

    ulen = 0;
    for (i = 0; i < ls; i++)
        ulen |= (uint32_t)data[need + i] << (8u * i);

    /* 长度域 4 字节最大 4G: 先判溢出, 再累加 */
    if (ulen > 0xFFFFFFFFu - need - ls)
        return -1;
    need += ls + ulen;

    if (cb & FCCF_CTRL_CRC)
        need += crc_bytes(ls);

    if (need > 0x7FFFFFFFu) /* 超出 int 可表达范围, 视为非法 */
        return -1;
    return (int)need;
}

/* ---------------- 编码 ---------------- */

/* prefix >= 0 时在数据域前插入 1 字节(错误码); 返回帧长, 0 表示失败 */
static uint32_t fccf_encode(fccf *n, bool addr_en, bool with_src,
                            uint32_t dst, uint32_t src,
                            uint32_t cmd, bool echo,
                            int prefix, const void *data, uint32_t len)
{
    uint8_t *p = n->cfg.tx_buf;
    uint32_t ulen = len + (prefix >= 0 ? 1u : 0u);
    uint32_t uc = width_code(cmd);
    uint32_t lc = width_code(ulen);
    uint32_t us = width_bytes(uc);
    uint32_t ls = width_bytes(lc);
    /* TX 降级: 被裁剪的功能不生成对应控制位/字段 */
#if !FCCF_FEAT_ADDR
    addr_en = false;
#endif
#if !FCCF_FEAT_SRC
    with_src = false;
#endif
#if !FCCF_FEAT_ECHO
    echo = false;
#endif
    uint32_t crc_n = n->cfg.crc ? tx_crc_bytes(ls) : 0u;
    uint32_t total = 2u + (addr_en ? FCCF_ADDR_BYTES : 0u) +
                     (with_src ? FCCF_ADDR_BYTES : 0u) + us + ls + ulen + crc_n;
    uint32_t i = 0;
    uint8_t ctrl = 0;

#if !FCCF_FEAT_LONG
    if (ls == 4u)
        return 0; /* 4 字节长度被裁剪, 无法编码 */
#endif
    if (!p || total > n->cfg.tx_cap)
        return 0;

    if (with_src)
        ctrl |= FCCF_CTRL_M_S;
    if (crc_n)
        ctrl |= FCCF_CTRL_CRC;
    if (echo && cmd != 0)
        ctrl |= FCCF_CTRL_ECHO;
    if (addr_en)
        ctrl |= FCCF_CTRL_ADDR_EN;
    ctrl |= (uint8_t)(uc << FCCF_USER_POS);
    ctrl |= (uint8_t)(lc << FCCF_LEN_POS);

    p[i++] = FCCF_HEAD_FLAG;
    p[i++] = ctrl;
    if (addr_en) {
        put_le(&p[i], dst, FCCF_ADDR_BYTES);
        i += FCCF_ADDR_BYTES;
    }
    if (with_src) {
        put_le(&p[i], src, FCCF_ADDR_BYTES);
        i += FCCF_ADDR_BYTES;
    }
    if (us) {
        put_le(&p[i], cmd, us);
        i += us;
    }
    if (ls) {
        put_le(&p[i], ulen, ls);
        i += ls;
    }
    if (prefix >= 0)
        p[i++] = (uint8_t)prefix;
    if (len && data) {
        memcpy(&p[i], data, len);
        i += len;
    }
    if (crc_n) {
        /* 覆盖范围: 校验字段之前的全部字节(帧头、控制字、地址、指令、长度、数据) */
#if FCCF_FEAT_CRC32
        if (ls == 4u)
            put_le(&p[i], Crc32ISOHDLC(p, i), FCCF_CRC32_BYTES);
        else
#endif
#if FCCF_FEAT_CRC16
            put_le(&p[i], ModBusCRC16(p, i), FCCF_CRC16_BYTES);
#else
            (void)p;
#endif
        i += crc_n;
    }
    return i;
}

/* ---------------- 解码 ---------------- */

static void handle_frame(fccf *n); /* 见后: 重同步救出帧时也要走同一条处理路径 */

static void rx_reset(fccf *n)
{
    n->st = ST_HEAD;
    n->pos = 0;
    n->need = 0;
    n->value = 0;
    n->data_len = 0;
    n->user_size = 0;
    n->len_size = 0;
    n->ctrl = 0;
}

static void go_crc(fccf *n)
{
    if (n->ctrl & FCCF_CTRL_CRC) {
        n->st = ST_CRC;
        n->need = rx_crc_bytes(n);
        n->value = 0;
    } else {
        n->st = ST_DONE;
    }
}

/* 进入数据域. 返回 false 表示声明的长度装不进接收缓冲 -> 立即判坏帧.
 * 这一步是"不被噪声吞掉真帧"的关键: 噪声的 ctrl 字节常把长度域解释成
 * 一个很大的数, 若无条件等齐, 后面的合法帧会全部被吃进这个假帧里. */
static bool go_data(fccf *n)
{
    uint32_t tail = rx_crc_bytes(n);
    uint32_t room = (n->cfg.rx_cap > n->pos) ? n->cfg.rx_cap - n->pos : 0u;

    n->frame.len = n->data_len;
    n->frame.data = NULL;

    if (room < tail || n->data_len > room - tail) {
        /* 装不下: 这一帧作废。此时 need 已经是 0, 若把状态留在 ST_LEN/ST_USER,
         * 下一个字节会按"字段内字节"处理, 8*(width-0) 可能等于 32 -> 左移 UB。
         * 退回 ST_HEAD 但保留 pos, 让 rx_resync 仍能扫描已收字节。 */
        n->st = ST_HEAD;
        return false;
    }

    if (n->data_len) {
        n->frame.data = &n->cfg.rx_buf[n->pos];
        n->st = ST_DATA;
        n->need = n->data_len;
    } else {
        go_crc(n);
    }
    return true;
}

static bool go_len(fccf *n)
{
    if (n->len_size) {
        n->st = ST_LEN;
        n->need = n->len_size;
        n->value = 0;
        return true;
    }
    n->data_len = 0;
    return go_data(n);
}

static bool go_user(fccf *n)
{
    if (n->user_size) {
        n->st = ST_USER;
        n->need = n->user_size;
        n->value = 0;
        return true;
    }
    n->frame.cmd = 0;
    return go_len(n); /* data_len 为 0, 但仍可能因为放不下帧尾 CRC 而失败 */
}

static bool go_src(fccf *n)
{
    if (n->ctrl & FCCF_CTRL_M_S) {
        n->st = ST_SRC;
        n->need = FCCF_ADDR_BYTES;
        n->value = 0;
        return true;
    }
    n->frame.src = 0;
    return go_user(n);
}

/* 0 继续, 1 收齐一帧, -1 结构/校验错误, -2 长度或容量越界,
 * -3 控制字请求了被裁剪掉的功能(单独上报 UNSUPPORTED, 不做坏帧重同步).
 * 失败时不复位解析状态(由 fccf_feed 决定重同步还是彻底复位),
 * 这样已收字节还能被重新扫描, 救出夹在坏帧里的真帧. */
static int rx_byte(fccf *n, uint8_t b)
{
    if (n->st == ST_HEAD) {
        if (b != FCCF_HEAD_FLAG)
            return 0; /* 帧外字节直接丢弃 */
        if (!n->cfg.rx_buf || n->cfg.rx_cap < 2u)
            return -1;
        n->pos = 0;
        n->cfg.rx_buf[n->pos++] = b;
        n->st = ST_CTRL;
        return 0;
    }

    if (n->pos >= n->cfg.rx_cap) /* 兜底: 长度预判已挡住超长帧, 正常不会到这 */
        return -2;
    n->cfg.rx_buf[n->pos++] = b;

    /* 自检: 除 ST_CTRL(此时 need 本来就未赋值)外, 进入字段状态时 need 必须 >= 1。
     * need 为 0 会让 8*(width-need) 溢出移位宽度(最多 32 位), 属于 UB。
     * 正常路径不会到这里; 万一到了, 丢弃本帧重同步, 绝不能带病继续解析。 */
    if (n->st != ST_CTRL && n->need == 0) {
        n->st = ST_HEAD;
        return -1;
    }

    switch (n->st) {
    case ST_CTRL:
        /* 控制字节全 0: 没有地址、指令、长度、校验、回显, 这种"帧"承载
         * 零信息, 只可能是噪声。按帧外字节处理: 不计数、不上报、不应答。 */
        if (b == 0) {
            rx_reset(n);
            return 0;
        }
        /* 功能裁剪: 控制字请求了编译期关闭的功能 -> 不支持, 直接丢弃。
         * 不进入正常解析, 不触发指令回调, 也不做坏帧救帧(避免噪声放大)。 */
        {
            uint8_t uns = unsupported_feature(b);
            if (uns) {
                rx_reset(n);
                return -3;
            }
        }
        /* 严格模式: 无校验的候选帧一律不认。噪声里 0xAF 后面跟一个
         * crc 位为 0 的控制字节就可能凑成一个"合法"短帧, 这是误启动
         * 的主要来源; 要求 CRC 后误判概率降到 1/65536 每帧头。 */
        if (n->cfg.require_crc && !(b & FCCF_CTRL_CRC))
            return -1;
        n->ctrl = b;
        n->user_size = width_bytes((uint32_t)((b & FCCF_USER_MASK) >> FCCF_USER_POS));
        n->len_size = width_bytes((uint32_t)((b & FCCF_LEN_MASK) >> FCCF_LEN_POS));
        n->frame.echo = (b & FCCF_CTRL_ECHO) != 0;
        n->frame.cmd = 0;
        n->frame.dst = 0;
        n->frame.src = 0;
        n->frame.len = 0;
        n->frame.data = NULL;
        n->data_len = 0;
        if (b & FCCF_CTRL_ADDR_EN) {
            n->st = ST_DST;
            n->need = FCCF_ADDR_BYTES;
            n->value = 0;
        } else if (!go_src(n)) {
            return -2; /* 整帧放不下接收缓冲 */
        }
        break;

    case ST_DST:
        n->value |= (uint32_t)b << (8u * (FCCF_ADDR_BYTES - n->need));
        if (--n->need == 0) {
            n->frame.dst = n->value;
            if (!go_src(n))
                return -2;
        }
        break;

    case ST_SRC:
        n->value |= (uint32_t)b << (8u * (FCCF_ADDR_BYTES - n->need));
        if (--n->need == 0) {
            n->frame.src = n->value;
            if (!go_user(n))
                return -2;
        }
        break;

    case ST_USER:
        n->value |= (uint32_t)b << (8u * (n->user_size - n->need));
        if (--n->need == 0) {
            n->frame.cmd = n->value;
            if (!go_len(n))
                return -2;
        }
        break;

    case ST_LEN:
        n->value |= (uint32_t)b << (8u * (n->len_size - n->need));
        if (--n->need == 0) {
            n->data_len = n->value;
            if (!go_data(n))
                return -2; /* 声明的长度超出接收缓冲 */
        }
        break;

    case ST_DATA:
        if (--n->need == 0)
            go_crc(n);
        break;

    case ST_CRC: {
        uint32_t width = rx_crc_bytes(n);
        n->value |= (uint32_t)b << (8u * (width - n->need));
        if (--n->need == 0) {
            uint32_t crc_len = n->pos - width; /* 校验字段之前的所有字节 */
            bool ok;
#if (FCCF_FEAT_CRC16 && FCCF_FEAT_CRC32)
            ok = (width == FCCF_CRC32_BYTES)
                   ? (Crc32ISOHDLC(n->cfg.rx_buf, crc_len) == n->value)
                   : (ModBusCRC16(n->cfg.rx_buf, crc_len) == (uint16_t)n->value);
#elif FCCF_FEAT_CRC32
            (void)width;
            ok = (Crc32ISOHDLC(n->cfg.rx_buf, crc_len) == n->value);
#elif FCCF_FEAT_CRC16
            (void)width;
            ok = (ModBusCRC16(n->cfg.rx_buf, crc_len) == (uint16_t)n->value);
#else
            (void)width;
            (void)crc_len;
            ok = false; /* 两种校验都被裁剪, 带校验帧在 ST_CTRL 已被拒 */
#endif
            if (!ok)
                return -1;
            n->st = ST_DONE;
        }
        break;
    }

    default:
        break;
    }

    return n->st == ST_DONE ? 1 : 0;
}

/* 坏帧重同步: 噪声可能把一帧切开, 坏帧的字节里往往藏着真正的帧头.
 * 从当前帧头之后找下一个 0xAF 重放一遍, 救出嵌在里面的合法帧.
 * 重放次数有上限, 对抗性数据也只是多花几次线性扫描.
 * 源区间在写指针之后, 边读边写不会自我覆盖. */
static int rx_resync(fccf *n)
{
    uint32_t end = n->pos;
    uint32_t tries = 0;
    int frames = 0;

    while (tries < n->cfg.resync_tries && end >= 2u) {
        uint32_t start = 0, k;
        int r = 0;

        tries++;
        for (k = 1; k < end; k++) {
            if (n->cfg.rx_buf[k] == FCCF_HEAD_FLAG) {
                start = k;
                break;
            }
        }
        if (!start)
            break;

        rx_reset(n);
        for (k = start; k < end; k++) {
            r = rx_byte(n, n->cfg.rx_buf[k]);
            if (r != 0)
                break;
        }
        n->stat.resync++;

        if (r == 1) { /* 夹在坏帧里的合法帧 */
            handle_frame(n);
            rx_reset(n);
            n->stat.frames++;
            frames++;
            return frames;
        }
        if (r == 0)
            return frames; /* 半帧: 留着等后续字节, 静默超时会兜底 */
        end = n->pos;      /* 又坏一次, 用更短的前缀再试 */
    }

    rx_reset(n);
    return frames;
}

/* ---------------- 接收处理绑定 ---------------- */

static fccf_cmd_bind *find_cmd(fccf_cmd_bind *tbl, uint8_t cnt, uint32_t cmd)
{
    uint8_t i;
    for (i = 0; i < cnt; i++) {
        if (tbl[i].cmd == cmd)
            return &tbl[i];
    }
    return NULL;
}

static fccf_err_bind *find_err(fccf *n, uint8_t code)
{
    uint8_t i;
    for (i = 0; i < n->err_cnt; i++) {
        if (n->err_binds[i].code == code)
            return &n->err_binds[i];
    }
    return NULL;
}

/* 错误上报: 精确码 -> 兜底码 -> 丢弃 */
static void emit_error(fccf *n, uint8_t code)
{
    fccf_err_bind *b = find_err(n, code);
    if (!b)
        b = find_err(n, FCCF_ERR_ANY);
    if (b && b->fn) {
        n->in_cb = true;
        b->fn(n, code, b->user);
        n->in_cb = false;
    }
}

/* 指令分发: 有数据先找"指令+数据"表, 无数据先找"纯指令"表, 再互为退路 */
static void dispatch_cmd(fccf *n, const fccf_frame *f, fccf_response *resp)
{
    fccf_cmd_bind *b;

    if (f->len)
        b = find_cmd(n->cmd_data_binds, n->cmd_data_cnt, f->cmd);
    else
        b = find_cmd(n->cmd_binds, n->cmd_cnt, f->cmd);

    if (!b) {
        if (f->len)
            b = find_cmd(n->cmd_binds, n->cmd_cnt, f->cmd);
        else
            b = find_cmd(n->cmd_data_binds, n->cmd_data_cnt, f->cmd);
    }

    if (!b) { /* 未绑定的指令号 */
        resp->code = FCCF_ERR_UNKNOWN_CMD;
        resp->data = NULL;
        resp->len = 0;
        return;
    }

    n->in_cb = true;
    b->fn(n, f, resp, b->user);
    n->in_cb = false;
}

/* ---------------- 帧处理 ---------------- */

static bool is_reply_to_me(fccf *n, const fccf_frame *f)
{
    if (!n->pending)
        return false;
    if (n->pend_echo) {
        if (!f->echo || f->cmd != n->pend_cmd)
            return false;
        if ((n->ctrl & FCCF_CTRL_M_S) && n->pend_dst != 0 && f->src != n->pend_dst)
            return false;
        return true;
    }
    /* 老式应答: "OK" / "ER" */
    return f->cmd == FCCF_CMD_OK || f->cmd == FCCF_CMD_ER;
}

/* 组应答并发出; resp 为空表示回 "OK" */
static void send_reply(fccf *n, const fccf_frame *req, const fccf_response *resp)
{
    bool addr_en = (n->ctrl & FCCF_CTRL_ADDR_EN) != 0;
    bool with_src = (n->ctrl & FCCF_CTRL_M_S) != 0;
    uint32_t dst = 0;
    uint32_t total;

    if (addr_en) {
        dst = with_src ? req->src : n->cfg.addr; /* 单地址模式下应答填自身 */
        if (dst == 0)
            dst = req->dst;
    }

    if (req->echo) {
        uint8_t code = resp ? resp->code : FCCF_ERR_NONE;
        total = fccf_encode(n, addr_en, with_src, dst, n->cfg.addr,
                            req->cmd, true, code,
                            resp ? resp->data : NULL, resp ? resp->len : 0);
    } else if (resp && resp->code != FCCF_ERR_NONE) {
        total = fccf_encode(n, addr_en, with_src, dst, n->cfg.addr,
                            FCCF_CMD_ER, false, resp->code, NULL, 0);
    } else {
        total = fccf_encode(n, addr_en, with_src, dst, n->cfg.addr,
                            FCCF_CMD_OK, false, -1, NULL, 0);
    }

    if (!total)
        return;

    if (n->cfg.write) {
        n->in_cb = true; /* write 里重入本实例的 feed/poll 会被忽略 */
        n->cfg.write(n->cfg.ctx, n->cfg.tx_buf, total);
        n->in_cb = false;
    }

    /* 缓存应答, 供重发去重使用 */
    if (n->cfg.dup_buf && total <= n->cfg.dup_cap) {
        memcpy(n->cfg.dup_buf, n->cfg.tx_buf, total);
        n->dup_len = total;
        n->dup_tick = n->tick_ms;
        n->dup_valid = true;
    }
}

static void handle_frame(fccf *n)
{
    fccf_frame f = n->frame;
    bool addr_en = (n->ctrl & FCCF_CTRL_ADDR_EN) != 0;
    uint32_t crc_len = n->pos - rx_crc_bytes(n);
    uint32_t fp = frame_fp(n->cfg.rx_buf, crc_len); /* 去重指纹, 与帧校验宽度无关 */

    if (addr_en && f.dst != n->cfg.addr)
        return; /* 不是发给本机的, 静默丢弃 */

    if (is_reply_to_me(n, &f)) {
        n->pending = false;
        if (n->on_reply) {
            n->in_cb = true;
            n->on_reply(n, &f, n->reply_user);
            n->in_cb = false;
        }
        return;
    }

    if (f.cmd == FCCF_CMD_OK || f.cmd == FCCF_CMD_ER)
        return; /* 无人认领的应答, 忽略 */

    if (n->pending)
        return; /* 等待应答期间不产生应答帧(单工事务模型) */

    /* 重发去重: 窗口内重复的请求 -> 原样重发上次应答, 不重复执行 */
    if (n->dup_valid && n->cfg.dup_buf && fp == n->dup_crc && n->dup_len &&
        (uint32_t)(n->tick_ms - n->dup_tick) < FCCF_DEDUP_MS) {
        if (n->cfg.write) {
            n->in_cb = true;
            n->cfg.write(n->cfg.ctx, n->cfg.dup_buf, n->dup_len);
            n->in_cb = false;
        }
        return;
    }

    if (f.cmd) {
        fccf_response resp;
        resp.code = FCCF_ERR_NONE;
        resp.data = NULL;
        resp.len = 0;
        dispatch_cmd(n, &f, &resp);
        if (!n->pending)
            send_reply(n, &f, &resp);
    } else {
        if (n->on_data) {
            n->in_cb = true;
            n->on_data(n, &f, n->data_user);
            n->in_cb = false;
        }
        if (!n->pending)
            send_reply(n, &f, NULL);
    }

    n->dup_crc = fp;
}

/* ---------------- 对外接口 ---------------- */

fccf_config fccf_config_default(void)
{
    fccf_config c;
    memset(&c, 0, sizeof(c));
    c.crc = true;
    c.echo = true;
    c.timeout_ms = FCCF_TIMEOUT_MS;
    c.retry_budget_ms = FCCF_RETRY_BUDGET_MS;
    c.frame_idle_ms = FCCF_FRAME_IDLE_MS;
    c.resync_tries = FCCF_RESYNC_TRIES;
    return c;
}

fccf_status fccf_init(fccf *n, const fccf_config *cfg)
{
    if (!n || !cfg)
        return FCCF_BAD_ARG;
    if (!cfg->tx_buf || cfg->tx_cap < FCCF_TX_MIN || !cfg->rx_buf || cfg->rx_cap < FCCF_RX_MIN)
        return FCCF_BAD_ARG; /* 缓冲太小: 连最短的帧都装不下, 拒绝初始化 */
    if (cfg->addr > FCCF_ADDR_MAX)
        return FCCF_BAD_ARG;

    memset(n, 0, sizeof(*n));
    n->cfg = *cfg;
    if (n->cfg.timeout_ms == 0)
        n->cfg.timeout_ms = FCCF_TIMEOUT_MS;
    if (n->cfg.retry_budget_ms == 0)
        n->cfg.retry_budget_ms = FCCF_RETRY_BUDGET_MS;
    if (n->cfg.retry_budget_ms < n->cfg.timeout_ms)
        n->cfg.retry_budget_ms = n->cfg.timeout_ms;
    /* 本机无校验能力(配置关闭 或 两种 CRC 都被编译掉)时严格模式无从谈起 */
#if (!FCCF_FEAT_CRC16 && !FCCF_FEAT_CRC32)
    n->cfg.crc = false;
#endif
    if (!n->cfg.crc)
        n->cfg.require_crc = false;
    if (!n->cfg.dup_buf || !n->cfg.dup_cap) { /* 半套配置当作"不去重" */
        n->cfg.dup_buf = NULL;
        n->cfg.dup_cap = 0;
    }
    rx_reset(n);
    return FCCF_OK;
}

/* 绑定通用: 已存在则覆盖, 否则追加 */
static fccf_status bind_cmd(fccf_cmd_bind *tbl, uint8_t *cnt, uint32_t cmd,
                            fccf_cmd_fn fn, void *user)
{
    fccf_cmd_bind *b = find_cmd(tbl, *cnt, cmd);

    if (!b) {
        if (*cnt >= FCCF_CMD_SLOTS)
            return FCCF_NO_SPACE;
        b = &tbl[(*cnt)++];
        b->cmd = cmd;
    }
    b->fn = fn;
    b->user = user;
    return FCCF_OK;
}

fccf_status fccf_bind_cmd(fccf *n, uint32_t cmd, fccf_cmd_fn fn, void *user)
{
    if (!n || !fn || cmd == 0)
        return FCCF_BAD_ARG;
    return bind_cmd(n->cmd_binds, &n->cmd_cnt, cmd, fn, user);
}

fccf_status fccf_bind_cmd_data(fccf *n, uint32_t cmd, fccf_cmd_fn fn, void *user)
{
    if (!n || !fn || cmd == 0)
        return FCCF_BAD_ARG;
    return bind_cmd(n->cmd_data_binds, &n->cmd_data_cnt, cmd, fn, user);
}

fccf_status fccf_bind_data(fccf *n, fccf_data_fn fn, void *user)
{
    if (!n || !fn)
        return FCCF_BAD_ARG;
    n->on_data = fn;
    n->data_user = user;
    return FCCF_OK;
}

fccf_status fccf_bind_reply(fccf *n, fccf_reply_fn fn, void *user)
{
    if (!n || !fn)
        return FCCF_BAD_ARG;
    n->on_reply = fn;
    n->reply_user = user;
    return FCCF_OK;
}

fccf_status fccf_bind_error(fccf *n, uint8_t code, fccf_error_fn fn, void *user)
{
    fccf_err_bind *b;

    if (!n || !fn)
        return FCCF_BAD_ARG;

    b = find_err(n, code);
    if (!b) {
        if (n->err_cnt >= FCCF_ERR_SLOTS)
            return FCCF_NO_SPACE;
        b = &n->err_binds[n->err_cnt++];
        b->code = code;
    }
    b->fn = fn;
    b->user = user;
    return FCCF_OK;
}

fccf_status fccf_send_cmd(fccf *n, uint32_t dst, uint32_t cmd)
{
    if (cmd == 0)
        return FCCF_BAD_ARG; /* 无指令请用 fccf_send_data */
    return fccf_send_cmd_data(n, dst, cmd, NULL, 0);
}

fccf_status fccf_send_data(fccf *n, uint32_t dst, const void *data, uint32_t len)
{
    return fccf_send_cmd_data(n, dst, 0, data, len);
}

fccf_status fccf_send_cmd_data(fccf *n, uint32_t dst, uint32_t cmd, const void *data, uint32_t len)
{
    uint32_t d, total;
    bool addr_en, with_src, echo;

    if (!n || !n->cfg.write)
        return FCCF_NO_WRITE;
    if (n->pending)
        return FCCF_TX_BUSY;
    if (len && !data)
        return FCCF_BAD_ARG;
#if !FCCF_FEAT_LONG
    if (len > 0xFFFFu)
        return FCCF_DISABLED; /* 长数据被裁剪, 无法用 4 字节长度字段 */
#endif

    d = dst ? dst : n->cfg.dst;
    if (d > FCCF_ADDR_MAX)
        return FCCF_BAD_ARG;
    addr_en = d != 0;
    with_src = addr_en && n->cfg.addr != 0;
    echo = n->cfg.echo && cmd != 0;

    total = fccf_encode(n, addr_en, with_src, d, n->cfg.addr, cmd, echo, -1, data, len);
    if (!total)
        return FCCF_NO_SPACE;

    n->tx_len = total;
    n->pend_cmd = cmd;
    n->pend_dst = d;
    n->pend_echo = echo;
    n->pending = true;
    n->retry = 0;
    n->timer_valid = false;

    n->cfg.write(n->cfg.ctx, n->cfg.tx_buf, total);
    return FCCF_OK;
}

int fccf_feed(fccf *n, const uint8_t *data, uint32_t len)
{
    int frames = 0;
    bool reported = false;
    uint32_t i;

    if (!n || !data || !len)
        return 0;
    if (n->in_cb) /* 回调里重入: 丢弃这批字节, 保护解析状态不被改写 */
        return 0;

    n->rx_dirty = true;

    for (i = 0; i < len; i++) {
        int r = rx_byte(n, data[i]);

        if (r == 1) {
            handle_frame(n);
            rx_reset(n);
            n->stat.frames++;
            frames++;
        } else if (r == -3) {
            /* 不支持的功能: 单独计数与上报, 不做坏帧救帧 */
            n->stat.unsupported++;
            if (!reported) {
                reported = true;
                emit_error(n, FCCF_ERR_UNSUPPORTED);
            }
        } else if (r < 0) {
            if (r == -2)
                n->stat.drop++;
            else
                n->stat.bad++;

            frames += rx_resync(n); /* 坏帧里可能夹着真帧, 先试着救出来 */

            /* 一段噪声只上报一次, 避免抖动的线路把上层回调刷爆 */
            if (!reported) {
                reported = true;
                emit_error(n, FCCF_ERR_FRAME);
            }
        }
    }
    return frames;
}

void fccf_poll(fccf *n, uint32_t now_ms)
{
    if (!n)
        return;
    if (n->in_cb) /* 回调里重入: 忽略这一拍 */
        return;

    n->tick_ms = now_ms;

    /* 静默计时: 以"最后一批字节之后的第一次 poll"为起点,
     * 避免 feed 发生在 poll 之前时被误判成早已超时 */
    if (n->rx_dirty) {
        n->last_rx_ms = now_ms;
        n->rx_dirty = false;
    }

    /* 半帧静默超时: 丢掉残帧, 免得和后面无关的数据粘成一帧 */
    if (n->st != ST_HEAD && n->cfg.frame_idle_ms &&
        (uint32_t)(now_ms - n->last_rx_ms) >= n->cfg.frame_idle_ms) {
        rx_reset(n);
        n->stat.drop++;
    }

    if (!n->pending)
        return;

    if (!n->timer_valid) { /* 首发后的第一拍开始计时 */
        n->start_ms = now_ms;
        n->timer_ms = now_ms;
        n->timer_valid = true;
        return;
    }

    if ((uint32_t)(now_ms - n->timer_ms) < n->cfg.timeout_ms)
        return;

    if ((uint32_t)(now_ms - n->start_ms) >= n->cfg.retry_budget_ms) {
        n->pending = false;
        emit_error(n, FCCF_ERR_TIMEOUT);
        return;
    }

    if (n->cfg.write) {
        n->in_cb = true;
        n->cfg.write(n->cfg.ctx, n->cfg.tx_buf, n->tx_len); /* 原样重发 */
        n->in_cb = false;
    }
    n->retry++;
    n->timer_ms = now_ms;
}

bool fccf_busy(const fccf *n)
{
    return n && n->pending;
}

void fccf_abort(fccf *n)
{
    if (n)
        n->pending = false;
}

void fccf_stats_get(const fccf *n, fccf_stats *out)
{
    if (!out)
        return;
    memset(out, 0, sizeof(*out));
    if (n)
        *out = n->stat;
}
