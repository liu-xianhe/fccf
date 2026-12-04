#include <string.h>

#include "crc.h"
#include "fccf.h"

/* 解码状态 */
enum {
    ST_H1 = 0,
    ST_H2,
    ST_PROTO,
    ST_CMD,
    ST_ECHO,
    ST_DST,
    ST_SRC,
    ST_USER,
    ST_LEN,
    ST_DATA,
    ST_CRC,
    ST_DONE,
};

/* ---------------- 小工具 ---------------- */

static void put_le(uint8_t *p, uint32_t v, uint32_t n)
{
    uint32_t i;
    for (i = 0; i < n; i++)
        p[i] = (uint8_t)(v >> (8u * i));
}

/* 宽度编码 0/1/2/3 -> 0/1/2/4 字节 */
static uint32_t width_bytes(uint32_t code)
{
    return code == FCCF_SIZE_4 ? 4u : code;
}

static uint32_t addr_width(uint8_t cmd)
{
    return width_bytes((uint32_t)((cmd & FCCF_CMD_ADDR_MASK) >> FCCF_CMD_ADDR_POS));
}

static uint32_t user_width(uint8_t cmd)
{
    return width_bytes((uint32_t)((cmd & FCCF_CMD_USER_MASK) >> FCCF_CMD_USER_POS));
}

static uint32_t len_width(uint8_t cmd)
{
    return width_bytes((uint32_t)((cmd & FCCF_CMD_LEN_MASK) >> FCCF_CMD_LEN_POS));
}

/* 线上的 CRC 宽度由长度字段实际字节数决定 */
static uint32_t crc_bytes(uint32_t ls)
{
    return ls == 4u ? FCCF_CRC32_BYTES : FCCF_CRC16_BYTES;
}

static uint32_t rx_crc_bytes(const fccf *n)
{
    return (n->proto_ctrl & FCCF_PROTO_CRC) ? crc_bytes(n->len_size) : 0u;
}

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

static uint32_t width_max(uint32_t w)
{
    if (w >= 4u) return 0xFFFFFFFFu;
    return (1u << (8u * w)) - 1u;
}

static bool value_fits(uint32_t v, uint32_t w)
{
    if (w == 0u) return v == 0u;
    if (v == FCCF_ADDR_RESERVED) return false;
    return v <= width_max(w);
}

/* 错误消息命令键：保留请求的地址宽度，user 固定 2 字节承载错误码，
 * 长度域清零，不再携带数据域。 */
static uint8_t error_cmd_for(uint8_t cmd)
{
    return (uint8_t)((cmd & FCCF_CMD_ADDR_MASK) |
                     (uint8_t)(FCCF_SIZE_2 << FCCF_CMD_USER_POS));
}

/* 去重指纹 */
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

/* 控制字是否触碰被裁剪掉的功能 */
static uint8_t unsupported_feature(uint8_t proto, uint8_t cmd)
{
    uint32_t ls = len_width(cmd);
    (void)proto;
    (void)cmd;
    (void)ls;

#if !FCCF_FEAT_ADDR
    if (addr_width(cmd) != 0u)
        return FCCF_ERR_UNSUPPORTED;
#endif
#if !FCCF_FEAT_SRC
    if (proto & FCCF_PROTO_M_S)
        return FCCF_ERR_UNSUPPORTED;
#endif
#if !FCCF_FEAT_ECHO
    if (proto & FCCF_PROTO_ECHO)
        return FCCF_ERR_UNSUPPORTED;
#endif
#if !FCCF_FEAT_LONG
    if (ls == 4u)
        return FCCF_ERR_UNSUPPORTED;
#endif
#if !FCCF_FEAT_CRC16
    if ((proto & FCCF_PROTO_CRC) && ls != 4u)
        return FCCF_ERR_UNSUPPORTED;
#endif
#if !FCCF_FEAT_CRC32
    if ((proto & FCCF_PROTO_CRC) && ls == 4u)
        return FCCF_ERR_UNSUPPORTED;
#endif
    return 0u;
}

/* ---------------- 帧长预判 ---------------- */

int fccf_frame_len(const uint8_t *data, uint32_t len)
{
    uint32_t aw, uw, lw, need, ulen, i;
    uint8_t proto, cmd;

    if (!data || len < FCCF_HEADER_BYTES + 2u)
        return -1;
    if (data[0] != FCCF_HEAD1 || data[1] != FCCF_HEAD2)
        return -1;

    proto = data[2];
    cmd = data[3];
    if ((proto & FCCF_PROTO_RESERVED_MASK) || (cmd & FCCF_CMD_RESERVED_MASK))
        return -1;
    if (unsupported_feature(proto, cmd))
        return -1;

    aw = addr_width(cmd);
    uw = user_width(cmd);
    lw = len_width(cmd);
    if ((proto & FCCF_PROTO_M_S) && aw == 0u)
        return -1;

    need = FCCF_HEADER_BYTES + 2u;
    if (proto & FCCF_PROTO_ECHO) need += 2u;
    if (aw) need += aw;
    if (proto & FCCF_PROTO_M_S) need += aw;
    need += uw;

    if (len < need + lw)
        return -1;

    ulen = 0;
    for (i = 0; i < lw; i++)
        ulen |= (uint32_t)data[need + i] << (8u * i);

    if (ulen > 0xFFFFFFFFu - need - lw)
        return -1;
    need += lw + ulen;

    if (proto & FCCF_PROTO_CRC)
        need += crc_bytes(lw);

    if (need > 0x7FFFFFFFu)
        return -1;
    return (int)need;
}

/* ---------------- 编码 ---------------- */

/* 返回帧长，0 表示失败。proto/cmd 完整指定线上格式。
 * echo_value 仅在 ECHO 位打开时写出，位置紧跟 cmd_ctrl。 */
static uint32_t fccf_encode(fccf *n, uint8_t proto, uint8_t cmd,
                            uint32_t dst, uint32_t src, uint32_t user,
                            uint16_t echo_value,
                            const void *data, uint32_t len)
{
    uint8_t *p = n->cfg.tx_buf;
    uint32_t aw, uw, lw, crc_n, echo_n, total, i;

    if (!p)
        return 0;
    if ((proto & FCCF_PROTO_RESERVED_MASK) || (cmd & FCCF_CMD_RESERVED_MASK))
        return 0;

#if !FCCF_FEAT_ADDR
    cmd &= (uint8_t)~FCCF_CMD_ADDR_MASK;
    proto &= (uint8_t)~FCCF_PROTO_M_S;
#endif
#if !FCCF_FEAT_SRC
    proto &= (uint8_t)~FCCF_PROTO_M_S;
#endif
#if !FCCF_FEAT_ECHO
    proto &= (uint8_t)~FCCF_PROTO_ECHO;
#endif
#if !FCCF_FEAT_LONG
    if (len_width(cmd) == 4u)
        return 0;
#endif

    aw = addr_width(cmd);
    uw = user_width(cmd);
    lw = len_width(cmd);
    if ((proto & FCCF_PROTO_M_S) && aw == 0u)
        return 0;
    echo_n = (proto & FCCF_PROTO_ECHO) ? 2u : 0u;

    if (!value_fits(user, uw))
        return 0;
    if (!value_fits(len, lw))
        return 0;
    if (aw) {
        if (!value_fits(dst, aw) || !value_fits(src, aw))
            return 0;
    }

    crc_n = (proto & FCCF_PROTO_CRC) ? tx_crc_bytes(lw) : 0u;
    if ((proto & FCCF_PROTO_CRC) && crc_n == 0u)
        proto &= (uint8_t)~FCCF_PROTO_CRC;

    if (len > 0xFFFFFFFFu - FCCF_HEADER_BYTES - 2u - echo_n - 2u * aw - uw - lw - crc_n)
        return 0;
    total = FCCF_HEADER_BYTES + 2u + echo_n +
            ((proto & FCCF_PROTO_M_S) ? 2u * aw : aw) + uw + lw + len + crc_n;
    if (total > n->cfg.tx_cap)
        return 0;

    i = 0;
    p[i++] = FCCF_HEAD1;
    p[i++] = FCCF_HEAD2;
    p[i++] = proto;
    p[i++] = cmd;
    if (echo_n) {
        put_le(&p[i], echo_value, 2u);
        i += 2u;
    }
    if (aw) put_le(&p[i], dst, aw);
    i += aw;
    if (proto & FCCF_PROTO_M_S) {
        put_le(&p[i], src, aw);
        i += aw;
    }
    if (uw) {
        put_le(&p[i], user, uw);
        i += uw;
    }
    if (lw) {
        put_le(&p[i], len, lw);
        i += lw;
    }
    if (len && data) {
        memcpy(&p[i], data, len);
        i += len;
    }
    if (crc_n) {
#if FCCF_FEAT_CRC32
        if (lw == 4u) {
            put_le(&p[i], Crc32ISOHDLC(p, i), FCCF_CRC32_BYTES);
        } else
#endif
#if FCCF_FEAT_CRC16
        {
            put_le(&p[i], ModBusCRC16(p, i), FCCF_CRC16_BYTES);
        }
#else
        (void)p;
#endif
        i += crc_n;
    }
    return i;
}

/* ---------------- 解码 ---------------- */

static void handle_frame(fccf *n);

static void rx_reset(fccf *n)
{
    n->st = ST_H1;
    n->pos = 0;
    n->need = 0;
    n->value = 0;
    n->data_len = 0;
    n->addr_size = 0;
    n->user_size = 0;
    n->len_size = 0;
    n->proto_ctrl = 0;
    n->cmd_ctrl = 0;
}

static void go_crc(fccf *n)
{
    if (n->proto_ctrl & FCCF_PROTO_CRC) {
        n->st = ST_CRC;
        n->need = rx_crc_bytes(n);
        n->value = 0;
    } else {
        n->st = ST_DONE;
    }
}

static bool go_data(fccf *n)
{
    uint32_t tail = rx_crc_bytes(n);
    uint32_t room = (n->cfg.rx_cap > n->pos) ? n->cfg.rx_cap - n->pos : 0u;

    n->frame.len = n->data_len;
    n->frame.data = NULL;

    if (room < tail || n->data_len > room - tail) {
        n->st = ST_H1;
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
    n->frame.user = 0;
    return go_len(n);
}

static bool go_src(fccf *n)
{
    if (n->proto_ctrl & FCCF_PROTO_M_S) {
        if (n->addr_size) {
            n->st = ST_SRC;
            n->need = n->addr_size;
            n->value = 0;
            return true;
        }
    }
    n->frame.src = 0;
    return go_user(n);
}

static bool go_dst(fccf *n)
{
    if (n->addr_size) {
        n->st = ST_DST;
        n->need = n->addr_size;
        n->value = 0;
        return true;
    }
    return go_src(n);
}

/* 回传字段紧跟 cmd_ctrl，先于地址。 */
static bool go_echo(fccf *n)
{
    if (n->proto_ctrl & FCCF_PROTO_ECHO) {
        n->st = ST_ECHO;
        n->need = 2u;
        n->value = 0;
        return true;
    }
    return go_dst(n);
}

static int rx_byte(fccf *n, uint8_t b)
{
    if (n->st == ST_H1) {
        if (b != FCCF_HEAD1)
            return 0;
        if (!n->cfg.rx_buf || n->cfg.rx_cap < FCCF_RX_MIN)
            return -1;
        n->pos = 0;
        n->cfg.rx_buf[n->pos++] = b;
        n->st = ST_H2;
        return 0;
    }

    if (n->pos >= n->cfg.rx_cap)
        return -2;
    n->cfg.rx_buf[n->pos++] = b;

    if (n->st != ST_H2 && n->st != ST_PROTO && n->st != ST_CMD && n->need == 0) {
        n->st = ST_H1;
        return -1;
    }

    switch (n->st) {
    case ST_H2:
        if (b != FCCF_HEAD2)
            return -1;
        n->st = ST_PROTO;
        break;

    case ST_PROTO:
        if (b & FCCF_PROTO_RESERVED_MASK)
            return -1;
        if (n->cfg.require_crc && !(b & FCCF_PROTO_CRC))
            return -1;
        n->proto_ctrl = b;
        n->frame.proto_ctrl = b;
        n->frame.echo = (b & FCCF_PROTO_ECHO) != 0;
        n->frame.is_error = (b & FCCF_PROTO_TYPE) != 0;
        n->st = ST_CMD;
        break;

    case ST_CMD: {
        uint8_t uns;
        if (b & FCCF_CMD_RESERVED_MASK)
            return -1;
        uns = unsupported_feature(n->proto_ctrl, b);
        if (uns)
            return -3;
        n->cmd_ctrl = b;
        n->addr_size = addr_width(b);
        n->user_size = user_width(b);
        n->len_size = len_width(b);
        if ((n->proto_ctrl & FCCF_PROTO_M_S) && n->addr_size == 0u)
            return -1;

        n->frame.cmd_ctrl = b;
        n->frame.user = 0;
        n->frame.echo_value = 0;
        n->frame.dst = 0;
        n->frame.src = 0;
        n->frame.len = 0;
        n->frame.data = NULL;
        n->data_len = 0;

        if (!go_echo(n))
            return -2;
        break;
    }

    case ST_ECHO:
        n->value |= (uint32_t)b << (8u * (2u - n->need));
        if (--n->need == 0) {
            n->frame.echo_value = (uint16_t)n->value;
            if (!go_dst(n))
                return -2;
        }
        break;

    case ST_DST:
        n->value |= (uint32_t)b << (8u * (n->addr_size - n->need));
        if (--n->need == 0) {
            n->frame.dst = n->value;
            if (!go_src(n))
                return -2;
        }
        break;

    case ST_SRC:
        n->value |= (uint32_t)b << (8u * (n->addr_size - n->need));
        if (--n->need == 0) {
            n->frame.src = n->value;
            if (!go_user(n))
                return -2;
        }
        break;

    case ST_USER:
        n->value |= (uint32_t)b << (8u * (n->user_size - n->need));
        if (--n->need == 0) {
            n->frame.user = n->value;
            if (!go_len(n))
                return -2;
        }
        break;

    case ST_LEN:
        n->value |= (uint32_t)b << (8u * (n->len_size - n->need));
        if (--n->need == 0) {
            n->data_len = n->value;
            if (!go_data(n))
                return -2;
        }
        break;

    case ST_DATA:
        if (--n->need == 0)
            go_crc(n);
        break;

    case ST_CRC: {
        uint32_t width = rx_crc_bytes(n);
        uint32_t crc_len = n->pos - width;
        bool ok;
        n->value |= (uint32_t)b << (8u * (width - n->need));
        if (--n->need == 0) {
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
            ok = false;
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

/* 坏帧重同步：在已收字节里找下一个 AF 55 重放 */
static int rx_resync(fccf *n)
{
    uint32_t end = n->pos;
    uint32_t tries = 0;
    int frames = 0;

    while (tries < n->cfg.resync_tries && end >= FCCF_HEADER_BYTES) {
        uint32_t start = 0, k;
        int r = 0;

        tries++;
        for (k = 1; k + 1 < end; k++) {
            if (n->cfg.rx_buf[k] == FCCF_HEAD1 && n->cfg.rx_buf[k + 1] == FCCF_HEAD2) {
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

        if (r == 1) {
            handle_frame(n);
            rx_reset(n);
            n->stat.frames++;
            frames++;
            return frames;
        }
        if (r == 0)
            return frames;
        end = n->pos;
    }

    rx_reset(n);
    return frames;
}

/* ---------------- 绑定与错误上报 ---------------- */

/* 命令匹配只看 cmd_ctrl 整字节；user 是随帧携带的可变定宽数据，不参与查找。 */
static fccf_binding *find_bind(fccf *n, uint8_t cmd)
{
    uint8_t i;
    for (i = 0; i < n->bind_cnt; i++) {
        if (n->binds[i].cmd_ctrl == cmd)
            return &n->binds[i];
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

static void emit_error(fccf *n, uint8_t code)
{
    fccf_err_bind *b = find_err(n, code);
    if (!b)
        b = find_err(n, FCCF_ERR_ANY);
    if (b && b->fn) {
        n->in_cb = true;
        b->fn(n, code, b->ctx);
        n->in_cb = false;
    }
}

/* ---------------- 事务 ---------------- */

static fccf_txn *find_txn(fccf *n, uint16_t echo_value)
{
    uint8_t i;
    for (i = 0; i < FCCF_REQ_SLOTS; i++) {
        if (n->txns[i].active && n->txns[i].echo_value == echo_value)
            return &n->txns[i];
    }
    return NULL;
}

static void cache_reply(fccf *n, uint32_t len)
{
    if (n->cfg.dup_buf && len && len <= n->cfg.dup_cap) {
        memcpy(n->cfg.dup_buf, n->cfg.tx_buf, len);
        n->dup_len = len;
        n->dup_tick = n->tick_ms;
        n->dup_valid = true;
    }
}

static void write_frame(fccf *n, uint32_t len)
{
    if (n->cfg.write) {
        n->in_cb = true;
        n->cfg.write(n->cfg.ctx, n->cfg.tx_buf, len);
        n->in_cb = false;
    }
}

static uint8_t reply_proto_of(uint8_t req_proto)
{
    return (uint8_t)(req_proto & (FCCF_PROTO_M_S | FCCF_PROTO_CRC | FCCF_PROTO_ECHO));
}

static uint32_t reply_dst(const fccf *n, const fccf_frame *req, uint8_t proto, uint8_t cmd)
{
    uint32_t d = 0;
    if (addr_width(cmd) == 0u)
        return 0;
    d = (proto & FCCF_PROTO_M_S) ? req->src : n->cfg.addr;
    if (d == 0u)
        d = req->dst;
    return d;
}

/* 成功应答：proto 继承请求的 m_s/crc/echo，type 保持正常；
 * cmd_ctrl 可由 resp 指定（0 = 沿用请求）；回传值原样回填。 */
static void send_ok_reply(fccf *n, const fccf_frame *req, const fccf_response *resp)
{
    uint8_t proto = reply_proto_of(req->proto_ctrl);
    uint8_t cmd = (resp && resp->cmd_ctrl) ? resp->cmd_ctrl : req->cmd_ctrl;
    uint32_t user = resp ? resp->user : req->user;
    uint32_t total;

    total = fccf_encode(n, proto, cmd, reply_dst(n, req, proto, cmd),
                        n->cfg.addr, user, req->echo_value,
                        resp ? resp->data : NULL, resp ? resp->len : 0u);
    if (!total)
        return;
    write_frame(n, total);
    cache_reply(n, total);
}

/* 错误消息：协议层闭环，type=1，错误码固定 2 字节 user，无长度/数据域；
 * 回传值同样原样回填，便于主机按回传值结束事务。 */
static void send_error_reply(fccf *n, const fccf_frame *req, uint8_t code)
{
    uint8_t proto = (uint8_t)(reply_proto_of(req->proto_ctrl) | FCCF_PROTO_TYPE_ERROR);
    uint8_t cmd = error_cmd_for(req->cmd_ctrl);
    uint32_t total;

    total = fccf_encode(n, proto, cmd, reply_dst(n, req, proto, cmd),
                        n->cfg.addr, (uint32_t)code, req->echo_value, NULL, 0u);
    if (!total)
        return;
    write_frame(n, total);
    cache_reply(n, total);
}

/* ---------------- 帧处理 ---------------- */

static void handle_frame(fccf *n)
{
    fccf_frame f = n->frame;
    uint32_t crc_len = n->pos - rx_crc_bytes(n);
    uint32_t fp = frame_fp(n->cfg.rx_buf, crc_len);
    fccf_txn *t;

    /* 事务匹配优先于从机地址过滤：
     * 单地址总线模式下，应答携带的是从机自身地址，不是主机地址；
     * 主机必须先按回传值认领应答，不能拿它去和本机地址比较。 */
    if (!(f.proto_ctrl & FCCF_PROTO_ECHO))
        t = NULL;
    else
        t = find_txn(n, f.echo_value);

    if (f.is_error) {
        uint8_t code = (f.user <= 0xFFu) ? (uint8_t)f.user : FCCF_ERR_UNSPEC;
        if (t) {
            t->active = false;
            emit_error(n, code);
            return;
        }
        if (n->addr_size && (n->cfg.addr == 0u || f.dst != n->cfg.addr))
            return;
        emit_error(n, code);
        return;
    }

    if (t) {
        fccf_reply_fn cb = t->on_resp;
        void *ctx = t->ctx;
        t->active = false;
        if (cb) {
            n->in_cb = true;
            cb(n, &f, ctx);
            n->in_cb = false;
        }
        return;
    }

    /* 从机地址过滤：地址不匹配静默丢弃，不应答、不回错误帧。
     * addr_size=0 表示点对点直连，没有地址可过滤，保持原一对一行为。 */
    if (n->addr_size && (n->cfg.addr == 0u || f.dst != n->cfg.addr))
        return;

    /* 从机请求去重 */
    if (n->dup_valid && fp == n->dup_crc && n->dup_len &&
        (uint32_t)(n->tick_ms - n->dup_tick) < FCCF_DEDUP_MS) {
        write_frame(n, n->dup_len);
        return;
    }

    {
        fccf_binding *b = find_bind(n, f.cmd_ctrl);
        if (!b) {
            send_error_reply(n, &f, FCCF_ERR_UNKNOWN_CMD);
        } else {
            fccf_response resp;
            uint8_t code;
            resp.cmd_ctrl = 0;
            resp.user = 0;
            resp.data = NULL;
            resp.len = 0;
            n->in_cb = true;
            code = b->fn(n, &f, &resp, b->ctx);
            n->in_cb = false;
            if (code != FCCF_ERR_NONE)
                send_error_reply(n, &f, code);
            else {
                uint8_t oc = resp.cmd_ctrl ? resp.cmd_ctrl : f.cmd_ctrl;
                if (!value_fits(resp.len, len_width(oc)) ||
                    !value_fits(resp.user, user_width(oc)))
                    send_error_reply(n, &f, FCCF_ERR_LENGTH);
                else
                    send_ok_reply(n, &f, &resp);
            }
        }
    }

    n->dup_crc = fp;
}

/* ---------------- 对外接口 ---------------- */

fccf_config fccf_config_default(void)
{
    fccf_config c;
    memset(&c, 0, sizeof(c));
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
        return FCCF_BAD_ARG;
    if (cfg->addr > FCCF_ADDR_MAX || cfg->dst > FCCF_ADDR_MAX)
        return FCCF_BAD_ARG;

    memset(n, 0, sizeof(*n));
    n->cfg = *cfg;
    if (n->cfg.timeout_ms == 0)
        n->cfg.timeout_ms = FCCF_TIMEOUT_MS;
    if (n->cfg.retry_budget_ms == 0)
        n->cfg.retry_budget_ms = FCCF_RETRY_BUDGET_MS;
    if (n->cfg.retry_budget_ms < n->cfg.timeout_ms)
        n->cfg.retry_budget_ms = n->cfg.timeout_ms;
#if (!FCCF_FEAT_CRC16 && !FCCF_FEAT_CRC32)
    n->cfg.require_crc = false;
#endif
    if (!n->cfg.dup_buf || !n->cfg.dup_cap) {
        n->cfg.dup_buf = NULL;
        n->cfg.dup_cap = 0;
    }
    rx_reset(n);
    return FCCF_OK;
}

fccf_status fccf_bind(fccf *n, uint8_t cmd, fccf_cmd_fn fn, void *ctx)
{
    fccf_binding *b;

    if (!n || !fn || (cmd & FCCF_CMD_RESERVED_MASK))
        return FCCF_BAD_ARG;

    b = find_bind(n, cmd);
    if (!b) {
        if (n->bind_cnt >= FCCF_BIND_SLOTS)
            return FCCF_NO_SPACE;
        b = &n->binds[n->bind_cnt++];
        b->cmd_ctrl = cmd;
    }
    b->fn = fn;
    b->ctx = ctx;
    return FCCF_OK;
}

fccf_status fccf_bind_error(fccf *n, uint8_t code, fccf_error_fn fn, void *ctx)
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
    b->ctx = ctx;
    return FCCF_OK;
}

static fccf_status submit(fccf *n, uint32_t dst,
                          uint8_t proto, uint8_t cmd, uint32_t user,
                          uint16_t echo_value, const void *data, uint32_t len,
                          bool tracked, fccf_reply_fn on_resp, void *ctx)
{
    uint8_t i;
    fccf_txn *t = NULL;
    uint32_t d, total;
    bool echo = (proto & FCCF_PROTO_ECHO) != 0u;

    if (!n || !n->cfg.write)
        return FCCF_NO_WRITE;
    if (len && !data)
        return FCCF_BAD_ARG;
    if ((proto & (FCCF_PROTO_RESERVED_MASK | FCCF_PROTO_TYPE)) ||
        (cmd & FCCF_CMD_RESERVED_MASK))
        return FCCF_BAD_ARG;
#if !FCCF_FEAT_LONG
    if (len_width(cmd) == 4u)
        return FCCF_DISABLED; /* 4 字节长度字段无法降级 */
#endif
    if (!value_fits(user, user_width(cmd)) || !value_fits(len, len_width(cmd)))
        return FCCF_BAD_ARG;
    if (tracked && !echo)
        return FCCF_BAD_ARG; /* request 必须打开回传位，否则无法配对 */

    d = dst ? dst : n->cfg.dst;
    if (d > FCCF_ADDR_MAX)
        return FCCF_BAD_ARG;
#if FCCF_FEAT_SRC
    if ((proto & FCCF_PROTO_M_S) &&
        (addr_width(cmd) == 0u || n->cfg.addr == 0u))
        return FCCF_BAD_ARG; /* 双地址模式必须同时有目标地址和本机源地址 */
#endif
#if FCCF_FEAT_ADDR
    /* 单地址总线模式：多从机可能同时应答，主机必须串行。
     * 双地址交换模式由交换设备串行桥接，允许并行登记。 */
    if (addr_width(cmd) != 0u && !(proto & FCCF_PROTO_M_S)) {
        for (i = 0; i < FCCF_REQ_SLOTS; i++) {
            if (n->txns[i].active)
                return FCCF_TX_BUSY;
        }
    }
#endif

    if (tracked) {
        if (find_txn(n, echo_value))
            return FCCF_TX_BUSY;
        for (i = 0; i < FCCF_REQ_SLOTS; i++) {
            if (!n->txns[i].active) {
                t = &n->txns[i];
                break;
            }
        }
        if (!t)
            return FCCF_NO_SPACE;
    }

    total = fccf_encode(n, proto, cmd, d, n->cfg.addr, user,
                        echo_value, data, len);
    if (!total)
        return FCCF_NO_SPACE;

    if (tracked) {
        t->active = true;
        t->req_proto = proto;
        t->req_cmd = cmd;
        t->req_user = user;
        t->echo_value = echo_value;
        t->on_resp = on_resp;
        t->ctx = ctx;
        t->dst = d;
        t->src = n->cfg.addr;
        t->data = data;
        t->len = len;
        t->timer_valid = false;
        t->timer_ms = 0;
        t->start_ms = 0;
        t->retry = 0;
    }

    write_frame(n, total);
    return FCCF_OK;
}

fccf_status fccf_send(fccf *n, uint32_t dst,
                      uint8_t proto, uint8_t cmd, uint32_t user,
                      uint16_t echo_value, const void *data, uint32_t len)
{
    return submit(n, dst, proto, cmd, user, echo_value, data, len,
                  false, NULL, NULL);
}

fccf_status fccf_request(fccf *n, uint32_t dst,
                         uint8_t proto, uint8_t cmd, uint32_t user,
                         uint16_t echo_value, const void *data, uint32_t len,
                         fccf_reply_fn on_resp, void *ctx)
{
    if (!on_resp)
        return FCCF_BAD_ARG;
    return submit(n, dst, proto, cmd, user, echo_value, data, len,
                  true, on_resp, ctx);
}

int fccf_feed(fccf *n, const uint8_t *data, uint32_t len)
{
    int frames = 0;
    bool reported = false;
    uint32_t i;

    if (!n || !data || !len)
        return 0;
    if (n->in_cb)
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
            frames += rx_resync(n);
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
    uint8_t i;

    if (!n || n->in_cb)
        return;

    n->tick_ms = now_ms;
    if (n->rx_dirty) {
        n->last_rx_ms = now_ms;
        n->rx_dirty = false;
    }

    if (n->st != ST_H1 && n->cfg.frame_idle_ms &&
        (uint32_t)(now_ms - n->last_rx_ms) >= n->cfg.frame_idle_ms) {
        rx_reset(n);
        n->stat.drop++;
    }

    for (i = 0; i < FCCF_REQ_SLOTS; i++) {
        fccf_txn *t = &n->txns[i];
        uint32_t total;

        if (!t->active)
            continue;
        if (!t->timer_valid) {
            t->start_ms = now_ms;
            t->timer_ms = now_ms;
            t->timer_valid = true;
            continue;
        }
        if ((uint32_t)(now_ms - t->timer_ms) < n->cfg.timeout_ms)
            continue;
        if ((uint32_t)(now_ms - t->start_ms) >= n->cfg.retry_budget_ms) {
            t->active = false;
            emit_error(n, FCCF_ERR_TIMEOUT);
            continue;
        }

        total = fccf_encode(n, t->req_proto, t->req_cmd, t->dst, t->src,
                            t->req_user, t->echo_value, t->data, t->len);
        if (total)
            write_frame(n, total);
        t->retry++;
        t->timer_ms = now_ms;
    }
}

bool fccf_busy(const fccf *n)
{
    uint8_t i;
    if (!n)
        return false;
    for (i = 0; i < FCCF_REQ_SLOTS; i++) {
        if (n->txns[i].active)
            return true;
    }
    return false;
}

void fccf_abort(fccf *n)
{
    uint8_t i;
    if (!n)
        return;
    for (i = 0; i < FCCF_REQ_SLOTS; i++)
        n->txns[i].active = false;
}

void fccf_abort_req(fccf *n, uint16_t echo_value)
{
    fccf_txn *t;
    if (!n)
        return;
    t = find_txn(n, echo_value);
    if (t)
        t->active = false;
}

void fccf_stats_get(const fccf *n, fccf_stats *out)
{
    if (!out)
        return;
    memset(out, 0, sizeof(*out));
    if (n)
        *out = n->stat;
}
