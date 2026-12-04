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

static uint32_t addr_width(uint8_t proto)
{
    return width_bytes((uint32_t)((proto & FCCF_PROTO_ADDR_MASK) >> FCCF_PROTO_ADDR_POS));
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

#if FCCF_FEAT_SLAVE
/* 错误消息命令字：err 置 1、rw 继承请求、user 固定 2 字节承载错误码、
 * 长度域清零（无数据域）。协议控制不动，所以地址宽度自然与请求一致。 */
static uint8_t error_cmd_for(uint8_t cmd)
{
    return (uint8_t)((cmd & FCCF_CMD_RW) | FCCF_CMD_ERR |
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
#endif /* FCCF_FEAT_SLAVE */

/* 控制字是否触碰被裁剪掉的功能 */
static uint8_t unsupported_feature(uint8_t proto, uint8_t cmd)
{
    uint32_t ls = len_width(cmd);
    (void)proto;
    (void)cmd;
    (void)ls;

#if !FCCF_FEAT_ADDR
    if (addr_width(proto) != 0u)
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

int fccf_frame_len_ex(const uint8_t *data, uint32_t len, bool is_reply)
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

    aw = addr_width(proto);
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

    /* 读请求没有数据域：长度字段只是“要读多少字节”的声明 */
    if ((cmd & FCCF_CMD_RW) && !is_reply)
        ulen = 0u;

    if (ulen > 0xFFFFFFFFu - need - lw)
        return -1;
    need += lw + ulen;

    if (proto & FCCF_PROTO_CRC)
        need += crc_bytes(lw);

    if (need > 0x7FFFFFFFu)
        return -1;
    return (int)need;
}

int fccf_frame_len(const uint8_t *data, uint32_t len)
{
    return fccf_frame_len_ex(data, len, false);
}

/* ---------------- 编码 ---------------- */

/* 返回帧长，0 表示失败。proto/cmd 完整指定线上格式。
 * echo_value 仅在 ECHO 位打开时写出，位置紧跟 cmd_ctrl。
 * len_field 写进长度字段；data_n 是紧随其后的实际数据字节数。
 * 写方向两者相等；读请求 len_field = 要读的字节数、data_n = 0；
 * 读应答 len_field = data_n = 实际回传字节数。 */
static uint32_t fccf_encode(fccf *n, uint8_t proto, uint8_t cmd,
                            uint32_t dst, uint32_t src, uint32_t user,
                            uint16_t echo_value,
                            uint32_t len_field, const void *data, uint32_t data_n)
{
    uint8_t *p = n->cfg.tx_buf;
    uint32_t aw, uw, lw, crc_n, echo_n, total, i;

    if (!p)
        return 0;
    if ((proto & FCCF_PROTO_RESERVED_MASK) || (cmd & FCCF_CMD_RESERVED_MASK))
        return 0;
    if (data_n && !data)
        return 0;

#if !FCCF_FEAT_ADDR
    proto &= (uint8_t)~FCCF_PROTO_ADDR_MASK;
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

    aw = addr_width(proto);
    uw = user_width(cmd);
    lw = len_width(cmd);
    if ((proto & FCCF_PROTO_M_S) && aw == 0u)
        return 0;
    echo_n = (proto & FCCF_PROTO_ECHO) ? 2u : 0u;

    if (!value_fits(user, uw))
        return 0;
    if (!value_fits(len_field, lw))
        return 0;
    if (aw) {
        if (!value_fits(dst, aw) || !value_fits(src, aw))
            return 0;
    }

    crc_n = (proto & FCCF_PROTO_CRC) ? tx_crc_bytes(lw) : 0u;
    if ((proto & FCCF_PROTO_CRC) && crc_n == 0u)
        proto &= (uint8_t)~FCCF_PROTO_CRC;

    if (data_n > 0xFFFFFFFFu - FCCF_HEADER_BYTES - 2u - echo_n - 2u * aw - uw - lw - crc_n)
        return 0;
    total = FCCF_HEADER_BYTES + 2u + echo_n +
            ((proto & FCCF_PROTO_M_S) ? 2u * aw : aw) + uw + lw + data_n + crc_n;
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
        put_le(&p[i], len_field, lw);
        i += lw;
    }
    if (data_n) {
        memcpy(&p[i], data, data_n);
        i += data_n;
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

/* 读帧的数据域是否存在，取决于本节点收到的方向：
 * 主机（MASTER）收到的读帧是应答，长度字段是计数，后面有数据；
 * 从机与 BOTH 模式收到的读帧是请求，长度字段只是声明，没有数据域。 */
static bool read_frame_has_data(const fccf *n)
{
    return n->cfg.role == FCCF_ROLE_MASTER;
}

static bool go_data(fccf *n)
{
    uint32_t tail = rx_crc_bytes(n);
    uint32_t room = (n->cfg.rx_cap > n->pos) ? n->cfg.rx_cap - n->pos : 0u;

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
        if ((b & FCCF_PROTO_M_S) && addr_width(b) == 0u)
            return -1;              /* 双地址模式必须有地址，同字节即可判死 */
        n->proto_ctrl = b;
        n->frame.proto_ctrl = b;
        n->frame.echo = (b & FCCF_PROTO_ECHO) != 0;
        n->addr_size = addr_width(b);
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
        n->user_size = user_width(b);
        n->len_size = len_width(b);
        n->frame.cmd_ctrl = b;
        n->frame.is_error = (b & FCCF_CMD_ERR) != 0;
        n->frame.is_read = (b & FCCF_CMD_RW) != 0;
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
            n->frame.len = n->value;          /* 长度字段的声明值 */
            n->data_len = n->value;
            if ((n->cmd_ctrl & FCCF_CMD_RW) && !read_frame_has_data(n))
                n->data_len = 0u;             /* 读请求止于长度字段 */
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

#if FCCF_FEAT_SLAVE
/* 命令匹配只看 cmd_ctrl 的 err=0 形式；rw 参与身份，user 是随帧携带的可变定宽数据，
 * 不参与查找。错误帧（err=1）不进绑定表，直接走错误回调。 */
static fccf_binding *find_bind(fccf *n, uint8_t cmd)
{
    uint8_t i;
    for (i = 0; i < n->bind_cnt; i++) {
        if (n->binds[i].cmd_ctrl == cmd)
            return &n->binds[i];
    }
    return NULL;
}
#endif /* FCCF_FEAT_SLAVE */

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

#if FCCF_FEAT_MASTER
static fccf_txn *find_txn(fccf *n, uint16_t echo_value)
{
    uint8_t i;
    for (i = 0; i < FCCF_REQ_SLOTS; i++) {
        if (n->txns[i].active && n->txns[i].echo_value == echo_value)
            return &n->txns[i];
    }
    return NULL;
}

/* 回传值由协议分配：从 echo_next 起取第一个没被在途事务占用的 16 位值。
 * 在途事务至多 FCCF_REQ_SLOTS 个，所以连续试 REQ_SLOTS+1 次必有空位；
 * 游标越过 0xFFFF 自然回绕到 0。用户既不需要给、也拿不到这个值。 */
static uint16_t alloc_echo(fccf *n)
{
    uint8_t t;
    for (t = 0; t <= FCCF_REQ_SLOTS; t++) {
        uint16_t v = n->echo_next++;
        if (!find_txn(n, v))
            return v;
    }
    return n->echo_next++; /* 只有事务表被外部改坏才会走到这里 */
}
#endif /* FCCF_FEAT_MASTER */

#if FCCF_FEAT_SLAVE
/* 缓存刚发出的应答，供设备端重发去重直接回放 */
static void cache_reply(fccf *n, uint32_t len)
{
    if (n->cfg.dup_buf && len && len <= n->cfg.dup_cap) {
        memcpy(n->cfg.dup_buf, n->cfg.tx_buf, len);
        n->dup_len = len;
        n->dup_tick = n->tick_ms;
        n->dup_valid = true;
    }
}
#endif /* FCCF_FEAT_SLAVE */


static void write_frame(fccf *n, uint32_t len)
{
    if (n->cfg.write) {
        n->in_cb = true;
        n->cfg.write(n->cfg.ctx, n->cfg.tx_buf, len);
        n->in_cb = false;
    }
}

#if FCCF_FEAT_SLAVE
/* 协议控制全程不变：应答逐位继承请求，错误帧也不改它。 */
static uint8_t reply_proto_of(uint8_t req_proto)
{
    return req_proto;
}

static uint32_t reply_dst(const fccf *n, const fccf_frame *req, uint8_t proto)
{
    uint32_t d = 0;
    if (addr_width(proto) == 0u)
        return 0;
    d = (proto & FCCF_PROTO_M_S) ? req->src : n->cfg.addr;
    if (d == 0u)
        d = req->dst;
    return d;
}

/* 成功应答：proto 与 cmd_ctrl 沿用请求（err 清零），user 也沿用请求；
 * 用户只决定数据域与状态，回传值原样回填。 */
static void send_ok_reply(fccf *n, const fccf_frame *req,
                          const uint8_t *data, uint32_t dlen)
{
    uint8_t proto = reply_proto_of(req->proto_ctrl);
    uint8_t cmd = (uint8_t)(req->cmd_ctrl & FCCF_CMD_KEY_MASK);
    uint32_t total;

    total = fccf_encode(n, proto, cmd, reply_dst(n, req, proto),
                        n->cfg.addr, req->user, req->echo_value,
                        dlen, data, dlen);
    if (!total)
        return;
    write_frame(n, total);
    cache_reply(n, total);
}

/* 错误消息：cmd_ctrl.err=1，错误码固定 2 字节 user，无长度/数据域；
 * 协议控制与地址与请求完全一致，回传值原样回填。 */
static void send_error_reply(fccf *n, const fccf_frame *req, uint8_t code)
{
    uint8_t proto = reply_proto_of(req->proto_ctrl);
    uint8_t cmd = error_cmd_for(req->cmd_ctrl);
    uint32_t total;

    total = fccf_encode(n, proto, cmd, reply_dst(n, req, proto),
                        n->cfg.addr, (uint32_t)code, req->echo_value, 0u, NULL, 0u);
    if (!total)
        return;
    write_frame(n, total);
    cache_reply(n, total);
}

#endif /* FCCF_FEAT_SLAVE */

/* ---------------- 帧处理 ---------------- */

static void handle_frame(fccf *n)
{
    fccf_frame f = n->frame;
#if FCCF_FEAT_MASTER
    /* 仅主机持有在途事务；设备端配置下认领逻辑整段不参与编译 */
    fccf_txn *t = NULL;
#endif
#if FCCF_FEAT_SLAVE
    uint32_t crc_len = n->pos - rx_crc_bytes(n);
    uint32_t fp = frame_fp(n->cfg.rx_buf, crc_len);
#endif

    /* 原始帧钩子：一帧收齐就交给它（错误帧、应答也都会经过）。
     * 业务回调看不到地址与回传值，桥接/诊断需要时挂这里。 */
    if (n->cfg.on_raw_frame) {
        n->in_cb = true;
        n->cfg.on_raw_frame(n->cfg.raw_ctx, &f);
        n->in_cb = false;
    }

#if FCCF_FEAT_MASTER
    /* 事务匹配优先于从机地址过滤：
     * 单地址总线模式下，应答携带的是从机自身地址，不是主机地址；
     * 主机必须先按回传值认领应答，不能拿它去和本机地址比较。 */
    if (f.proto_ctrl & FCCF_PROTO_ECHO)
        t = find_txn(n, f.echo_value);
#endif

    /* 错误帧：主从两侧都只做本地上报，不往下分发 */
    if (f.is_error) {
        uint8_t code = (f.user <= 0xFFu) ? (uint8_t)f.user : FCCF_ERR_UNSPEC;
#if FCCF_FEAT_MASTER
        if (t) {
            t->active = false;
            emit_error(n, code);
            return;
        }
#endif
        if (n->addr_size && (n->cfg.addr == 0u || f.dst != n->cfg.addr))
            return;
        emit_error(n, code);
        return;
    }

#if FCCF_FEAT_MASTER
    /* 认领到的应答：结束事务，把数据交给发起者 */
    if (t) {
        fccf_reply_fn cb = t->on_resp;
        void *ctx = t->ctx;
        t->active = false;
        if (cb) {
            n->in_cb = true;
            cb(f.user, f.data, f.len, ctx);
            n->in_cb = false;
        }
        return;
    }
#endif

#if FCCF_FEAT_SLAVE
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
        fccf_binding *b = find_bind(n, (uint8_t)(f.cmd_ctrl & FCCF_CMD_KEY_MASK));
        if (!b) {
            send_error_reply(n, &f, FCCF_ERR_UNKNOWN_CMD);
        } else {
            const uint8_t *out = NULL;
            uint32_t out_len = 0;
            uint8_t code;
            /* 业务只拿到 user 与数据域；宽度、地址、回传、错误帧都由库处理 */
            n->in_cb = true;
            code = b->fn(f.user, f.data, f.len, &out, &out_len, b->ctx);
            n->in_cb = false;
            if (code != FCCF_ERR_NONE)
                send_error_reply(n, &f, code);
            else if (out_len && !out)
                send_error_reply(n, &f, FCCF_ERR_PARAM);   /* 声明了长度却没有指针 */
            else if (!value_fits(out_len, len_width(f.cmd_ctrl)))
                send_error_reply(n, &f, FCCF_ERR_LENGTH);  /* 放不进请求声明的长度域 */
            else if (f.is_read && out_len > f.len)
                send_error_reply(n, &f, FCCF_ERR_PARAM);   /* 超过声明的读取大小 */
            else
                send_ok_reply(n, &f, out, out_len);
        }
    }

    n->dup_crc = fp;
#else
    /* 纯主机：没认领到的普通帧是迟到的应答（事务已超时或已 abort），静默丢弃。 */
    (void)f;
#endif /* FCCF_FEAT_SLAVE */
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

#if FCCF_FEAT_SLAVE
fccf_status fccf_bind(fccf *n, uint8_t cmd, fccf_cmd_fn fn, void *ctx)
{
    fccf_binding *b;

    if (!n || !fn || (cmd & (FCCF_CMD_RESERVED_MASK | FCCF_CMD_ERR)))
        return FCCF_BAD_ARG;              /* err 是消息性质，不是命令身份 */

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
#endif /* FCCF_FEAT_SLAVE */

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

#if FCCF_FEAT_MASTER
/* echo_value 由 submit 内部从 alloc_echo 取，调用方不参与 */
static fccf_status submit(fccf *n, uint32_t dst,
                          uint8_t proto, uint8_t cmd, uint32_t user,
                          const void *data, uint32_t len,
                          bool tracked, fccf_reply_fn on_resp, void *ctx)
{
    uint8_t i;
    fccf_txn *t = NULL;
    uint32_t d, total;
    uint16_t echo_value;
    bool echo = (proto & FCCF_PROTO_ECHO) != 0u;

    if (!n || !n->cfg.write)
        return FCCF_NO_WRITE;
    /* 读请求的 len 是声明值，帧内不带数据；写方向必须给出数据指针 */
    if (len && !data && !(cmd & FCCF_CMD_RW))
        return FCCF_BAD_ARG;
    if ((proto & FCCF_PROTO_RESERVED_MASK) ||
        (cmd & (FCCF_CMD_RESERVED_MASK | FCCF_CMD_ERR)))
        return FCCF_BAD_ARG;              /* 主机不发错误消息，err 由协议层置位 */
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
        (addr_width(proto) == 0u || n->cfg.addr == 0u))
        return FCCF_BAD_ARG; /* 双地址模式必须同时有目标地址和本机源地址 */
#endif
#if FCCF_FEAT_ADDR
    /* 单地址总线模式：多从机可能同时应答，主机必须串行。
     * 双地址交换模式由交换设备串行桥接，允许并行登记。 */
    if (addr_width(proto) != 0u && !(proto & FCCF_PROTO_M_S)) {
        for (i = 0; i < FCCF_REQ_SLOTS; i++) {
            if (n->txns[i].active)
                return FCCF_TX_BUSY;
        }
    }
#endif

    if (tracked) {
        for (i = 0; i < FCCF_REQ_SLOTS; i++) {
            if (!n->txns[i].active) {
                t = &n->txns[i];
                break;
            }
        }
        if (!t)
            return FCCF_NO_SPACE;
    }

    /* 回传值也由协议分配：只有这一帧真的要携带时才消耗序号，
     * 不带 ECHO 的写帧不推进游标。 */
    echo_value = echo ? alloc_echo(n) : 0u;

    /* 读请求：len 是“要读多少字节”的声明，帧内不带数据 */
    total = fccf_encode(n, proto, cmd, d, n->cfg.addr, user, echo_value,
                        len, data, (cmd & FCCF_CMD_RW) ? 0u : len);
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
                      const void *data, uint32_t len)
{
    return submit(n, dst, proto, cmd, user, data, len,
                  false, NULL, NULL);
}

fccf_status fccf_request(fccf *n, uint32_t dst,
                         uint8_t proto, uint8_t cmd, uint32_t user,
                         const void *data, uint32_t len,
                         fccf_reply_fn on_resp, void *ctx)
{
    if (!on_resp)
        return FCCF_BAD_ARG;
    return submit(n, dst, proto, cmd, user, data, len,
                  true, on_resp, ctx);
}
#endif /* FCCF_FEAT_MASTER */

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
#if FCCF_FEAT_MASTER
    uint8_t i;
#endif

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

    /* 超时与重传只在主机侧：设备端没有在途事务，收到什么回什么。 */
#if FCCF_FEAT_MASTER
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
                            t->req_user, t->echo_value, t->len, t->data,
                            (t->req_cmd & FCCF_CMD_RW) ? 0u : t->len);
        if (total)
            write_frame(n, total);
        t->retry++;
        t->timer_ms = now_ms;
    }
#endif /* FCCF_FEAT_MASTER */
}

#if FCCF_FEAT_MASTER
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
#endif /* FCCF_FEAT_MASTER */

void fccf_stats_get(const fccf *n, fccf_stats *out)
{
    if (!out)
        return;
    memset(out, 0, sizeof(*out));
    if (n)
        *out = n->stat;
}
