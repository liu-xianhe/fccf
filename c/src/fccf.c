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
    uint32_t total = 2u + (addr_en ? 3u : 0u) + (with_src ? 3u : 0u) + us + ls + ulen +
                     (n->cfg.crc ? 2u : 0u);
    uint32_t i = 0;
    uint8_t ctrl = 0;

    if (!p || total > n->cfg.tx_cap)
        return 0;

    if (with_src)
        ctrl |= FCCF_CTRL_M_S;
    if (n->cfg.crc)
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
    if (n->cfg.crc) {
        put_le(&p[i], ModBusCRC16(p, i), 2);
        i += 2;
    }
    return i;
}

/* ---------------- 解码 ---------------- */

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
        n->need = 2;
        n->value = 0;
    } else {
        n->st = ST_DONE;
    }
}

static void go_data(fccf *n)
{
    n->frame.len = n->data_len;
    n->frame.data = &n->cfg.rx_buf[n->pos];
    if (n->data_len) {
        n->st = ST_DATA;
        n->need = n->data_len;
    } else {
        go_crc(n);
    }
}

static void go_len(fccf *n)
{
    if (n->len_size) {
        n->st = ST_LEN;
        n->need = n->len_size;
        n->value = 0;
    } else {
        n->data_len = 0;
        go_data(n);
    }
}

static void go_user(fccf *n)
{
    if (n->user_size) {
        n->st = ST_USER;
        n->need = n->user_size;
        n->value = 0;
    } else {
        n->frame.cmd = 0;
        go_len(n);
    }
}

static void go_src(fccf *n)
{
    if (n->ctrl & FCCF_CTRL_M_S) {
        n->st = ST_SRC;
        n->need = FCCF_ADDR_BYTES;
        n->value = 0;
    } else {
        n->frame.src = 0;
        go_user(n);
    }
}

/* 0 继续, 1 收齐一帧, -1 错误(已复位) */
static int rx_byte(fccf *n, uint8_t b)
{
    if (n->st == ST_HEAD) {
        if (b != FCCF_HEAD_FLAG)
            return 0; /* 帧外字节直接丢弃 */
        if (!n->cfg.rx_buf || n->cfg.rx_cap < 2)
            return -1;
        n->pos = 0;
        n->cfg.rx_buf[n->pos++] = b;
        n->st = ST_CTRL;
        return 0;
    }

    if (!n->cfg.rx_buf || n->pos >= n->cfg.rx_cap) { /* 超长帧: 丢弃并重新同步 */
        rx_reset(n);
        return -1;
    }
    n->cfg.rx_buf[n->pos++] = b;

    switch (n->st) {
    case ST_CTRL:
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
        } else {
            go_src(n);
        }
        break;

    case ST_DST:
        n->value |= (uint32_t)b << (8u * (FCCF_ADDR_BYTES - n->need));
        if (--n->need == 0) {
            n->frame.dst = n->value;
            go_src(n);
        }
        break;

    case ST_SRC:
        n->value |= (uint32_t)b << (8u * (FCCF_ADDR_BYTES - n->need));
        if (--n->need == 0) {
            n->frame.src = n->value;
            go_user(n);
        }
        break;

    case ST_USER:
        n->value |= (uint32_t)b << (8u * (n->user_size - n->need));
        if (--n->need == 0) {
            n->frame.cmd = n->value;
            go_len(n);
        }
        break;

    case ST_LEN:
        n->value |= (uint32_t)b << (8u * (n->len_size - n->need));
        if (--n->need == 0) {
            n->data_len = n->value;
            go_data(n);
        }
        break;

    case ST_DATA:
        if (--n->need == 0)
            go_crc(n);
        break;

    case ST_CRC:
        n->value |= (uint32_t)b << (8u * (2u - n->need));
        if (--n->need == 0) {
            uint16_t calc = ModBusCRC16(n->cfg.rx_buf, n->pos - 2u);
            if (calc != (uint16_t)n->value) {
                rx_reset(n);
                return -1;
            }
            n->st = ST_DONE;
        }
        break;

    default:
        break;
    }

    return n->st == ST_DONE ? 1 : 0;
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
    if (b && b->fn)
        b->fn(n, code, b->user);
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

    b->fn(n, f, resp, b->user);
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

    if (n->cfg.write)
        n->cfg.write(n->cfg.ctx, n->cfg.tx_buf, total);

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
    uint32_t crc_len = n->pos - ((n->ctrl & FCCF_CTRL_CRC) ? 2u : 0u);
    uint16_t fp = ModBusCRC16(n->cfg.rx_buf, crc_len);

    if (addr_en && f.dst != n->cfg.addr)
        return; /* 不是发给本机的, 静默丢弃 */

    if (is_reply_to_me(n, &f)) {
        n->pending = false;
        if (n->on_reply)
            n->on_reply(n, &f, n->reply_user);
        return;
    }

    if (f.cmd == FCCF_CMD_OK || f.cmd == FCCF_CMD_ER)
        return; /* 无人认领的应答, 忽略 */

    if (n->pending)
        return; /* 等待应答期间不产生应答帧(单工事务模型) */

    /* 重发去重: 窗口内逐字节相同的请求 -> 重发上次应答, 不重复执行 */
    if (n->dup_valid && n->cfg.dup_buf && fp == n->dup_crc && n->dup_len &&
        (uint32_t)(n->tick_ms - n->dup_tick) < FCCF_DEDUP_MS) {
        if (n->cfg.write)
            n->cfg.write(n->cfg.ctx, n->cfg.dup_buf, n->dup_len);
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
        if (n->on_data)
            n->on_data(n, &f, n->data_user);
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
    return c;
}

fccf_status fccf_init(fccf *n, const fccf_config *cfg)
{
    if (!n || !cfg)
        return FCCF_BAD_ARG;
    if (!cfg->tx_buf || !cfg->tx_cap || !cfg->rx_buf || !cfg->rx_cap)
        return FCCF_BAD_ARG;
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
    uint32_t i;

    if (!n || !data)
        return 0;

    for (i = 0; i < len; i++) {
        int r = rx_byte(n, data[i]);
        if (r == 1) {
            handle_frame(n);
            rx_reset(n);
            frames++;
        } else if (r < 0) {
            emit_error(n, FCCF_ERR_FRAME);
        }
    }
    return frames;
}

void fccf_poll(fccf *n, uint32_t now_ms)
{
    if (!n)
        return;

    n->tick_ms = now_ms;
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

    if (n->cfg.write)
        n->cfg.write(n->cfg.ctx, n->cfg.tx_buf, n->tx_len); /* 原样重发 */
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
