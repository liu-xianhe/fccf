//! FCCF v0.9 协议实现（Rust）
//!
//! 帧头 AF 55；其后是 proto_ctrl（地址模式/CRC/回传/正常或错误消息）与
//! cmd_ctrl（地址宽度/user 宽度/长度宽度）。命令身份就是 cmd_ctrl 整字节，
//! user 是随帧携带的定宽可变数据，不参与匹配；proto_ctrl 也不参与匹配。
//!
//! 拓扑：单主机 + 多从机。addr_size=0 为点对点直连；m_s=0 为单地址总线
//! （地址是从机身份，不匹配静默丢弃）；m_s=1 为双地址交换模式（目标 + 源）。
//! 单地址总线强制串行事务，双地址交换模式允许并行登记。
//!
//! 错误消息由协议层闭环：处理函数返回错误码即可。
//! 错误帧固定 cmd_ctrl（保留 addr_size、user 2 字节、无长度域），错误码放 user；
//! 主机按回传值配对，只触发本地错误回调，不进响应回调。

pub const HEAD1: u8 = 0xAF;
pub const HEAD2: u8 = 0x55;
pub const HEAD_BYTES: usize = 2;
pub const CTRL_BYTES: usize = 2;
pub const ADDR_RESERVED: u32 = 0xFFFF_FFFF;
pub const ADDR_MAX: u32 = 0xFFFF_FFFE;

pub const PROTO_M_S: u8 = 0x80;
pub const PROTO_CRC: u8 = 0x40;
pub const PROTO_ECHO: u8 = 0x20;
pub const PROTO_TYPE: u8 = 0x10;
pub const PROTO_RESERVED_MASK: u8 = 0x0F;

pub const CMD_ADDR_POS: u8 = 6;
pub const CMD_ADDR_MASK: u8 = 3 << CMD_ADDR_POS;
pub const CMD_USER_POS: u8 = 4;
pub const CMD_USER_MASK: u8 = 3 << CMD_USER_POS;
pub const CMD_LEN_POS: u8 = 2;
pub const CMD_LEN_MASK: u8 = 3 << CMD_LEN_POS;
pub const CMD_RESERVED_MASK: u8 = 0x03;

pub const SIZE_NONE: u8 = 0;
pub const SIZE_1: u8 = 1;
pub const SIZE_2: u8 = 2;
pub const SIZE_4: u8 = 3;

pub const CRC16_BYTES: usize = 2;
pub const CRC32_BYTES: usize = 4;

pub const TIMEOUT_MS: u32 = 10;
pub const RETRY_BUDGET_MS: u32 = 50;
pub const DEDUP_MS: u32 = RETRY_BUDGET_MS + TIMEOUT_MS;

pub const FRAME_IDLE_MS: u32 = 100;
pub const RESYNC_TRIES: u32 = 4;
pub const RX_MIN: usize = 4;
pub const TX_MIN: usize = 6;

pub const BIND_SLOTS: usize = 12;
pub const REQ_SLOTS: usize = 8;
pub const ERR_SLOTS: usize = 6;

const FEAT_ADDR: bool = cfg!(feature = "feat-addr");
const FEAT_SRC: bool = cfg!(feature = "feat-src");
const FEAT_ECHO: bool = cfg!(feature = "feat-echo");
const FEAT_CRC16: bool = cfg!(feature = "feat-crc16");
const FEAT_CRC32: bool = cfg!(feature = "feat-crc32");
const FEAT_LONG: bool = cfg!(feature = "feat-long");

pub mod err {
    pub const NONE: u8 = 0x00;
    pub const UNKNOWN_CMD: u8 = 0x01;
    pub const PARAM: u8 = 0x02;
    pub const BUSY: u8 = 0x03;
    pub const FRAME: u8 = 0x04;
    pub const TIMEOUT: u8 = 0x05;
    pub const DISCARD: u8 = 0x06;
    pub const RANGE: u8 = 0x10;
    pub const LENGTH: u8 = 0x11;
    pub const UNSUPPORTED: u8 = 0x12;
    pub const STATE: u8 = 0x13;
    pub const STORAGE: u8 = 0x20;
    pub const HARDWARE: u8 = 0x21;
    pub const RESOURCE: u8 = 0x22;
    pub const NOT_READY: u8 = 0x23;
    pub const UNSPEC: u8 = 0x7F;
    pub const ANY: u8 = 0xFF;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    BadArg,
    NoSpace,
    Busy,
    NoWrite,
    Disabled,
}

pub type Result<T> = core::result::Result<T, Error>;

#[derive(Debug, Clone, Copy)]
pub struct Frame<'a> {
    pub proto_ctrl: u8,
    pub cmd_ctrl: u8,
    pub src: u32,
    pub dst: u32,
    pub user: u32,
    pub echo_value: u16,
    pub echo: bool,
    pub is_error: bool,
    pub data: &'a [u8],
}

#[derive(Debug, Clone, Copy)]
pub struct Response<'a> {
    pub cmd_ctrl: u8, // 0 = 沿用请求的 cmd_ctrl
    pub user: u32,
    pub data: &'a [u8],
}

impl<'a> Default for Response<'a> {
    fn default() -> Self {
        Self { cmd_ctrl: 0, user: 0, data: &[] }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    pub frames: u32,
    pub bad: u32,
    pub drop: u32,
    pub resync: u32,
    pub unsupported: u32,
}

/// 返回 0 表示成功；非 0 由库自动组错误消息
pub type CmdFn<'a> = Box<dyn FnMut(&Frame<'_>, &mut Response<'_>) -> u8 + 'a>;
pub type ReplyFn<'a> = Box<dyn FnMut(&Frame<'_>) + 'a>;
pub type ErrorFn<'a> = Box<dyn FnMut(u8) + 'a>;

struct CmdBind<'a> {
    cmd: u8,
    f: CmdFn<'a>,
}

struct Txn<'a> {
    active: bool,
    req_proto: u8,
    req_cmd: u8,
    req_user: u32,
    echo_value: u16,
    on_resp: Option<ReplyFn<'a>>,
    dst: u32,
    src: u32,
    data: Vec<u8>,
    timer_valid: bool,
    timer_ms: u32,
    start_ms: u32,
    retry: u32,
}

pub struct Config<'a> {
    pub addr: u32,
    pub dst: u32,
    pub require_crc: bool,
    pub timeout_ms: u32,
    pub retry_budget_ms: u32,
    pub frame_idle_ms: u32,
    pub resync_tries: u32,
    pub tx_buf: &'a mut [u8],
    pub rx_buf: &'a mut [u8],
    pub dup_buf: Option<&'a mut [u8]>,
    pub write: Option<Box<dyn FnMut(&[u8]) + 'a>>,
}

impl<'a> Config<'a> {
    pub fn new(tx_buf: &'a mut [u8], rx_buf: &'a mut [u8]) -> Self {
        Self {
            addr: 0,
            dst: 0,
            require_crc: false,
            timeout_ms: TIMEOUT_MS,
            retry_budget_ms: RETRY_BUDGET_MS,
            frame_idle_ms: FRAME_IDLE_MS,
            resync_tries: RESYNC_TRIES,
            tx_buf,
            rx_buf,
            dup_buf: None,
            write: None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    H1,
    H2,
    Proto,
    Cmd,
    Echo,
    Dst,
    Src,
    User,
    Len,
    Data,
    Crc,
    Done,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    More,
    Frame,
    Fail,
    Over,
    Unsupported,
}

fn width_bytes(code: u32) -> u32 {
    if code == SIZE_4 as u32 { 4 } else { code }
}

fn addr_width(cmd: u8) -> u32 {
    width_bytes(u32::from((cmd & CMD_ADDR_MASK) >> CMD_ADDR_POS))
}

fn user_width(cmd: u8) -> u32 {
    width_bytes(u32::from((cmd & CMD_USER_MASK) >> CMD_USER_POS))
}

fn len_width(cmd: u8) -> u32 {
    width_bytes(u32::from((cmd & CMD_LEN_MASK) >> CMD_LEN_POS))
}

fn crc_bytes(ls: u32) -> usize {
    if ls == 4 { CRC32_BYTES } else { CRC16_BYTES }
}

fn tx_crc_bytes(ls: u32) -> usize {
    if ls == 4 {
        if FEAT_CRC32 && FEAT_LONG { CRC32_BYTES } else { 0 }
    } else if FEAT_CRC16 {
        CRC16_BYTES
    } else {
        0
    }
}

fn width_max(w: u32) -> u32 {
    if w >= 4 { 0xFFFF_FFFF } else { (1u32 << (8 * w)) - 1 }
}

fn value_fits(v: u32, w: u32) -> bool {
    if w == 0 { return v == 0; }
    if v == ADDR_RESERVED { return false; }
    v <= width_max(w)
}

fn error_cmd_for(cmd: u8) -> u8 {
    // 错误帧：保留请求的地址宽度，user 固定 2 字节，长度域清零
    (cmd & CMD_ADDR_MASK) | (SIZE_2 << CMD_USER_POS)
}

fn unsupported_feature(proto: u8, cmd: u8) -> bool {
    if !FEAT_ADDR && addr_width(cmd) != 0 { return true; }
    if !FEAT_SRC && proto & PROTO_M_S != 0 { return true; }
    if !FEAT_ECHO && proto & PROTO_ECHO != 0 { return true; }
    if !FEAT_LONG && len_width(cmd) == 4 { return true; }
    if proto & PROTO_CRC != 0 {
        if len_width(cmd) == 4 && !FEAT_CRC32 { return true; }
        if len_width(cmd) != 4 && !FEAT_CRC16 { return true; }
    }
    false
}

fn put_le(buf: &mut [u8], v: u32, nbytes: usize) {
    for i in 0..nbytes {
        buf[i] = (v >> (8 * i)) as u8;
    }
}

pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xA001 } else { crc >> 1 };
        }
    }
    crc
}

pub fn crc32(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = (crc >> 1) ^ if crc & 1 != 0 { 0xEDB8_8320 } else { 0 };
        }
    }
    crc ^ 0xFFFF_FFFF
}

fn frame_fp(data: &[u8]) -> u32 {
    if FEAT_CRC32 {
        crc32(data)
    } else if FEAT_CRC16 {
        u32::from(crc16(data))
    } else {
        let mut h = 2166136261u32;
        for &b in data {
            h ^= b as u32;
            h = h.wrapping_mul(16777619);
        }
        h
    }
}

pub fn frame_len(bytes: &[u8]) -> Option<usize> {
    if bytes.len() < HEAD_BYTES + CTRL_BYTES { return None; }
    if bytes[0] != HEAD1 || bytes[1] != HEAD2 { return None; }
    let proto = bytes[2];
    let cmd = bytes[3];
    if proto & PROTO_RESERVED_MASK != 0 || cmd & CMD_RESERVED_MASK != 0 { return None; }
    if unsupported_feature(proto, cmd) { return None; }

        let aw = addr_width(cmd) as usize;
        let uw = user_width(cmd) as usize;
        let lw = len_width(cmd) as usize;
        if proto & PROTO_M_S != 0 && aw == 0 { return None; }

        let mut need = HEAD_BYTES + CTRL_BYTES + uw;
    if proto & PROTO_ECHO != 0 { need += 2; }
    if aw != 0 { need += aw; }
    if proto & PROTO_M_S != 0 { need += aw; }

    if bytes.len() < need + lw { return None; }
    let mut ulen = 0usize;
    for i in 0..lw {
        ulen |= (bytes[need + i] as usize) << (8 * i);
    }
    need = need.checked_add(lw)?.checked_add(ulen)?;
    if proto & PROTO_CRC != 0 { need += crc_bytes(len_width(cmd)); }
    if need > 0x7FFF_FFFF { return None; }
    Some(need)
}

fn encode(tx: &mut [u8], proto_in: u8, cmd_in: u8, dst: u32, src: u32, user: u32, echo_value: u16, data: &[u8]) -> Result<usize> {
    let mut proto = proto_in;
    let mut cmd = cmd_in;
    if proto & PROTO_RESERVED_MASK != 0 || cmd & CMD_RESERVED_MASK != 0 {
        return Err(Error::BadArg);
    }
    if !FEAT_ADDR { cmd &= !CMD_ADDR_MASK; }
    if !FEAT_SRC { proto &= !PROTO_M_S; }
    if !FEAT_ECHO { proto &= !PROTO_ECHO; }
    if !FEAT_LONG && len_width(cmd) == 4 { return Err(Error::Disabled); }

    let aw = addr_width(cmd) as usize;
    let uw = user_width(cmd) as usize;
    let lw = len_width(cmd) as usize;
    let echo_n = if proto & PROTO_ECHO != 0 { 2usize } else { 0 };
    if !value_fits(user, uw as u32) || !value_fits(data.len() as u32, lw as u32) {
        return Err(Error::BadArg);
    }
    if aw != 0 && (!value_fits(dst, aw as u32) || !value_fits(src, aw as u32)) {
        return Err(Error::BadArg);
    }

    let mut crc_n = 0usize;
    if proto & PROTO_CRC != 0 {
        crc_n = tx_crc_bytes(len_width(cmd));
        if crc_n == 0 { proto &= !PROTO_CRC; }
    }

    let total = HEAD_BYTES + CTRL_BYTES + echo_n + aw +
        if proto & PROTO_M_S != 0 { aw } else { 0 } + uw + lw + data.len() + crc_n;
    if total > tx.len() { return Err(Error::NoSpace); }

    let mut i = 0usize;
    tx[i] = HEAD1; i += 1;
    tx[i] = HEAD2; i += 1;
    tx[i] = proto; i += 1;
    tx[i] = cmd; i += 1;
    if echo_n != 0 {
        put_le(&mut tx[i..], u32::from(echo_value), 2);
        i += 2;
    }
    if aw != 0 {
        put_le(&mut tx[i..], dst, aw);
        i += aw;
    }
    if proto & PROTO_M_S != 0 {
        put_le(&mut tx[i..], src, aw);
        i += aw;
    }
    if uw != 0 {
        put_le(&mut tx[i..], user, uw);
        i += uw;
    }
    if lw != 0 {
        put_le(&mut tx[i..], data.len() as u32, lw);
        i += lw;
    }
    if !data.is_empty() {
        tx[i..i + data.len()].copy_from_slice(data);
        i += data.len();
    }
    if crc_n != 0 {
        let c = if len_width(cmd) == 4 {
            crc32(&tx[..i])
        } else {
            u32::from(crc16(&tx[..i]))
        };
        put_le(&mut tx[i..], c, crc_n);
        i += crc_n;
    }
    Ok(i)
}

#[derive(Clone, Copy)]
struct ReplyReq {
    proto: u8,
    cmd: u8,
    src: u32,
    dst: u32,
    echo_value: u16,
}

pub struct Node<'a> {
    cfg: Config<'a>,
    write: Option<Box<dyn FnMut(&[u8]) + 'a>>,

    st: State,
    pos: usize,
    need: u32,
    value: u32,
    data_len: u32,
    data_start: usize,
    addr_size: u32,
    user_size: u32,
    len_size: u32,
    proto_ctrl: u8,
    cmd_ctrl: u8,
    frame_src: u32,
    frame_dst: u32,
    frame_user: u32,
    frame_echo_value: u16,
    frame_echo: bool,
    frame_is_error: bool,

    rx_dirty: bool,
    last_rx_ms: u32,
    tick_ms: u32,
    stat: Stats,

    dup_valid: bool,
    dup_crc: u32,
    dup_tick: u32,
    dup_len: usize,

    cmds: Vec<CmdBind<'a>>,
    errs: Vec<(u8, ErrorFn<'a>)>,
    txns: Vec<Txn<'a>>,
}

impl<'a> Node<'a> {
    pub fn new(mut cfg: Config<'a>) -> Result<Self> {
        if cfg.tx_buf.len() < TX_MIN || cfg.rx_buf.len() < RX_MIN { return Err(Error::BadArg); }
        if cfg.addr > ADDR_MAX || cfg.dst > ADDR_MAX { return Err(Error::BadArg); }
        if cfg.write.is_none() { return Err(Error::NoWrite); }
        if cfg.timeout_ms == 0 { cfg.timeout_ms = TIMEOUT_MS; }
        if cfg.retry_budget_ms == 0 { cfg.retry_budget_ms = RETRY_BUDGET_MS; }
        if cfg.retry_budget_ms < cfg.timeout_ms { cfg.retry_budget_ms = cfg.timeout_ms; }
        if !FEAT_CRC16 && !FEAT_CRC32 { cfg.require_crc = false; }
        let write = cfg.write.take();
        Ok(Self {
            cfg,
            write,
            st: State::H1,
            pos: 0,
            need: 0,
            value: 0,
            data_len: 0,
            data_start: 0,
            addr_size: 0,
            user_size: 0,
            len_size: 0,
            proto_ctrl: 0,
            cmd_ctrl: 0,
            frame_src: 0,
            frame_dst: 0,
            frame_user: 0,
            frame_echo_value: 0,
            frame_echo: false,
            frame_is_error: false,
            rx_dirty: false,
            last_rx_ms: 0,
            tick_ms: 0,
            stat: Stats::default(),
            dup_valid: false,
            dup_crc: 0,
            dup_tick: 0,
            dup_len: 0,
            cmds: Vec::new(),
            errs: Vec::new(),
            txns: Vec::new(),
        })
    }

    pub fn stats(&self) -> Stats { self.stat }
    pub fn busy(&self) -> bool { self.txns.iter().any(|t| t.active) }

    // ---- 绑定 ----

    pub fn bind<F>(&mut self, cmd: u8, f: F) -> Result<()>
    where
        F: FnMut(&Frame<'_>, &mut Response<'_>) -> u8 + 'a,
    {
        if cmd & CMD_RESERVED_MASK != 0 {
            return Err(Error::BadArg);
        }
        if let Some(b) = self.cmds.iter_mut().find(|b| b.cmd == cmd) {
            b.f = Box::new(f);
            return Ok(());
        }
        if self.cmds.len() >= BIND_SLOTS { return Err(Error::NoSpace); }
        self.cmds.push(CmdBind { cmd, f: Box::new(f) });
        Ok(())
    }

    pub fn bind_error<F>(&mut self, code: u8, f: F) -> Result<()>
    where
        F: FnMut(u8) + 'a,
    {
        if let Some(b) = self.errs.iter_mut().find(|(c, _)| *c == code) {
            b.1 = Box::new(f);
            return Ok(());
        }
        if self.errs.len() >= ERR_SLOTS { return Err(Error::NoSpace); }
        self.errs.push((code, Box::new(f)));
        Ok(())
    }

    fn emit_error(&mut self, code: u8) {
        let idx = self.errs.iter().position(|(c, _)| *c == code)
            .or_else(|| self.errs.iter().position(|(c, _)| *c == err::ANY));
        if let Some(i) = idx { (self.errs[i].1)(code); }
    }

    // ---- 发送 ----

    fn emit_tx(&mut self, len: usize) {
        if let Some(w) = self.write.as_mut() {
            w(&self.cfg.tx_buf[..len]);
        }
    }

    fn cache_reply(&mut self, len: usize) {
        if let Some(dup) = self.cfg.dup_buf.as_deref_mut() {
            if len != 0 && len <= dup.len() {
                dup[..len].copy_from_slice(&self.cfg.tx_buf[..len]);
                self.dup_len = len;
                self.dup_tick = self.tick_ms;
                self.dup_valid = true;
            }
        }
    }

    fn emit_dup(&mut self, len: usize) {
        let Some(dup) = self.cfg.dup_buf.as_deref() else { return; };
        if let Some(w) = self.write.as_mut() { w(&dup[..len]); }
    }

    fn find_txn(&self, echo_value: u16) -> Option<usize> {
        self.txns.iter().position(|t| t.active && t.echo_value == echo_value)
    }

    fn reply_proto_of(proto: u8) -> u8 {
        proto & (PROTO_M_S | PROTO_CRC | PROTO_ECHO)
    }

    fn reply_dst(&self, req: ReplyReq, proto: u8) -> u32 {
        if addr_width(req.cmd) == 0 { return 0; }
        let mut d = if proto & PROTO_M_S != 0 { req.src } else { self.cfg.addr };
        if d == 0 { d = req.dst; }
        d
    }

    fn send_ok_reply(&mut self, req: ReplyReq, cmd: u8, user: u32, data: &[u8]) {
        let proto = Self::reply_proto_of(req.proto);
        let dst = self.reply_dst(req, proto);
        let total = match encode(self.cfg.tx_buf, proto, cmd, dst,
            self.cfg.addr, user, req.echo_value, data)
        {
            Ok(n) => n,
            Err(_) => return,
        };
        self.emit_tx(total);
        self.cache_reply(total);
    }

    fn send_error_reply(&mut self, req: ReplyReq, code: u8) {
        let proto = Self::reply_proto_of(req.proto) | PROTO_TYPE;
        let cmd = error_cmd_for(req.cmd);
        let dst = self.reply_dst(req, proto);
        let total = match encode(self.cfg.tx_buf, proto, cmd, dst,
            self.cfg.addr, u32::from(code), req.echo_value, &[])
        {
            Ok(n) => n,
            Err(_) => return,
        };
        self.emit_tx(total);
        self.cache_reply(total);
    }

    fn submit<F>(
        &mut self,
        dst: u32,
        proto: u8,
        cmd: u8,
        user: u32,
        echo_value: u16,
        data: &[u8],
        tracked: bool,
        on_resp: F,
    ) -> Result<()>
    where
        F: FnMut(&Frame<'_>) + 'a,
    {
        if self.write.is_none() { return Err(Error::NoWrite); }
        if proto & (PROTO_RESERVED_MASK | PROTO_TYPE) != 0 || cmd & CMD_RESERVED_MASK != 0 {
            return Err(Error::BadArg);
        }
        if !FEAT_LONG && len_width(cmd) == 4 { return Err(Error::Disabled); }
        if !value_fits(user, user_width(cmd)) || !value_fits(data.len() as u32, len_width(cmd)) {
            return Err(Error::BadArg);
        }
        if tracked && proto & PROTO_ECHO == 0 { return Err(Error::BadArg); }
        let d = if dst != 0 { dst } else { self.cfg.dst };
        if d > ADDR_MAX { return Err(Error::BadArg); }

        // 双地址模式必须同时有目标地址和本机源地址
        if FEAT_SRC && proto & PROTO_M_S != 0 && (addr_width(cmd) == 0 || self.cfg.addr == 0) {
            return Err(Error::BadArg);
        }
        // 单地址总线：多从机可能同时应答，主机必须串行。
        // 双地址交换模式由交换设备串行桥接，允许并行登记。
        if FEAT_ADDR && addr_width(cmd) != 0 && proto & PROTO_M_S == 0 &&
            self.txns.iter().any(|t| t.active)
        {
            return Err(Error::Busy);
        }

        if tracked {
            if self.find_txn(echo_value).is_some() { return Err(Error::Busy); }
            self.txns.retain(|t| t.active); // 回收已结束/超时的槽位
            if self.txns.len() >= REQ_SLOTS { return Err(Error::NoSpace); }
        }

        let total = encode(self.cfg.tx_buf, proto, cmd, d, self.cfg.addr, user, echo_value, data)?;
        if tracked {
            self.txns.push(Txn {
                active: true,
                req_proto: proto,
                req_cmd: cmd,
                req_user: user,
                echo_value,
                on_resp: Some(Box::new(on_resp)),
                dst: d,
                src: self.cfg.addr,
                data: data.to_vec(),
                timer_valid: false,
                timer_ms: 0,
                start_ms: 0,
                retry: 0,
            });
        }
        self.emit_tx(total);
        Ok(())
    }

    pub fn send(&mut self, dst: u32, proto: u8, cmd: u8, user: u32, echo_value: u16, data: &[u8]) -> Result<()> {
        self.submit(dst, proto, cmd, user, echo_value, data, false, |_| {})
    }

    pub fn request<F>(
        &mut self,
        dst: u32,
        proto: u8,
        cmd: u8,
        user: u32,
        echo_value: u16,
        data: &[u8],
        on_resp: F,
    ) -> Result<()>
    where
        F: FnMut(&Frame<'_>) + 'a,
    {
        self.submit(dst, proto, cmd, user, echo_value, data, true, on_resp)
    }

    pub fn abort(&mut self) {
        for t in &mut self.txns { t.active = false; }
    }

    pub fn abort_req(&mut self, echo_value: u16) {
        if let Some(i) = self.find_txn(echo_value) { self.txns[i].active = false; }
    }

    // ---- 接收 ----

    fn rx_reset(&mut self) {
        self.st = State::H1;
        self.pos = 0;
        self.need = 0;
        self.value = 0;
        self.data_len = 0;
        self.addr_size = 0;
        self.user_size = 0;
        self.len_size = 0;
        self.proto_ctrl = 0;
        self.cmd_ctrl = 0;
        self.frame_src = 0;
        self.frame_dst = 0;
        self.frame_user = 0;
        self.frame_echo_value = 0;
        self.frame_echo = false;
        self.frame_is_error = false;
    }

    fn rx_crc_bytes(&self) -> usize {
        if self.proto_ctrl & PROTO_CRC != 0 { crc_bytes(self.len_size) } else { 0 }
    }

    fn go_crc(&mut self) {
        if self.proto_ctrl & PROTO_CRC != 0 {
            self.st = State::Crc;
            self.need = self.rx_crc_bytes() as u32;
            self.value = 0;
        } else {
            self.st = State::Done;
        }
    }

    fn go_data(&mut self) -> bool {
        let tail = self.rx_crc_bytes();
        let room = self.cfg.rx_buf.len().saturating_sub(self.pos);
        if room < tail || self.data_len as usize > room - tail {
            self.st = State::H1;
            return false;
        }
        if self.data_len != 0 {
            self.data_start = self.pos;
            self.st = State::Data;
            self.need = self.data_len;
        } else {
            self.go_crc();
        }
        true
    }

    fn go_len(&mut self) -> bool {
        if self.len_size != 0 {
            self.st = State::Len;
            self.need = self.len_size;
            self.value = 0;
            true
        } else {
            self.data_len = 0;
            self.go_data()
        }
    }

    fn go_user(&mut self) -> bool {
        if self.user_size != 0 {
            self.st = State::User;
            self.need = self.user_size;
            self.value = 0;
            true
        } else {
            self.frame_user = 0;
            self.go_len()
        }
    }

    fn go_src(&mut self) -> bool {
        if self.proto_ctrl & PROTO_M_S != 0 && self.addr_size != 0 {
            self.st = State::Src;
            self.need = self.addr_size;
            self.value = 0;
            true
        } else {
            self.go_user()
        }
    }

    fn go_dst(&mut self) -> bool {
        if self.addr_size != 0 {
            self.st = State::Dst;
            self.need = self.addr_size;
            self.value = 0;
            true
        } else {
            self.go_src()
        }
    }

    fn go_echo(&mut self) -> bool {
        if self.proto_ctrl & PROTO_ECHO != 0 {
            self.st = State::Echo;
            self.need = 2;
            self.value = 0;
            true
        } else {
            self.go_dst()
        }
    }

    fn rx_byte(&mut self, b: u8) -> Step {
        if self.st == State::H1 {
            if b != HEAD1 { return Step::More; }
            if self.cfg.rx_buf.len() < RX_MIN { return Step::Fail; }
            self.pos = 0;
            self.cfg.rx_buf[self.pos] = b;
            self.pos += 1;
            self.st = State::H2;
            return Step::More;
        }

        if self.pos >= self.cfg.rx_buf.len() { return Step::Over; }
        self.cfg.rx_buf[self.pos] = b;
        self.pos += 1;

        if !matches!(self.st, State::H2 | State::Proto | State::Cmd) && self.need == 0 {
            self.st = State::H1;
            return Step::Fail;
        }

        match self.st {
            State::H2 => {
                if b != HEAD2 { return Step::Fail; }
                self.st = State::Proto;
            }
            State::Proto => {
                if b & PROTO_RESERVED_MASK != 0 { return Step::Fail; }
                if self.cfg.require_crc && b & PROTO_CRC == 0 { return Step::Fail; }
                self.proto_ctrl = b;
                self.frame_echo = b & PROTO_ECHO != 0;
                self.frame_is_error = b & PROTO_TYPE != 0;
                self.st = State::Cmd;
            }
            State::Cmd => {
                if b & CMD_RESERVED_MASK != 0 { return Step::Fail; }
                if unsupported_feature(self.proto_ctrl, b) { return Step::Unsupported; }
                self.cmd_ctrl = b;
                self.addr_size = addr_width(b);
                self.user_size = user_width(b);
                self.len_size = len_width(b);
                self.frame_user = 0;
                self.frame_echo_value = 0;
                if !self.go_echo() { return Step::Over; }
            }
            State::Echo => {
                self.value |= u32::from(b) << (8 * (2 - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.frame_echo_value = self.value as u16;
                    if !self.go_dst() { return Step::Over; }
                }
            }
            State::Dst => {
                self.value |= u32::from(b) << (8 * (self.addr_size - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.frame_dst = self.value;
                    if !self.go_src() { return Step::Over; }
                }
            }
            State::Src => {
                self.value |= u32::from(b) << (8 * (self.addr_size - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.frame_src = self.value;
                    if !self.go_user() { return Step::Over; }
                }
            }
            State::User => {
                self.value |= u32::from(b) << (8 * (self.user_size - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.frame_user = self.value;
                    if !self.go_len() { return Step::Over; }
                }
            }
            State::Len => {
                self.value |= u32::from(b) << (8 * (self.len_size - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.data_len = self.value;
                    if !self.go_data() { return Step::Over; }
                }
            }
            State::Data => {
                self.need -= 1;
                if self.need == 0 { self.go_crc(); }
            }
            State::Crc => {
                let width = self.rx_crc_bytes() as u32;
                let crc_len = self.pos - width as usize;
                self.value |= u32::from(b) << (8 * (width - self.need));
                self.need -= 1;
                if self.need == 0 {
                    let ok = if FEAT_CRC32 && width == CRC32_BYTES as u32 {
                        crc32(&self.cfg.rx_buf[..crc_len]) == self.value
                    } else if FEAT_CRC16 {
                        crc16(&self.cfg.rx_buf[..crc_len]) == self.value as u16
                    } else if FEAT_CRC32 {
                        crc32(&self.cfg.rx_buf[..crc_len]) == self.value
                    } else {
                        false
                    };
                    if !ok { return Step::Fail; }
                    self.st = State::Done;
                }
            }
            State::Done => {}
            State::H1 => unreachable!(),
        }
        if self.st == State::Done { Step::Frame } else { Step::More }
    }

    fn rx_resync(&mut self) -> u32 {
        let mut end = self.pos;
        let mut tries = 0u32;
        while tries < self.cfg.resync_tries && end >= HEAD_BYTES {
            tries += 1;
            let mut start = 0usize;
            let mut k = 1usize;
            while k + 1 < end {
                if self.cfg.rx_buf[k] == HEAD1 && self.cfg.rx_buf[k + 1] == HEAD2 {
                    start = k;
                    break;
                }
                k += 1;
            }
            if start == 0 { break; }
            self.rx_reset();
            let mut r = Step::More;
            for idx in start..end {
                r = self.rx_byte(self.cfg.rx_buf[idx]);
                if r != Step::More { break; }
            }
            self.stat.resync += 1;
            match r {
                Step::Frame => {
                    self.handle_frame();
                    self.rx_reset();
                    self.stat.frames += 1;
                    return 1;
                }
                Step::More => return 0,
                _ => end = self.pos,
            }
        }
        self.rx_reset();
        0
    }

    fn handle_frame(&mut self) {
        let proto = self.proto_ctrl;
        let cmd = self.cmd_ctrl;
        let src = self.value_src();
        let dst = self.value_dst();
        let user = self.frame_user;
        let echo_value = self.frame_echo_value;
        let echo = self.frame_echo;
        let is_error = self.frame_is_error;
        let ds = self.data_start;
        let dl = self.data_len as usize;
        let req = ReplyReq { proto, cmd, src, dst, echo_value };

        // 事务匹配优先于从机地址过滤：单地址总线模式下，应答携带的是
        // 从机自身地址而不是主机地址，主机不能拿它和本机地址比较。
        let txn = if echo { self.find_txn(echo_value) } else { None };

        if is_error {
            let code = if user <= u32::from(u8::MAX) { user as u8 } else { err::UNSPEC };
            if let Some(i) = txn {
                self.txns.remove(i);
                self.emit_error(code);
                return;
            }
            if self.addr_size != 0 && (self.cfg.addr == 0 || dst != self.cfg.addr) {
                return;
            }
            self.emit_error(code);
            return;
        }

        {
            let frame = Frame {
                proto_ctrl: proto,
                cmd_ctrl: cmd,
                src,
                dst,
                user,
                echo_value,
                echo,
                is_error,
                data: &self.cfg.rx_buf[ds..ds + dl],
            };
            if let Some(i) = txn {
                let mut t = self.txns.remove(i);
                if let Some(mut cb) = t.on_resp.take() { cb(&frame); }
                return;
            }
        }

        // 从机地址过滤：地址不匹配静默丢弃，不应答、不回错误帧。
        // addr_size=0 表示点对点直连，没有地址可过滤。
        if self.addr_size != 0 && (self.cfg.addr == 0 || dst != self.cfg.addr) {
            return;
        }

        let crc_len = self.pos - self.rx_crc_bytes();
        let fp = frame_fp(&self.cfg.rx_buf[..crc_len]);
        if self.dup_valid && fp == self.dup_crc && self.dup_len != 0 &&
            self.tick_ms.wrapping_sub(self.dup_tick) < DEDUP_MS
        {
            let len = self.dup_len;
            self.emit_dup(len);
            return;
        }

        let (code, cmd_out, user_out, body) = {
            let frame = Frame {
                proto_ctrl: proto,
                cmd_ctrl: cmd,
                src,
                dst,
                user,
                echo_value,
                echo,
                is_error,
                data: &self.cfg.rx_buf[ds..ds + dl],
            };
            dispatch(&mut self.cmds, &frame)
        };

        let out_cmd = if cmd_out != 0 { cmd_out } else { cmd };
        if code != err::NONE {
            self.send_error_reply(req, code);
        } else if !value_fits(body.len() as u32, len_width(out_cmd)) ||
            !value_fits(user_out, user_width(out_cmd))
        {
            self.send_error_reply(req, err::LENGTH);
        } else {
            self.send_ok_reply(req, out_cmd, user_out, &body);
        }
        self.dup_crc = fp;
    }

    // 地址字段解析时 value 暂存 dst/src，这里保存的标量在 rx_byte 完成时写入字段。
    fn value_src(&self) -> u32 { self.frame_src }
    fn value_dst(&self) -> u32 { self.frame_dst }

    pub fn feed_byte(&mut self, b: u8) -> bool {
        if self.cfg.rx_buf.is_empty() { return false; }
        self.rx_dirty = true;
        match self.rx_byte(b) {
            Step::Frame => {
                self.handle_frame();
                self.rx_reset();
                self.stat.frames += 1;
                true
            }
            Step::More => false,
            Step::Unsupported => {
                self.stat.unsupported += 1;
                self.emit_error(err::UNSUPPORTED);
                false
            }
            s => {
                if s == Step::Over { self.stat.drop += 1; } else { self.stat.bad += 1; }
                let rescued = self.rx_resync();
                self.emit_error(err::FRAME);
                rescued > 0
            }
        }
    }

    pub fn feed(&mut self, bytes: &[u8]) -> u32 {
        let mut frames = 0u32;
        let mut reported = false;
        if !bytes.is_empty() { self.rx_dirty = true; }
        for &b in bytes {
            match self.rx_byte(b) {
                Step::Frame => {
                    self.handle_frame();
                    self.rx_reset();
                    self.stat.frames += 1;
                    frames += 1;
                }
                Step::More => {}
                Step::Unsupported => {
                    self.stat.unsupported += 1;
                    if !reported { reported = true; self.emit_error(err::UNSUPPORTED); }
                }
                s => {
                    if s == Step::Over { self.stat.drop += 1; } else { self.stat.bad += 1; }
                    frames += self.rx_resync();
                    if !reported { reported = true; self.emit_error(err::FRAME); }
                }
            }
        }
        frames
    }

    pub fn poll(&mut self, now_ms: u32) {
        self.tick_ms = now_ms;
        if self.rx_dirty {
            self.last_rx_ms = now_ms;
            self.rx_dirty = false;
        }
        if self.st != State::H1 && self.cfg.frame_idle_ms != 0 &&
            now_ms.wrapping_sub(self.last_rx_ms) >= self.cfg.frame_idle_ms
        {
            self.rx_reset();
            self.stat.drop += 1;
        }

        let mut timeouts = 0usize;
        for i in 0..self.txns.len() {
            if !self.txns[i].active { continue; }
            if !self.txns[i].timer_valid {
                self.txns[i].start_ms = now_ms;
                self.txns[i].timer_ms = now_ms;
                self.txns[i].timer_valid = true;
                continue;
            }
            if now_ms.wrapping_sub(self.txns[i].timer_ms) < self.cfg.timeout_ms { continue; }
            if now_ms.wrapping_sub(self.txns[i].start_ms) >= self.cfg.retry_budget_ms {
                self.txns[i].active = false;
                timeouts += 1;
                continue;
            }
            let (proto, cmd, dst, src, user, echo_value, data) = {
                let t = &self.txns[i];
                (t.req_proto, t.req_cmd, t.dst, t.src, t.req_user, t.echo_value, t.data.clone())
            };
            let total = encode(self.cfg.tx_buf, proto, cmd, dst, src, user, echo_value, &data);
            if let Ok(total) = total { self.emit_tx(total); }
            self.txns[i].retry += 1;
            self.txns[i].timer_ms = now_ms;
        }
        for _ in 0..timeouts { self.emit_error(err::TIMEOUT); }
    }
}

fn dispatch<'a>(cmds: &mut Vec<CmdBind<'a>>, f: &Frame<'_>) -> (u8, u8, u32, Vec<u8>) {
    if let Some(i) = cmds.iter().position(|b| b.cmd == f.cmd_ctrl) {
        let mut resp = Response::default();
        let code = (cmds[i].f)(f, &mut resp);
        (code, resp.cmd_ctrl, resp.user, resp.data.to_vec())
    } else {
        (err::UNKNOWN_CMD, 0, 0, Vec::new())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::rc::Rc;

    const EV: u16 = 0x1234;

    fn setup<'a>(tx: &'a mut [u8], rx: &'a mut [u8], out: Rc<RefCell<Vec<u8>>>) -> Config<'a> {
        let mut cfg = Config::new(tx, rx);
        cfg.write = Some(Box::new(move |b: &[u8]| out.borrow_mut().extend_from_slice(b)));
        cfg
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-src", feature = "feat-echo", feature = "feat-crc16"))]
    #[test]
    fn crc_and_encode() {
        assert_eq!(crc16(b"123456789"), 0x4B37);
        assert_eq!(crc32(b"123456789"), 0xCBF43926);

        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out.clone())).unwrap();
        n.send(0, PROTO_ECHO, 0x10, 5, EV, &[]).unwrap();
        assert_eq!(&*out.borrow(), b"\xAF\x55\x20\x10\x34\x12\x05");
        drop(n);

        out.borrow_mut().clear();
        let mut cfg2 = setup(&mut tx, &mut rx, out.clone());
        cfg2.addr = 1;
        let mut n2 = Node::new(cfg2).unwrap();
        n2.send(0xA5, PROTO_M_S | PROTO_ECHO, 0x90, 5, EV, &[]).unwrap();
        assert_eq!(&*out.borrow(), b"\xAF\x55\xA0\x90\x34\x12\xA5\x00\x01\x00\x05");
        drop(n2);

        out.borrow_mut().clear();
        let mut n3 = Node::new(setup(&mut tx, &mut rx, out.clone())).unwrap();
        n3.send(0, PROTO_ECHO | PROTO_CRC, 0x14, 5, EV, &[0x00]).unwrap();
        assert_eq!(&*out.borrow(), b"\xAF\x55\x60\x14\x34\x12\x05\x01\x00\xB0\x3B");
        drop(n3);

        out.borrow_mut().clear();
        let mut n4 = Node::new(setup(&mut tx, &mut rx, out.clone())).unwrap();
        n4.send(0, 0, 0, 0, 0, &[]).unwrap();
        assert_eq!(&*out.borrow(), b"\xAF\x55\x00\x00");
    }

    #[test]
    fn header_and_bad_frame() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out)).unwrap();
        assert_eq!(n.feed(b"\xAF\x00"), 0);
        assert_eq!(n.feed(b"\xAF\x54\x20\x10\x05"), 0);
        let st = n.stats();
        assert_eq!(st.bad, 2);
        assert_eq!(st.frames, 0);
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn command_key_is_cmd_ctrl_user_is_data() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out)).unwrap();
        let hits = Rc::new(RefCell::new(0));
        let echoes = Rc::new(RefCell::new(Vec::new()));
        let users = Rc::new(RefCell::new(Vec::new()));
        let h = hits.clone();
        let e = echoes.clone();
        let u = users.clone();
        n.bind(0x10, move |f, resp| {
            *h.borrow_mut() += 1;
            e.borrow_mut().push(f.echo_value);
            u.borrow_mut().push(f.user);
            *resp = Response::default();
            err::NONE
        }).unwrap();
        n.feed(b"\xAF\x55\x20\x10\x34\x12\x05");
        n.feed(b"\xAF\x55\x00\x10\x05");
        // 同一 cmd_ctrl、不同 user 值：仍命中同一绑定，user 只是随帧数据
        n.feed(b"\xAF\x55\x20\x10\x34\x12\xFF");
        assert_eq!(*hits.borrow(), 3);
        assert_eq!(*echoes.borrow(), vec![EV, 0, EV]);
        assert_eq!(*users.borrow(), vec![5, 5, 0xFF]);
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn different_cmd_same_user_data() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out)).unwrap();
        let a = Rc::new(RefCell::new(0));
        let b = Rc::new(RefCell::new(0));
        let ha = a.clone();
        let hb = b.clone();
        n.bind(0x10, move |_, resp| {
            *ha.borrow_mut() += 1;
            *resp = Response::default();
            err::NONE
        }).unwrap();
        n.bind(0x20, move |_, resp| {
            *hb.borrow_mut() += 1;
            *resp = Response::default();
            err::NONE
        }).unwrap();
        n.feed(b"\xAF\x55\x20\x10\x34\x12\x05");
        n.feed(b"\xAF\x55\x20\x20\x34\x12\x05\x00");
        assert_eq!(*a.borrow(), 1);
        assert_eq!(*b.borrow(), 1);
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn auto_error_reply() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out.clone())).unwrap();
        n.bind(0x10, |_, resp| { *resp = Response::default(); err::NONE }).unwrap();
        n.feed(b"\xAF\x55\x20\x20\x34\x12\x05\x00");
        assert_eq!(&*out.borrow(), b"\xAF\x55\x30\x20\x34\x12\x01\x00");
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn handler_error_and_echo_reply() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out.clone())).unwrap();
        n.bind(0x14, |_, resp| {
            *resp = Response::default();
            err::PARAM
        }).unwrap();
        n.feed(b"\xAF\x55\x20\x14\x34\x12\x05\x01\x00");
        assert_eq!(&*out.borrow(), b"\xAF\x55\x30\x20\x34\x12\x02\x00");
        drop(n);

        out.borrow_mut().clear();
        let mut n2 = Node::new(setup(&mut tx, &mut rx, out.clone())).unwrap();
        n2.bind(0x14, |_, resp| {
            resp.user = 9;
            resp.data = &[0xAA];
            err::NONE
        }).unwrap();
        n2.feed(b"\xAF\x55\x20\x14\x34\x12\x05\x01\x00");
        assert_eq!(&*out.borrow(), b"\xAF\x55\x20\x14\x34\x12\x09\x01\xAA");
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn response_cmd_can_differ() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out.clone())).unwrap();
        n.bind(0x14, |_, resp| {
            resp.cmd_ctrl = 0x24;
            resp.user = 0x0201;
            resp.data = &[0xBB];
            err::NONE
        }).unwrap();
        n.feed(b"\xAF\x55\x20\x14\x34\x12\x05\x01\x00");
        assert_eq!(&*out.borrow(), b"\xAF\x55\x20\x24\x34\x12\x01\x02\x01\xBB");
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn request_success_and_error() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out)).unwrap();
        let ok = Rc::new(RefCell::new(0));
        let echoes = Rc::new(RefCell::new(Vec::new()));
        let h = ok.clone();
        let e = echoes.clone();
        n.request(0, PROTO_ECHO, 0x10, 5, EV, &[], move |f| {
            *h.borrow_mut() += 1;
            e.borrow_mut().push(f.echo_value);
        }).unwrap();
        n.feed(b"\xAF\x55\x20\x14\x34\x12\x05\x01\xAA");
        assert_eq!(*ok.borrow(), 1);
        assert_eq!(*echoes.borrow(), vec![EV]);
        assert!(!n.busy());
        drop(n);

        let out2 = Rc::new(RefCell::new(Vec::new()));
        let mut n2 = Node::new(setup(&mut tx, &mut rx, out2)).unwrap();
        let errs = Rc::new(RefCell::new(0));
        let he = errs.clone();
        n2.bind_error(err::PARAM, move |_code| { *he.borrow_mut() += 1; }).unwrap();
        let ok2 = Rc::new(RefCell::new(0));
        let h2 = ok2.clone();
        n2.request(0, PROTO_ECHO, 0x10, 5, EV, &[], move |_f| {
            *h2.borrow_mut() += 1;
        }).unwrap();
        n2.feed(b"\xAF\x55\x30\x20\x34\x12\x02\x00");
        assert_eq!(*ok2.borrow(), 0);
        assert_eq!(*errs.borrow(), 1);
        assert!(!n2.busy());
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn request_requires_echo_and_matches_by_echo_value() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out)).unwrap();
        assert_eq!(n.request(0, 0, 0x10, 5, EV, &[], |_| {}), Err(Error::BadArg));
        let ok = Rc::new(RefCell::new(0));
        let h = ok.clone();
        n.request(0, PROTO_ECHO, 0x10, 5, EV, &[], move |_| { *h.borrow_mut() += 1; }).unwrap();
        n.feed(b"\xAF\x55\x20\x14\x78\x56\x05\x01\xAA");
        assert_eq!(*ok.borrow(), 0);
        assert!(n.busy());
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn busy_retry_and_abort() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out.clone())).unwrap();
        n.request(0, PROTO_ECHO, 0x10, 5, EV, &[], |_| {}).unwrap();
        assert_eq!(n.request(0, PROTO_ECHO, 0x10, 5, EV, &[], |_| {}), Err(Error::Busy));
        let before = out.borrow().len();
        n.poll(10);
        n.poll(20);
        assert_eq!(out.borrow().len(), before + 7);
        n.abort_req(EV);
        assert!(!n.busy());
    }

    #[cfg(all(feature = "feat-echo", feature = "feat-crc16"))]
    #[test]
    fn frame_len_and_embedded_header() {
        assert_eq!(frame_len(b"\xAF\x55\x20\x10\x34\x12\x05"), Some(7));
        assert_eq!(frame_len(b"\xAF\x55\x60\x14\x34\x12\x05"), None);
        assert_eq!(frame_len(b"\xAF\x55\x20\x14\x34\x12\x05\x02"), Some(10));
        assert_eq!(frame_len(b"\xAF\x55\x00\x10\x05"), Some(5));

        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out)).unwrap();
        assert_eq!(n.feed(b"\xAF\x55\x00\x04\x04\xAF\x55\x10\x05\xAF"), 1);
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-echo", feature = "feat-src"))]
    #[test]
    fn slave_address_filter() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut cfg = setup(&mut tx, &mut rx, out.clone());
        cfg.addr = 0xA5;
        let mut n = Node::new(cfg).unwrap();
        let hits = Rc::new(RefCell::new(0));
        let h = hits.clone();
        n.bind(0x90, move |_, resp| {
            *h.borrow_mut() += 1;
            *resp = Response::default();
            err::NONE
        }).unwrap();

        // 错地址：静默丢弃，不应答
        n.feed(b"\xAF\x55\x20\x90\x34\x12\xA6\x00\x05");
        assert_eq!(*hits.borrow(), 0);
        assert!(out.borrow().is_empty());

        // 正确地址：应答地址回填从机自身
        n.feed(b"\xAF\x55\x20\x90\x34\x12\xA5\x00\x05");
        assert_eq!(*hits.borrow(), 1);
        assert_eq!(&*out.borrow(), b"\xAF\x55\x20\x90\x34\x12\xA5\x00\x00");
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-echo"))]
    #[test]
    fn addr_zero_drops_addressed_frames() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out.clone())).unwrap();
        let hits = Rc::new(RefCell::new(0));
        let h = hits.clone();
        n.bind(0x90, move |_, resp| {
            *h.borrow_mut() += 1;
            *resp = Response::default();
            err::NONE
        }).unwrap();
        n.feed(b"\xAF\x55\x20\x90\x34\x12\xA5\x00\x05");
        assert_eq!(*hits.borrow(), 0);
        assert!(out.borrow().is_empty());
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-echo"))]
    #[test]
    fn host_claims_addressed_reply_and_error() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out)).unwrap();
        let errs = Rc::new(RefCell::new(0));
        let e = errs.clone();
        n.bind_error(err::PARAM, move |_| { *e.borrow_mut() += 1; }).unwrap();

        let replies = Rc::new(RefCell::new(0));
        let r = replies.clone();
        n.request(0xA5, PROTO_ECHO, 0x90, 5, EV, &[], move |_| {
            *r.borrow_mut() += 1;
        }).unwrap();
        n.feed(b"\xAF\x55\x20\x90\x34\x12\xA5\x00\x05");
        assert_eq!(*replies.borrow(), 1);
        assert!(!n.busy());

        let r = replies.clone();
        n.request(0xA5, PROTO_ECHO, 0x90, 5, EV, &[], move |_| {
            *r.borrow_mut() += 1;
        }).unwrap();
        n.feed(b"\xAF\x55\x30\xA0\x34\x12\xA5\x00\x02\x00");
        assert_eq!(*replies.borrow(), 1);
        assert_eq!(*errs.borrow(), 1);
        assert!(!n.busy());
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-src", feature = "feat-echo"))]
    #[test]
    fn dual_address_request_and_reply() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut cfg = setup(&mut tx, &mut rx, out.clone());
        cfg.addr = 0x0100;
        let mut n = Node::new(cfg).unwrap();
        n.send(0xA5, PROTO_M_S | PROTO_ECHO, 0x90, 5, EV, &[]).unwrap();
        assert_eq!(&*out.borrow(), b"\xAF\x55\xA0\x90\x34\x12\xA5\x00\x00\x01\x05");
        drop(n);

        out.borrow_mut().clear();
        let mut cfg2 = setup(&mut tx, &mut rx, out.clone());
        cfg2.addr = 0xA5;
        let mut s = Node::new(cfg2).unwrap();
        s.bind(0x90, |_, resp| { *resp = Response::default(); err::NONE }).unwrap();
        s.feed(b"\xAF\x55\xA0\x90\x34\x12\xA5\x00\x00\x01\x05");
        assert_eq!(&*out.borrow(), b"\xAF\x55\xA0\x90\x34\x12\x00\x01\xA5\x00\x00");
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-echo"))]
    #[test]
    fn addressed_error_frame_uses_two_byte_user() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut cfg = setup(&mut tx, &mut rx, out.clone());
        cfg.addr = 0xA5;
        let mut n = Node::new(cfg).unwrap();
        n.bind(0x90, |_, resp| { *resp = Response::default(); err::PARAM }).unwrap();
        n.feed(b"\xAF\x55\x20\x90\x34\x12\xA5\x00\x05");
        assert_eq!(&*out.borrow(), b"\xAF\x55\x30\xA0\x34\x12\xA5\x00\x02\x00");
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-src", feature = "feat-echo"))]
    #[test]
    fn m_s_requires_addr_and_local_source() {
        assert_eq!(frame_len(b"\xAF\x55\x80\x10"), None);

        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out)).unwrap();
        assert_eq!(n.send(0xA5, PROTO_M_S | PROTO_ECHO, 0x90, 5, EV, &[]), Err(Error::BadArg));
        assert_eq!(n.send(0xA5, PROTO_M_S | PROTO_ECHO, 0x10, 5, EV, &[]), Err(Error::BadArg));
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-src", feature = "feat-echo"))]
    #[test]
    fn bus_is_serial_exchange_is_parallel() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut cfg = setup(&mut tx, &mut rx, out);
        cfg.addr = 0x0100;
        let mut n = Node::new(cfg).unwrap();

        n.request(0xA5, PROTO_ECHO, 0x90, 5, 1, &[], |_| {}).unwrap();
        assert_eq!(
            n.request(0xA6, PROTO_ECHO, 0x90, 5, 2, &[], |_| {}),
            Err(Error::Busy)
        );

        n.abort_req(1);
        n.request(0xA5, PROTO_M_S | PROTO_ECHO, 0x90, 5, 2, &[], |_| {}).unwrap();
        n.request(0xA6, PROTO_M_S | PROTO_ECHO, 0x90, 5, 3, &[], |_| {}).unwrap();
        assert!(n.busy());
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn tx_slots_are_recycled() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out)).unwrap();
        for i in 0..REQ_SLOTS as u16 {
            n.request(0, PROTO_ECHO, 0x10, 5, i, &[], |_| {}).unwrap();
        }
        assert_eq!(
            n.request(0, PROTO_ECHO, 0x10, 5, 99, &[], |_| {}),
            Err(Error::NoSpace)
        );
        n.abort();
        // abort 只置 inactive；下一次 request 会回收槽位
        n.request(0, PROTO_ECHO, 0x10, 5, 99, &[], |_| {}).unwrap();
        assert!(n.busy());
    }

    #[cfg(not(feature = "feat-echo"))]
    #[test]
    fn echo_frame_unsupported_when_trimmed() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out)).unwrap();
        assert_eq!(n.feed(b"\xAF\x55\x20\x10\x34\x12\x05"), 0);
        assert!(n.stats().unsupported >= 1);
    }

    #[cfg(not(feature = "feat-crc16"))]
    #[test]
    fn crc16_frame_unsupported_when_trimmed() {
        let mut tx = [0u8; 128];
        let mut rx = [0u8; 128];
        let out = Rc::new(RefCell::new(Vec::new()));
        let mut n = Node::new(setup(&mut tx, &mut rx, out)).unwrap();
        assert_eq!(n.feed(b"\xAF\x55\x40\x14\x05\x01\x00\x00\x00"), 0);
        assert_eq!(n.stats().unsupported, 1);
    }
}
