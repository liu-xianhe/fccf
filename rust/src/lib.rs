//! FCCF v0.4 协议实现（Rust）
//!
//! 与 C 版（`c/src/fccf.c`）、Zig 版（`zig/fccf.zig`）行为一致：可变长控制字节、
//! 3 字节地址、指令回显、CRC16-Modbus、10 ms 单轮超时 / 50 ms 事务预算、从机去重。
//!
//! 接收处理按指令号绑定闭包，闭包捕获的数据就是这条指令的上下文：
//!
//! ```no_run
//! use fccf::{err, Config, Node};
//!
//! let mut tx = [0u8; 64];
//! let mut rx = [0u8; 64];
//! let mut cfg = Config::new(&mut tx, &mut rx);
//! cfg.addr = 1;
//! cfg.write = Some(Box::new(|bytes: &[u8]| { let _ = bytes; }));
//!
//! let mut node = Node::new(cfg).unwrap();
//! node.bind_cmd(5, |_req, resp| resp.code = err::NONE);
//! node.bind_cmd_data(6, |req, resp| {
//!     resp.code = if req.data.len() == 4 { err::NONE } else { err::PARAM };
//! });
//! node.bind_data(|_f| {});
//! node.bind_error(err::TIMEOUT, |_code| {});
//!
//! node.send_cmd(0xA5, 5).unwrap();                    // 只发指令
//! node.send_cmd_data(0xA5, 6, &[1, 2, 3, 4]).unwrap(); // 指令 + 数据
//! node.send_data(0xA5, &[1, 2, 3, 4]).unwrap();        // 只发数据
//! node.poll(0);
//! ```

pub const HEAD_FLAG: u8 = 0xAF;
pub const ADDR_BYTES: usize = 3;

pub const CTRL_M_S: u8 = 0x80;
pub const CTRL_CRC: u8 = 0x40;
pub const CTRL_ECHO: u8 = 0x20;
pub const CTRL_ADDR_EN: u8 = 0x10;
pub const USER_POS: u8 = 2;
pub const LEN_POS: u8 = 0;

pub const TIMEOUT_MS: u32 = 10;
pub const RETRY_BUDGET_MS: u32 = 50;
pub const DEDUP_MS: u32 = RETRY_BUDGET_MS + TIMEOUT_MS;

pub const ADDR_NONE: u32 = 0x000000;
pub const ADDR_MAX: u32 = 0xFFFFFE;
pub const ADDR_RESERVED: u32 = 0xFFFFFF;

/// 错误绑定的兜底码
pub const ERR_ANY: u8 = 0xFF;

/// 应答错误码（回显应答数据域首字节）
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
}

const CMD_OK: u32 = 0x4B4F; // "OK"
const CMD_ER: u32 = 0x5245; // "ER"

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    BadArg,
    NoSpace,
    Busy,
    NoWrite,
}

pub type Result<T> = core::result::Result<T, Error>;

#[derive(Debug, Clone, Copy)]
pub struct Frame<'a> {
    pub src: u32,
    pub dst: u32,
    pub cmd: u32,
    pub echo: bool,
    pub data: &'a [u8],
}

#[derive(Debug, Clone, Copy)]
pub struct Response<'a> {
    pub code: u8,
    pub data: &'a [u8],
}

impl<'a> Default for Response<'a> {
    fn default() -> Self {
        Self {
            code: err::NONE,
            data: &[],
        }
    }
}

/// 指令处理闭包：填 `resp` 即可，库负责组应答帧
pub type CmdFn<'a> = Box<dyn FnMut(&Frame<'_>, &mut Response<'_>) + 'a>;
/// 裸数据帧处理（无指令），应答固定为 "OK"
pub type DataFn<'a> = Box<dyn FnMut(&Frame<'_>) + 'a>;
/// 应答到达
pub type ReplyFn<'a> = Box<dyn FnMut(&Frame<'_>) + 'a>;
/// 本地错误：坏帧 / 超时，参数为 `err::*`
pub type ErrorFn<'a> = Box<dyn FnMut(u8) + 'a>;

struct CmdBind<'a> {
    cmd: u32,
    f: CmdFn<'a>,
}

pub struct Config<'a> {
    pub addr: u32,
    pub dst: u32,
    pub crc: bool,
    pub echo: bool,
    pub timeout_ms: u32,
    pub retry_budget_ms: u32,
    pub tx_buf: &'a mut [u8],
    pub rx_buf: &'a mut [u8],
    pub dup_buf: Option<&'a mut [u8]>,
    pub write: Option<Box<dyn FnMut(&[u8]) + 'a>>,
}

impl<'a> Config<'a> {
    /// 默认配置：带校验、要求回显、10 ms 超时、50 ms 预算
    pub fn new(tx_buf: &'a mut [u8], rx_buf: &'a mut [u8]) -> Self {
        Self {
            addr: ADDR_NONE,
            dst: ADDR_NONE,
            crc: true,
            echo: true,
            timeout_ms: TIMEOUT_MS,
            retry_budget_ms: RETRY_BUDGET_MS,
            tx_buf,
            rx_buf,
            dup_buf: None,
            write: None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Head,
    Ctrl,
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
}

/// CRC16-Modbus。返回值高字节即线上首字节（与 C 版 ModBusCRC16 一致），
/// 编码时按低字节先写，故帧尾 CRC 为高字节在前。
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xA001
            } else {
                crc >> 1
            };
        }
    }
    crc.swap_bytes()
}

fn put_le(buf: &mut [u8], v: u32, nbytes: usize) {
    for i in 0..nbytes {
        buf[i] = (v >> (8 * i)) as u8;
    }
}

fn width_code(v: u32) -> u32 {
    match v {
        0 => 0,
        1..=0xFF => 1,
        0x100..=0xFFFF => 2,
        _ => 3, // 4 字节
    }
}

fn width_bytes(code: u32) -> u32 {
    if code == 3 {
        4
    } else {
        code
    }
}

#[allow(clippy::too_many_arguments)]
fn encode(
    tx: &mut [u8],
    crc: bool,
    addr_en: bool,
    with_src: bool,
    dst: u32,
    src: u32,
    cmd: u32,
    echo: bool,
    prefix: Option<u8>,
    data: &[u8],
) -> Result<usize> {
    let ulen = data.len() + usize::from(prefix.is_some());
    let uc = width_code(cmd);
    let lc = width_code(ulen as u32);
    let us = width_bytes(uc) as usize;
    let ls = width_bytes(lc) as usize;
    let total = 2
        + if addr_en { ADDR_BYTES } else { 0 }
        + if with_src { ADDR_BYTES } else { 0 }
        + us
        + ls
        + ulen
        + if crc { 2 } else { 0 };
    if total > tx.len() {
        return Err(Error::NoSpace);
    }

    let mut ctrl = 0u8;
    if with_src {
        ctrl |= CTRL_M_S;
    }
    if crc {
        ctrl |= CTRL_CRC;
    }
    if echo && cmd != 0 {
        ctrl |= CTRL_ECHO;
    }
    if addr_en {
        ctrl |= CTRL_ADDR_EN;
    }
    ctrl |= (uc as u8) << USER_POS;
    ctrl |= (lc as u8) << LEN_POS;

    let mut i = 0usize;
    tx[i] = HEAD_FLAG;
    i += 1;
    tx[i] = ctrl;
    i += 1;
    if addr_en {
        put_le(&mut tx[i..], dst, ADDR_BYTES);
        i += ADDR_BYTES;
    }
    if with_src {
        put_le(&mut tx[i..], src, ADDR_BYTES);
        i += ADDR_BYTES;
    }
    if us > 0 {
        put_le(&mut tx[i..], cmd, us);
        i += us;
    }
    if ls > 0 {
        put_le(&mut tx[i..], ulen as u32, ls);
        i += ls;
    }
    if let Some(c) = prefix {
        tx[i] = c;
        i += 1;
    }
    if !data.is_empty() {
        tx[i..i + data.len()].copy_from_slice(data);
        i += data.len();
    }
    if crc {
        let c = crc16(&tx[..i]);
        put_le(&mut tx[i..], c as u32, 2);
        i += 2;
    }
    Ok(i)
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
    user_size: u32,
    len_size: u32,
    ctrl: u8,

    src: u32,
    dst: u32,
    cmd: u32,
    echo: bool,

    pending: bool,
    timer_valid: bool,
    pend_echo: bool,
    timer_ms: u32,
    start_ms: u32,
    retry: u32,
    tx_len: usize,
    tick_ms: u32,
    pend_cmd: u32,
    pend_dst: u32,

    dup_valid: bool,
    dup_crc: u16,
    dup_tick: u32,
    dup_len: usize,

    // 接收处理绑定
    cmds: Vec<CmdBind<'a>>,
    cmd_datas: Vec<CmdBind<'a>>,
    data_fn: Option<DataFn<'a>>,
    reply_fn: Option<ReplyFn<'a>>,
    errs: Vec<(u8, ErrorFn<'a>)>,
}

impl<'a> Node<'a> {
    pub fn new(mut cfg: Config<'a>) -> Result<Self> {
        if cfg.tx_buf.is_empty() || cfg.rx_buf.len() < 2 {
            return Err(Error::BadArg);
        }
        if cfg.addr > ADDR_MAX {
            return Err(Error::BadArg);
        }
        if cfg.write.is_none() {
            return Err(Error::NoWrite);
        }
        if cfg.timeout_ms == 0 {
            cfg.timeout_ms = TIMEOUT_MS;
        }
        if cfg.retry_budget_ms == 0 {
            cfg.retry_budget_ms = RETRY_BUDGET_MS;
        }
        if cfg.retry_budget_ms < cfg.timeout_ms {
            cfg.retry_budget_ms = cfg.timeout_ms;
        }
        let write = cfg.write.take();
        Ok(Self {
            cfg,
            write,
            st: State::Head,
            pos: 0,
            need: 0,
            value: 0,
            data_len: 0,
            data_start: 0,
            user_size: 0,
            len_size: 0,
            ctrl: 0,
            src: 0,
            dst: 0,
            cmd: 0,
            echo: false,
            pending: false,
            timer_valid: false,
            pend_echo: false,
            timer_ms: 0,
            start_ms: 0,
            retry: 0,
            tx_len: 0,
            tick_ms: 0,
            pend_cmd: 0,
            pend_dst: 0,
            dup_valid: false,
            dup_crc: 0,
            dup_tick: 0,
            dup_len: 0,
            cmds: Vec::new(),
            cmd_datas: Vec::new(),
            data_fn: None,
            reply_fn: None,
            errs: Vec::new(),
        })
    }

    // ---- 接收处理绑定 ----

    /// 该指令不带数据时触发。闭包捕获的数据即这条指令的上下文。
    pub fn bind_cmd<F>(&mut self, cmd: u32, f: F) -> Result<()>
    where
        F: FnMut(&Frame<'_>, &mut Response<'_>) + 'a,
    {
        if cmd == 0 {
            return Err(Error::BadArg);
        }
        bind_into(&mut self.cmds, cmd, f);
        Ok(())
    }

    /// 该指令带数据时触发
    pub fn bind_cmd_data<F>(&mut self, cmd: u32, f: F) -> Result<()>
    where
        F: FnMut(&Frame<'_>, &mut Response<'_>) + 'a,
    {
        if cmd == 0 {
            return Err(Error::BadArg);
        }
        bind_into(&mut self.cmd_datas, cmd, f);
        Ok(())
    }

    /// 裸数据帧（无指令），不需要指令号
    pub fn bind_data<F>(&mut self, f: F)
    where
        F: FnMut(&Frame<'_>) + 'a,
    {
        self.data_fn = Some(Box::new(f));
    }

    /// 应答到达
    pub fn bind_reply<F>(&mut self, f: F)
    where
        F: FnMut(&Frame<'_>) + 'a,
    {
        self.reply_fn = Some(Box::new(f));
    }

    /// 错误按码绑定；`code = ERR_ANY` 为兜底
    pub fn bind_error<F>(&mut self, code: u8, f: F)
    where
        F: FnMut(u8) + 'a,
    {
        let f: ErrorFn<'a> = Box::new(f);
        if let Some(e) = self.errs.iter_mut().find(|(c, _)| *c == code) {
            e.1 = f;
            return;
        }
        self.errs.push((code, f));
    }

    pub fn busy(&self) -> bool {
        self.pending
    }

    pub fn abort(&mut self) {
        self.pending = false;
    }

    // ---- 发送 ----

    /// 只发指令，不带数据段
    pub fn send_cmd(&mut self, dst: u32, cmd: u32) -> Result<()> {
        if cmd == 0 {
            return Err(Error::BadArg);
        }
        self.send_raw(dst, cmd, &[])
    }

    /// 只发数据，无指令字段
    pub fn send_data(&mut self, dst: u32, data: &[u8]) -> Result<()> {
        self.send_raw(dst, 0, data)
    }

    /// 指令 + 数据
    pub fn send_cmd_data(&mut self, dst: u32, cmd: u32, data: &[u8]) -> Result<()> {
        if cmd == 0 {
            return Err(Error::BadArg);
        }
        self.send_raw(dst, cmd, data)
    }

    /// 三档发送的公共实现：字段宽度按内容自动选择
    fn send_raw(&mut self, dst: u32, cmd: u32, data: &[u8]) -> Result<()> {
        if self.pending {
            return Err(Error::Busy);
        }
        if self.write.is_none() {
            return Err(Error::NoWrite);
        }
        let d = if dst != 0 { dst } else { self.cfg.dst };
        if d > ADDR_MAX {
            return Err(Error::BadArg);
        }
        let addr_en = d != 0;
        let with_src = addr_en && self.cfg.addr != 0;
        let echo = self.cfg.echo && cmd != 0;
        let crc = self.cfg.crc;
        let addr = self.cfg.addr;

        let total = encode(
            self.cfg.tx_buf,
            crc,
            addr_en,
            with_src,
            d,
            addr,
            cmd,
            echo,
            None,
            data,
        )?;

        self.tx_len = total;
        self.pend_cmd = cmd;
        self.pend_dst = d;
        self.pend_echo = echo;
        self.pending = true;
        self.retry = 0;
        self.timer_valid = false;

        self.emit_tx(total);
        Ok(())
    }

    fn emit_tx(&mut self, len: usize) {
        if let Some(w) = self.write.as_mut() {
            let tx: &[u8] = &self.cfg.tx_buf[..len];
            w(tx);
        }
    }

    fn emit_dup(&mut self, len: usize) {
        let Some(dup) = self.cfg.dup_buf.as_deref() else {
            return;
        };
        if let Some(w) = self.write.as_mut() {
            w(&dup[..len]);
        }
    }

    // ---- 接收 ----

    fn rx_reset(&mut self) {
        self.st = State::Head;
        self.pos = 0;
        self.need = 0;
        self.value = 0;
        self.data_len = 0;
        self.user_size = 0;
        self.len_size = 0;
        self.ctrl = 0;
    }

    fn go_crc(&mut self) {
        if self.ctrl & CTRL_CRC != 0 {
            self.st = State::Crc;
            self.need = 2;
            self.value = 0;
        } else {
            self.st = State::Done;
        }
    }

    fn go_data(&mut self) {
        if self.data_len > 0 {
            self.data_start = self.pos;
            self.st = State::Data;
            self.need = self.data_len;
        } else {
            self.go_crc();
        }
    }

    fn go_len(&mut self) {
        if self.len_size > 0 {
            self.st = State::Len;
            self.need = self.len_size;
            self.value = 0;
        } else {
            self.data_len = 0;
            self.go_data();
        }
    }

    fn go_user(&mut self) {
        if self.user_size > 0 {
            self.st = State::User;
            self.need = self.user_size;
            self.value = 0;
        } else {
            self.cmd = 0;
            self.go_len();
        }
    }

    fn go_src(&mut self) {
        if self.ctrl & CTRL_M_S != 0 {
            self.st = State::Src;
            self.need = ADDR_BYTES as u32;
            self.value = 0;
        } else {
            self.src = 0;
            self.go_user();
        }
    }

    fn rx_byte(&mut self, b: u8) -> Step {
        if self.st == State::Head {
            if b != HEAD_FLAG {
                return Step::More;
            }
            self.pos = 0;
            self.cfg.rx_buf[0] = b;
            self.pos = 1;
            self.st = State::Ctrl;
            return Step::More;
        }

        if self.pos >= self.cfg.rx_buf.len() {
            self.rx_reset();
            return Step::Fail;
        }
        self.cfg.rx_buf[self.pos] = b;
        self.pos += 1;

        match self.st {
            State::Ctrl => {
                self.ctrl = b;
                self.user_size = width_bytes(((b & (3 << USER_POS)) >> USER_POS) as u32);
                self.len_size = width_bytes(((b & (3 << LEN_POS)) >> LEN_POS) as u32);
                self.echo = b & CTRL_ECHO != 0;
                self.cmd = 0;
                self.dst = 0;
                self.src = 0;
                self.data_len = 0;
                if b & CTRL_ADDR_EN != 0 {
                    self.st = State::Dst;
                    self.need = ADDR_BYTES as u32;
                    self.value = 0;
                } else {
                    self.go_src();
                }
            }
            State::Dst => {
                self.value |= (b as u32) << (8 * (ADDR_BYTES as u32 - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.dst = self.value;
                    self.go_src();
                }
            }
            State::Src => {
                self.value |= (b as u32) << (8 * (ADDR_BYTES as u32 - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.src = self.value;
                    self.go_user();
                }
            }
            State::User => {
                self.value |= (b as u32) << (8 * (self.user_size - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.cmd = self.value;
                    self.go_len();
                }
            }
            State::Len => {
                self.value |= (b as u32) << (8 * (self.len_size - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.data_len = self.value;
                    self.go_data();
                }
            }
            State::Data => {
                self.need -= 1;
                if self.need == 0 {
                    self.go_crc();
                }
            }
            State::Crc => {
                self.value |= (b as u32) << (8 * (2 - self.need));
                self.need -= 1;
                if self.need == 0 {
                    let end = self.pos - 2;
                    if crc16(&self.cfg.rx_buf[..end]) != self.value as u16 {
                        self.rx_reset();
                        return Step::Fail;
                    }
                    self.st = State::Done;
                }
            }
            _ => {}
        }

        if self.st == State::Done {
            Step::Frame
        } else {
            Step::More
        }
    }

    fn is_reply_to_me(&self) -> bool {
        if !self.pending {
            return false;
        }
        if self.pend_echo {
            if !self.echo || self.cmd != self.pend_cmd {
                return false;
            }
            if (self.ctrl & CTRL_M_S != 0) && self.pend_dst != 0 && self.src != self.pend_dst {
                return false;
            }
            return true;
        }
        self.cmd == CMD_OK || self.cmd == CMD_ER
    }

    /// 错误上报：精确码 -> 兜底码 -> 丢弃
    fn emit_error(&mut self, code: u8) {
        let i = self
            .errs
            .iter()
            .position(|(c, _)| *c == code)
            .or_else(|| self.errs.iter().position(|(c, _)| *c == ERR_ANY));
        if let Some(i) = i {
            (self.errs[i].1)(code);
        }
    }

    /// 组应答并发出；resp 为空表示回 "OK"
    fn send_reply(&mut self, resp: Option<(u8, &[u8])>) {
        let addr_en = self.ctrl & CTRL_ADDR_EN != 0;
        let with_src = self.ctrl & CTRL_M_S != 0;
        let mut dst = 0u32;
        if addr_en {
            dst = if with_src { self.src } else { self.cfg.addr };
            if dst == 0 {
                dst = self.dst;
            }
        }

        let (cmd, echo, prefix, data): (u32, bool, Option<u8>, &[u8]) = if self.echo {
            (
                self.cmd,
                true,
                Some(resp.map_or(err::NONE, |r| r.0)),
                resp.map_or(&[][..], |r| r.1),
            )
        } else if let Some((code, _)) = resp {
            if code != err::NONE {
                (CMD_ER, false, Some(code), &[] as &[u8])
            } else {
                (CMD_OK, false, None, &[] as &[u8])
            }
        } else {
            (CMD_OK, false, None, &[] as &[u8])
        };

        let crc = self.cfg.crc;
        let addr = self.cfg.addr;
        let total = match encode(
            self.cfg.tx_buf,
            crc,
            addr_en,
            with_src,
            dst,
            addr,
            cmd,
            echo,
            prefix,
            data,
        ) {
            Ok(t) => t,
            Err(_) => return,
        };

        self.emit_tx(total);

        // 缓存应答，供重发去重使用
        if let Some(dup) = self.cfg.dup_buf.as_deref_mut() {
            if total <= dup.len() {
                dup[..total].copy_from_slice(&self.cfg.tx_buf[..total]);
                self.dup_len = total;
                self.dup_tick = self.tick_ms;
                self.dup_valid = true;
            }
        }
    }

    fn handle_frame(&mut self) {
        let addr_en = self.ctrl & CTRL_ADDR_EN != 0;
        if addr_en && self.dst != self.cfg.addr {
            return;
        }

        if self.is_reply_to_me() {
            self.pending = false;
            let (src, dst, cmd, echo, ds, dl) = (
                self.src,
                self.dst,
                self.cmd,
                self.echo,
                self.data_start,
                self.data_len as usize,
            );
            let frame = Frame {
                src,
                dst,
                cmd,
                echo,
                data: &self.cfg.rx_buf[ds..ds + dl],
            };
            if let Some(h) = self.reply_fn.as_mut() {
                h(&frame);
            }
            return;
        }

        if self.cmd == CMD_OK || self.cmd == CMD_ER {
            return;
        }
        if self.pending {
            return;
        }

        let crc_len = self.pos - usize::from(self.ctrl & CTRL_CRC != 0) * 2;
        let fp = crc16(&self.cfg.rx_buf[..crc_len]);

        // 去重：窗口内重复请求 -> 重发缓存应答
        if self.dup_valid
            && self.cfg.dup_buf.is_some()
            && fp == self.dup_crc
            && self.dup_len > 0
            && self.tick_ms.wrapping_sub(self.dup_tick) < DEDUP_MS
        {
            let len = self.dup_len;
            self.emit_dup(len);
            return;
        }

        let (src, dst, cmd, echo, ds, dl) = (
            self.src,
            self.dst,
            self.cmd,
            self.echo,
            self.data_start,
            self.data_len as usize,
        );

        if cmd != 0 {
            // 借用拆分：帧借用 rx_buf，闭包借用 cmds / cmd_datas（不同字段）
            let frame = Frame {
                src,
                dst,
                cmd,
                echo,
                data: &self.cfg.rx_buf[ds..ds + dl],
            };
            let (code, data) = dispatch(&mut self.cmds, &mut self.cmd_datas, &frame);
            if !self.pending {
                self.send_reply(Some((code, &data)));
            }
        } else {
            let frame = Frame {
                src,
                dst,
                cmd,
                echo,
                data: &self.cfg.rx_buf[ds..ds + dl],
            };
            if let Some(h) = self.data_fn.as_mut() {
                h(&frame);
            }
            if !self.pending {
                self.send_reply(None);
            }
        }

        self.dup_crc = fp;
    }

    /// 喂入一个字节，返回是否收齐一帧
    pub fn feed_byte(&mut self, b: u8) -> bool {
        match self.rx_byte(b) {
            Step::Frame => {
                self.handle_frame();
                self.rx_reset();
                true
            }
            Step::Fail => {
                self.emit_error(err::FRAME);
                false
            }
            Step::More => false,
        }
    }

    /// 喂入一段字节，返回完成的帧数
    pub fn feed(&mut self, bytes: &[u8]) -> u32 {
        let mut frames = 0;
        for &b in bytes {
            if self.feed_byte(b) {
                frames += 1;
            }
        }
        frames
    }

    /// 周期驱动（建议 1 ms）：超时重发 / 超时上报
    pub fn poll(&mut self, now_ms: u32) {
        self.tick_ms = now_ms;
        if !self.pending {
            return;
        }
        if !self.timer_valid {
            self.start_ms = now_ms;
            self.timer_ms = now_ms;
            self.timer_valid = true;
            return;
        }
        if now_ms.wrapping_sub(self.timer_ms) < self.cfg.timeout_ms {
            return;
        }
        if now_ms.wrapping_sub(self.start_ms) >= self.cfg.retry_budget_ms {
            self.pending = false;
            self.emit_error(err::TIMEOUT);
            return;
        }
        let len = self.tx_len;
        self.emit_tx(len);
        self.retry += 1;
        self.timer_ms = now_ms;
    }
}

/// 指令分发：有数据先找"指令+数据"表，无数据先找"纯指令"表，再互为退路。
/// 传表而不是 &mut Node，避免和"帧借用 rx_buf"冲突。
fn dispatch<'a>(
    cmds: &mut Vec<CmdBind<'a>>,
    cmd_datas: &mut Vec<CmdBind<'a>>,
    f: &Frame<'_>,
) -> (u8, Vec<u8>) {
    let (first, second) = if f.data.is_empty() {
        (cmds, cmd_datas)
    } else {
        (cmd_datas, cmds)
    };

    let mut resp = Response::default();
    match first.iter().position(|b| b.cmd == f.cmd) {
        Some(i) => (first[i].f)(f, &mut resp),
        None => match second.iter().position(|b| b.cmd == f.cmd) {
            Some(i) => (second[i].f)(f, &mut resp),
            None => resp.code = err::UNKNOWN_CMD, // 未绑定的指令号
        },
    }
    (resp.code, resp.data.to_vec())
}

/// 同号覆盖、否则追加
fn bind_into<'a, F>(tbl: &mut Vec<CmdBind<'a>>, cmd: u32, f: F)
where
    F: FnMut(&Frame<'_>, &mut Response<'_>) + 'a,
{
    let f: CmdFn<'a> = Box::new(f);
    if let Some(b) = tbl.iter_mut().find(|b| b.cmd == cmd) {
        b.f = f;
        return;
    }
    tbl.push(CmdBind { cmd, f });
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::{Cell, RefCell};
    use std::rc::Rc;

    #[derive(Clone)]
    struct Cap {
        buf: Rc<RefCell<Vec<u8>>>,
        cnt: Rc<Cell<u32>>,
    }

    impl Cap {
        fn new() -> Self {
            Self {
                buf: Rc::new(RefCell::new(Vec::new())),
                cnt: Rc::new(Cell::new(0)),
            }
        }
        fn bytes(&self) -> Vec<u8> {
            self.buf.borrow().clone()
        }
        fn count(&self) -> u32 {
            self.cnt.get()
        }
    }

    fn node<'a>(
        addr: u32,
        crc: bool,
        echo: bool,
        dedup: bool,
        tx: &'a mut [u8],
        rx: &'a mut [u8],
        dup: &'a mut [u8],
        cap: &Cap,
    ) -> Node<'a> {
        let mut cfg = Config::new(tx, rx);
        cfg.addr = addr;
        cfg.crc = crc;
        cfg.echo = echo;
        let b = cap.buf.clone();
        let c = cap.cnt.clone();
        cfg.write = Some(Box::new(move |bytes: &[u8]| {
            b.borrow_mut().extend_from_slice(bytes);
            c.set(c.get() + 1);
        }));
        if dedup {
            cfg.dup_buf = Some(dup);
        }
        Node::new(cfg).unwrap()
    }

    #[test]
    fn encode_point_to_point_echo() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);
        n.send_cmd(0, 5).unwrap();
        assert_eq!(cap.bytes(), vec![0xAF, 0x24, 0x05]);
    }

    #[test]
    fn encode_with_address() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(
            0x000001, false, true, false, &mut tx, &mut rx, &mut dup, &cap,
        );
        n.send_cmd(0xA5, 5).unwrap();
        assert_eq!(
            cap.bytes(),
            vec![0xAF, 0xB4, 0xA5, 0x00, 0x00, 0x01, 0x00, 0x00, 0x05]
        );
    }

    #[test]
    fn encode_cmd_with_crc_and_data() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, true, true, false, &mut tx, &mut rx, &mut dup, &cap);
        n.send_cmd_data(0, 5, &[0x00]).unwrap();
        assert_eq!(cap.bytes(), vec![0xAF, 0x65, 0x05, 0x01, 0x00, 0x45, 0xFF]);
    }

    #[test]
    fn encode_data_frame() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);
        n.send_data(0, &[1, 2, 3, 4]).unwrap();
        assert_eq!(cap.bytes(), vec![0xAF, 0x01, 0x04, 0x01, 0x02, 0x03, 0x04]);
    }

    #[test]
    fn decode_crc_ok_and_bad() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, true, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let errs = Rc::new(Cell::new(0u32));
        let e = errs.clone();
        n.bind_error(ERR_ANY, move |_| e.set(e.get() + 1));
        assert_eq!(n.feed(&[0xAF, 0x65, 0x05, 0x01, 0x00, 0x45, 0xFF]), 1);
        assert_eq!(errs.get(), 0);
        assert_eq!(n.feed(&[0xAF, 0x65, 0x05, 0x01, 0x00, 0x45, 0x00]), 0);
        assert_eq!(errs.get(), 1);
    }

    #[test]
    fn slave_echo_reply() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let cnt = Rc::new(Cell::new(0u32));
        let c = cnt.clone();
        n.bind_cmd(5, move |_req, resp| {
            c.set(c.get() + 1);
            resp.code = err::NONE;
        })
        .unwrap();
        n.feed(&[0xAF, 0x24, 0x05]);
        assert_eq!(cnt.get(), 1);
        assert_eq!(cap.bytes(), vec![0xAF, 0x25, 0x05, 0x01, 0x00]);
    }

    #[test]
    fn unbound_cmd_replies_unknown() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);
        n.bind_cmd(5, |_req, _resp| {}).unwrap();
        n.feed(&[0xAF, 0x24, 0x07]);
        assert_eq!(cap.bytes(), vec![0xAF, 0x25, 0x07, 0x01, 0x01]);
    }

    #[test]
    fn cmd_data_binding() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let len = Rc::new(Cell::new(0usize));
        let l = len.clone();
        n.bind_cmd_data(10, move |req, resp| {
            l.set(req.data.len());
            resp.code = err::NONE;
        })
        .unwrap();
        n.feed(&[0xAF, 0x25, 0x0A, 0x02, 0xAA, 0xBB]);
        assert_eq!(len.get(), 2);
        assert_eq!(cap.bytes(), vec![0xAF, 0x25, 0x0A, 0x01, 0x00]);
    }

    #[test]
    fn cmd_table_fallback() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let cnt = Rc::new(Cell::new(0u32));
        let c = cnt.clone();
        n.bind_cmd(11, move |_req, resp| {
            c.set(c.get() + 1);
            resp.code = err::NONE;
        })
        .unwrap();
        n.feed(&[0xAF, 0x25, 0x0B, 0x01, 0x01]);
        assert_eq!(cnt.get(), 1);
    }

    #[test]
    fn per_binding_capture() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let a = Rc::new(Cell::new(0u32));
        let b = Rc::new(Cell::new(0u32));
        let (ca, cb) = (a.clone(), b.clone());
        n.bind_cmd(5, move |_req, resp| {
            ca.set(ca.get() + 1);
            resp.code = err::NONE;
        })
        .unwrap();
        n.bind_cmd(6, move |_req, resp| {
            cb.set(cb.get() + 1);
            resp.code = err::NONE;
        })
        .unwrap();
        n.feed(&[0xAF, 0x04, 0x05]);
        assert_eq!((a.get(), b.get()), (1, 0));
        n.feed(&[0xAF, 0x04, 0x06]);
        assert_eq!((a.get(), b.get()), (1, 1));
    }

    #[test]
    fn data_binding_without_cmd() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let len = Rc::new(Cell::new(0usize));
        let l = len.clone();
        n.bind_data(move |f| l.set(f.data.len()));
        n.feed(&[0xAF, 0x01, 0x04, 0x01, 0x02, 0x03, 0x04]);
        assert_eq!(len.get(), 4);
        assert_eq!(cap.bytes(), vec![0xAF, 0x08, 0x4F, 0x4B]);
    }

    #[test]
    fn error_by_code_and_fallback() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, true, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let f = Rc::new(Cell::new(0u32));
        let a = Rc::new(Cell::new(0u32));
        let (cf, ca) = (f.clone(), a.clone());
        n.bind_error(err::FRAME, move |_| cf.set(cf.get() + 1));
        n.bind_error(ERR_ANY, move |_| ca.set(ca.get() + 1));

        n.send_cmd(0, 5).unwrap();
        for t in 0..=60 {
            n.poll(t);
        }
        assert_eq!(f.get(), 0);
        assert_eq!(a.get(), 1);

        n.feed(&[0xAF, 0x65, 0x05, 0x01, 0x00, 0x45, 0x00]);
        assert_eq!(f.get(), 1);
        assert_eq!(a.get(), 1);
    }

    #[test]
    fn slave_legacy_error_reply() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, false, false, &mut tx, &mut rx, &mut dup, &cap);
        n.bind_cmd(7, |_req, resp| resp.code = err::BUSY).unwrap();
        n.feed(&[0xAF, 0x04, 0x07]);
        assert_eq!(cap.bytes(), vec![0xAF, 0x09, 0x45, 0x52, 0x01, 0x03]);
    }

    #[test]
    fn address_filter_silent() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(
            0x000001, false, true, false, &mut tx, &mut rx, &mut dup, &cap,
        );
        n.bind_cmd(5, |_req, _resp| {}).unwrap();
        n.feed(&[0xAF, 0xB4, 0xA5, 0x00, 0x00, 0x01, 0x00, 0x00, 0x05]);
        assert_eq!(cap.count(), 0);
    }

    #[test]
    fn reply_pairing() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let cnt = Rc::new(Cell::new(0u32));
        let c = cnt.clone();
        n.bind_reply(move |_f| c.set(c.get() + 1));
        n.send_cmd(0, 5).unwrap();
        assert!(n.busy());
        n.feed(&[0xAF, 0x25, 0x05, 0x01, 0x00]);
        assert_eq!(cnt.get(), 1);
        assert!(!n.busy());
    }

    #[test]
    fn retry_then_timeout() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let got = Rc::new(Cell::new(0u8));
        let g = got.clone();
        n.bind_error(err::TIMEOUT, move |code| g.set(code));
        n.send_cmd(0, 5).unwrap();
        for t in 0..=60 {
            n.poll(t);
        }
        assert_eq!(cap.count(), 5);
        assert_eq!(got.get(), err::TIMEOUT);
        assert!(!n.busy());
    }

    #[test]
    fn dedup_window() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, true, &mut tx, &mut rx, &mut dup, &cap);
        let cnt = Rc::new(Cell::new(0u32));
        let c = cnt.clone();
        n.bind_cmd(5, move |_req, resp| {
            c.set(c.get() + 1);
            resp.code = err::NONE;
        })
        .unwrap();
        n.poll(100);
        n.feed(&[0xAF, 0x24, 0x05]);
        n.feed(&[0xAF, 0x24, 0x05]);
        assert_eq!(cnt.get(), 1);
        assert_eq!(cap.count(), 2);
    }

    #[test]
    fn two_frames_in_one_feed() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);
        assert_eq!(n.feed(&[0xAF, 0x00, 0xAF, 0x00]), 2);
    }
}
