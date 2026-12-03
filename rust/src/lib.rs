//! FCCF v0.4 协议实现（Rust）
//!
//! 与 C 版（`c/src/fccf.c`）、Zig 版（`zig/fccf.zig`）行为一致：可变长控制字节、
//! 2 字节地址、指令回显、长度字段 4 字节时用 CRC32-ISO-HDLC（否则 CRC16-Modbus）、
//! 10 ms 单轮超时 / 50 ms 事务预算、从机去重。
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
pub const ADDR_BYTES: usize = 2;

pub const CTRL_M_S: u8 = 0x80;
pub const CTRL_CRC: u8 = 0x40;
pub const CTRL_ECHO: u8 = 0x20;
pub const CTRL_ADDR_EN: u8 = 0x10;
pub const USER_POS: u8 = 2;
pub const LEN_POS: u8 = 0;

pub const TIMEOUT_MS: u32 = 10;
pub const RETRY_BUDGET_MS: u32 = 50;
pub const DEDUP_MS: u32 = RETRY_BUDGET_MS + TIMEOUT_MS;

/// 抗干扰参数：半帧静默超时 / 单个坏帧内的重同步次数上限 / 缓冲最小值
pub const FRAME_IDLE_MS: u32 = 100;
pub const RESYNC_TRIES: u32 = 4;
pub const RX_MIN: usize = 4;
pub const TX_MIN: usize = 6;

pub const ADDR_NONE: u32 = 0x0000;
pub const ADDR_MAX: u32 = 0xFFFE;
pub const ADDR_RESERVED: u32 = 0xFFFF;

/// 帧尾校验宽度：长度字段 4 字节 -> 4 字节 CRC32，否则 2 字节 CRC16
pub const CRC16_BYTES: usize = 2;
pub const CRC32_BYTES: usize = 4;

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

// ---------------- 功能裁剪（Cargo features）----------------
// 由 Cargo.toml 的 [features] 决定；关闭时发送侧降级、接收侧报 err::UNSUPPORTED。
const FEAT_ADDR: bool = cfg!(feature = "feat-addr");
const FEAT_SRC: bool = cfg!(feature = "feat-src");
const FEAT_ECHO: bool = cfg!(feature = "feat-echo");
const FEAT_CRC16: bool = cfg!(feature = "feat-crc16");
const FEAT_CRC32: bool = cfg!(feature = "feat-crc32");
const FEAT_LONG: bool = cfg!(feature = "feat-long");

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    BadArg,
    NoSpace,
    Busy,
    NoWrite,
    Disabled, // 请求了被裁剪掉的功能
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

/// 抗干扰统计：只增不减。`bad`/`drop` 长时间不涨说明线路干净。
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    pub frames: u32, // 成功收齐的帧
    pub bad: u32,    // 结构或 CRC 错误被丢弃的候选帧
    pub drop: u32,   // 超长(声明长度超出接收缓冲) / 半帧静默超时
    pub resync: u32, // 坏帧内部重新找到帧头的次数
    pub unsupported: u32, // 收到被裁剪功能控制位而丢弃的帧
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
    /// 严格模式：只接受控制字节带 CRC 的帧（需 `crc = true`）。
    /// 噪声里 0xAF 后跟一个 crc 位为 0 的控制字节就可能凑成"合法"短帧，
    /// 这是误启动的主要来源；打开后误判概率降到 1/65536 每帧头。
    pub require_crc: bool,
    pub timeout_ms: u32,
    pub retry_budget_ms: u32,
    /// 半帧静默超时，0 = 关闭
    pub frame_idle_ms: u32,
    /// 坏帧内最多重同步几次（从坏帧字节里找 0xAF 救出真帧），0 = 关闭救帧
    pub resync_tries: u32,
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
    Over,
    Unsupported,
}

/// CRC16-Modbus，返回标准 CRC 寄存器值（与 C 版 ModBusCRC16 一致）。
/// 协议所有多字节字段小端，编码时按低字节先写，故帧尾 CRC 也是低字节先发。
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
    crc
}

/// CRC-32/ISO-HDLC（zlib 兼容）：poly 0xEDB88320（反射），init/xorout 0xFFFFFFFF。
/// 与 C 版 Crc32ISOHDLC 一致："123456789" -> 0xCBF43926。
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

/// 帧尾校验字节数（入参为长度字段实际字节数）
fn crc_bytes(len_size: usize) -> usize {
    if len_size == 4 { CRC32_BYTES } else { CRC16_BYTES }
}

/// 发送侧可用校验字节数：被裁剪的校验模式降级为 0
fn tx_crc_bytes(ls: usize) -> usize {
    if ls == 4 {
        if FEAT_CRC32 && FEAT_LONG { CRC32_BYTES } else { 0 }
    } else if FEAT_CRC16 {
        CRC16_BYTES
    } else {
        0
    }
}

/// 去重指纹：按编译进去的校验函数选，都不在时用 FNV-1a
fn frame_fp(data: &[u8]) -> u32 {
    if FEAT_CRC32 {
        crc32(data)
    } else if FEAT_CRC16 {
        crc16(data) as u32
    } else {
        let mut h = 2166136261u32;
        for &b in data {
            h ^= b as u32;
            h = h.wrapping_mul(16777619);
        }
        h
    }
}

/// 控制字是否触碰被裁剪掉的功能
fn unsupported_feature(cb: u8) -> bool {
    let ls = width_bytes(((cb & 3) >> LEN_POS) as u32) as usize;
    if !FEAT_ADDR && cb & CTRL_ADDR_EN != 0 { return true; }
    if !FEAT_SRC && cb & CTRL_M_S != 0 { return true; }
    if !FEAT_ECHO && cb & CTRL_ECHO != 0 { return true; }
    if !FEAT_LONG && ls == 4 { return true; }
    if cb & CTRL_CRC != 0 {
        if ls == 4 && !FEAT_CRC32 { return true; }
        if ls != 4 && !FEAT_CRC16 { return true; }
    }
    false
}

fn put_le(buf: &mut [u8], v: u32, nbytes: usize) {
    for i in 0..nbytes {
        buf[i] = (v >> (8 * i)) as u8;
    }
}

/// 已收到 `bytes` 这个前缀时，整帧一共该有多少字节（含帧头与 CRC）。
/// 信息还不够（长度域都没收全）、帧头不对、或字段非法时返回 `None`。
///
/// 纯函数，不读也不改 `Node` 的解析状态——USART 中断靠它判断"这帧收完了"。
/// 规则与 encode/decode 完全一致：多字节字段小端，ctrl 的宽度编码决定字段大小。
/// 注意：不做 CRC 校验，也不判断是否发给本机。
pub fn frame_len(bytes: &[u8]) -> Option<usize> {
    if bytes.len() < 2 || bytes[0] != HEAD_FLAG {
        return None;
    }
    let cb = bytes[1];
    if unsupported_feature(cb) {
        return None;
    }
    let us = width_bytes(((cb & (3 << USER_POS)) >> USER_POS) as u32) as usize;
    let ls = width_bytes(((cb & (3 << LEN_POS)) >> LEN_POS) as u32) as usize;

    let mut need = 2usize;
    if cb & CTRL_ADDR_EN != 0 {
        need += ADDR_BYTES;
    }
    if cb & CTRL_M_S != 0 {
        need += ADDR_BYTES;
    }
    need += us; // 指令字段

    if bytes.len() < need + ls {
        return None; // 长度域还没收全，算不出来
    }

    let mut ulen = 0usize;
    for i in 0..ls {
        ulen |= (bytes[need + i] as usize) << (8 * i);
    }

    // 长度域最大 4 字节：32 位平台上累加可能溢出 -> 视为非法
    need = need.checked_add(ls)?.checked_add(ulen)?;

    if cb & CTRL_CRC != 0 {
        need += crc_bytes(ls);
    }
    // 与 C 版 int 返回值对齐：超过 int32 可表达的帧视为非法
    if need > 0x7FFF_FFFF {
        return None;
    }
    Some(need)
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
    // TX 降级：被裁剪的功能不生成对应控制位/字段
    let eff_addr = addr_en && FEAT_ADDR;
    let eff_src = with_src && FEAT_SRC;
    let eff_echo = echo && FEAT_ECHO;
    let ulen = data.len() + usize::from(prefix.is_some());
    let uc = width_code(cmd);
    let lc = width_code(ulen as u32);
    let us = width_bytes(uc) as usize;
    let ls = width_bytes(lc) as usize;
    if !FEAT_LONG && ls == 4 {
        return Err(Error::Disabled);
    }
    let crc_n = if crc { tx_crc_bytes(ls) } else { 0 };
    let total = 2
        + if eff_addr { ADDR_BYTES } else { 0 }
        + if eff_src { ADDR_BYTES } else { 0 }
        + us
        + ls
        + ulen
        + crc_n;
    if total > tx.len() {
        return Err(Error::NoSpace);
    }

    let mut ctrl = 0u8;
    if eff_src {
        ctrl |= CTRL_M_S;
    }
    if crc_n != 0 {
        ctrl |= CTRL_CRC;
    }
    if eff_echo && cmd != 0 {
        ctrl |= CTRL_ECHO;
    }
    if eff_addr {
        ctrl |= CTRL_ADDR_EN;
    }
    ctrl |= (uc as u8) << USER_POS;
    ctrl |= (lc as u8) << LEN_POS;

    let mut i = 0usize;
    tx[i] = HEAD_FLAG;
    i += 1;
    tx[i] = ctrl;
    i += 1;
    if eff_addr {
        put_le(&mut tx[i..], dst, ADDR_BYTES);
        i += ADDR_BYTES;
    }
    if eff_src {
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
    if crc_n != 0 {
        // 覆盖范围：校验字段之前的全部字节
        let c = if ls == 4 {
            crc32(&tx[..i])
        } else {
            crc16(&tx[..i]) as u32
        };
        put_le(&mut tx[i..], c, crc_n);
        i += crc_n;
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
    dup_crc: u32,
    dup_tick: u32,
    dup_len: usize,

    rx_dirty: bool,
    last_rx_ms: u32,
    stat: Stats,

    // 接收处理绑定
    cmds: Vec<CmdBind<'a>>,
    cmd_datas: Vec<CmdBind<'a>>,
    data_fn: Option<DataFn<'a>>,
    reply_fn: Option<ReplyFn<'a>>,
    errs: Vec<(u8, ErrorFn<'a>)>,
}

impl<'a> Node<'a> {
    pub fn new(mut cfg: Config<'a>) -> Result<Self> {
        // 缓冲连最短的帧都装不下就不让构造，免得后面出半初始化的实例
        if cfg.tx_buf.len() < TX_MIN || cfg.rx_buf.len() < RX_MIN {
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
        if !FEAT_CRC16 && !FEAT_CRC32 {
            cfg.crc = false; // 两种校验都被裁剪
        }
        if !cfg.crc {
            cfg.require_crc = false; // 本机不校验时严格模式无从谈起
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
            rx_dirty: false,
            last_rx_ms: 0,
            stat: Stats::default(),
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

    /// 当前接收帧期望的校验字节数（0 = 无校验）
    fn rx_crc_bytes(&self) -> usize {
        if self.ctrl & CTRL_CRC != 0 {
            crc_bytes(self.len_size as usize)
        } else {
            0
        }
    }

    fn go_crc(&mut self) {
        if self.ctrl & CTRL_CRC != 0 {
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
            // 装不下：这一帧作废。need 此时已是 0，状态若留在 Len/User，
            // 下一字节会做 8*(width-0)=32 位移（debug 直接 panic）。
            // 退回 Head 但保留 pos，让 rx_resync 仍能扫描已收字节。
            self.st = State::Head;
            return false;
        }
        if self.data_len > 0 {
            self.data_start = self.pos;
            self.st = State::Data;
            self.need = self.data_len;
        } else {
            self.go_crc();
        }
        true
    }

    fn go_len(&mut self) -> bool {
        if self.len_size > 0 {
            self.st = State::Len;
            self.need = self.len_size;
            self.value = 0;
            return true;
        }
        self.data_len = 0;
        self.go_data()
    }

    fn go_user(&mut self) -> bool {
        if self.user_size > 0 {
            self.st = State::User;
            self.need = self.user_size;
            self.value = 0;
            return true;
        }
        self.cmd = 0;
        self.go_len() // data_len 为 0，但仍可能放不下帧尾 CRC
    }

    fn go_src(&mut self) -> bool {
        if self.ctrl & CTRL_M_S != 0 {
            self.st = State::Src;
            self.need = ADDR_BYTES as u32;
            self.value = 0;
            return true;
        }
        self.src = 0;
        self.go_user()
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
            return Step::Over;
        }
        self.cfg.rx_buf[self.pos] = b;
        self.pos += 1;

        // 自检：除 Ctrl（此时 need 未赋值）外，进入字段状态时 need 必须 >= 1，
        // 否则 8*(width-need) 会超出移位宽度。正常不可达；到了就丢弃重同步。
        if self.st != State::Ctrl && self.need == 0 {
            self.st = State::Head;
            return Step::Fail;
        }

        match self.st {
            State::Ctrl => {
                // 空控制字：地址/指令/长度/校验/回显全关，承载零信息，按噪声丢弃
                if b == 0 {
                    self.rx_reset();
                    return Step::More;
                }
                // 功能裁剪：控制字请求了关闭的功能 -> 不支持，直接丢弃
                if unsupported_feature(b) {
                    self.rx_reset();
                    return Step::Unsupported;
                }
                // 严格模式：无校验的候选帧一律不认
                if self.cfg.require_crc && b & CTRL_CRC == 0 {
                    return Step::Fail;
                }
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
                } else if !self.go_src() {
                    return Step::Over; // 整帧放不下接收缓冲
                }
            }
            State::Dst => {
                self.value |= (b as u32) << (8 * (ADDR_BYTES as u32 - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.dst = self.value;
                    if !self.go_src() {
                        return Step::Over;
                    }
                }
            }
            State::Src => {
                self.value |= (b as u32) << (8 * (ADDR_BYTES as u32 - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.src = self.value;
                    if !self.go_user() {
                        return Step::Over;
                    }
                }
            }
            State::User => {
                self.value |= (b as u32) << (8 * (self.user_size - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.cmd = self.value;
                    if !self.go_len() {
                        return Step::Over;
                    }
                }
            }
            State::Len => {
                self.value |= (b as u32) << (8 * (self.len_size - self.need));
                self.need -= 1;
                if self.need == 0 {
                    self.data_len = self.value;
                    if !self.go_data() {
                        return Step::Over; // 声明的长度超出接收缓冲
                    }
                }
            }
            State::Data => {
                self.need -= 1;
                if self.need == 0 {
                    self.go_crc();
                }
            }
            State::Crc => {
                let width = self.rx_crc_bytes();
                self.value |= (b as u32) << (8 * (width as u32 - self.need));
                self.need -= 1;
                if self.need == 0 {
                    let end = self.pos - width; // 校验字段之前的所有字节
                    let ok = if width == CRC32_BYTES {
                        crc32(&self.cfg.rx_buf[..end]) == self.value
                    } else {
                        crc16(&self.cfg.rx_buf[..end]) == self.value as u16
                    };
                    if !ok {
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

    /// 坏帧重同步：噪声可能把一帧切开，坏帧的字节里往往藏着真正的帧头。
    /// 从当前帧头之后找下一个 0xAF 重放一遍，救出嵌在里面的合法帧。
    /// 重放次数有上限；源区间在写指针之后，边读边写不会自我覆盖。
    fn rx_resync(&mut self) -> u32 {
        let mut end = self.pos;
        let mut tries = 0u32;

        while tries < self.cfg.resync_tries && end >= 2 {
            tries += 1;
            let mut start = 0usize;
            for k in 1..end {
                if self.cfg.rx_buf[k] == HEAD_FLAG {
                    start = k;
                    break;
                }
            }
            if start == 0 {
                break;
            }

            self.rx_reset();
            let mut r = Step::More;
            for k in start..end {
                let b = self.cfg.rx_buf[k];
                r = self.rx_byte(b);
                if r != Step::More {
                    break;
                }
            }
            self.stat.resync += 1;

            match r {
                Step::Frame => {
                    // 夹在坏帧里的合法帧
                    self.handle_frame();
                    self.rx_reset();
                    self.stat.frames += 1;
                    return 1;
                }
                Step::More => return 0, // 半帧：留着等后续字节，静默超时兜底
                _ => end = self.pos,    // 又坏一次，用更短的前缀再试
            }
        }

        self.rx_reset();
        0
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

        let crc_len = self.pos - self.rx_crc_bytes();
        let fp = frame_fp(&self.cfg.rx_buf[..crc_len]); // 去重指纹，与帧校验宽度无关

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
                if s == Step::Over {
                    self.stat.drop += 1;
                } else {
                    self.stat.bad += 1;
                }
                let rescued = self.rx_resync();
                self.emit_error(err::FRAME);
                rescued > 0
            }
        }
    }

    /// 喂入一段字节，返回完成的帧数
    pub fn feed(&mut self, bytes: &[u8]) -> u32 {
        let mut frames = 0u32;
        let mut reported = false;
        if !bytes.is_empty() {
            self.rx_dirty = true;
        }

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
                    if !reported {
                        reported = true;
                        self.emit_error(err::UNSUPPORTED);
                    }
                }
                s => {
                    if s == Step::Over {
                        self.stat.drop += 1;
                    } else {
                        self.stat.bad += 1;
                    }
                    frames += self.rx_resync();
                    // 一段噪声只上报一次，避免抖动的线路把上层回调刷爆
                    if !reported {
                        reported = true;
                        self.emit_error(err::FRAME);
                    }
                }
            }
        }
        frames
    }

    /// 周期驱动（建议 1 ms）：超时重发 / 超时上报 / 半帧静默丢弃
    pub fn poll(&mut self, now_ms: u32) {
        self.tick_ms = now_ms;

        // 静默计时：以"最后一批字节之后的第一次 poll"为起点
        if self.rx_dirty {
            self.last_rx_ms = now_ms;
            self.rx_dirty = false;
        }
        if self.st != State::Head
            && self.cfg.frame_idle_ms != 0
            && now_ms.wrapping_sub(self.last_rx_ms) >= self.cfg.frame_idle_ms
        {
            self.rx_reset();
            self.stat.drop += 1;
        }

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

    /// 抗干扰统计快照
    pub fn stats(&self) -> Stats {
        self.stat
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
            0x0001, false, true, false, &mut tx, &mut rx, &mut dup, &cap,
        );
        n.send_cmd(0xA5, 5).unwrap();
        assert_eq!(
            cap.bytes(),
            vec![0xAF, 0xB4, 0xA5, 0x00, 0x01, 0x00, 0x05]
        );
    }

    #[test]
    fn encode_cmd_with_crc_and_data() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, true, true, false, &mut tx, &mut rx, &mut dup, &cap);
        n.send_cmd_data(0, 5, &[0x00]).unwrap();
        assert_eq!(cap.bytes(), vec![0xAF, 0x65, 0x05, 0x01, 0x00, 0xFF, 0x45]);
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
        assert_eq!(n.feed(&[0xAF, 0x65, 0x05, 0x01, 0x00, 0xFF, 0x45]), 1);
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
        assert_eq!(n.feed(&[0xAF, 0x24, 0x05, 0xAF, 0x24, 0x05]), 2);
    }

    #[test]
    fn frame_len_vectors() {
        // 与 C / Zig 版同一组向量
        assert_eq!(frame_len(&[0xAF, 0x24, 0x05]), Some(3));
        assert_eq!(frame_len(&[0xAF, 0x25, 0x05, 0x01, 0x00]), Some(5));
        assert_eq!(
            frame_len(&[0xAF, 0x65, 0x05, 0x01, 0x00, 0xFF, 0x45]),
            Some(7)
        );
        assert_eq!(
            frame_len(&[0xAF, 0xB4, 0xA5, 0x00, 0x01, 0x00, 0x05]),
            Some(7)
        );
        assert_eq!(
            frame_len(&[0xAF, 0x01, 0x04, 0x01, 0x02, 0x03, 0x04]),
            Some(7)
        );
    }

    #[test]
    fn frame_len_rejects_incomplete_or_bad() {
        assert_eq!(frame_len(&[]), None);
        assert_eq!(frame_len(&[0xAF]), None);
        assert_eq!(frame_len(&[0xAE, 0x24, 0x05]), None);
        assert_eq!(frame_len(&[0xAF, 0x44]), None); // 声明指令域但没收全
        assert_eq!(frame_len(&[0xAF, 0x41]), None); // 声明长度域但没收全
                                                    // 4 字节长度域全 FF -> 累加溢出, 视为非法
        assert_eq!(frame_len(&[0xAF, 0x07, 0x01, 0xFF, 0xFF, 0xFF, 0xFF]), None);
    }

    #[test]
    fn frame_len_before_data_arrives() {
        // 1 字节指令 + 1 字节长度=255: 数据一个都没到, 目标长度已确定
        assert_eq!(frame_len(&[0xAF, 0x05, 0x01, 0xFF]), Some(259));
    }

    #[test]
    fn frame_len_matches_encoder() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(
            0x0000A5, true, true, false, &mut tx, &mut rx, &mut dup, &cap,
        );
        n.send_cmd(0x000001, 5).unwrap();
        let sent = cap.bytes();
        // 每个前缀: 要么 None, 要么等于完整帧长
        for k in 0..sent.len() {
            if let Some(len) = frame_len(&sent[..k]) {
                assert_eq!(len, sent.len(), "prefix {k}");
            }
        }
        assert_eq!(frame_len(&sent), Some(sent.len()));
    }

    // ---- 抗干扰 / 健壮性：无关数据既不能误开帧，也不能吞掉真帧 ----

    /// 严格模式节点：只接受带 CRC 的帧
    fn node_strict<'a>(tx: &'a mut [u8], rx: &'a mut [u8], cap: &Cap) -> Node<'a> {
        let mut cfg = Config::new(tx, rx);
        cfg.crc = true;
        cfg.echo = true;
        cfg.require_crc = true;
        let b = cap.buf.clone();
        let c = cap.cnt.clone();
        cfg.write = Some(Box::new(move |bytes: &[u8]| {
            b.borrow_mut().extend_from_slice(bytes);
            c.set(c.get() + 1);
        }));
        Node::new(cfg).unwrap()
    }

    #[test]
    fn strict_mode_rejects_frames_without_crc() {
        let cap = Cap::new();
        let (mut tx, mut rx) = ([0u8; 64], [0u8; 64]);
        let mut n = node_strict(&mut tx, &mut rx, &cap);
        let cnt = Rc::new(Cell::new(0u32));
        let c = cnt.clone();
        n.bind_cmd(5, move |_req, resp| {
            c.set(c.get() + 1);
            resp.code = err::NONE;
        })
        .unwrap();

        assert_eq!(n.feed(&[0xAF, 0x24, 0x05]), 0); // 无 CRC -> 拒
        assert_eq!(cnt.get(), 0);
        assert_eq!(cap.count(), 0);
        assert_eq!(n.feed(&[0xAF, 0x65, 0x05, 0x01, 0x00, 0xFF, 0x45]), 1);
        assert_eq!(cnt.get(), 1);
    }

    #[test]
    fn resync_rescues_frame_inside_bad_frame() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, true, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let cnt = Rc::new(Cell::new(0u32));
        let c = cnt.clone();
        n.bind_cmd(5, move |_req, resp| {
            c.set(c.get() + 1);
            resp.code = err::NONE;
        })
        .unwrap();

        // 外层假帧 + 内嵌真帧 AF 24 05 + 坏 CRC
        let inp = [
            0xAF, 0x65, 0x05, 0x05, 0xAF, 0x24, 0x05, 0xAA, 0xBB, 0x00, 0x00,
        ];
        assert_eq!(n.feed(&inp), 1);
        assert_eq!(cnt.get(), 1);
        assert_eq!(cap.bytes(), vec![0xAF, 0x65, 0x05, 0x01, 0x00, 0xFF, 0x45]);
    }

    #[test]
    fn oversized_length_does_not_swallow_next_frame() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, true, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let cnt = Rc::new(Cell::new(0u32));
        let c = cnt.clone();
        n.bind_cmd(5, move |_req, resp| {
            c.set(c.get() + 1);
            resp.code = err::NONE;
        })
        .unwrap();

        // ctrl=0x05 声明 255 字节数据(缓冲只有 64)，紧跟一个真帧
        assert_eq!(n.feed(&[0xAF, 0x05, 0x05, 0xFF, 0xAF, 0x24, 0x05]), 1);
        assert_eq!(cnt.get(), 1);
        assert_eq!(n.stats().drop, 1);
    }

    #[test]
    fn noise_4kb_no_false_start() {
        let cap = Cap::new();
        let (mut tx, mut rx) = ([0u8; 64], [0u8; 64]);
        let mut n = node_strict(&mut tx, &mut rx, &cap);
        let cnt = Rc::new(Cell::new(0u32));
        let c = cnt.clone();
        n.bind_cmd(5, move |_req, resp| {
            c.set(c.get() + 1);
            resp.code = err::NONE;
        })
        .unwrap();

        let mut seed: u32 = 0x1234_5678;
        let mut got = 0u32;
        for k in 0..128u32 {
            let mut chunk = [0u8; 32];
            for p in chunk.iter_mut() {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                *p = (seed >> 16) as u8;
            }
            got += n.feed(&chunk);
            n.poll(k);
        }
        assert_eq!(got, 0);
        assert_eq!(cnt.get(), 0);
        assert_eq!(cap.count(), 0);

        // 噪声之后状态仍然干净
        assert_eq!(n.feed(&[0xAF, 0x65, 0x05, 0x01, 0x00, 0xFF, 0x45]), 1);
        assert_eq!(cnt.get(), 1);
    }

    #[test]
    fn half_frame_dropped_after_idle() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let len = Rc::new(Cell::new(99usize));
        let l = len.clone();
        n.bind_cmd(5, move |req, resp| {
            l.set(req.data.len());
            resp.code = err::NONE;
        })
        .unwrap();

        n.feed(&[0xAF, 0x25, 0x05, 0x01]); // 还差 1 字节数据
        n.poll(0);
        n.poll(50);
        assert_eq!(len.get(), 99);
        n.poll(101); // 静默超过 FRAME_IDLE_MS
        assert_eq!(n.stats().drop, 1);

        assert_eq!(n.feed(&[0xAF, 0x24, 0x05]), 1);
        assert_eq!(len.get(), 0); // 没有被残帧污染成"带 1 字节数据"
    }

    #[test]
    fn noise_reports_single_frame_error() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, true, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let errs = Rc::new(Cell::new(0u32));
        let e = errs.clone();
        n.bind_error(err::FRAME, move |_| e.set(e.get() + 1));

        let mut junk = [0u8; 150];
        let mut p = 0usize;
        for _ in 0..10 {
            junk[p..p + 4].copy_from_slice(&[0xAF, 0x65, 0x05, 0x09]);
            p += 4;
            for j in 0..9u8 {
                junk[p] = j + 1;
                p += 1;
            }
            junk[p..p + 2].copy_from_slice(&[0x00, 0x00]);
            p += 2;
        }
        assert_eq!(p, 150);
        assert_eq!(n.feed(&junk), 0);
        assert_eq!(errs.get(), 1);
        let st = n.stats();
        assert_eq!((st.bad, st.resync, st.frames), (10, 0, 0));
    }

    #[test]
    fn init_rejects_tiny_buffers() {
        let cap = Cap::new();
        let (mut tx, mut rx) = ([0u8; 2], [0u8; 2]);
        let mut cfg = Config::new(&mut tx, &mut rx);
        let b = cap.buf.clone();
        cfg.write = Some(Box::new(move |bytes: &[u8]| {
            b.borrow_mut().extend_from_slice(bytes)
        }));
        assert!(matches!(Node::new(cfg), Err(Error::BadArg)));
    }

    // ---- 空控制字与重同步开关 ----

    #[test]
    fn empty_ctrl_is_silent() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, false, true, false, &mut tx, &mut rx, &mut dup, &cap);

        let cmds = Rc::new(Cell::new(0u32));
        let datas = Rc::new(Cell::new(0u32));
        let errs = Rc::new(Cell::new(0u32));
        let c = cmds.clone();
        n.bind_cmd(5, move |_req, resp| {
            c.set(c.get() + 1);
            resp.code = err::NONE;
        })
        .unwrap();
        let d = datas.clone();
        n.bind_data(move |_| d.set(d.get() + 1));
        let e = errs.clone();
        n.bind_error(ERR_ANY, move |_| e.set(e.get() + 1));

        // AF 00：地址/指令/长度/校验/回显全关 -> 静默丢弃
        assert_eq!(n.feed(&[0xAF, 0x00]), 0);
        assert_eq!((cmds.get(), datas.get(), errs.get()), (0, 0, 0));
        assert_eq!(cap.count(), 0); // 不回任何应答
        let st = n.stats();
        assert_eq!((st.frames, st.bad, st.drop), (0, 0, 0));

        // 丢完空控制字，紧跟的真帧照收
        assert_eq!(n.feed(&[0xAF, 0x00, 0xAF, 0x24, 0x05]), 1);
        assert_eq!(cmds.get(), 1);
    }

    #[test]
    fn empty_ctrl_is_silent_in_strict_mode() {
        let cap = Cap::new();
        let (mut tx, mut rx) = ([0u8; 64], [0u8; 64]);
        let mut n = node_strict(&mut tx, &mut rx, &cap);
        let errs = Rc::new(Cell::new(0u32));
        let e = errs.clone();
        n.bind_error(ERR_ANY, move |_| e.set(e.get() + 1));

        assert_eq!(n.feed(&[0xAF, 0x00]), 0);
        assert_eq!(errs.get(), 0); // 不升级成 FRAME 错
        assert_eq!(n.stats().bad, 0);
    }

    #[test]
    fn af_in_payload_does_not_split_frame() {
        let cap = Cap::new();
        let (mut tx, mut rx, mut dup) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut n = node(0, true, true, false, &mut tx, &mut rx, &mut dup, &cap);
        let payload = [0xAF, 0xAF, 0x24, 0x05, 0x00, 0xAF];
        n.send_cmd_data(0, 5, &payload).unwrap();
        let frame = cap.bytes();
        drop(n);

        // 换一个干净节点收这一帧：数据域里的 AF 只当数据
        let cap2 = Cap::new();
        let (mut tx2, mut rx2, mut dup2) = ([0u8; 64], [0u8; 64], [0u8; 64]);
        let mut m = node(0, true, true, false, &mut tx2, &mut rx2, &mut dup2, &cap2);
        let len = Rc::new(Cell::new(99usize));
        let l = len.clone();
        m.bind_cmd_data(5, move |req, resp| {
            l.set(req.data.len());
            resp.code = err::NONE;
        })
        .unwrap();

        assert_eq!(m.feed(&frame), 1); // 一整帧, 不是 3 帧
        assert_eq!(len.get(), payload.len());
    }

    #[test]
    fn resync_disabled_has_no_salvage() {
        let cap = Cap::new();
        let (mut tx, mut rx) = ([0u8; 64], [0u8; 64]);
        let mut cfg = Config::new(&mut tx, &mut rx);
        cfg.crc = true;
        cfg.echo = true;
        cfg.resync_tries = 0;
        let b = cap.buf.clone();
        let c = cap.cnt.clone();
        cfg.write = Some(Box::new(move |bytes: &[u8]| {
            b.borrow_mut().extend_from_slice(bytes);
            c.set(c.get() + 1);
        }));
        let mut n = Node::new(cfg).unwrap();

        let cmds = Rc::new(Cell::new(0u32));
        let cl = cmds.clone();
        n.bind_cmd(5, move |_req, resp| {
            cl.set(cl.get() + 1);
            resp.code = err::NONE;
        })
        .unwrap();
        let errs = Rc::new(Cell::new(0u32));
        let e = errs.clone();
        n.bind_error(err::FRAME, move |_| e.set(e.get() + 1));

        let inp = [
            0xAF, 0x65, 0x05, 0x05, 0xAF, 0x24, 0x05, 0xAA, 0xBB, 0x00, 0x00,
        ];
        assert_eq!(n.feed(&inp), 0);
        assert_eq!(cmds.get(), 0); // 不许凭数据里的 0xAF 起帧
        assert_eq!(errs.get(), 1); // 坏帧本身照报
    }

    #[test]
    fn crc_tail_not_fitting_invalidates_frame() {
        let cap = Cap::new();
        let (mut tx, mut rx) = ([0u8; 64], [0u8; 11]);
        let mut cfg = Config::new(&mut tx, &mut rx);
        cfg.crc = true;
        cfg.echo = true;
        let b = cap.buf.clone();
        let c = cap.cnt.clone();
        cfg.write = Some(Box::new(move |bytes: &[u8]| {
            b.borrow_mut().extend_from_slice(bytes);
            c.set(c.get() + 1);
        }));
        let mut n = Node::new(cfg).unwrap();

        let cmds = Rc::new(Cell::new(0u32));
        let cl = cmds.clone();
        n.bind_cmd(5, move |_req, resp| {
            cl.set(cl.get() + 1);
            resp.code = err::NONE;
        })
        .unwrap();

        // 1+1+2+2+4 = 10 字节头部，11 字节缓冲放不下 2 字节 CRC
        let bad = [0xAF, 0xDC, 1, 1, 1, 1, 5, 0, 0, 0, 0, 0, 0xAF, 0x24, 0x05];
        assert_eq!(n.feed(&bad), 1); // 残帧丢弃，后面的真帧照收
        assert_eq!(cmds.get(), 1);
        let st = n.stats();
        assert_eq!((st.drop, st.frames), (1, 1));
    }

    #[test]
    fn crc32_vectors() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32(&[0u8; 5]), 0xC622_F71D);
        assert_eq!(crc32(&[]), 0x0000_0000);
    }

    #[test]
    fn crc32_with_four_byte_length() {
        const PRE: usize = 2 + 1 + 4 + 65536; // 头+控制字 + 指令 + 4B 长度 + 数据
        const TOTAL: usize = PRE + 4;
        let src = vec![0x5Au8; 65536];
        let cap = Cap::new();
        let mut tx = vec![0u8; TOTAL + 16];
        let mut rx_send = vec![0u8; TOTAL + 16];
        let mut dup = [0u8; 8];
        let mut n = node(0, true, false, false, &mut tx, &mut rx_send, &mut dup, &cap);
        n.send_cmd_data(0, 5, &src).unwrap();

        let frame = cap.bytes();
        assert_eq!(frame.len(), TOTAL);
        assert_eq!(frame[1], 0x47); // CRC + 1B 指令 + 4B 长度
        assert_eq!(frame[2], 0x05);
        assert_eq!(frame[5], 0x01); // 65536 = 00 00 01 00
        assert_eq!(crc32(&frame[..PRE]), 0xB8B5_E6CC); // 覆盖校验字段前全部字节
        assert_eq!(&frame[PRE..PRE + 4], &[0xCC, 0xE6, 0xB5, 0xB8]); // 小端
        assert_eq!(frame_len(&frame[..7]), Some(TOTAL));
        assert_eq!(frame_len(&frame), Some(TOTAL));

        let cap2 = Cap::new();
        let mut tx2 = [0u8; 64];
        let mut rx_recv = vec![0u8; TOTAL + 16];
        let mut dup2 = [0u8; 8];
        let mut rx = node(0, true, false, false, &mut tx2, &mut rx_recv, &mut dup2, &cap2);
        let hits = Rc::new(Cell::new(0u32));
        let h = hits.clone();
        rx.bind_cmd_data(5, move |_f, _resp| h.set(h.get() + 1)).unwrap();
        assert_eq!(rx.feed(&frame), 1);
        assert_eq!(hits.get(), 1);

        let mut bad = frame.clone();
        bad[PRE] ^= 1;
        assert_eq!(rx.feed(&bad), 0);
        assert_eq!(hits.get(), 1);
    }

    // ---- 功能裁剪专项 ----
    #[test]
    fn trimming_unsupported_and_degrade() {
        let mut tx = [0u8; 64];
        let mut rx = [0u8; 64];
        let sent_ctrl = Rc::new(Cell::new(0u8));
        let sc = sent_ctrl.clone();
        let mut cfg = Config::new(&mut tx, &mut rx);
        cfg.write = Some(Box::new(move |b: &[u8]| sc.set(b.get(1).copied().unwrap_or(0))));
        let mut n = Node::new(cfg).unwrap();
        let errs = Rc::new(Cell::new(0u8));
        let e = errs.clone();
        n.bind_error(err::UNSUPPORTED, move |code| e.set(code));

        // 逐项检查：控制字触碰被裁功能 -> UNSUPPORTED
        let cases: &[(u8, &[u8], bool)] = &[
            (CTRL_ADDR_EN, &[0xAF, 0x14, 0xA5, 0x00, 0x05], !FEAT_ADDR),
            (CTRL_M_S, &[0xAF, 0x84, 0x05], !FEAT_SRC),
            (CTRL_ECHO, &[0xAF, 0x24, 0x05], !FEAT_ECHO),
        ];
        for &(_, frame, disabled) in cases {
            let before = n.stats().unsupported;
            n.feed(frame);
            if disabled {
                assert_eq!(errs.get(), err::UNSUPPORTED);
                assert_eq!(n.stats().unsupported, before + 1);
            } else {
                assert_eq!(n.stats().unsupported, before);
            }
        }

        // LONG 关闭：4 字节长度字段帧被拒，长数据发送返回 Disabled
        if !FEAT_LONG {
            let before = n.stats().unsupported;
            n.feed(&[0xAF, 0x47, 0x05, 0x01, 0x00, 0x00, 0x00, 0x5A,
                     0x57, 0x61, 0xF0, 0x71]);
            assert_eq!(n.stats().unsupported, before + 1);
            let big = vec![0x5Au8; 65536];
            assert_eq!(n.send_data(0, &big), Err(Error::Disabled));
        }

        // CRC16 关闭：带 CRC16 的短帧被拒，发送不置 CRC 位
        if !FEAT_CRC16 {
            let before = n.stats().unsupported;
            n.feed(&[0xAF, 0x65, 0x05, 0x01, 0x00, 0xFF, 0x45]);
            assert_eq!(n.stats().unsupported, before + 1);
            n.send_cmd_data(0, 5, &[0x5A]).unwrap();
            assert_eq!(sent_ctrl.get() & CTRL_CRC, 0);
        }

        // 两种 CRC 都关：cfg.crc 被强制清零，发送无校验
        if !FEAT_CRC16 && !FEAT_CRC32 {
            n.abort();
            n.send_cmd(0, 5).unwrap();
            assert_eq!(sent_ctrl.get() & CTRL_CRC, 0);
        }
    }

}
