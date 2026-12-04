//! FCCF v0.11 协议实现：`AF 55` 双控制字节。
//!
//! 帧 = 帧头 + `proto_ctrl` + `cmd_ctrl` + [回传值] + [目标地址] + [源地址]
//!      + [user] + [长度] + [数据] + [CRC]
//!
//! **协议控制全程不变**：请求、成功应答、错误帧的 `proto_ctrl` 逐位相同。地址宽度是
//! 链路属性，改了它就是另一套帧结构，所以它放在 `proto_ctrl` 而不是命令空间。
//!
//! 命令身份是 `cmd_ctrl & CMD_KEY_MASK`（去掉 `err` 位）。`rw` 参与身份——读与写是两条
//! 命令；`user` 是随帧携带的定宽数据，不参与匹配，由处理函数自行解释。
//!
//! **分层**：业务代码只接触 `user` 与数据域。地址、回传值、控制字节、应答与错误帧都在
//! 本库内闭环；完整帧 [`Frame`] 只出现在 [`Config::on_raw_frame`] 钩子里，供桥接与诊断用。
//!
//! 拓扑：单主机 + 多从机。`addr_size=0` 为点对点直连；`m_s=0` 为单地址总线（地址是从机
//! 身份，不匹配静默丢弃）；`m_s=1` 为双地址交换模式（目标 + 源）。单地址总线强制串行
//! 事务，双地址交换模式由交换设备串行桥接，允许并行登记。
//!
//! 读模式（`rw=1`）：长度字段只声明"要读多少字节"，请求止于长度字段、不带数据；应答按
//! 实际字节数回填并携带数据。同一 `rw=1` 帧在主机侧是应答、在从机侧是请求，靠帧内容无法
//! 区分，所以需要 [`Config::role`] 显式声明，[`frame_len_ex`] 也需要方向参数。
//!
//! 回传值由本库从 0 自增分配（回绕 `0xFFFF`，跳过在途值），调用方既不给也拿不到；应答与
//! 错误帧原样回填请求里的值，事务按这个值认领。
//!
//! 错误消息同样由协议层闭环：处理函数返回错误码即可。错误帧固定 `cmd_ctrl`（`err=1`、
//! `rw` 继承、`user` 2 字节、无长度域），错误码放 `user`；主机按回传值配对，只触发本地
//! 错误回调，不进应答回调。错误帧不重传。

use core::fmt;

pub const HEAD1: u8 = 0xAF;
pub const HEAD2: u8 = 0x55;
pub const HEAD_BYTES: usize = 2;
pub const CTRL_BYTES: usize = 2;
pub const ADDR_RESERVED: u32 = 0xFFFF_FFFF;
pub const ADDR_MAX: u32 = 0xFFFF_FFFE;

pub const PROTO_M_S: u8 = 0x80;
pub const PROTO_CRC: u8 = 0x40;
pub const PROTO_ECHO: u8 = 0x20;
pub const PROTO_ADDR_POS: u8 = 3;
pub const PROTO_ADDR_MASK: u8 = 3 << PROTO_ADDR_POS;
pub const PROTO_RESERVED_MASK: u8 = 0x07;

pub const CMD_ERR: u8 = 0x80;
pub const CMD_RW: u8 = 0x40;
pub const CMD_USER_POS: u8 = 4;
pub const CMD_USER_MASK: u8 = 3 << CMD_USER_POS;
pub const CMD_LEN_POS: u8 = 2;
pub const CMD_LEN_MASK: u8 = 3 << CMD_LEN_POS;
pub const CMD_RESERVED_MASK: u8 = 0x03;
/// 命令身份：去掉 `err` 位后的 `cmd_ctrl`
pub const CMD_KEY_MASK: u8 = 0x7F;

pub const SIZE_NONE: u8 = 0;
pub const SIZE_1: u8 = 1;
pub const SIZE_2: u8 = 2;
pub const SIZE_4: u8 = 3;

/// 地址宽度的 `proto_ctrl` 片段，便于组合：
/// `send(0xA5, PROTO_ECHO | PROTO_A2, 0x10, 5, &[], 0)`
pub const PROTO_A1: u8 = SIZE_1 << PROTO_ADDR_POS;
pub const PROTO_A2: u8 = SIZE_2 << PROTO_ADDR_POS;
pub const PROTO_A4: u8 = SIZE_4 << PROTO_ADDR_POS;

pub const CRC16_BYTES: usize = 2;
pub const CRC32_BYTES: usize = 4;

pub const TIMEOUT_MS: u32 = 10;
pub const RETRY_BUDGET_MS: u32 = 50;
/// 首发 + 4 次重传，不超过 5 次
pub const TRIES_MAX: u32 = 5;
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

/// 协议错误码。`0x00` 是"成功"，`0xFF` 是错误绑定的兜底码。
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

/// 本地 API 返回值，与线上的协议错误码无关。🡒
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// 参数非法：控制位保留位非 0、宽度放不下、读写语义不符
    BadArg,
    /// 缓冲不够，或绑定表 / 事务表已满
    NoSpace,
    /// 单地址总线上已有在途事务（必须串行）
    Busy,
    /// 没有配置发送出口
    NoWrite,
    /// 请求了被编译期裁剪掉的功能
    Disabled,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let msg = match self {
            Self::BadArg => "参数非法",
            Self::NoSpace => "缓冲或槽位不足",
            Self::Busy => "已有在途事务",
            Self::NoWrite => "发送出口为空",
            Self::Disabled => "功能已被编译期裁剪",
        };
        f.write_str(msg)
    }
}

impl std::error::Error for Error {}

pub type Result<T> = core::result::Result<T, Error>;

/// 解码后的完整帧。**只出现在 [`Config::on_raw_frame`] 钩子里**：业务回调只收 `user`
/// 与数据域，地址、回传值、控制字节都不外露。
///
/// `len` 是长度字段的原值——读请求里它是"要读多少字节"的声明，不是 `data.len()`。
#[derive(Debug, Clone, Copy)]
pub struct Frame<'a> {
    pub proto_ctrl: u8,
    pub cmd_ctrl: u8,
    pub src: u32,
    pub dst: u32,
    pub user: u32,
    pub echo_value: u16,
    pub len: u32,
    pub data: &'a [u8],
}

impl Frame<'_> {
    /// `proto_ctrl` 是否带回传值
    pub fn has_echo(&self) -> bool {
        self.proto_ctrl & PROTO_ECHO != 0
    }

    /// `cmd_ctrl.rw`：读命令
    pub fn is_read(&self) -> bool {
        self.cmd_ctrl & CMD_RW != 0
    }

    /// `cmd_ctrl.err`：错误消息，`user` 固定 2 字节错误码
    pub fn is_error(&self) -> bool {
        self.cmd_ctrl & CMD_ERR != 0
    }

    pub fn addr_size(&self) -> u32 {
        addr_width(self.proto_ctrl)
    }

    pub fn user_size(&self) -> u32 {
        user_width(self.cmd_ctrl)
    }

    pub fn len_size(&self) -> u32 {
        len_width(self.cmd_ctrl)
    }
}

/// 命令处理函数的返回值：状态码 + 应答数据。
///
/// 应答的 `cmd_ctrl` 与 `user` 由库按请求回填（`err` 清零），处理函数只能决定这两项，
/// 所以宽度放不下时库会改写为 [`err::LENGTH`]。读请求的数据不得超过声明的读取大小。
///
/// 用 `Vec` 而不是借用切片，是因为 Rust 的借用检查器不允许把闭包内部缓冲借出闭包体；
/// 空应答走 [`Reply::ok`]，不产生分配。
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Reply {
    pub code: u8,
    pub data: Vec<u8>,
}

impl Reply {
    /// 成功，无数据
    pub const fn ok() -> Self {
        Self {
            code: err::NONE,
            data: Vec::new(),
        }
    }

    /// 成功，回传 `data`（会复制一份）
    pub fn data(data: &[u8]) -> Self {
        Self {
            code: err::NONE,
            data: data.to_vec(),
        }
    }

    /// 失败：库据此组错误帧，数据域被忽略
    pub const fn err(code: u8) -> Self {
        Self {
            code,
            data: Vec::new(),
        }
    }
}

impl From<&[u8]> for Reply {
    fn from(data: &[u8]) -> Self {
        Self::data(data)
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

/// 命令处理函数：只拿到 `user` 与数据域，返回状态码 + 应答数据
pub type CmdFn<'a> = Box<dyn FnMut(u32, &[u8]) -> Reply + 'a>;
/// 应答回调：只拿到 `user` 与数据域
pub type ReplyFn<'a> = Box<dyn FnMut(u32, &[u8]) + 'a>;
/// 本地错误回调：坏帧 / 超时 / 收到的错误消息 / 不支持功能
pub type ErrorFn<'a> = Box<dyn FnMut(u8) + 'a>;
/// 原始帧钩子：每收齐一帧、分发之前回调一次，只读
pub type RawFn<'a> = Box<dyn FnMut(&Frame<'_>) + 'a>;
/// 发送出口：把编码好的字节写到物理层
pub type WriteFn<'a> = Box<dyn FnMut(&[u8]) + 'a>;

struct CmdBind<'a> {
    cmd: u8,
    f: CmdFn<'a>,
}

/// 在途事务：重发时按这些参数重新编码，所以 `payload` 是副本而不是借用。
struct Txn<'a> {
    active: bool,
    proto: u8,
    cmd: u8,
    user: u32,
    echo: u16,
    dst: u32,
    src: u32,
    len: u32,
    payload: Vec<u8>,
    on_resp: Option<ReplyFn<'a>>,
    /// 首次 poll 的时刻；`None` 表示还没开始计时
    started_at: Option<u32>,
    /// 最近一次上线的时刻
    sent_at: u32,
}

/// 节点角色：读方向下"长度字段是声明还是计数"由此决定。
///
/// `Master` 收到的帧是应答（`rw=1` 时按长度字段读数据域）；`Slave` / `Both` 收到的帧按
/// 请求处理（`rw=1` 时没有数据域）。一主多从总线上每个节点只承担一种角色。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Role {
    #[default]
    Both,
    Master,
    Slave,
}

pub struct Config<'a> {
    /// 本机地址，`0` = 不启用地址
    pub addr: u32,
    /// 默认目标地址，`send` / `request` 传 0 时用它
    pub dst: u32,
    pub role: Role,
    /// 严格模式：只接受带 CRC 的帧
    pub require_crc: bool,
    pub timeout_ms: u32,
    pub retry_budget_ms: u32,
    pub frame_idle_ms: u32,
    pub resync_tries: u32,
    pub tx_buf: &'a mut [u8],
    pub rx_buf: &'a mut [u8],
    /// 去重缓冲，给了才做请求去重
    pub dup_buf: Option<&'a mut [u8]>,
    /// 发送出口
    pub write: Option<WriteFn<'a>>,
    /// 原始帧钩子，`None` = 不启用
    pub on_raw_frame: Option<RawFn<'a>>,
}

impl<'a> Config<'a> {
    pub fn new(tx_buf: &'a mut [u8], rx_buf: &'a mut [u8]) -> Self {
        Self {
            addr: 0,
            dst: 0,
            role: Role::Both,
            require_crc: false,
            timeout_ms: TIMEOUT_MS,
            retry_budget_ms: RETRY_BUDGET_MS,
            frame_idle_ms: FRAME_IDLE_MS,
            resync_tries: RESYNC_TRIES,
            tx_buf,
            rx_buf,
            dup_buf: None,
            write: None,
            on_raw_frame: None,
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

/// 已解析的帧字段。宽度不另存副本——全部由 `proto_ctrl` / `cmd_ctrl` 派生，
/// 省掉一组可能与帧内容失同步的状态。
#[derive(Debug, Clone, Copy, Default)]
struct Parsed {
    proto_ctrl: u8,
    cmd_ctrl: u8,
    src: u32,
    dst: u32,
    user: u32,
    echo_value: u16,
    len: u32,
}

/// 最近一次成功应答，用于重发请求时直接回放
#[derive(Debug, Clone, Copy, Default)]
struct Dup {
    valid: bool,
    crc: u32,
    tick: u32,
    len: usize,
}

/// 构造应答所需的请求快照
#[derive(Debug, Clone, Copy)]
struct Origin {
    proto: u8,
    cmd: u8,
    user: u32,
    dst: u32,
    src: u32,
    echo: u16,
}

// ---------------------------------------------------------------------------
// 纯函数：宽度、CRC、帧长预判、编码
// ---------------------------------------------------------------------------

/// 宽度编码 0/1/2/3 → 字节数 0/1/2/4
fn width_bytes(code: u8) -> u32 {
    if code == SIZE_4 {
        4
    } else {
        u32::from(code)
    }
}

/// 地址宽度来自协议控制：整套帧结构由它决定，所以它必须全程不变
fn addr_width(proto: u8) -> u32 {
    width_bytes((proto & PROTO_ADDR_MASK) >> PROTO_ADDR_POS)
}

fn user_width(cmd: u8) -> u32 {
    width_bytes((cmd & CMD_USER_MASK) >> CMD_USER_POS)
}

fn len_width(cmd: u8) -> u32 {
    width_bytes((cmd & CMD_LEN_MASK) >> CMD_LEN_POS)
}

/// 校验字节数只取决于长度字段宽度：4 字节长度配 CRC32，其余配 CRC16
fn crc_bytes(len_bytes: u32) -> usize {
    if len_bytes == 4 {
        CRC32_BYTES
    } else {
        CRC16_BYTES
    }
}

fn tx_crc_bytes(len_bytes: u32) -> usize {
    if len_bytes == 4 {
        if FEAT_CRC32 && FEAT_LONG {
            CRC32_BYTES
        } else {
            0
        }
    } else if FEAT_CRC16 {
        CRC16_BYTES
    } else {
        0
    }
}

fn width_max(w: u32) -> u32 {
    if w >= 4 {
        u32::MAX
    } else {
        (1u32 << (8 * w)) - 1
    }
}

fn value_fits(v: u32, w: u32) -> bool {
    if v == ADDR_RESERVED {
        return false;
    }
    w == 0 && v == 0 || w != 0 && v <= width_max(w)
}

/// 错误帧：`err` 置 1、`rw` 继承请求、`user` 固定 2 字节、长度域清零。
/// 协议控制不动，所以地址宽度自然与请求一致。
fn error_cmd_for(cmd: u8) -> u8 {
    (cmd & CMD_RW) | CMD_ERR | (SIZE_2 << CMD_USER_POS)
}

fn unsupported_feature(proto: u8, cmd: u8) -> bool {
    if !FEAT_ADDR && addr_width(proto) != 0 {
        return true;
    }
    if !FEAT_SRC && proto & PROTO_M_S != 0 {
        return true;
    }
    if !FEAT_ECHO && proto & PROTO_ECHO != 0 {
        return true;
    }
    if !FEAT_LONG && len_width(cmd) == 4 {
        return true;
    }
    if proto & PROTO_CRC != 0 {
        if len_width(cmd) == 4 {
            if !FEAT_CRC32 {
                return true;
            }
        } else if !FEAT_CRC16 {
            return true;
        }
    }
    false
}

fn put_le(buf: &mut [u8], v: u32, nbytes: usize) {
    for (i, slot) in buf.iter_mut().take(nbytes).enumerate() {
        *slot = (v >> (8 * i)) as u8;
    }
}

pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= u16::from(b);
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

pub fn crc32(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = (crc >> 1) ^ if crc & 1 != 0 { 0xEDB8_8320 } else { 0 };
        }
    }
    crc ^ 0xFFFF_FFFF
}

/// 去重指纹：优先用最长的 CRC，都没有时退化成 FNV-1a
fn frame_fp(data: &[u8]) -> u32 {
    if FEAT_CRC32 {
        return crc32(data);
    }
    if FEAT_CRC16 {
        return u32::from(crc16(data));
    }
    let mut h: u32 = 2_166_136_261;
    for &b in data {
        h ^= u32::from(b);
        h = h.wrapping_mul(16_777_619);
    }
    h
}

/// 帧长预判：信息不足 / 帧头错 / 字段非法返回 `None`。
///
/// 读帧（`rw=1`）的长度字段在请求里是声明、在应答里是计数，所以需要方向参数：
/// `is_reply = false` 按请求算（无数据域），`true` 按应答算（含数据域）。
pub fn frame_len_ex(bytes: &[u8], is_reply: bool) -> Option<usize> {
    if bytes.len() < HEAD_BYTES + CTRL_BYTES || bytes[0] != HEAD1 || bytes[1] != HEAD2 {
        return None;
    }
    let (proto, cmd) = (bytes[2], bytes[3]);
    if proto & PROTO_RESERVED_MASK != 0 || cmd & CMD_RESERVED_MASK != 0 {
        return None;
    }
    if unsupported_feature(proto, cmd) {
        return None;
    }

    let aw = addr_width(proto) as usize;
    let lw = len_width(cmd) as usize;
    if proto & PROTO_M_S != 0 && aw == 0 {
        return None;
    }

    let mut at = HEAD_BYTES + CTRL_BYTES;
    if proto & PROTO_ECHO != 0 {
        at += 2;
    }
    at += aw; // 目标地址
    if proto & PROTO_M_S != 0 {
        at += aw; // 源地址
    }
    at += user_width(cmd) as usize;

    if bytes.len() < at + lw {
        return None;
    }
    let mut declared = 0usize;
    for i in 0..lw {
        declared |= usize::from(bytes[at + i]) << (8 * i);
    }
    // 读请求没有数据域：长度字段只是"要读多少字节"的声明
    if cmd & CMD_RW != 0 && !is_reply {
        declared = 0;
    }
    let mut total = at.checked_add(lw)?.checked_add(declared)?;
    if proto & PROTO_CRC != 0 {
        total += crc_bytes(len_width(cmd));
    }
    if total > 0x7FFF_FFFF {
        return None;
    }
    Some(total)
}

/// 等价于 `frame_len_ex(bytes, false)`：按"收到的请求"解释
pub fn frame_len(bytes: &[u8]) -> Option<usize> {
    frame_len_ex(bytes, false)
}

/// `len_field` 写进长度字段，`payload` 是紧随其后的实际数据字节：
/// 写方向两者长度相同；读请求 `len_field` = 要读的字节数、`payload` 为空；
/// 读应答 `len_field` = `payload.len()` = 实际回传字节数。
#[allow(clippy::too_many_arguments)]
fn encode(
    tx: &mut [u8],
    proto_in: u8,
    cmd: u8,
    dst: u32,
    src: u32,
    user: u32,
    echo_value: u16,
    len_field: u32,
    payload: &[u8],
) -> Result<usize> {
    if proto_in & PROTO_RESERVED_MASK != 0 || cmd & CMD_RESERVED_MASK != 0 {
        return Err(Error::BadArg);
    }

    // 裁剪后发送侧自动降级：清掉本库不支持的位
    let mut proto = proto_in;
    if !FEAT_ADDR {
        proto &= !(PROTO_ADDR_MASK | PROTO_M_S);
    }
    if !FEAT_SRC {
        proto &= !PROTO_M_S;
    }
    if !FEAT_ECHO {
        proto &= !PROTO_ECHO;
    }
    if !FEAT_LONG && len_width(cmd) == 4 {
        return Err(Error::Disabled);
    }

    let aw = addr_width(proto) as usize;
    let uw = user_width(cmd) as usize;
    let lw = len_width(cmd) as usize;
    if proto & PROTO_M_S != 0 && aw == 0 {
        return Err(Error::BadArg);
    }
    if !value_fits(user, uw as u32) || !value_fits(len_field, lw as u32) {
        return Err(Error::BadArg);
    }
    if aw != 0 && (!value_fits(dst, aw as u32) || !value_fits(src, aw as u32)) {
        return Err(Error::BadArg);
    }

    let echo_n = if proto & PROTO_ECHO != 0 { 2 } else { 0 };
    let mut crc_n = 0;
    if proto & PROTO_CRC != 0 {
        crc_n = tx_crc_bytes(len_width(cmd));
        if crc_n == 0 {
            proto &= !PROTO_CRC;
        }
    }

    let total = HEAD_BYTES
        + CTRL_BYTES
        + echo_n
        + aw
        + if proto & PROTO_M_S != 0 { aw } else { 0 }
        + uw
        + lw
        + payload.len()
        + crc_n;
    if total > tx.len() {
        return Err(Error::NoSpace);
    }

    tx[0] = HEAD1;
    tx[1] = HEAD2;
    tx[2] = proto;
    tx[3] = cmd;
    let mut at = HEAD_BYTES + CTRL_BYTES;
    if echo_n != 0 {
        put_le(&mut tx[at..], u32::from(echo_value), echo_n);
        at += echo_n;
    }
    if aw != 0 {
        put_le(&mut tx[at..], dst, aw);
        at += aw;
    }
    if proto & PROTO_M_S != 0 {
        put_le(&mut tx[at..], src, aw);
        at += aw;
    }
    if uw != 0 {
        put_le(&mut tx[at..], user, uw);
        at += uw;
    }
    if lw != 0 {
        put_le(&mut tx[at..], len_field, lw);
        at += lw;
    }
    if !payload.is_empty() {
        tx[at..at + payload.len()].copy_from_slice(payload);
        at += payload.len();
    }
    if crc_n != 0 {
        let crc = if len_width(cmd) == 4 {
            crc32(&tx[..at])
        } else {
            u32::from(crc16(&tx[..at]))
        };
        put_le(&mut tx[at..], crc, crc_n);
        at += crc_n;
    }
    Ok(at)
}

// ---------------------------------------------------------------------------
// 节点
// ---------------------------------------------------------------------------

pub struct Node<'a> {
    cfg: Config<'a>,

    // 解析状态
    st: State,
    pos: usize,
    need: u32,
    acc: u32,
    data_start: usize,
    data_len: u32,
    parsed: Parsed,

    // 驱动与统计
    rx_dirty: bool,
    last_rx_ms: u32,
    tick_ms: u32,
    stat: Stats,
    dup: Dup,
    echo_next: u16,

    // 角色相关
    cmds: Vec<CmdBind<'a>>,
    errs: Vec<(u8, ErrorFn<'a>)>,
    txns: Vec<Txn<'a>>,
}

impl<'a> Node<'a> {
    pub fn new(mut cfg: Config<'a>) -> Result<Self> {
        if cfg.tx_buf.len() < TX_MIN || cfg.rx_buf.len() < RX_MIN {
            return Err(Error::BadArg);
        }
        if cfg.addr > ADDR_MAX || cfg.dst > ADDR_MAX {
            return Err(Error::BadArg);
        }
        if cfg.write.is_none() {
            return Err(Error::NoWrite);
        }
        cfg.timeout_ms = if cfg.timeout_ms == 0 {
            TIMEOUT_MS
        } else {
            cfg.timeout_ms
        };
        cfg.retry_budget_ms = if cfg.retry_budget_ms == 0 {
            RETRY_BUDGET_MS
        } else {
            cfg.retry_budget_ms
        }
        .max(cfg.timeout_ms);
        if !FEAT_CRC16 && !FEAT_CRC32 {
            cfg.require_crc = false;
        }
        Ok(Self {
            cfg,
            st: State::H1,
            pos: 0,
            need: 0,
            acc: 0,
            data_start: 0,
            data_len: 0,
            parsed: Parsed::default(),
            rx_dirty: false,
            last_rx_ms: 0,
            tick_ms: 0,
            stat: Stats::default(),
            dup: Dup::default(),
            echo_next: 0,
            cmds: Vec::new(),
            errs: Vec::new(),
            txns: Vec::new(),
        })
    }

    pub fn stats(&self) -> Stats {
        self.stat
    }

    /// 是否有在途事务
    pub fn busy(&self) -> bool {
        self.txns.iter().any(|t| t.active)
    }

    // ---- 绑定 ----

    /// 按 `cmd_ctrl`（去掉 `err` 位）绑定命令。`user` 不参与匹配。
    pub fn bind<F>(&mut self, cmd: u8, f: F) -> Result<()>
    where
        F: FnMut(u32, &[u8]) -> Reply + 'a,
    {
        // err 是消息性质，不是命令身份
        if cmd & (CMD_RESERVED_MASK | CMD_ERR) != 0 {
            return Err(Error::BadArg);
        }
        if let Some(b) = self.cmds.iter_mut().find(|b| b.cmd == cmd) {
            b.f = Box::new(f);
            return Ok(());
        }
        if self.cmds.len() >= BIND_SLOTS {
            return Err(Error::NoSpace);
        }
        self.cmds.push(CmdBind {
            cmd,
            f: Box::new(f),
        });
        Ok(())
    }

    /// 按错误码绑定本地错误回调，[`err::ANY`] 兜底
    pub fn bind_error<F>(&mut self, code: u8, f: F) -> Result<()>
    where
        F: FnMut(u8) + 'a,
    {
        if let Some(b) = self.errs.iter_mut().find(|(c, _)| *c == code) {
            b.1 = Box::new(f);
            return Ok(());
        }
        if self.errs.len() >= ERR_SLOTS {
            return Err(Error::NoSpace);
        }
        self.errs.push((code, Box::new(f)));
        Ok(())
    }

    fn emit_error(&mut self, code: u8) {
        let idx = self
            .errs
            .iter()
            .position(|(c, _)| *c == code)
            .or_else(|| self.errs.iter().position(|(c, _)| *c == err::ANY));
        if let Some(i) = idx {
            (self.errs[i].1)(code);
        }
    }

    // ---- 发送 ----

    /// 只发一帧：不建事务、不重传、不判超时。可以带 `ECHO` 位，但没人替它配对。
    ///
    /// `len` 是长度字段的值：写方向必须等于 `data.len()`；读方向（`rw=1`）`data` 必须
    /// 为空，`len` 表示要读多少字节，0 表示只探活。
    pub fn send(
        &mut self,
        dst: u32,
        proto: u8,
        cmd: u8,
        user: u32,
        data: &[u8],
        len: u32,
    ) -> Result<()> {
        self.submit(dst, proto, cmd, user, data, len, None)
    }

    /// 建事务：必须带 [`PROTO_ECHO`] 且给出回调，否则 [`Error::BadArg`]。
    /// 回传值由库分配，事务结束前 `data` 会被复制保留，栈上临时缓冲可以用。
    #[allow(clippy::too_many_arguments)] // 与 C / Zig 的位置参数保持一致
    pub fn request<F>(
        &mut self,
        dst: u32,
        proto: u8,
        cmd: u8,
        user: u32,
        data: &[u8],
        len: u32,
        on_resp: F,
    ) -> Result<()>
    where
        F: FnMut(u32, &[u8]) + 'a,
    {
        self.submit(dst, proto, cmd, user, data, len, Some(Box::new(on_resp)))
    }

    #[allow(clippy::too_many_arguments)] // 与 C / Zig 的位置参数保持一致
    fn submit(
        &mut self,
        dst: u32,
        proto: u8,
        cmd: u8,
        user: u32,
        data: &[u8],
        len: u32,
        on_resp: Option<ReplyFn<'a>>,
    ) -> Result<()> {
        if self.cfg.write.is_none() {
            return Err(Error::NoWrite);
        }
        // 主机不发错误消息，err 由协议层置位
        if proto & PROTO_RESERVED_MASK != 0 || cmd & (CMD_RESERVED_MASK | CMD_ERR) != 0 {
            return Err(Error::BadArg);
        }
        if !FEAT_LONG && len_width(cmd) == 4 {
            return Err(Error::Disabled);
        }
        if !value_fits(user, user_width(cmd)) || !value_fits(len, len_width(cmd)) {
            return Err(Error::BadArg);
        }
        // 读请求：len 是"要读多少字节"的声明，帧内不带数据；
        // 写方向：len 必须等于实际字节数，避免声明与负载不一致
        if cmd & CMD_RW != 0 {
            if !data.is_empty() {
                return Err(Error::BadArg);
            }
        } else if len != data.len() as u32 {
            return Err(Error::BadArg);
        }
        let tracked = on_resp.is_some();
        if tracked && proto & PROTO_ECHO == 0 {
            return Err(Error::BadArg);
        }

        let d = if dst != 0 { dst } else { self.cfg.dst };
        if d > ADDR_MAX {
            return Err(Error::BadArg);
        }
        // 双地址模式必须同时有目标地址和本机源地址
        if proto & PROTO_M_S != 0 && (addr_width(proto) == 0 || self.cfg.addr == 0) {
            return Err(Error::BadArg);
        }
        // 单地址总线：多从机可能同时应答，主机必须串行。
        // 双地址交换模式由交换设备串行桥接，允许并行登记。
        if addr_width(proto) != 0 && proto & PROTO_M_S == 0 && self.busy() {
            return Err(Error::Busy);
        }
        if tracked {
            self.txns.retain(|t| t.active); // 回收已结束 / 超时的槽位
            if self.txns.len() >= REQ_SLOTS {
                return Err(Error::NoSpace);
            }
        }

        // 回传值也由协议分配：只有真要携带时才消耗序号，不带 ECHO 的帧不推进游标
        let echo = if proto & PROTO_ECHO != 0 {
            self.alloc_echo()
        } else {
            0
        };

        let total = encode(
            self.cfg.tx_buf,
            proto,
            cmd,
            d,
            self.cfg.addr,
            user,
            echo,
            len,
            data,
        )?;

        if let Some(on_resp) = on_resp {
            self.txns.push(Txn {
                active: true,
                proto,
                cmd,
                user,
                echo,
                dst: d,
                src: self.cfg.addr,
                len,
                payload: data.to_vec(),
                on_resp: Some(on_resp),
                started_at: None,
                sent_at: 0,
            });
        }

        self.emit_tx(total);
        Ok(())
    }

    /// 从 0 自增分配回传值，跳过仍被在途事务占用的值。
    /// 在用的至多 `REQ_SLOTS` 个，所以最多试 `REQ_SLOTS + 1` 次必有空位。
    fn alloc_echo(&mut self) -> u16 {
        for _ in 0..=REQ_SLOTS {
            let candidate = self.echo_next;
            self.echo_next = self.echo_next.wrapping_add(1);
            if self.find_txn(candidate).is_none() {
                return candidate;
            }
        }
        let candidate = self.echo_next;
        self.echo_next = self.echo_next.wrapping_add(1);
        candidate
    }

    /// 放弃全部在途事务，不报错
    pub fn abort(&mut self) {
        for t in &mut self.txns {
            t.active = false;
        }
    }

    fn emit_tx(&mut self, len: usize) {
        if let Some(w) = self.cfg.write.as_mut() {
            w(&self.cfg.tx_buf[..len]);
        }
    }

    fn cache_reply(&mut self, len: usize) {
        let Some(dup) = self.cfg.dup_buf.as_deref_mut() else {
            return;
        };
        if len == 0 || len > dup.len() {
            return;
        }
        dup[..len].copy_from_slice(&self.cfg.tx_buf[..len]);
        self.dup.len = len;
        self.dup.tick = self.tick_ms;
        self.dup.valid = true;
    }

    fn emit_dup(&mut self, len: usize) {
        let Some(dup) = self.cfg.dup_buf.as_deref() else {
            return;
        };
        if let Some(w) = self.cfg.write.as_mut() {
            w(&dup[..len]);
        }
    }

    fn find_txn(&self, echo_value: u16) -> Option<usize> {
        self.txns
            .iter()
            .position(|t| t.active && t.echo == echo_value)
    }

    fn addr_size(&self) -> u32 {
        addr_width(self.parsed.proto_ctrl)
    }

    fn user_size(&self) -> u32 {
        user_width(self.parsed.cmd_ctrl)
    }

    fn len_size(&self) -> u32 {
        len_width(self.parsed.cmd_ctrl)
    }

    fn reply_dst(&self, req: Origin) -> u32 {
        if self.addr_size() == 0 {
            return 0;
        }
        let mut d = if req.proto & PROTO_M_S != 0 {
            req.src
        } else {
            self.cfg.addr
        };
        if d == 0 {
            d = req.dst;
        }
        d
    }

    /// 成功应答：`proto_ctrl` 逐位继承请求，`cmd_ctrl` 沿用请求（`err` 清零），
    /// `user` 与数据域由业务决定，回传值原样回填。
    fn send_ok_reply(&mut self, req: Origin, data: &[u8]) {
        let dst = self.reply_dst(req);
        let total = encode(
            self.cfg.tx_buf,
            req.proto,
            req.cmd & CMD_KEY_MASK,
            dst,
            self.cfg.addr,
            req.user,
            req.echo,
            data.len() as u32,
            data,
        );
        if let Ok(n) = total {
            self.emit_tx(n);
            self.cache_reply(n);
        }
    }

    /// 错误消息：`cmd_ctrl.err=1`，错误码固定 2 字节 `user`，无长度 / 数据域；
    /// 协议控制、地址与回传值和请求完全一致。
    fn send_error_reply(&mut self, req: Origin, code: u8) {
        let dst = self.reply_dst(req);
        let total = encode(
            self.cfg.tx_buf,
            req.proto,
            error_cmd_for(req.cmd),
            dst,
            self.cfg.addr,
            u32::from(code),
            req.echo,
            0,
            &[],
        );
        if let Ok(n) = total {
            self.emit_tx(n);
            self.cache_reply(n);
        }
    }

    // ---- 接收 ----

    fn rx_reset(&mut self) {
        self.st = State::H1;
        self.pos = 0;
        self.need = 0;
        self.acc = 0;
        self.data_start = 0;
        self.data_len = 0;
        self.parsed = Parsed::default();
    }

    fn rx_crc_bytes(&self) -> usize {
        if self.parsed.proto_ctrl & PROTO_CRC != 0 {
            crc_bytes(self.len_size())
        } else {
            0
        }
    }

    /// 读帧是否带数据域取决于本节点收到的方向：主机收到的是应答（长度字段是计数，
    /// 后面有数据）；从机与 `Both` 模式收到的是请求（长度字段只是声明，没有数据域）。
    fn read_frame_has_data(&self) -> bool {
        self.cfg.role == Role::Master
    }

    /// 进入下一个定宽字段；宽度 0 表示该字段不存在，直接跳过
    fn enter(&mut self, st: State, width: u32) -> bool {
        self.st = st;
        self.need = width;
        self.acc = 0;
        true
    }

    fn go_crc(&mut self) {
        if self.parsed.proto_ctrl & PROTO_CRC == 0 {
            self.st = State::Done;
            return;
        }
        let width = self.rx_crc_bytes() as u32;
        self.enter(State::Crc, width);
    }

    fn go_data(&mut self) -> bool {
        let tail = self.rx_crc_bytes();
        let room = self.cfg.rx_buf.len().saturating_sub(self.pos);
        if room < tail || self.data_len as usize > room - tail {
            self.st = State::H1;
            return false;
        }
        if self.data_len == 0 {
            self.go_crc();
            return true;
        }
        self.data_start = self.pos;
        self.enter(State::Data, self.data_len)
    }

    fn go_len(&mut self) -> bool {
        let width = self.len_size();
        if width != 0 {
            return self.enter(State::Len, width);
        }
        self.data_len = 0;
        self.go_data()
    }

    fn go_user(&mut self) -> bool {
        let width = self.user_size();
        if width != 0 {
            return self.enter(State::User, width);
        }
        self.parsed.user = 0;
        self.go_len()
    }

    fn go_src(&mut self) -> bool {
        let width = self.addr_size();
        if self.parsed.proto_ctrl & PROTO_M_S != 0 && width != 0 {
            return self.enter(State::Src, width);
        }
        self.parsed.src = 0;
        self.go_user()
    }

    fn go_dst(&mut self) -> bool {
        let width = self.addr_size();
        if width != 0 {
            return self.enter(State::Dst, width);
        }
        self.parsed.dst = 0;
        self.go_src()
    }

    fn go_echo(&mut self) -> bool {
        if self.parsed.proto_ctrl & PROTO_ECHO != 0 {
            return self.enter(State::Echo, 2);
        }
        self.parsed.echo_value = 0;
        self.go_dst()
    }

    /// 累加一个字节；返回 `true` 表示这个字段收齐了
    fn take_byte(&mut self, b: u8, width: u32) -> bool {
        self.acc |= u32::from(b) << (8 * (width - self.need));
        self.need -= 1;
        self.need == 0
    }

    fn rx_byte(&mut self, b: u8) -> Step {
        if self.st == State::H1 {
            if b != HEAD1 {
                return Step::More;
            }
            if self.cfg.rx_buf.len() < RX_MIN {
                return Step::Fail;
            }
            self.pos = 0;
            self.cfg.rx_buf[self.pos] = b;
            self.pos += 1;
            self.st = State::H2;
            return Step::More;
        }

        if self.pos >= self.cfg.rx_buf.len() {
            return Step::Over;
        }
        self.cfg.rx_buf[self.pos] = b;
        self.pos += 1;

        if !matches!(self.st, State::H2 | State::Proto | State::Cmd) && self.need == 0 {
            self.st = State::H1;
            return Step::Fail;
        }

        match self.st {
            State::H2 => {
                if b != HEAD2 {
                    return Step::Fail;
                }
                self.st = State::Proto;
            }
            State::Proto => {
                if b & PROTO_RESERVED_MASK != 0 {
                    return Step::Fail;
                }
                if self.cfg.require_crc && b & PROTO_CRC == 0 {
                    return Step::Fail;
                }
                // 双地址模式必须有地址：同一字节内即可判死
                if b & PROTO_M_S != 0 && addr_width(b) == 0 {
                    return Step::Fail;
                }
                self.parsed.proto_ctrl = b;
                self.st = State::Cmd;
            }
            State::Cmd => {
                if b & CMD_RESERVED_MASK != 0 {
                    return Step::Fail;
                }
                if unsupported_feature(self.parsed.proto_ctrl, b) {
                    return Step::Unsupported;
                }
                self.parsed.cmd_ctrl = b;
                self.parsed.user = 0;
                self.parsed.echo_value = 0;
                if !self.go_echo() {
                    return Step::Over;
                }
            }
            State::Echo => {
                if self.take_byte(b, 2) {
                    self.parsed.echo_value = self.acc as u16;
                    if !self.go_dst() {
                        return Step::Over;
                    }
                }
            }
            State::Dst => {
                let width = self.addr_size();
                if self.take_byte(b, width) {
                    self.parsed.dst = self.acc;
                    if !self.go_src() {
                        return Step::Over;
                    }
                }
            }
            State::Src => {
                let width = self.addr_size();
                if self.take_byte(b, width) {
                    self.parsed.src = self.acc;
                    if !self.go_user() {
                        return Step::Over;
                    }
                }
            }
            State::User => {
                let width = self.user_size();
                if self.take_byte(b, width) {
                    self.parsed.user = self.acc;
                    if !self.go_len() {
                        return Step::Over;
                    }
                }
            }
            State::Len => {
                let width = self.len_size();
                if self.take_byte(b, width) {
                    self.parsed.len = self.acc;
                    self.data_len = self.acc;
                    // 读请求止于长度字段：从机侧没有数据域
                    if self.parsed.cmd_ctrl & CMD_RW != 0 && !self.read_frame_has_data() {
                        self.data_len = 0;
                    }
                    if !self.go_data() {
                        return Step::Over;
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
                if self.take_byte(b, width as u32) {
                    let body = self.pos - width;
                    if !self.crc_ok(body) {
                        return Step::Fail;
                    }
                    self.st = State::Done;
                }
            }
            State::Done => {}
            State::H1 => unreachable!(),
        }

        if self.st == State::Done {
            Step::Frame
        } else {
            Step::More
        }
    }

    fn crc_ok(&self, body: usize) -> bool {
        let data = &self.cfg.rx_buf[..body];
        let calc = match self.rx_crc_bytes() {
            CRC32_BYTES => crc32(data),
            _ => u32::from(crc16(data)),
        };
        calc == self.acc
    }

    /// 坏帧救帧：从帧头之后找下一个 `AF 55` 重放，返回救出的帧数（0 或 1）
    fn rx_resync(&mut self) -> usize {
        let mut end = self.pos;
        let mut tries = 0;
        while tries < self.cfg.resync_tries && end >= HEAD_BYTES {
            tries += 1;
            let mut start = None;
            for k in 1..end - 1 {
                if self.cfg.rx_buf[k] == HEAD1 && self.cfg.rx_buf[k + 1] == HEAD2 {
                    start = Some(k);
                    break;
                }
            }
            let Some(start) = start else { break };

            self.rx_reset();
            let mut step = Step::More;
            for idx in start..end {
                step = self.rx_byte(self.cfg.rx_buf[idx]);
                if step != Step::More {
                    break;
                }
            }
            self.stat.resync += 1;
            match step {
                Step::Frame => {
                    self.on_frame();
                    return 1;
                }
                Step::More => return 0,
                _ => end = self.pos,
            }
        }
        self.rx_reset();
        0
    }

    fn on_frame(&mut self) {
        self.handle_frame();
        self.rx_reset();
        self.stat.frames += 1;
    }

    fn handle_frame(&mut self) {
        let f = self.parsed;
        let (ds, dl) = (self.data_start, self.data_len as usize);

        self.run_raw_hook(ds, dl);

        // 事务认领优先于地址过滤：单地址总线模式下，应答携带的是从机自身地址，
        // 不是主机地址，主机不能拿它和本机地址比较。
        let txn = if f.proto_ctrl & PROTO_ECHO != 0 {
            self.find_txn(f.echo_value)
        } else {
            None
        };

        if f.cmd_ctrl & CMD_ERR != 0 {
            self.handle_error(f, txn);
            return;
        }

        if let Some(i) = txn {
            let mut t = self.txns.remove(i);
            if let Some(mut cb) = t.on_resp.take() {
                cb(f.user, &self.cfg.rx_buf[ds..ds + dl]);
            }
            return;
        }

        // 从机地址过滤：地址不匹配静默丢弃，不应答、不回错误帧。
        // addr_size=0 表示点对点直连，没有地址可过滤。
        if self.addr_size() != 0 && (self.cfg.addr == 0 || f.dst != self.cfg.addr) {
            return;
        }

        let body = self.pos - self.rx_crc_bytes();
        let fp = frame_fp(&self.cfg.rx_buf[..body]);
        if self.dup.valid
            && self.dup.crc == fp
            && self.dup.len != 0
            && self.tick_ms.wrapping_sub(self.dup.tick) < DEDUP_MS
        {
            let len = self.dup.len;
            self.emit_dup(len);
            return;
        }

        let reply = self.dispatch(f, ds, dl);
        self.answer(f, reply);
        self.dup.crc = fp;
    }

    /// 原始帧钩子：一帧收齐就交给它（请求、应答、错误帧都会经过），传的是只读视图
    fn run_raw_hook(&mut self, ds: usize, dl: usize) {
        let Some(hook) = self.cfg.on_raw_frame.as_mut() else {
            return;
        };
        let f = self.parsed;
        hook(&Frame {
            proto_ctrl: f.proto_ctrl,
            cmd_ctrl: f.cmd_ctrl,
            src: f.src,
            dst: f.dst,
            user: f.user,
            echo_value: f.echo_value,
            len: f.len,
            data: &self.cfg.rx_buf[ds..ds + dl],
        });
    }

    /// 错误帧只做本地上报，不往下分发：认领到事务就走错误回调，否则按地址过滤
    fn handle_error(&mut self, f: Parsed, txn: Option<usize>) {
        let code = if f.user <= u32::from(u8::MAX) {
            f.user as u8
        } else {
            err::UNSPEC
        };
        if let Some(i) = txn {
            self.txns.remove(i);
        } else if self.addr_size() != 0 && (self.cfg.addr == 0 || f.dst != self.cfg.addr) {
            return;
        }
        self.emit_error(code);
    }

    fn dispatch(&mut self, f: Parsed, ds: usize, dl: usize) -> Reply {
        let key = f.cmd_ctrl & CMD_KEY_MASK;
        let Some(i) = self.cmds.iter().position(|b| b.cmd == key) else {
            return Reply::err(err::UNKNOWN_CMD);
        };
        // 业务只拿到 user 与数据域；宽度、地址、回传、错误帧都由库处理
        let input = &self.cfg.rx_buf[ds..ds + dl];
        (self.cmds[i].f)(f.user, input)
    }

    fn answer(&mut self, f: Parsed, reply: Reply) {
        let req = Origin {
            proto: f.proto_ctrl,
            cmd: f.cmd_ctrl,
            user: f.user,
            dst: f.dst,
            src: f.src,
            echo: f.echo_value,
        };
        let dlen = reply.data.len() as u32;
        let code = if reply.code != err::NONE {
            reply.code
        } else if !value_fits(dlen, len_width(f.cmd_ctrl)) {
            // 放不进请求声明的长度域
            err::LENGTH
        } else if f.cmd_ctrl & CMD_RW != 0 && dlen > f.len {
            // 超过请求声明的读取大小
            err::PARAM
        } else {
            err::NONE
        };
        if code == err::NONE {
            self.send_ok_reply(req, &reply.data);
        } else {
            self.send_error_reply(req, code);
        }
    }

    // ---- 字节流与驱动 ----

    /// 喂一段字节，返回本次收齐的帧数（含坏帧里救回的帧）
    pub fn feed(&mut self, bytes: &[u8]) -> usize {
        let mut frames = 0;
        let mut reported = false;
        if !bytes.is_empty() {
            self.rx_dirty = true;
        }
        for &b in bytes {
            match self.rx_byte(b) {
                Step::Frame => {
                    self.on_frame();
                    frames += 1;
                }
                Step::More => {}
                step => frames += self.on_fault(step, &mut reported),
            }
        }
        frames
    }

    /// 喂一个字节，返回是否收齐了一帧
    pub fn feed_byte(&mut self, b: u8) -> bool {
        if self.cfg.rx_buf.is_empty() {
            return false;
        }
        self.rx_dirty = true;
        let mut reported = false;
        match self.rx_byte(b) {
            Step::Frame => {
                self.on_frame();
                true
            }
            Step::More => false,
            step => self.on_fault(step, &mut reported) > 0,
        }
    }

    /// 坏帧 / 不支持功能的共同善后：统计、救帧、上报一次
    fn on_fault(&mut self, step: Step, reported: &mut bool) -> usize {
        let rescued;
        match step {
            Step::Unsupported => {
                self.stat.unsupported += 1;
                rescued = 0;
                if !*reported {
                    *reported = true;
                    self.emit_error(err::UNSUPPORTED);
                }
            }
            _ => {
                if step == Step::Over {
                    self.stat.drop += 1;
                } else {
                    self.stat.bad += 1;
                }
                rescued = self.rx_resync();
                if !*reported {
                    *reported = true;
                    self.emit_error(err::FRAME);
                }
            }
        }
        rescued
    }

    /// 驱动 10 ms 重传窗口与 50 ms 总预算，建议 1 ms 一次
    pub fn poll(&mut self, now_ms: u32) {
        self.tick_ms = now_ms;
        if self.rx_dirty {
            self.last_rx_ms = now_ms;
            self.rx_dirty = false;
        }
        if self.st != State::H1
            && self.cfg.frame_idle_ms != 0
            && now_ms.wrapping_sub(self.last_rx_ms) >= self.cfg.frame_idle_ms
        {
            self.rx_reset();
            self.stat.drop += 1;
        }

        let mut timeouts = 0;
        for i in 0..self.txns.len() {
            if self.txns[i].active && self.drive_txn(i, now_ms) {
                timeouts += 1;
            }
        }
        for _ in 0..timeouts {
            self.emit_error(err::TIMEOUT);
        }
    }

    /// 推进一个事务；返回 `true` 表示这次判了超时
    fn drive_txn(&mut self, i: usize, now_ms: u32) -> bool {
        if self.txns[i].started_at.is_none() {
            self.txns[i].started_at = Some(now_ms);
            self.txns[i].sent_at = now_ms;
            return false;
        }
        if now_ms.wrapping_sub(self.txns[i].sent_at) < self.cfg.timeout_ms {
            return false;
        }
        let started = self.txns[i].started_at.unwrap_or(now_ms);
        if now_ms.wrapping_sub(started) >= self.cfg.retry_budget_ms {
            self.txns[i].active = false;
            return true;
        }
        // 重发按保存的参数重新编码；tx_buf 与 txns 是不相交的字段
        let resent = {
            let t = &self.txns[i];
            encode(
                self.cfg.tx_buf,
                t.proto,
                t.cmd,
                t.dst,
                t.src,
                t.user,
                t.echo,
                t.len,
                &t.payload,
            )
            .ok()
        };
        if let Some(n) = resent {
            self.emit_tx(n);
        }
        self.txns[i].sent_at = now_ms;
        false
    }
}

impl Node<'_> {
    /// 帧长预判（关联函数，不需要实例）
    pub fn frame_len(bytes: &[u8]) -> Option<usize> {
        frame_len(bytes)
    }

    pub fn frame_len_ex(bytes: &[u8], is_reply: bool) -> Option<usize> {
        frame_len_ex(bytes, is_reply)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::rc::Rc;

    // 控制字节：proto = m_s|crc|echo|addr_size，cmd = err|rw|user_size|len_size
    const C_1U: u8 = 0x10; // 写，1B user
    const C_1U_D: u8 = 0x14; // 写，1B user + 1B 长度
    const R_1U: u8 = 0x50; // 读，1B user
    const R_1U_D: u8 = 0x54; // 读，1B user + 1B 长度

    type Out = Rc<RefCell<Vec<u8>>>;

    /// 业务侧观测点：只有 user 与数据域
    #[derive(Default)]
    struct Biz {
        cmd_cnt: usize,
        user: u32,
        in_len: usize,
        reply_cnt: usize,
        reply_user: u32,
        reply_len: usize,
    }

    /// 协议侧观测点：由 raw 钩子填充
    #[derive(Default)]
    struct Raw {
        cnt: usize,
        proto: u8,
        echo: u16,
        len_field: u32,
        is_read: bool,
        has_data: bool,
        user: u32,
        dst: u32,
    }

    #[derive(Default)]
    struct Obs {
        biz: Biz,
        raw: Raw,
        err_cnt: usize,
        err_code: u8,
        /// 处理函数要返回的错误码
        ret: u8,
        /// 处理函数要回传的数据
        resp: Vec<u8>,
    }

    thread_local! {
        static OBS: RefCell<Obs> = RefCell::new(Obs::default());
    }

    fn obs<R>(f: impl FnOnce(&Obs) -> R) -> R {
        OBS.with(|o| f(&o.borrow()))
    }

    fn obs_mut<R>(f: impl FnOnce(&mut Obs) -> R) -> R {
        OBS.with(|o| f(&mut o.borrow_mut()))
    }

    fn reset() {
        obs_mut(|o| *o = Obs::default());
    }

    fn bufs() -> ([u8; 192], [u8; 192], Out) {
        ([0; 192], [0; 192], Rc::new(RefCell::new(Vec::new())))
    }

    fn config<'a>(tx: &'a mut [u8], rx: &'a mut [u8], out: &Out) -> Config<'a> {
        let mut cfg = Config::new(tx, rx);
        let sink = out.clone();
        cfg.write = Some(Box::new(move |b: &[u8]| {
            sink.borrow_mut().extend_from_slice(b)
        }));
        cfg.on_raw_frame = Some(Box::new(on_raw));
        cfg
    }

    fn expect_out(out: &Out, hex: &[u8]) {
        assert_eq!(&out.borrow()[..], hex);
    }

    /// 业务回调：只拿到 user 与数据域，回什么由 `OBS` 决定
    fn on_cmd(user: u32, data: &[u8]) -> Reply {
        let (code, resp) = obs_mut(|o| {
            o.biz.cmd_cnt += 1;
            o.biz.user = user;
            o.biz.in_len = data.len();
            (o.ret, o.resp.clone())
        });
        if code == err::NONE {
            Reply::data(&resp)
        } else {
            Reply::err(code)
        }
    }

    fn on_reply(user: u32, data: &[u8]) {
        obs_mut(|o| {
            o.biz.reply_cnt += 1;
            o.biz.reply_user = user;
            o.biz.reply_len = data.len();
        });
    }

    fn on_err(code: u8) {
        obs_mut(|o| {
            o.err_cnt += 1;
            o.err_code = code;
        });
    }

    fn on_raw(f: &Frame<'_>) {
        obs_mut(|o| {
            o.raw.cnt += 1;
            o.raw.proto = f.proto_ctrl;
            o.raw.echo = f.echo_value;
            o.raw.len_field = f.len;
            o.raw.is_read = f.is_read();
            o.raw.has_data = !f.data.is_empty();
            o.raw.user = f.user;
            o.raw.dst = f.dst;
        });
    }

    #[cfg(all(
        feature = "feat-addr",
        feature = "feat-src",
        feature = "feat-echo",
        feature = "feat-crc16"
    ))]
    #[test]
    fn crc_and_encode() {
        assert_eq!(crc16(b"123456789"), 0x4B37);
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);

        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.send(0, PROTO_ECHO, C_1U, 5, &[], 0).unwrap();
        expect_out(&out, b"\xAF\x55\x20\x10\x00\x00\x05");
        // 写方向声明长度与实际字节数不一致 → 拒绝
        assert_eq!(n.send(0, 0, C_1U_D, 0, &[0x00], 4), Err(Error::BadArg));
        // 读请求不得携带数据
        assert_eq!(n.send(0, 0, R_1U_D, 0, &[0x00], 1), Err(Error::BadArg));

        // 双地址：地址宽度写在协议控制 bit4:3
        let (mut tx2, mut rx2, out2) = bufs();
        let mut cfg = config(&mut tx2, &mut rx2, &out2);
        cfg.addr = 1;
        let mut n2 = Node::new(cfg).unwrap();
        n2.send(0xA5, PROTO_M_S | PROTO_ECHO | PROTO_A2, C_1U, 5, &[], 0)
            .unwrap();
        expect_out(&out2, b"\xAF\x55\xB0\x10\x00\x00\xA5\x00\x01\x00\x05");

        // CRC16：长度字段 1 字节 → 2 字节校验
        let (mut tx3, mut rx3, out3) = bufs();
        let mut n3 = Node::new(config(&mut tx3, &mut rx3, &out3)).unwrap();
        n3.send(0, PROTO_ECHO | PROTO_CRC, C_1U_D, 5, &[0x00], 1)
            .unwrap();
        expect_out(&out3, b"\xAF\x55\x60\x14\x00\x00\x05\x01\x00\x04\x87");

        // 最小帧
        let (mut tx4, mut rx4, out4) = bufs();
        let mut n4 = Node::new(config(&mut tx4, &mut rx4, &out4)).unwrap();
        n4.send(0, 0, 0, 0, &[], 0).unwrap();
        expect_out(&out4, b"\xAF\x55\x00\x00");
    }

    #[test]
    fn header_and_bad_frame() {
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        assert_eq!(n.feed(b"\xAF\x00"), 0);
        assert_eq!(n.feed(b"\xAF\x54\x20\x10\x05"), 0);
        let st = n.stats();
        assert_eq!((st.bad, st.frames), (2, 0));
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn echo_is_allocated_from_zero() {
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();

        // 不带 ECHO 的帧不消耗序号
        n.send(0, 0, 0, 0, &[], 0).unwrap();
        out.borrow_mut().clear();
        n.send(0, PROTO_ECHO, C_1U, 5, &[], 0).unwrap();
        expect_out(&out, b"\xAF\x55\x20\x10\x00\x00\x05");

        out.borrow_mut().clear();
        n.send(0, PROTO_ECHO, C_1U, 5, &[], 0).unwrap();
        expect_out(&out, b"\xAF\x55\x20\x10\x01\x00\x05");

        // 0xFFFE -> 0xFFFF -> 0x0000
        n.echo_next = 0xFFFE;
        out.borrow_mut().clear();
        for _ in 0..3 {
            n.send(0, PROTO_ECHO, C_1U, 5, &[], 0).unwrap();
        }
        expect_out(
            &out,
            b"\xAF\x55\x20\x10\xFE\xFF\x05\xAF\x55\x20\x10\xFF\xFF\x05\xAF\x55\x20\x10\x00\x00\x05",
        );
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn command_key_ignores_user() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.bind(C_1U, on_cmd).unwrap();

        n.feed(b"\xAF\x55\x20\x10\x34\x12\x05");
        assert_eq!(obs(|o| o.biz.cmd_cnt), 1);
        assert_eq!(obs(|o| o.biz.user), 5);
        assert_eq!(obs(|o| o.raw.cnt), 1);
        // 回传值原样回填
        expect_out(&out, b"\xAF\x55\x20\x10\x34\x12\x05");

        // 同一 cmd_ctrl、不同 user：仍命中同一绑定，user 只作为数据下发
        out.borrow_mut().clear();
        n.feed(b"\xAF\x55\x00\x10\x05");
        assert_eq!(obs(|o| o.biz.cmd_cnt), 2);
        assert_eq!(obs(|o| o.raw.proto), 0);

        out.borrow_mut().clear();
        n.feed(b"\xAF\x55\x20\x10\x34\x12\xFF");
        assert_eq!(obs(|o| o.biz.user), 0xFF);
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn read_and_write_are_distinct_commands() {
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        let (w, r) = (Rc::new(RefCell::new(0)), Rc::new(RefCell::new(0)));
        let (hw, hr) = (w.clone(), r.clone());
        n.bind(C_1U, move |_, _| {
            *hw.borrow_mut() += 1;
            Reply::ok()
        })
        .unwrap();
        n.bind(R_1U, move |_, _| {
            *hr.borrow_mut() += 1;
            Reply::ok()
        })
        .unwrap();

        n.feed(b"\xAF\x55\x00\x10\x05");
        assert_eq!((*w.borrow(), *r.borrow()), (1, 0));
        n.feed(b"\xAF\x55\x00\x50\x05");
        assert_eq!((*w.borrow(), *r.borrow()), (1, 1));
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn unbound_command_yields_error_frame() {
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.bind(C_1U, on_cmd).unwrap();
        n.feed(b"\xAF\x55\x20\x20\x34\x12\x05\x00");
        expect_out(&out, b"\xAF\x55\x20\xA0\x34\x12\x01\x00");
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn handler_code_and_echo_reply() {
        reset();
        obs_mut(|o| o.ret = err::PARAM);
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.bind(C_1U_D, on_cmd).unwrap();
        n.feed(b"\xAF\x55\x20\x14\x34\x12\x05\x01\x00");
        expect_out(&out, b"\xAF\x55\x20\xA0\x34\x12\x02\x00");

        reset();
        obs_mut(|o| o.resp = vec![0xAA]);
        let (mut tx2, mut rx2, out2) = bufs();
        let mut n2 = Node::new(config(&mut tx2, &mut rx2, &out2)).unwrap();
        n2.bind(C_1U_D, on_cmd).unwrap();
        n2.feed(b"\xAF\x55\x20\x14\x34\x12\x05\x01\x00");
        // user 沿用请求的 5，不是回调自己填的
        expect_out(&out2, b"\xAF\x55\x20\x14\x34\x12\x05\x01\xAA");
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn reply_cannot_change_command_width() {
        reset();
        obs_mut(|o| o.resp = vec![0xAA, 0xBB]);
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.bind(C_1U, on_cmd).unwrap();

        // 请求没有长度字段（len_size=0）却回 2 字节数据：库回 LENGTH，cmd 沿用 0x10
        n.feed(b"\xAF\x55\x20\x10\x34\x12\x05");
        expect_out(&out, b"\xAF\x55\x20\xA0\x34\x12\x11\x00");
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn read_request_ends_at_len_field() {
        reset();
        obs_mut(|o| o.resp = vec![0xAA, 0xBB, 0xCC, 0xDD]);
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.bind(R_1U_D, on_cmd).unwrap();

        assert_eq!(n.feed(b"\xAF\x55\x20\x54\x34\x12\x05\x04"), 1);
        // 从机侧：没有数据域，长度字段只是声明
        assert!(obs(|o| o.raw.is_read));
        assert_eq!(obs(|o| o.raw.len_field), 4);
        assert!(!obs(|o| o.raw.has_data));
        assert_eq!(obs(|o| o.biz.in_len), 0);
        expect_out(&out, b"\xAF\x55\x20\x54\x34\x12\x05\x04\xAA\xBB\xCC\xDD");
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn read_over_declared_size_is_param() {
        reset();
        obs_mut(|o| o.resp = vec![1, 2, 3, 4, 5]);
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.bind(R_1U_D, on_cmd).unwrap();
        n.feed(b"\xAF\x55\x20\x54\x34\x12\x05\x04");
        // 错误帧继承 rw：cmd = err|rw|user 2B = 0xE0
        expect_out(&out, b"\xAF\x55\x20\xE0\x34\x12\x02\x00");
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn read_probe_without_len_field() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.bind(R_1U, on_cmd).unwrap();
        n.feed(b"\xAF\x55\x20\x50\x34\x12\x05");
        assert_eq!(obs(|o| o.raw.len_field), 0);
        assert!(obs(|o| o.raw.is_read));
        expect_out(&out, b"\xAF\x55\x20\x50\x34\x12\x05");
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn no_stale_len_field() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.bind(R_1U_D, on_cmd).unwrap();
        n.bind(C_1U, on_cmd).unwrap();

        n.feed(b"\xAF\x55\x20\x54\x34\x12\x05\x04");
        assert_eq!(obs(|o| o.raw.len_field), 4);
        // 无长度字段的帧不残留上一帧的声明值
        n.feed(b"\xAF\x55\x20\x10\x34\x12\x05");
        assert_eq!(obs(|o| o.raw.len_field), 0);
        assert!(!obs(|o| o.raw.is_read));
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn master_read_transaction() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut cfg = config(&mut tx, &mut rx, &out);
        cfg.role = Role::Master; // 主机：读应答按数据域解析
        let mut n = Node::new(cfg).unwrap();

        n.request(0, PROTO_ECHO, R_1U_D, 5, &[], 4, on_reply)
            .unwrap();
        // 请求只声明大小，帧内不带数据
        expect_out(&out, b"\xAF\x55\x20\x54\x00\x00\x05\x04");

        assert_eq!(
            n.feed(b"\xAF\x55\x20\x54\x00\x00\x05\x04\xAA\xBB\xCC\xDD"),
            1
        );
        assert_eq!(obs(|o| o.biz.reply_cnt), 1);
        assert_eq!(obs(|o| o.biz.reply_len), 4);
        assert!(!n.busy());
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn slave_view_of_read_frame_has_no_data() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut cfg = config(&mut tx, &mut rx, &out);
        cfg.role = Role::Slave;
        let mut n = Node::new(cfg).unwrap();
        n.bind(R_1U_D, on_cmd).unwrap();

        // 同一前缀在从机侧止于长度字段，不会误读后面的字节
        assert_eq!(n.feed(b"\xAF\x55\x20\x54\x34\x12\x05\x04"), 1);
        assert_eq!(obs(|o| o.raw.len_field), 4);
        assert!(!obs(|o| o.raw.has_data));
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn request_success_and_error() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.request(0, PROTO_ECHO, C_1U, 5, &[], 0, on_reply).unwrap();
        n.feed(b"\xAF\x55\x20\x10\x00\x00\x05");
        assert_eq!(obs(|o| o.biz.reply_cnt), 1);
        assert_eq!(obs(|o| o.biz.reply_user), 5);
        assert!(!n.busy());

        reset();
        let (mut tx2, mut rx2, out2) = bufs();
        let mut n2 = Node::new(config(&mut tx2, &mut rx2, &out2)).unwrap();
        n2.bind_error(err::PARAM, on_err).unwrap();
        n2.request(0, PROTO_ECHO, C_1U, 5, &[], 0, on_reply)
            .unwrap();
        n2.feed(b"\xAF\x55\x20\xA0\x00\x00\x02\x00");
        assert_eq!(obs(|o| o.biz.reply_cnt), 0);
        assert_eq!(obs(|o| (o.err_cnt, o.err_code)), (1, err::PARAM));
        assert!(!n2.busy());
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn request_requires_echo_and_matches_by_echo() {
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        assert_eq!(
            n.request(0, 0, C_1U, 5, &[], 0, on_reply),
            Err(Error::BadArg)
        );

        n.request(0, PROTO_ECHO, C_1U, 5, &[], 0, on_reply).unwrap();
        n.feed(b"\xAF\x55\x20\x14\x78\x56\x05\x01\xAA");
        assert_eq!(obs(|o| o.biz.reply_cnt), 0);
        assert!(n.busy());
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn retry_window_and_abort() {
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.request(0, PROTO_ECHO, C_1U, 5, &[], 0, on_reply).unwrap();

        let before = out.borrow().len();
        n.poll(10); // 首次计时，不重发
        assert_eq!(out.borrow().len(), before);
        n.poll(20); // 10 ms 窗口到期，重发一次
        assert_eq!(out.borrow().len(), before + 7);

        // 点对点直连没有地址，可以并行登记，回传值各不相同
        n.request(0, PROTO_ECHO, C_1U, 5, &[], 0, on_reply).unwrap();
        assert_eq!(&out.borrow()[before + 7..], b"\xAF\x55\x20\x10\x01\x00\x05");

        n.abort();
        assert!(!n.busy());
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn retry_times_out_after_five_tries() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.bind_error(err::TIMEOUT, on_err).unwrap();
        n.request(0, PROTO_ECHO, C_1U, 5, &[], 0, on_reply).unwrap();

        let first = out.borrow().len();
        // 首发 + t=10/20/30/40 各重传一次 = 5 次，t=50 判超时
        for t in (0..=50u32).step_by(10) {
            n.poll(t);
        }
        assert_eq!(out.borrow().len() - first, 4 * 7);
        assert_eq!(obs(|o| (o.err_cnt, o.err_code)), (1, err::TIMEOUT));
        assert!(!n.busy());
    }

    #[cfg(all(feature = "feat-echo", feature = "feat-crc16"))]
    #[test]
    fn frame_len_and_embedded_header() {
        assert_eq!(frame_len(b"\xAF\x55\x20\x10\x34\x12\x05"), Some(7));
        assert_eq!(frame_len(b"\xAF\x55\x60\x14\x34\x12\x05"), None);
        assert_eq!(frame_len(b"\xAF\x55\x20\x14\x34\x12\x05\x02"), Some(10));
        assert_eq!(frame_len(b"\xAF\x55\x00\x10\x05"), Some(5));
        // 读请求止于长度字段；同一前缀按应答算则是 12 字节
        assert_eq!(frame_len(b"\xAF\x55\x20\x54\x34\x12\x05\x04"), Some(8));
        assert_eq!(
            frame_len_ex(b"\xAF\x55\x20\x54\x34\x12\x05\x04", true),
            Some(12)
        );
        // 读请求的长度字段不参与写方向的长度预判
        assert_eq!(frame_len(b"\xAF\x55\x00\x54\x05\xFF"), Some(6));
        assert_eq!(Node::frame_len(b"\xAF\x55\x00\x10\x05"), Some(5));

        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        assert_eq!(n.feed(b"\xAF\x55\x00\x04\x04\xAF\x55\x10\x05\xAF"), 1);
    }

    #[cfg(feature = "feat-crc16")]
    #[test]
    fn strict_mode_rejects_frame_without_crc() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut cfg = config(&mut tx, &mut rx, &out);
        cfg.require_crc = true;
        let mut n = Node::new(cfg).unwrap();
        n.bind(C_1U, on_cmd).unwrap();
        assert_eq!(n.feed(b"\xAF\x55\x20\x10\x34\x12\x05"), 0);
        assert_eq!(obs(|o| o.biz.cmd_cnt), 0);
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-echo"))]
    #[test]
    fn slave_address_filter() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut cfg = config(&mut tx, &mut rx, &out);
        cfg.addr = 0xA5;
        let mut n = Node::new(cfg).unwrap();
        n.bind(C_1U, on_cmd).unwrap();

        // 错地址：静默丢弃，不应答
        n.feed(b"\xAF\x55\x30\x10\x34\x12\xA6\x00\x05");
        assert_eq!(obs(|o| o.biz.cmd_cnt), 0);
        assert!(out.borrow().is_empty());

        // 正确地址：应答地址回填从机自身
        n.feed(b"\xAF\x55\x30\x10\x34\x12\xA5\x00\x05");
        assert_eq!(obs(|o| o.biz.cmd_cnt), 1);
        expect_out(&out, b"\xAF\x55\x30\x10\x34\x12\xA5\x00\x05");
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-echo"))]
    #[test]
    fn addr_zero_drops_addressed_frames() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        n.bind(C_1U, on_cmd).unwrap();
        n.feed(b"\xAF\x55\x30\x10\x34\x12\xA5\x00\x05");
        assert_eq!(obs(|o| o.biz.cmd_cnt), 0);
        assert!(out.borrow().is_empty());
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-echo"))]
    #[test]
    fn host_claims_addressed_reply_and_error() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut cfg = config(&mut tx, &mut rx, &out);
        cfg.role = Role::Master;
        let mut n = Node::new(cfg).unwrap();
        n.bind_error(err::PARAM, on_err).unwrap();

        n.request(0xA5, PROTO_ECHO | PROTO_A2, C_1U, 5, &[], 0, on_reply)
            .unwrap();
        n.feed(b"\xAF\x55\x30\x10\x00\x00\xA5\x00\x05");
        assert_eq!(obs(|o| o.biz.reply_cnt), 1);
        assert!(!n.busy());

        n.request(0xA5, PROTO_ECHO | PROTO_A2, C_1U, 5, &[], 0, on_reply)
            .unwrap();
        n.feed(b"\xAF\x55\x30\xA0\x01\x00\xA5\x00\x02\x00");
        assert_eq!(obs(|o| (o.biz.reply_cnt, o.err_cnt)), (1, 1));
        assert!(!n.busy());
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-src", feature = "feat-echo"))]
    #[test]
    fn dual_address_request_and_reply() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut cfg = config(&mut tx, &mut rx, &out);
        cfg.addr = 0x0100;
        let mut n = Node::new(cfg).unwrap();
        n.send(0xA5, PROTO_M_S | PROTO_ECHO | PROTO_A2, C_1U, 5, &[], 0)
            .unwrap();
        expect_out(&out, b"\xAF\x55\xB0\x10\x00\x00\xA5\x00\x00\x01\x05");

        reset();
        let (mut tx2, mut rx2, out2) = bufs();
        let mut cfg2 = config(&mut tx2, &mut rx2, &out2);
        cfg2.addr = 0xA5;
        let mut s = Node::new(cfg2).unwrap();
        s.bind(C_1U, on_cmd).unwrap();
        s.feed(b"\xAF\x55\xB0\x10\x34\x12\xA5\x00\x00\x01\x05");
        // 目标 = 请求源地址 0x0100，源 = 自身 0xA5
        expect_out(&out2, b"\xAF\x55\xB0\x10\x34\x12\x00\x01\xA5\x00\x05");
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-echo"))]
    #[test]
    fn addressed_error_frame_uses_two_byte_user() {
        reset();
        obs_mut(|o| o.ret = err::PARAM);
        let (mut tx, mut rx, out) = bufs();
        let mut cfg = config(&mut tx, &mut rx, &out);
        cfg.addr = 0xA5;
        let mut n = Node::new(cfg).unwrap();
        n.bind(C_1U, on_cmd).unwrap();
        n.feed(b"\xAF\x55\x30\x10\x34\x12\xA5\x00\x05");
        expect_out(&out, b"\xAF\x55\x30\xA0\x34\x12\xA5\x00\x02\x00");
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-src", feature = "feat-echo"))]
    #[test]
    fn m_s_requires_addr_and_local_source() {
        // 0x80 = m_s，但 addr_size=0 -> 帧非法
        assert_eq!(frame_len(b"\xAF\x55\x80\x10"), None);

        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        assert_eq!(
            n.send(0xA5, PROTO_M_S | PROTO_ECHO, C_1U, 5, &[], 0),
            Err(Error::BadArg)
        );
        assert_eq!(
            n.send(0xA5, PROTO_M_S | PROTO_ECHO | PROTO_A2, C_1U, 5, &[], 0),
            Err(Error::BadArg)
        );
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-src", feature = "feat-echo"))]
    #[test]
    fn bus_is_serial_exchange_is_parallel() {
        let (mut tx, mut rx, out) = bufs();
        let mut cfg = config(&mut tx, &mut rx, &out);
        cfg.addr = 0x0100;
        let mut n = Node::new(cfg).unwrap();

        n.request(0xA5, PROTO_ECHO | PROTO_A2, C_1U, 5, &[], 0, on_reply)
            .unwrap();
        assert_eq!(
            n.request(0xA6, PROTO_ECHO | PROTO_A2, C_1U, 5, &[], 0, on_reply),
            Err(Error::Busy)
        );

        n.abort();
        n.request(
            0xA5,
            PROTO_M_S | PROTO_ECHO | PROTO_A2,
            C_1U,
            5,
            &[],
            0,
            on_reply,
        )
        .unwrap();
        n.request(
            0xA6,
            PROTO_M_S | PROTO_ECHO | PROTO_A2,
            C_1U,
            5,
            &[],
            0,
            on_reply,
        )
        .unwrap();
        assert!(n.busy());
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn tx_slots_are_recycled() {
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        for _ in 0..REQ_SLOTS {
            n.request(0, PROTO_ECHO, C_1U, 5, &[], 0, on_reply).unwrap();
        }
        assert_eq!(
            n.request(0, PROTO_ECHO, C_1U, 5, &[], 0, on_reply),
            Err(Error::NoSpace)
        );
        n.abort();
        // abort 只置 inactive；下一次 request 会回收槽位
        n.request(0, PROTO_ECHO, C_1U, 5, &[], 0, on_reply).unwrap();
        assert!(n.busy());
    }

    #[cfg(feature = "feat-echo")]
    #[test]
    fn duplicate_request_replays_cached_reply() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut dup = [0u8; 64];
        let mut cfg = config(&mut tx, &mut rx, &out);
        cfg.dup_buf = Some(&mut dup);
        let mut n = Node::new(cfg).unwrap();
        n.bind(C_1U, on_cmd).unwrap();

        n.feed(b"\xAF\x55\x20\x10\x34\x12\x05");
        let once = out.borrow().clone();
        n.feed(b"\xAF\x55\x20\x10\x34\x12\x05");
        assert_eq!(&out.borrow()[once.len()..], &once[..]);
        // 去重命中不会重复进业务回调
        assert_eq!(obs(|o| o.biz.cmd_cnt), 1);
    }

    #[cfg(all(feature = "feat-addr", feature = "feat-src"))]
    #[test]
    fn raw_hook_sees_protocol_business_sees_data() {
        reset();
        let (mut tx, mut rx, out) = bufs();
        let mut cfg = config(&mut tx, &mut rx, &out);
        cfg.addr = 0xA5;
        cfg.role = Role::Slave;
        let mut n = Node::new(cfg).unwrap();
        n.bind(C_1U, on_cmd).unwrap();

        n.feed(b"\xAF\x55\x30\x10\x34\x12\xA5\x00\x07");

        // 业务侧：只有 user 与数据域
        assert_eq!(obs(|o| o.biz.cmd_cnt), 1);
        assert_eq!(obs(|o| (o.biz.user, o.biz.in_len)), (7, 0));
        // 协议侧：地址、回传值、控制字节都在钩子里
        assert_eq!(obs(|o| o.raw.cnt), 1);
        assert_eq!(
            obs(|o| (o.raw.proto, o.raw.echo, o.raw.dst)),
            (0x30, 0x1234, 0xA5)
        );
        assert_eq!(
            obs(|o| (o.raw.user, o.raw.is_read, o.raw.has_data)),
            (7, false, false)
        );
        // 应答 user 沿用请求，回传值原样回填
        expect_out(&out, b"\xAF\x55\x30\x10\x34\x12\xA5\x00\x07");
    }

    #[cfg(not(feature = "feat-echo"))]
    #[test]
    fn echo_frame_unsupported_when_trimmed() {
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        assert_eq!(n.feed(b"\xAF\x55\x20\x10\x34\x12\x05"), 0);
        assert!(n.stats().unsupported >= 1);
    }

    #[cfg(not(feature = "feat-crc16"))]
    #[test]
    fn crc16_frame_unsupported_when_trimmed() {
        let (mut tx, mut rx, out) = bufs();
        let mut n = Node::new(config(&mut tx, &mut rx, &out)).unwrap();
        assert_eq!(n.feed(b"\xAF\x55\x40\x14\x05\x01\x00\x00\x00"), 0);
        assert_eq!(n.stats().unsupported, 1);
    }
}
