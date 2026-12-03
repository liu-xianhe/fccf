# FCCF Python 版

纯标准库实现，对应协议 **v0.5**（2 字节地址、条件 CRC32、所有多字节字段统一小端）。
行为与 `c/src/fccf.c` / `zig/fccf.zig` / `rust/src/lib.rs` 对齐，共用同一组帧向量。

## 文件

| 文件 | 说明 |
| --- | --- |
| `fccf.py` | 协议实现：`Config` / `Node` / `Frame` / `Response` / `Stats` / `crc16` / `crc32` / `frame_len` |
| `test_fccf.py` | 47 个 `unittest` 用例（编码、解码、绑定、事务、抗干扰、共用向量） |

要求 Python 3.9+，无第三方依赖。

## 快速开始

```python
from fccf import Config, Node, ERR_NONE

sent = []                       # 这里换成串口/SPI 的 write
node = Node(Config(crc=False, write=sent.append))

def on_ping(frame, resp):
    resp.code = ERR_NONE        # 库负责组应答帧

node.bind_cmd(5, on_ping)
node.feed(bytes.fromhex("AF 24 05"))
print(sent[0].hex(" ").upper()) # AF 25 05 01 00
```

主机侧：

```python
from fccf import Config, Node, ERR_TIMEOUT

def uart_write(data: bytes) -> None:
    ...                         # 把 data 原样写到物理层

node = Node(Config(addr=1, write=uart_write))
node.bind_reply(lambda frame: print("reply:", frame.cmd))
node.bind_error(ERR_TIMEOUT, lambda code: print("timeout"))

node.send_cmd(0xA5, 5)          # 只发指令
node.send_data(0xA5, b"hello")  # 裸数据
node.send_cmd_data(0xA5, 6, b"\x01\x02")

# 收到字节就喂进去（可以分包）
node.feed(uart_read())

# 建议每 1 ms 调一次，驱动重发 / 超时 / 半帧丢弃
node.poll(now_ms)
```

## 配置

`Config` 字段与默认值：

| 字段 | 默认值 | 说明 |
| --- | --- | --- |
| `addr` | `0` | 本机地址，1 ~ `0xFFFE`；`0` = 不启用地址 |
| `dst` | `0` | 默认对端地址，`0` = 不启用地址 |
| `crc` | `True` | 带校验：`len_size=4` 用 CRC32，否则 CRC16 |
| `echo` | `True` | 请求是否要求指令回显 |
| `require_crc` | `False` | 严格模式：只接受带 CRC 的帧；`crc=False` 时自动关闭 |
| `timeout_ms` | `10` | 单轮超时；0 表示用默认值 |
| `retry_budget_ms` | `50` | 事务总预算；小于 `timeout_ms` 时自动抬到 `timeout_ms` |
| `frame_idle_ms` | `100` | 半帧静默超时；0 = 关闭 |
| `resync_tries` | `4` | 坏帧内最多重同步几次；0 = 关闭救帧 |
| `tx_cap` / `rx_cap` | `64` / `64` | 收发缓冲字节数；Node 自行分配，最小 6 / 4 |
| `dup_cap` | `64` | 去重缓存字节数；0 = 不去重 |
| `write` | `None` | 发送出口 `write(data: bytes) -> None`，必填（可在构造后赋值） |

配置非法（缓冲太小、地址越界）会抛 `FccfError`，其 `.status` 是 `Status.BAD_ARG`。

## API

### 绑定（回调用闭包捕获上下文，不需要 user 指针）

| 方法 | 回调签名 | 说明 |
| --- | --- | --- |
| `bind_cmd(cmd, fn)` | `fn(frame: Frame, resp: Response) -> None` | 该指令不带数据时触发 |
| `bind_cmd_data(cmd, fn)` | 同上 | 该指令带数据时触发 |
| `bind_data(fn)` | `fn(frame: Frame) -> None` | 裸数据帧（无指令） |
| `bind_reply(fn)` | `fn(frame: Frame) -> None` | 在途事务的应答到达 |
| `bind_error(code, fn)` | `fn(code: int) -> None` | 本地错误；`ERR_ANY` 为兜底 |

查找规则：有数据先查 `bind_cmd_data`，无数据先查 `bind_cmd`，再互为退路；都没命中回 `ERR_UNKNOWN_CMD`。
同一指令号 / 错误码重复绑定会覆盖。C/Zig 的绑定表是定长（12 / 6）槽位，Python 用 `dict`，不限制数量。

### 发送与驱动

| 方法 | 返回 | 说明 |
| --- | --- | --- |
| `send_cmd(dst, cmd)` | `Status` | 只发指令；`cmd=0` 返回 `BAD_ARG` |
| `send_data(dst, data)` | `Status` | 裸数据，无指令字段 |
| `send_cmd_data(dst, cmd, data)` | `Status` | 指令 + 数据；`cmd=0` 等价于 `send_data` |
| `feed(data: bytes)` | `int` | 喂入接收字节，返回收齐的帧数 |
| `poll(now_ms: int)` | `None` | 周期驱动（建议 1 ms） |
| `busy()` | `bool` | 是否有在途事务 |
| `abort()` | `None` | 放弃在途事务 |
| `stats()` | `Stats` | 抗干扰统计快照：`frames` / `bad` / `drop` / `resync` |

`Status`：`OK=0`、`BAD_ARG=-1`、`NO_SPACE=-2`、`TX_BUSY=-3`、`NO_WRITE=-4`（Python 版不做功能裁剪，故无 `DISABLED`）。
发送帧只编码一次，10 ms 一轮重发、50 ms 预算内共 5 次发送，重发逐字节一致；
60 ms 窗口内收到逐字节相同的请求会直接重发缓存应答，不重复执行业务。

### 顶层函数

- `crc16(data) -> int`：CRC16-Modbus 标准寄存器值。线上按小端写出（低字节先发）。
- `crc32(data) -> int`：CRC32-ISO-HDLC（zlib 兼容），`len_size=4` 时使用。
- `frame_len(data) -> int`：按已收到的前缀推算整帧长度，信息不足 / 帧头不对 / 字段非法返回 `-1`；
  纯函数，适合在串口中断里判断「这帧收完了没有」，不做 CRC 校验也不判断地址。

## 帧向量（v0.5，2 字节地址 + 小端校验）

| 场景 | 字节 |
| --- | --- |
| 指令 5 请求 | `AF 24 05` |
| 指令 5 + 1 字节数据 `00` | `AF 25 05 01 00` |
| 同上 + CRC | `AF 65 05 01 00 FF 45` |
| 裸数据 `01 02 03 04` | `AF 01 04 01 02 03 04` |
| 主从地址（目标 00A5、源 0001） | `AF B4 A5 00 01 00 05` |
| 指令 5 + 4 字节数据 | `AF 25 05 04 DE AD BE EF` |
| `"ER"` + 错误码 `03` | `AF 09 45 52 01 03` |

CRC 基准：`crc16(bytes(5)) == 0x0024`（线上 `24 00`），
`crc16(b"123456789") == 0x4B37`（线上 `37 4B`），可直接用 Modbus 工具核对；
CRC32 基准：`crc32(bytes(5)) == 0xC622F71D`、`crc32(b"123456789") == 0xCBF43926`（与 `zlib.crc32` 一致）。

## 测试

```bash
cd python
python3 -m unittest -v test_fccf
```

47 个用例覆盖 CRC16/CRC32 标准值、帧长预判、7 组共用向量、回显/老式应答、地址过滤、
按指令绑定与退路、错误按码绑定与兜底、重发与超时、去重窗口、回调重入保护、
`AF 00` 静默丢弃、`AF` 出现在数据域、严格模式、坏帧救帧、4 KB 噪声、半帧静默超时、
统计与 32 位时间戳回绕。

## 与 C/Zig/Rust 的差异

| 项目 | C / Zig | Rust | Python |
| --- | --- | --- | --- |
| 收发缓冲 | 调用方提供定长数组 | 调用方提供切片 | `Config` 指定容量，Node 自行分配 |
| 回调上下文 | `user` 指针 / `?*anyopaque` | 闭包捕获 | 闭包捕获 |
| 绑定表容量 | 固定 12 / 6 槽 | `Vec`，无上限 | `dict`，无上限 |
| 配置非法 | `fccf_init` 返回 `BAD_ARG` | `Node::init` 返回 `Err` | 构造抛 `FccfError` |
| 运行时错误 | 返回 `fccf_status` | 返回 `Result` | 返回 `Status` |

协议行为、字段宽度选择、CRC 字节序、状态机与事务时序与 C/Zig/Rust 全开配置完全一致。
Python 版始终启用全部功能，不做编译期功能裁剪。
