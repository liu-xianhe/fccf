# FCCF Verilog IP 核

可综合的纯 RTL 帧编解码 IP，实现 FCCF **v0.5 帧格式**（2 字节地址 + 条件 CRC32 + 全字段小端）与 **v0.4.2 抗干扰行为**。
与 [C](../c/README.md) / [Zig](../zig/README.md) / [Rust](../rust/README.md) / [Python](../python/README.md) 四套软件实现逐字节对齐，
用于 FPGA / ASIC 侧直接接 UART、SPI 等裸字节流。

> 范围说明：本 IP 只做**帧编码与帧解析**（含 CRC、长度预判、重同步、静默超时、统计）。
> 主机事务层（10 ms 超时重发、50 ms 预算、从机去重、按指令号回调绑定、应答组帧）**不在 RTL 内**，
> 由上层逻辑或 MCU 软件实现。这样 IP 保持无状态、单时钟域、可流水，也便于挂在 AXI-Stream / Wishbone 后面。

---

## 快速开始

```bash
# 工程根目录下
./verilog/run.sh            # iverilog 仿真 49 + 12 条断言 + 与 C 编码器逐字节 diff
./verilog/run.sh sim        # 只跑仿真
./verilog/run.sh clean      # 清产物

# 有 make 的环境等价命令
make -f verilog/Makefile all
```

依赖：`iverilog` + `vvp`（仿真必需）、`zig cc`（生成 C 参考向量，本机无 gcc）。
`gtkwave verilog/sim/fccf.vcd` 可看波形。

当前结果：**49/49 断言通过**，C 与 RTL 的 8 组帧字节流 `diff` 完全一致。

---

## 文件

| 路径 | 说明 |
| --- | --- |
| `rtl/fccf_defs.vh` | 控制位 / 错误码宏，与 `c/src/fccf_def.h` 逐位一致 |
| `rtl/fccf_crc16.v` | CRC16-MODBUS 逐字节累加器（8 次 LFSR 展开成组合逻辑） |
| `rtl/fccf_crc32_acc.v` | CRC32-ISO-HDLC 逐字节累加器（zlib 兼容） |
| `rtl/fccf_tx.v` | 帧编码器：帧描述 + 数据流 → 字节流 |
| `rtl/fccf_rx.v` | 帧解析器：字节流 → 帧描述 + 数据流 |
| `rtl/fccf_top.v` | 顶层封装（RX + TX，共用 clk/rst_n，互不干扰） |
| `tb/tb_fccf.v` | 统一 testbench：49 条断言、VCD、向量日志 |
| `tb/tb_trim.v` | 功能裁剪 testbench：12 条断言 |
| `tb/gen_vectors.c` | 用 C 公开 API 生成参考字节流 |
| `run.sh` / `Makefile` | 编译、仿真、交叉验证 |

---

## 参数

| 参数 | 默认 | 作用 |
| --- | --- | --- |
| `RX_BUF_SIZE` | `64` | 接收缓冲字节数，也是允许的最大整帧长度（含帧头与 CRC）。必须 ≥ 4 |
| `IDLE_CYCLES` | `0` | 半帧静默超时的时钟拍数，`0` = 关闭。换算：`frame_idle_ms × f_clk / 1000`（例：100 ms @ 100 MHz → `10_000_000`） |
| `RESYNC_TRIES` | `4` | 一个坏帧内最多重同步几次，`0` = 关闭救帧 |
| `ENABLE_ADDR` / `ENABLE_SRC` / `ENABLE_ECHO` | `1` | 功能裁剪：地址段 / 源地址 / 回显，`0` = 关闭 |
| `ENABLE_CRC16` / `ENABLE_CRC32` / `ENABLE_LONG` | `1` | 功能裁剪：CRC16 / CRC32 / 4 字节长度，`0` = 关闭 |

---

## 接口

全部信号**同步于 `clk` 上升沿**，`rst_n` 低有效异步复位。字节流统一用 `valid/ready`：
只有 `*_valid && *_ready` 才算传输一个字节。

### 接收侧（`fccf_rx`）

| 信号 | 方向 | 位宽 | 说明 |
| --- | --- | --- | --- |
| `cfg_require_crc` | in | 1 | 严格模式：拒收控制字节不带 CRC 的候选帧 |
| `cfg_addr_check` | in | 1 | 1 = 按 `cfg_addr` 过滤目标地址 |
| `cfg_addr` | in | 16 | 本机地址 |
| `cfg_resync_en` | in | 1 | 1 = 坏帧内尝试重同步救帧 |
| `din` / `din_valid` / `din_ready` | in/out | 8/1/1 | 接收字节流 |
| `frame_valid` | out | 1 | 帧收齐且校验通过，**单拍脉冲** |
| `frame_cmd` | out | 32 | 指令值（无指令字段时为 0） |
| `frame_dst` / `frame_src` | out | 16 | 目标 / 源地址 |
| `frame_echo` | out | 1 | 控制字节 bit5 |
| `frame_has_cmd` | out | 1 | 是否存在指令字段（区分「指令值为 0」和「无指令」） |
| `frame_len` | out | 32 | 数据域字节数 |
| `dout` / `dout_valid` / `dout_ready` / `dout_last` | out/in | 8/1/1/1 | 数据域输出流 |
| `err_valid` / `err_code` | out | 1/8 | 本地错误脉冲：`0x04` FRAME 或 `0x12` UNSUPPORTED（功能被裁） |
| `stat_frames` / `stat_bad` / `stat_drop` / `stat_resync` / `stat_unsupported` | out | 32×5 | 只增计数器（`unsupported` = 收到被裁功能控制位的帧数） |

时序：

```
din:        AF 24 05 ...
frame_valid:        __/‾‾\__           (帧描述同拍有效，上层需自己锁存)
dout_valid:            ____/‾‾\__      (数据从 frame_valid 的下一拍开始)
dout_last:             _______/‾‾\__   (最后一个数据字节)
din_ready:  ‾‾‾‾‾‾‾‾‾‾‾‾‾\____/‾‾   (输出数据 / 重同步期间拉低，反压上游)
```

- 帧数据**先整帧缓存、CRC 通过后才吐出**，坏帧不会漏出半个数据域。
- `frame_len == 0` 时不产生 `dout_valid`，只有一拍 `frame_valid`。
- 输出期间 `din_ready = 0`，上游必须能背压（UART 接收 FIFO 建议 ≥ 一帧）。
- 地址不匹配的帧：`stat_frames` 仍计数，但 `frame_valid` 不拉高、数据不输出。

### 发送侧（`fccf_tx`）

| 信号 | 方向 | 位宽 | 说明 |
| --- | --- | --- | --- |
| `req_valid` / `req_ready` | in/out | 1 | 帧描述握手，`req_ready` 仅 IDLE 时为 1 |
| `req_dst` / `req_src` | in | 16 | 目标 / 源地址（小端写出） |
| `req_addr_en` | in | 1 | 输出 2 字节目标地址 |
| `req_with_src` | in | 1 | 额外输出 2 字节源地址 |
| `req_cmd` | in | 32 | 指令值，`0` = 无指令字段（裸数据帧） |
| `req_echo` | in | 1 | 回显位，仅 `req_cmd != 0` 时生效 |
| `req_crc_en` | in | 1 | 帧尾加校验：4 字节长度字段用 4 字节 CRC32，否则 2 字节 CRC16 |
| `req_prefix_en` / `req_prefix` | in | 1/8 | 数据域首字节插入错误码（用于组应答） |
| `req_data_len` | in | 32 | 数据字节数（不含 prefix） |
| `din` / `din_valid` / `din_ready` | in/out | 8/1/1 | 数据域输入流 |
| `dout` / `dout_valid` / `dout_ready` / `dout_last` | out/in | 8/1/1/1 | 编码后的字节流 |
| `busy` / `done` | out | 1/1 | 忙 / 最后一字节发出后的单拍脉冲 |

字段宽度自动选最小（`0 → 无`，`≤0xFF → 1B`，`≤0xFFFF → 2B`，其它 `4B`），
控制字节、CRC 覆盖范围、字节序与 `c/src/fccf.c` 的 `fccf_encode()` 完全一致。
数据区把 `din` 直接透传到 `dout`，因此两侧同拍握手，不需要额外缓冲。

---

## CRC 约定（容易踩坑）

校验宽度由**长度字段宽度**决定：`len_size=4` 时用 CRC32-ISO-HDLC（zlib 兼容，poly `0xEDB88320`，
init/xorout `0xFFFFFFFF`），否则用 CRC16-MODBUS（poly `0xA001`，init `0xFFFF`）。
两者都覆盖**校验字段之前的全部字节**，输出标准寄存器值，帧尾一律低字节先发。
两个累加器（含 `fccf_crc32_acc`）都由控制字节的 `crc` 位使能，Rx/Tx 各算两路再按宽度选一路。

| 帧内容 | 标准 CRC | 线上字节 | C 返回值 |
| --- | --- | --- | --- |
| `AF 65 05 01 00` | `0x45FF` | `FF 45` | `0x45FF` |
| 5 × `0x00` | `0x0024` | `24 00` | `0x0024` |
| `"123456789"` | `0x4B37` | `37 4B` | `0x4B37` |
| CRC32：`"123456789"` | `0xCBF43926` | `26 39 F4 CB` | `0xCBF43926` |
| CRC32：5 × `0x00` | `0xC622F71D` | `1D F7 22 C6` | `0xC622F71D` |

v0.4.3 及以前帧尾是高字节先发，v0.4.4 起改为小端；v0.5 起 4 字节长度字段改 CRC32。
五套实现与全部测试向量已同步。CRC16 可直接用 Modbus 工具核对，CRC32 与 `zlib.crc32` 一致。

---

## 与 C v0.5 的行为对照

| C 行为 | RTL 对应 |
| --- | --- |
| `rx_byte` 状态机 | `fccf_rx` 的 `ST_HEAD/CTRL/DST/SRC/USER/LEN/DATA/CRC` |
| 控制字节 `0x00` 静默丢弃 | `ST_CTRL` 里 `b == 8'h00` 直接复位，不报错不计数 |
| `require_crc` 严格模式 | `cfg_require_crc` |
| `go_data` 容量预判（`data_len + CRC 尾 ≤ rx_cap`） | `t_go_data` 的 `dlen + tail > RX_BUF_SIZE - p_after` |
| `go_src/go_user/go_len` 失败逐层传回（防 32 位左移 UB） | 跳转链用 `fail_pending` 统一作废整帧，另有 `need == 0` 自检 |
| `rx_resync` 从已收字节找下一个 `0xAF` 重放 | `replay_active` + `replay_idx/replay_end`，上限 `RESYNC_TRIES` |
| `frame_idle_ms` 半帧静默超时 | `IDLE_CYCLES`（时钟拍） |
| 一次 `feed` 只上报一次 FRAME | 一个坏帧链只拉高一次 `err_valid` |
| 数据域按长度收集，不扫描 `0xAF` | 同；只有所在帧判坏后才会重放 |
| `fccf_stats`（frames/bad/drop/resync） | 四个 32 位只增计数器 |
| `fccf_encode` / `width_code` | `fccf_tx` / `width_code` |

差异（有意为之，文档已标注）：

- RTL 不做「按指令号回调绑定」「应答自动组帧」「主机超时重发」「从机去重」——这些是事务层职责。
- 地址过滤在帧收齐后做，不匹配时仍计入 `stat_frames`（C 里 `feed` 也计 `frames`）。
- 重放期间若救出一帧，坏帧尾部剩余字节会被丢弃，不会继续重放（软件会继续扫）。

---

## 集成要点

1. **缓冲尺寸**：`RX_BUF_SIZE` 必须 ≥ `2 + 3(目标) + 3(源) + 4(指令) + 4(长度) + 最大数据长 + 2(CRC)`。
   每加 1 字节缓冲约多 8 个触发器 + 少量比较逻辑。
2. **静默超时换算**：`IDLE_CYCLES = frame_idle_ms × f_clk(kHz)`。100 MHz 下 100 ms → `10_000_000`。
   设太小会误杀长帧（低波特率 9600 时一帧可达 11.5 ms），设太大则残帧粘连风险上升。
3. **背压**：`din_ready` 在输出数据与重同步期间为 0。UART 接收侧要配 FIFO 或 DMA，不要直接把
   无缓冲的 UART rx 数据线硬接到 `din`。
4. **CRC 性能**：每字节 8 次 LFSR 迭代展开成纯组合逻辑，单周期完成，无多周期路径；
   高时钟频率下若成为关键路径，可在 `crc_step` 输出插一级寄存并相应调整握手。
5. **严格模式**：总线上有别的数据时必须 `cfg_require_crc = 1`；否则 `AF 24 05` 这类 3 字节组合
   会被当成合法帧。若连救帧这次猜测也不想要，置 `cfg_resync_en = 0` 或 `RESYNC_TRIES = 0`。
6. **统计**：`stat_bad` / `stat_drop` 长时间不涨说明线路干净；涨得快多半是波特率或 CRC 配置不一致。
7. **资源**（`RX_BUF_SIZE=64`，未综合实测，仅结构估算）：RX 约 512 个触发器（帧缓冲）+ 状态机
   与计数器约 200 个触发器；TX 约 150 个触发器；两个 CRC 展开各约 8 级异或。
   **无乘法器、无除法器、无块 RAM、无三态**，全部可综合到普通 FPGA LUT/FF。

---

## 测试

`tb/tb_fccf.v` 共 49 条断言，分四组：

- **RX 向量（1–10）**：README 全部帧示例、CRC 对错、主从地址、裸数据、2 字节指令、`AF 00` 静默、一包两帧。
- **抗干扰（11–19）**：严格模式、4 KB 伪随机噪声、超长声明不吞真帧、坏帧救真帧 / 关闭救帧、
  半帧静默超时、地址过滤、11 字节缓冲下「帧尾 CRC 放不下」整帧作废。
- **TX 向量（20–27）**：8 组请求编码，含自动宽度选择、prefix、地址、CRC16/CRC32（65536 字节数据触发 CRC32）。
- **回环（27–28）**：TX 输出喂回 RX，验证裸数据帧与「数据域含 `AF`」仍解析为单帧。

交叉验证：`tb/gen_vectors.c` 用 C 公开 API `fccf_send_cmd_data()` 编码同样 8 组请求，
`run.sh` 把它的输出与 testbench dump 的 `sim/tx_vectors.log` 做 `diff -u`，结果必须完全一致。

另有 `tb/tb_trim.v`（12 条断言）验证功能裁剪：实例化全部功能关闭的 `fccf_rx` / `fccf_tx`，
检查收到 `addr_en` / `echo` / `crc` 等控制位时报 `err_code = 0x12`、`stat_unsupported` 递增、
不出帧；全裁剪下无功能帧仍可正常收；TX 请求全功能时降级为 `AF 04 05`。`run.sh` 已自动包含它。

## 功能裁剪（Verilog）

6 个 parameter 同时作用于 `fccf_rx` / `fccf_tx` / `fccf_top`，默认全开、帧格式不变：

| parameter | 关闭后行为 |
| --- | --- |
| `ENABLE_ADDR` | RX 收到 `addr_en=1` 报 `0x12`；TX 不生成地址段 |
| `ENABLE_SRC` | RX 收到 `m_s=1` 报 `0x12`；TX 不生成源地址 |
| `ENABLE_ECHO` | RX 收到 `echo=1` 报 `0x12`；TX 不置回显位 |
| `ENABLE_CRC16` | RX 收到短数据带 CRC 报 `0x12`；TX 该帧不带校验；**不例化 CRC16 累加器** |
| `ENABLE_CRC32` | RX 收到 4 字节长度 + CRC 报 `0x12`；TX 该帧不带校验；**不例化 CRC32 累加器** |
| `ENABLE_LONG` | RX 收到 4 字节长度字段报 `0x12`；TX 无法编码超长帧 |

CRC 累加器用 `generate if` 按开关条件例化，关闭时输出常量 0，综合器不会生成对应逻辑，
从而真正节省 LUT / FF。示例：

```verilog
fccf_rx #(
    .RX_BUF_SIZE(64),
    .ENABLE_CRC32(0), .ENABLE_LONG(0)   // 只要短数据 + CRC16
) u_rx ( ... );
```

> 已知限制：RTL 尚未做综合 / 时序收敛 / 上板联调；`REPLAY` 扫描是 `RX_BUF_SIZE` 次比较的
> 并行展开，缓冲配得很大时会增加组合逻辑面积，可按需要改成逐级扫描。
