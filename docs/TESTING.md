# 构建与测试

四套软件实现（C / Zig / Rust / Python）都不依赖第三方库，共用**同一组帧向量**，
保证同一份输入在四种语言里编码出逐字节相同的帧；Verilog IP 核额外把编码字节流与 C 编码器做 `diff`。

> 下表中的路径均相对仓库根目录。

| 实现 | 源文件 | 用例 | 当前结果 |
| --- | --- | --- | --- |
| C | `c/src/fccf.c`、`c/src/crc.c` | `crc_test` 6 + `fccf_test` 185 + `trim_test` 多组合 | 191/191 通过 + 裁剪组合全通过 |
| Zig | `zig/fccf.zig` | 19 个 `test` 块 | 19/19 通过 |
| Rust | `rust/src/lib.rs` | 19 个 `#[test]` | 19/19 通过（各 feature 组合另测） |
| Python | `python/fccf.py` | `python/test_fccf.py` 47 条 | 47/47 通过（仍为 v0.5 协议） |
| Verilog | `verilog/rtl/*.v` | `tb_fccf.v` 49 + `tb_trim.v` 12 条断言 + 8 组 diff | 61/61 通过，diff 一致（仍为 v0.5） |

> **注意**：上表数字为当前实测；第 4 节起的详细用例清单仍是 v0.3「指令模型」的旧描述，
> 与 v0.10 的 `cmd_ctrl` 单键绑定、`user` 不参与匹配不一致，待整体重写。
> 权威用例说明见 [../README.md](../README.md) 与各语言 README。

---

## 1. 环境要求

| 工具 | 版本 | 说明 |
| --- | --- | --- |
| C 编译器 | 支持 C99 | `gcc`、`clang`、`zig cc` 均可；Windows 可用 MinGW |
| make | 可选 | 没有 make 就直接调编译器（见下） |
| Zig | 0.13 及以上 | 仅跑 Zig 实现时需要 |
| Rust | 1.70 及以上 | `cargo test`；无外部依赖，可离线 |
| Python | 3.9 及以上 | 仅跑 Python 实现时需要，无第三方依赖 |
| Icarus Verilog | 支持 `-g2012` | `iverilog` + `vvp`，跑 RTL 仿真 |
| zig cc | 同 C | 交叉验证时编译 `tb/gen_vectors.c`（本机无 gcc） |

---

## 2. 运行

### 2.1 C

```bash
# 方式一: make（推荐）
make -C c/test            # 编译
make -C c/test run        # 编译并依次运行

# 方式二: 直接调编译器（无 make 时）
cd c/test
cc -std=c99 -Wall -Wextra -I../src crc_test.c ../src/crc.c -o crc_test
cc -std=c99 -Wall -Wextra -I../src fccf_test.c ../src/fccf.c ../src/crc.c -o fccf_test
./crc_test
./fccf_test

# 功能裁剪专项：用 -D 覆盖开关，多组合编译运行
cc -std=c99 -Wall -Wextra -DFCCF_FEAT_ADDR=0 -I../src trim_test.c ../src/fccf.c ../src/crc.c -o trim_test
./trim_test
cc -std=c99 -Wall -Wextra -DFCCF_FEAT_CRC16=0 -DFCCF_FEAT_CRC32=0 -I../src trim_test.c ../src/fccf.c ../src/crc.c -o trim_test
./trim_test
```

输出形如：

```
[ok] ModBusCRC16(zeros, 5) == 0x0024
[ok] ModBusCRC16((const uint8_t *)"123456789", 9) == 0x4B37
[ok] ModBusCRC16(zeros, 0) == 0xFFFF
[ok] Crc32ISOHDLC("123456789", 9) == 0xCBF43926
[ok] Crc32ISOHDLC(zeros, 5) == 0xC622F71D
[ok] Crc32ISOHDLC(zeros, 0) == 0x00000000
--- 6/6 passed
```

**退出码**：全部通过返回 `0`，有任一断言失败返回 `1`，可直接用于 CI。

Windows 下注意两点：

- 产物是 `crc_test.exe` / `fccf_test.exe`，`makefile` 已按 `$(OS)` 自动补后缀；
- 用 `zig cc` 时若提示缓存目录不可写，加环境变量
  `ZIG_GLOBAL_CACHE_DIR=<项目>/.zigcache`。

### 2.2 Zig

```bash
zig test zig/fccf.zig
```

输出：

```
1/12 fccf.test.编码: 点对点回显...OK
...
All 12 tests passed.
```

### 2.3 Rust

```bash
cd rust
cargo test
cargo test --offline      # 无网络时
```

输出包含单元测试与 doctest 两部分：

```
running 11 tests
test tests::encode_point_to_point_echo ... ok
...
test result: ok. 11 passed; 0 failed
   Doc-tests fccf
test result: ok. 1 passed; 0 failed
```

### 2.4 Python

```bash
cd python
python3 -m unittest -v test_fccf
```

47 条用例全部通过（`Ran 47 tests ... OK`）。用例覆盖 CRC16/CRC32 标准值、帧长预判、
7 组共用向量、绑定/退路、错误码兜底、重发超时、去重窗口、`AF 00` 静默、
数据域含 `AF`、严格模式、坏帧救帧、4 KB 噪声、半帧静默超时、统计快照与 32 位时间戳回绕。

### 2.5 Verilog

```bash
./verilog/run.sh            # 编译 + 仿真 + C↔RTL 逐字节 diff
./verilog/run.sh sim        # 只跑仿真
./verilog/run.sh clean      # 清掉 sim/ 产物
# 有 make 的环境：make -f verilog/Makefile all
```

脚本会依次：`iverilog -g2012` 编译 → `vvp` 跑 49 条断言 + 12 条裁剪断言（同时写 `verilog/sim/fccf.vcd`
与 `verilog/sim/tx_vectors.log`）→ `zig cc` 编译 `gen_vectors.c` 生成 C 参考向量 →
`diff -u` 比较两者。任一环节失败即非零退出，适合直接挂 CI。

```
==> [2/5] vvp 运行仿真
=== FCCF Verilog testbench: 49 passed, 0 failed ===
ALL PASS
==> [3/5] 功能裁剪专项仿真
=== tb_trim: 12 passed, 0 failed ===
ALL PASS
==> [5/5] diff C 与 RTL 的字节流
OK: C and RTL byte streams are identical
```

---

## 3. 功能裁剪测试

C / Zig / Rust / Verilog 各自验证"关闭功能 → 收到控制位报 `FCCF_ERR_UNSUPPORTED` + 发送降级"，
默认全开的回归测试不受影响。
**Python 版不做裁剪**（解释型语言裁剪不改变产物体积），无裁剪专项测试。

| 语言 | 开关入口 | 裁剪测试 |
| --- | --- | --- |
| C | `-DFCCF_FEAT_*=0` | `c/test/trim_test.c`，多组合编译运行（ADDR / SRC / ECHO / CRC16 / CRC32 / LONG / 全关） |
| Zig | `fccf.zig` 顶部 `pub const feat_*` | 修改常量后 `zig test zig/fccf.zig` |
| Rust | Cargo features | `cargo test --no-default-features --features ... trimming_unsupported` |
| Verilog | module parameter | `verilog/tb/tb_trim.v` 12 条断言，已纳入 `run.sh` |

C 单组合示例：

```bash
cd c/test
cc -std=c99 -Wall -Wextra -DFCCF_FEAT_ADDR=0 -I../src trim_test.c ../src/fccf.c ../src/crc.c -o trim_test
./trim_test        # 关闭 ADDR：收到 addr_en 帧报 0x12，发送不生成地址段
```

Rust 组合示例：

```bash
cd rust
cargo test --offline --no-default-features --features feat-crc16,feat-long trimming_unsupported
```

## 4. 用例清单

### 4.1 CRC（`c/test/crc_test.c`，6 条）

| 断言 | 目的 |
| --- | --- |
| `ModBusCRC16(zeros, 5) == 0x0024` | 标准 CRC-16/MODBUS 值（线上小端 `24 00`），防止改动表算法时静默漂移 |
| `ModBusCRC16("123456789", 9) == 0x4B37` | 对齐 CRC-16/MODBUS 标准值 `0x4B37`（线上小端 `37 4B`） |
| `ModBusCRC16(zeros, 0) == 0xFFFF` | 空输入返回初值 |
| `Crc32ISOHDLC("123456789", 9) == 0xCBF43926` | CRC-32/ISO-HDLC 标准值（zlib 兼容） |
| `Crc32ISOHDLC(zeros, 5) == 0xC622F71D` | 防止 CRC32 实现漂移 |
| `Crc32ISOHDLC(zeros, 0) == 0x00000000` | init ^ xorout |

### 4.2 协议、绑定与事务（`c/test/fccf_test.c`，183 条 / 50 组）

| # | 组 | 断言数 | 覆盖点 |
| --- | --- | --- | --- |
| 1 | 编码：点对点 + 回显 | 2 | `AF 24 05` |
| 2 | 编码：主从地址 | 2 | 目标 + 源地址段，`AF B4 ...` |
| 3 | 编码：指令 + 数据 + 校验 | 2 | `AF 65 05 01 00 FF 45` |
| 4 | 解码：回显应答 | 1 | 无校验帧收齐一帧 |
| 5 | 解码：校验通过 | 2 | 返回帧数 1、不触发错误回调 |
| 6 | 解码：校验错误 | 2 | 丢弃帧并上报 `FCCF_ERR_FRAME` |
| 7 | 从机：回显应答 | 3 | 绑指令 5 → 收到 `AF 24 05` → 回 `AF 25 05 01 00` |
| 8 | 从机：老式应答 | 1 | `echo=0` 成功 → `"OK"` |
| 9 | 从机：老式失败应答 | 1 | `"ER"` + 错误码 `0x03` |
| 10 | 地址过滤 | 2 | 目标非本机：不调回调、不应答 |
| 11 | 主机：应答配对 | 4 | 发送置忙 → 匹配应答清忙 → 回调带指令号 |
| 12 | 超时重发 | 4 | 5 次发送、上报 `TIMEOUT`、事务结束 |
| 13 | 重发一致性 | 2 | 5 份输出逐字节相同 |
| 14 | 去重：窗口内 | 2 | 业务只执行 1 次、应答发 2 次 |
| 15 | 去重：窗口外 | 1 | 超过 `FCCF_DEDUP_MS` 重新执行 |
| 16 | 一包两帧 | 1 | `feed` 返回 2 |
| 17 | 坏校验后重同步 | 1 | 坏帧之后的正常帧仍能解析 |
| 18 | 纯数据帧编码 | 2 | `AF 01 04 01 02 03 04` |
| 19 | 无地址帧接收 | 1 | 本机有地址时，无地址帧不做过滤 |
| 20 | 未绑定指令 | 2 | 不调处理函数，自动回 `AF 25 07 01 01` |
| 21 | 指令数据绑定 | 3 | 只有 `bind_cmd_data` 时带数据帧能命中，回 `AF 25 0A 01 00` |
| 22 | 两张表互为退路 | 1 | 只绑 `bind_cmd`，带数据帧仍能收到 |
| 23 | 用户指针按绑定区分 | 2 | 指令 5 → `mk_a`，指令 6 → `mk_b`，互不干扰 |
| 24 | 裸数据绑定 | 2 | 不绑指令号，`on_data` 收到 4 字节并回 `"OK"` |
| 25 | 错误按码绑定 | 1 | 只绑 `FRAME` 时，超时不触发 |
| 26 | 错误兜底绑定 | 2 | 未匹配的错误落到 `FCCF_ERR_ANY`，`FRAME` 仍走精确绑定 |
| 27 | 绑定表槽位 | 14 | 同号覆盖不占槽；写满后返回 `FCCF_NO_SPACE` |
| 28 | 发送参数校验 | 3 | `cmd == 0`、空指针带长度、绑定 `cmd == 0` 均为 `FCCF_BAD_ARG` |
| 29 | 帧长预判：各档 | 5 | `AF 24 05`→3、`AF 25 05 01 00`→5、带 CRC→7、主从地址→9、裸数据→7 |
| 30 | 帧长预判：失败 | 5 | 空指针 / 不足 2 字节 / 帧头错 / 指令域没收全 / 长度域没收全 → `-1` |
| 31 | 帧长预判：数据未到 | 1 | `AF 05 01 FF` → 259（2 + 1 指令 + 1 长度 + 255 数据） |
| 32 | 帧长预判：超长 | 1 | 4 字节长度域全 `FF` → 溢出/超 `int` 上限 → `-1` |
| 33 | 帧长预判 vs 编码器 | 12 | 编码输出的每段前缀：要么 `-1`，要么等于整帧长 |
| 34 | 严格模式 | 3 | `require_crc` 下无 CRC 帧被拒；带 CRC 帧正常收 |
| 35 | 坏帧里救真帧 | 2 | 外层假帧 CRC 错，重同步救出内嵌的 `AF 24 05` |
| 36 | 超长声明 | 2 | 声明 255 字节数据（缓冲 64）→ 立刻判坏帧，后面的真帧照收 |
| 37 | 4 KB 噪声 | 3 | 伪随机 4096 字节不产生任何帧；之后仍能正常收帧 |
| 38 | 半帧静默超时 | 3 | 断流 100 ms 丢残帧；后续帧不被污染成"带 1 字节数据" |
| 39 | 回调重入 | 3 | 回调里 `feed` 返回 0，正在处理的帧与应答不受影响 |
| 40 | 噪声只报一次 | 3 | 150 字节 / 10 个坏候选帧 → 只触发 1 次 `FRAME` |
| 41 | 抗干扰统计 | 3 | `bad`/`frames`/`resync` 对得上；空指针不崩 |
| 42 | 长度边界 | 3 | 58 字节负载恰好填满 64 字节缓冲，收得下 |
| 43 | 缓冲下限 | 1 | 2 字节缓冲拒绝初始化 |
| 44 | 空控制字 AF 00 | 9 | 不触发回调、不应答、不报错、不计数；后续真帧照收；严格模式同样静默 |
| 45 | 数据域含 AF | 3 | 一帧数据里塞 `AF AF 24 05 00 AF`，仍是一整帧 |
| 46 | 关闭救帧 | 5 | `resync_tries = 0`：坏帧里的 `0xAF` 不再起帧，坏帧照报 |
| 47 | CRC 无处安放 | 4 | 12 字节帧刚好填满缓冲、CRC 没位置：整帧作废计入 `drop`，不做越界移位 |

### 4.3 Zig（38 条）

`编码: 点对点回显`、`编码: 主从地址`、`编码: 指令 + 数据 + 校验`、`编码: 裸数据帧`、
`解码: 带校验帧通过`、`解码: 校验错误上报 FRAME`、`从机: 回显应答`、
`从机: 未绑定的指令回 UNKNOWN_CMD`、`绑定: 指令数据走 cmd_data 表`、`绑定: 两张表互为退路`、
`绑定: 用户指针按指令区分`、`绑定: 裸数据帧不需要指令`、`绑定: 错误按码 + 兜底`、
`从机: 老式失败应答带错误码`、`地址过滤: 非本机静默丢弃`、`主机: 应答配对`、
`重发: 10 ms x 5 次后超时`、`去重: 窗口内只执行一次`、`去重: 窗口外重新执行`、
`绑定: 表满返回 NoSpace`、`frameLen: 各档帧长度`、`frameLen: 信息不足或帧头不对返回 null`、
`frameLen: 长度域未收全时能算出目标长度`、`frameLen: 与编码器输出一致`、
`抗干扰: 严格模式拒收无 CRC 帧`、`抗干扰: 坏帧里救出真帧`、`抗干扰: 声明长度超缓冲不吞后续真帧`、
`抗干扰: 4 KB 噪声不误启动`、`抗干扰: 半帧静默超时丢弃`、`抗干扰: 回调里重入 feed 被忽略`、
`抗干扰: 一段噪声只上报一次 FRAME`、`AF 00 是空控制字: 静默丢弃, 不触发也不报错`、
`AF 00 在严格模式下同样静默丢弃`、`数据域里的 AF 不切帧`、`resync_tries = 0 关闭救帧`、
`字段收齐但帧尾 CRC 放不下: 整帧作废, 不做越界移位`

`frameLen: 与编码器输出一致` 把编码器实际输出的每个前缀都喂给 `frameLen`：返回非 `null` 时必须等于
完整帧长，保证「预判长度」和「编码长度」不会各算一套。

### 4.4 Rust（36 条 + 1 doctest）

`encode_point_to_point_echo`、`encode_with_address`、`encode_cmd_with_crc_and_data`、
`encode_data_frame`、`decode_crc_ok_and_bad`、`slave_echo_reply`、`unbound_cmd_replies_unknown`、
`cmd_data_binding`、`cmd_table_fallback`、`per_binding_capture`、`data_binding_without_cmd`、
`error_by_code_and_fallback`、`slave_legacy_error_reply`、`address_filter_silent`、
`reply_pairing`、`retry_then_timeout`、`dedup_window`、`two_frames_in_one_feed`、
`frame_len_vectors`、`frame_len_rejects_incomplete_or_bad`、`frame_len_before_data_arrives`、
`frame_len_matches_encoder`、`strict_mode_rejects_frames_without_crc`、
`resync_rescues_frame_inside_bad_frame`、`oversized_length_does_not_swallow_next_frame`、
`noise_4kb_no_false_start`、`half_frame_dropped_after_idle`、`noise_reports_single_frame_error`、
`init_rejects_tiny_buffers`、`empty_ctrl_is_silent`、`empty_ctrl_is_silent_in_strict_mode`、
`af_in_payload_does_not_split_frame`、`resync_disabled_has_no_salvage`、
`crc_tail_not_fitting_invalidates_frame`

### 4.5 Python（`python/test_fccf.py`，47 条）

| 组 | 用例数 | 覆盖 |
| --- | --- | --- |
| CRC / 帧长 | 5 | `crc16` / `crc32` 标准值、7 组帧长向量、信息不足 / 4 字节全 `FF` |
| 编码 / 解码 | 12 | 7 组共用向量逐字节比对、CRC16/CRC32 对错、65536 字节数据触发 CRC32、缓冲不足 |
| 绑定与分发 | 11 | 指令 / 指令+数据 / 裸数据 / 应答 / 错误绑定、退路、覆盖、地址过滤、去重 |
| 事务 | 6 | 10 ms × 5 次重发、50 ms 超时、abort、`TX_BUSY` / `NO_WRITE`、32 位回绕 |
| 抗干扰 | 13 | `AF 00`、数据含 `AF`、严格模式、救帧、超长声明、4 KB 噪声、半帧超时、重入、统计、CRC 无处安放 |

### 4.6 Verilog（`verilog/tb/tb_fccf.v` 49 条 + `verilog/tb/tb_trim.v` 12 条）

裁剪专项 `tb_trim.v` 实例化全部功能关闭的 `fccf_rx` / `fccf_tx`，检查：
收到 `addr_en` / `echo` / `crc` 控制位上报 `0x12`、`stat_unsupported` 计数、不出帧；
全裁剪下无功能帧仍可正常接收；TX 请求全功能时降级为 `AF 04 05`（不生成地址/源/回显/校验）。

| 组 | 断言数 | 覆盖 |
| --- | --- | --- |
| RX-01 ~ RX-10 | 14 | README 全部帧向量、CRC16/CRC32 对错、主从地址、裸数据、2 字节指令、`AF 00` 静默、一包两帧 |
| RX-11 ~ RX-19 | 14 | 严格模式、4 KB 伪随机噪声、超长声明不吞真帧、坏帧救真帧 / 关闭救帧、半帧静默超时、地址过滤、11 字节缓冲下 CRC 无处安放 |
| TX-01 ~ TX-08 | 8 | 8 组编码请求（自动宽度、prefix、地址、CRC16/CRC32），字节流 dump 给 C diff |
| LOOP-01 ~ LOOP-02 | 4 | TX 输出回灌 RX：裸数据帧一致、数据域含 `AF` 仍解析为单帧 |

`tb/tb_fccf.v` 另实例化一个 `RX_BUF_SIZE=11` 的 `fccf_rx`，专门覆盖「字段收齐但帧尾 CRC 放不下」
这条在软件里曾导致越界移位的路径。

---

## 5. 共用帧向量

四套软件实现与 Verilog 编码器的断言都引用下表，改动协议时必须五处同步。

| 场景 | 字节 | 备注 |
| --- | --- | --- |
| 指令 5 请求 | `AF 24 05` | `echo=1`，无地址、无校验 |
| 主从请求 | `AF B4 A5 00 01 00 05` | 目标 `00A5`、源 `0001` |
| 带校验请求 | `AF 65 05 01 00 FF 45` | 整帧 CRC16，低字节先发（小端） |
| 4 字节长度 + CRC32 | `AF 47 05 00 00 01 00 … CC E6 B5 B8` | 65536 字节 `0x5A` 数据，CRC32-ISO-HDLC |
| 回显应答 | `AF 25 05 01 00` | 指令 5 + 错误码 `0x00` |
| 老式失败应答 | `AF 09 45 52 01 03` | `"ER"` + 原因 `0x03` |
| 指令 + 数据 | `AF 25 05 04 01 02 03 04` | `send_cmd_data(0, 5, 4 字节)`，无校验无地址 |
| 纯数据帧 | `AF 01 04 01 02 03 04` | `send_data`，`cmd=0`，4 字节数据 |
| 指令数据应答 | `AF 25 0A 01 00` | 指令 10 回显成功 |
| 未绑定指令应答 | `AF 25 07 01 01` | 指令 7 未绑 → `0x01` |
| 心跳 | `AF 04 05` | 1 字节指令，无校验无地址 |
| 无效空帧 | `AF 00` | 控制字 `0x00` → 静默丢弃，不触发回调、不应答、不报错 |

CRC 基准：

| 输入 | 本实现返回值 | 标准 CRC-16/MODBUS 值 |
| --- | --- | --- |
| 5 × `0x00` | `0x0024` | `0x0024` |
| `"123456789"` | `0x4B37` | `0x4B37` |

> 返回值即标准 CRC 寄存器值；协议所有多字节字段统一小端，
> 编码处用 `put_le(..., 2)` 写出，线上低字节先发。详见 `c/src/crc.c` 文件头。

---

## 6. 断言宏

`c/test/test.h` 提供两个宏，C 测试共用：

```c
TEST(expr);        /* 打印 [ok]/[no] 并计数 */
return TEST_REPORT();   /* 打印 "--- n/m passed", 有失败返回 1 */
```

`TEST` 内部是 `do { ... } while (0)`，调用时必须带分号。

---

## 7. 新增用例

C 侧沿用现有脚手架：

```c
/* 编码类: 先 setup, 清输出, 发帧, 比对字节 */
out_clear();
setup(&n, 0, 0, /*crc=*/false, /*echo=*/true, /*dedup=*/false);
TEST(fccf_send_cmd(&n, 0, 9) == FCCF_OK);          /* 只发指令 */
TEST(eq_hex(out, out_len, "AF 24 09"));

/* 解码类: 先绑定该指令号, 再喂字节串 */
TEST(fccf_bind_cmd(&n, 9, on_cmd, NULL) == FCCF_OK);
frames = fccf_feed(&n, (const uint8_t *)"\xAF\x24\x09", 3);
TEST(frames == 1);
TEST(cmd_cnt == 1);
```

绑定表是实例内的静态数组，`setup()` 重新 `fccf_init` 会**清空所有绑定**，所以每个用例都要重新 `bind`。

`setup(addr, dst, crc, echo, dedup)` 会重新初始化实例，用例之间互不影响。

新增向量后同步更新 Zig / Rust / Python 测试，保持四套一致。

### 6.1 抗干扰用例怎么写

噪声类用例的关键是**固定种子**，不要用真随机，否则 CI 上偶发失败：

```c
/* 伪随机噪声: 固定种子 -> 结果可复现 */
uint32_t seed = 0x12345678u;
for (k = 0; k < 128; k++) {
    for (j = 0; j < 32; j++) {
        seed = seed * 1664525u + 1013904223u;
        chunk[j] = (uint8_t)(seed >> 16);
    }
    got += fccf_feed(&n, chunk, 32);
}
TEST(got == 0);          /* 严格模式 + CRC 下不该凑出任何帧 */
TEST(cmd_cnt == 0);
```

要点：

- 噪声用例一定要配 `require_crc = true`，否则 `AF 00` 这类两字节组合会被当成合法帧（这是设计允许的）。
- 「救真帧」用例的构造方式：外层控制字节声明 `n` 字节数据，把真帧塞进数据域，帧尾给两字节错 CRC。
- 「半帧超时」用例必须按顺序调 `poll`：先 `poll(0)` 让静默计时起点落到"最后一批字节之后"，再 `poll(idle+1)`。
- 统计断言比"帧数对不对"更能定位问题：`bad` 涨说明 CRC/结构错，`drop` 涨说明长度或静默超时。

---

## 8. 常见问题

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| `fccf.h: No such file` | 缺 `-I` 路径 | 加 `-I../src`（在 `c/test` 下编译时） |
| `make: command not found` | 环境无 make | 用第 2.1 节的方式二直接调编译器 |
| 链接报 `ModBusCRC16` 未定义 | 漏编 `crc.c` | 把 `../src/crc.c` 加进编译命令 |
| Zig 报缓存目录无权限 | 默认缓存在 AppData | `export ZIG_GLOBAL_CACHE_DIR=$PWD/.zigcache` |
| `cargo test` 卡在下载 | 无网络 | `cargo test --offline`；本项目无依赖 |
| 超时用例不通过 | `poll` 的时间序列不对 | 用例用假时钟从 0 递推到 60 ms，不依赖真实时间 |
| 去重用例不通过 | 没给 `dup_buf` | `setup(..., dedup=true)` 才启用了去重 |
| 噪声用例偶发收到帧 | 用了真随机或没开严格模式 | 固定种子；配 `require_crc = true` |
| 半帧超时用例不触发 | `poll` 没先打一拍 | 先 `poll(t0)` 再 `poll(t0 + idle + 1)` |
| 误报 `bad` 而不是 `drop` | 长度装得下但 CRC 错 | 两类都算坏帧，只是统计口径不同 |

---

## 9. CI 建议

```yaml
# 三种实现分别跑, 任一失败即中断
- run: make -C c/test run
- run: zig test zig/fccf.zig
- run: cd rust && cargo test --offline
- run: ./verilog/run.sh
```

C 侧不依赖 make 时可用：

```bash
cd c/test
cc -std=c99 -Wall -Wextra -Werror -I../src crc_test.c ../src/crc.c -o crc_test && ./crc_test
cc -std=c99 -Wall -Wextra -Werror -I../src fccf_test.c ../src/fccf.c ../src/crc.c -o fccf_test && ./fccf_test
```

加上 `-Werror` 可以在 CI 里把警告当错误，防止新增未使用变量之类的问题。
Verilog 侧 `iverilog -Wall` 会在 testbench 有隐式线网时告警，`run.sh` 用 `grep ALL PASS`
兜底判定，不会把告警当失败但也不会漏掉断言失败。
