# 构建与测试

三套实现（C / Zig / Rust）都不依赖第三方库，共用**同一组帧向量**，
保证同一份输入在三种语言里编码出逐字节相同的帧。

> 下表中的路径均相对仓库根目录。

| 实现 | 源文件 | 用例 | 当前结果 |
| --- | --- | --- | --- |
| C | `c/src/fccf.c`、`c/src/crc.c` | `crc_test` 3 条 + `fccf_test` 66 条 | 69/69 通过 |
| Zig | `zig/fccf.zig` | 20 个 `test` 块 | 20/20 通过 |
| Rust | `rust/src/lib.rs` | 18 个 `#[test]` + 1 doctest | 19/19 通过 |

---

## 1. 环境要求

| 工具 | 版本 | 说明 |
| --- | --- | --- |
| C 编译器 | 支持 C99 | `gcc`、`clang`、`zig cc` 均可；Windows 可用 MinGW |
| make | 可选 | 没有 make 就直接调编译器（见下） |
| Zig | 0.13 及以上 | 仅跑 Zig 实现时需要 |
| Rust | 1.70 及以上 | `cargo test`；无外部依赖，可离线 |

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
```

输出形如：

```
[ok] ModBusCRC16(zeros, 5) == 0x2400
[ok] ModBusCRC16((const uint8_t *)"123456789", 9) == 0x374B
[ok] ModBusCRC16(zeros, 0) == 0xFFFF
--- 3/3 passed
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

---

## 3. 用例清单

### 3.1 CRC（`c/test/crc_test.c`，3 条）

| 断言 | 目的 |
| --- | --- |
| `ModBusCRC16(zeros, 5) == 0x2400` | 原工程基准值，防止改动表算法时静默漂移 |
| `ModBusCRC16("123456789", 9) == 0x374B` | 对齐 CRC-16/MODBUS 标准值 `0x4B37`（本实现返回字节交换形式） |
| `ModBusCRC16(zeros, 0) == 0xFFFF` | 空输入返回初值 |

### 3.2 协议、绑定与事务（`c/test/fccf_test.c`，66 条 / 28 组）

| # | 组 | 断言数 | 覆盖点 |
| --- | --- | --- | --- |
| 1 | 编码：点对点 + 回显 | 2 | `AF 24 05` |
| 2 | 编码：主从地址 | 2 | 目标 + 源地址段，`AF B4 ...` |
| 3 | 编码：指令 + 数据 + 校验 | 2 | `AF 65 05 01 00 45 FF` |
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

### 3.3 Zig（20 条）

`编码: 点对点回显`、`编码: 主从地址`、`编码: 指令 + 数据 + 校验`、`编码: 裸数据帧`、
`解码: 带校验帧通过`、`解码: 校验错误上报 FRAME`、`从机: 回显应答`、
`从机: 未绑定的指令回 UNKNOWN_CMD`、`绑定: 指令数据走 cmd_data 表`、`绑定: 两张表互为退路`、
`绑定: 用户指针按指令区分`、`绑定: 裸数据帧不需要指令`、`绑定: 错误按码 + 兜底`、
`从机: 老式失败应答带错误码`、`地址过滤: 非本机静默丢弃`、`主机: 应答配对`、
`重发: 10 ms x 5 次后超时`、`去重: 窗口内只执行一次`、`去重: 窗口外重新执行`、
`绑定: 表满返回 NoSpace`

### 3.4 Rust（18 条 + 1 doctest）

`encode_point_to_point_echo`、`encode_with_address`、`encode_cmd_with_crc_and_data`、
`encode_data_frame`、`decode_crc_ok_and_bad`、`slave_echo_reply`、`unbound_cmd_replies_unknown`、
`cmd_data_binding`、`cmd_table_fallback`、`per_binding_capture`、`data_binding_without_cmd`、
`error_by_code_and_fallback`、`slave_legacy_error_reply`、`address_filter_silent`、
`reply_pairing`、`retry_then_timeout`、`dedup_window`、`two_frames_in_one_feed`

---

## 4. 共用帧向量

三套实现的编码断言都引用下表，改动协议时必须三处同步。

| 场景 | 字节 | 备注 |
| --- | --- | --- |
| 指令 5 请求 | `AF 24 05` | `echo=1`，无地址、无校验 |
| 主从请求 | `AF B4 A5 00 00 01 00 00 05` | 目标 `A5`、源 `01` |
| 带校验请求 | `AF 65 05 01 00 45 FF` | 整帧 CRC，高字节先发 |
| 回显应答 | `AF 25 05 01 00` | 指令 5 + 错误码 `0x00` |
| 老式失败应答 | `AF 09 45 52 01 03` | `"ER"` + 原因 `0x03` |
| 指令 + 数据 | `AF 25 05 04 01 02 03 04` | `send_cmd_data(0, 5, 4 字节)`，无校验无地址 |
| 纯数据帧 | `AF 01 04 01 02 03 04` | `send_data`，`cmd=0`，4 字节数据 |
| 指令数据应答 | `AF 25 0A 01 00` | 指令 10 回显成功 |
| 未绑定指令应答 | `AF 25 07 01 01` | 指令 7 未绑 → `0x01` |
| 心跳 | `AF 00` | 全字段关闭 |

CRC 基准：

| 输入 | 本实现返回值 | 标准 CRC-16/MODBUS 值 |
| --- | --- | --- |
| 5 × `0x00` | `0x2400` | `0x0024` |
| `"123456789"` | `0x374B` | `0x4B37` |

> 返回值是「高字节即线上首字节」的形式，与标准值的两个字节相反，
> 详见 `c/src/crc.c` 文件头说明。

---

## 5. 断言宏

`c/test/test.h` 提供两个宏，三套 C 测试共用：

```c
TEST(expr);        /* 打印 [ok]/[no] 并计数 */
return TEST_REPORT();   /* 打印 "--- n/m passed", 有失败返回 1 */
```

`TEST` 内部是 `do { ... } while (0)`，调用时必须带分号。

---

## 6. 新增用例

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

新增向量后同步更新 Zig / Rust 测试，保持三套一致。

---

## 7. 常见问题

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| `fccf.h: No such file` | 缺 `-I` 路径 | 加 `-I../src`（在 `c/test` 下编译时） |
| `make: command not found` | 环境无 make | 用第 2.1 节的方式二直接调编译器 |
| 链接报 `ModBusCRC16` 未定义 | 漏编 `crc.c` | 把 `../src/crc.c` 加进编译命令 |
| Zig 报缓存目录无权限 | 默认缓存在 AppData | `export ZIG_GLOBAL_CACHE_DIR=$PWD/.zigcache` |
| `cargo test` 卡在下载 | 无网络 | `cargo test --offline`；本项目无依赖 |
| 超时用例不通过 | `poll` 的时间序列不对 | 用例用假时钟从 0 递推到 60 ms，不依赖真实时间 |
| 去重用例不通过 | 没给 `dup_buf` | `setup(..., dedup=true)` 才启用了去重 |

---

## 8. CI 建议

```yaml
# 三种实现分别跑, 任一失败即中断
- run: make -C c/test run
- run: zig test zig/fccf.zig
- run: cd rust && cargo test --offline
```

C 侧不依赖 make 时可用：

```bash
cd c/test
cc -std=c99 -Wall -Wextra -Werror -I../src crc_test.c ../src/crc.c -o crc_test && ./crc_test
cc -std=c99 -Wall -Wextra -Werror -I../src fccf_test.c ../src/fccf.c ../src/crc.c -o fccf_test && ./fccf_test
```

加上 `-Werror` 可以在 CI 里把警告当错误，防止新增未使用变量之类的问题。
