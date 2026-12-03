#!/usr/bin/env bash
# FCCF Verilog IP 核：编译、仿真、与 C 编码器逐字节交叉验证。
#
#   ./verilog/run.sh            # 全部：仿真 + 交叉验证
#   ./verilog/run.sh sim        # 只跑 iverilog 仿真
#   ./verilog/run.sh clean      # 清掉仿真产物
#
# 依赖：iverilog / vvp（必需）、zig cc（交叉验证用，本机无 gcc）。
# 仿真器工作目录必须是工程根：tb 里的 VCD / 向量日志用的是相对路径。

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

RTL="verilog/rtl/fccf_crc16.v verilog/rtl/fccf_crc32_acc.v verilog/rtl/fccf_tx.v verilog/rtl/fccf_rx.v verilog/rtl/fccf_top.v"
TB="verilog/tb/tb_fccf.v"
SIM="verilog/sim"

mode="${1:-all}"

if [ "$mode" = "clean" ]; then
    rm -f "$SIM/tb.vvp" "$SIM/sim.log" "$SIM/tb_trim.vvp" "$SIM/trim.log" \
          "$SIM/ref_vectors.log" "$SIM/tx_vectors.log" "$SIM/fccf.vcd" "$SIM/gen_vectors.exe"
    echo "cleaned"
    exit 0
fi

mkdir -p "$SIM"

echo "==> [1/5] iverilog 编译 RTL + testbench"
iverilog -g2012 -Wall -I verilog/rtl -s tb_fccf -o "$SIM/tb.vvp" $RTL "$TB"

echo "==> [2/5] vvp 运行仿真"
vvp "$SIM/tb.vvp" | tee "$SIM/sim.log"
if ! grep -q "ALL PASS" "$SIM/sim.log"; then
    echo "simulation FAILED, see $SIM/sim.log" >&2
    exit 1
fi
grep -E "passed|ALL PASS" "$SIM/sim.log" | tail -2

echo "==> [3/5] 功能裁剪专项仿真"
iverilog -g2012 -Wall -I verilog/rtl -s tb_trim -o "$SIM/tb_trim.vvp" \
    verilog/rtl/fccf_crc16.v verilog/rtl/fccf_crc32_acc.v \
    verilog/rtl/fccf_rx.v verilog/rtl/fccf_tx.v verilog/tb/tb_trim.v
vvp "$SIM/tb_trim.vvp" | tee "$SIM/trim.log"
if ! grep -q "ALL PASS" "$SIM/trim.log"; then
    echo "trim simulation FAILED, see $SIM/trim.log" >&2
    exit 1
fi
grep -E "passed|ALL PASS" "$SIM/trim.log" | tail -2

if [ "$mode" = "sim" ]; then
    exit 0
fi

echo "==> [4/5] 用 C 编码器生成参考向量"
ZIG_GLOBAL_CACHE_DIR="$ROOT/.zigcache" zig cc -std=c99 -Wall -Wextra -I c/src \
    -o "$SIM/gen_vectors.exe" verilog/tb/gen_vectors.c c/src/fccf.c c/src/crc.c
"$SIM/gen_vectors.exe" > "$SIM/ref_vectors.log"

echo "==> [5/5] diff C 与 RTL 的字节流"
echo "--- vector summary ---"
echo "C reference: $(wc -l < "$SIM/ref_vectors.log") vectors, $(wc -c < "$SIM/ref_vectors.log") bytes"
echo "RTL output : $(wc -l < "$SIM/tx_vectors.log") vectors, $(wc -c < "$SIM/tx_vectors.log") bytes"
if ! diff -q "$SIM/ref_vectors.log" "$SIM/tx_vectors.log" >/dev/null; then
    diff -u "$SIM/ref_vectors.log" "$SIM/tx_vectors.log" | head -40 >&2
    echo "diff FAILED" >&2
    exit 1
fi
echo "OK: C and RTL byte streams are identical"
