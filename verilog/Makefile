# FCCF Verilog IP 核：编译 / 仿真 / C<->RTL 交叉验证
#
#   make -f verilog/Makefile sim     # iverilog 仿真（43 条断言）
#   make -f verilog/Makefile cross   # 与 C 编码器逐字节 diff
#   make -f verilog/Makefile all     # 两者都跑
#   make -f verilog/Makefile wave    # 用 gtkwave 打开波形
#   make -f verilog/Makefile clean   # 清掉仿真产物
#
# 依赖：iverilog / vvp（仿真）、zig cc（编 C 参考程序，本机无 gcc）。

ROOT     := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))..)
IVERILOG ?= iverilog
VVP      ?= vvp
ZIG      ?= zig
GTKWAVE  ?= gtkwave
CACHE    := $(ROOT)/.zigcache

VDIR     := verilog
RTL      := $(addprefix $(VDIR)/rtl/, fccf_crc16.v fccf_tx.v fccf_rx.v fccf_top.v)
TB       := $(VDIR)/tb/tb_fccf.v
SIMDIR   := $(VDIR)/sim
VVP_FILE := $(SIMDIR)/tb.vvp
SIMLOG   := $(SIMDIR)/sim.log
REFLOG   := $(SIMDIR)/ref_vectors.log
RTLLOG   := $(SIMDIR)/tx_vectors.log
VCD      := $(SIMDIR)/fccf.vcd
REFEXE   := $(SIMDIR)/gen_vectors.exe

.PHONY: all build sim ref cross wave clean

all: sim cross

build:
	mkdir -p $(SIMDIR)
	$(IVERILOG) -g2012 -Wall -I $(VDIR)/rtl -s tb_fccf -o $(VVP_FILE) $(RTL) $(TB)

sim: build
	cd $(ROOT) && $(VVP) $(VVP_FILE) | tee $(SIMLOG)
	@grep -q "ALL PASS" $(SIMLOG) || (echo "simulation FAILED, see $(SIMLOG)"; exit 1)
	@grep -E "passed|ALL PASS" $(SIMLOG) | tail -2

ref:
	mkdir -p $(SIMDIR)
	ZIG_GLOBAL_CACHE_DIR=$(CACHE) $(ZIG) cc -std=c99 -Wall -Wextra -I $(ROOT)/c/src \
		-o $(REFEXE) $(VDIR)/tb/gen_vectors.c $(ROOT)/c/src/fccf.c $(ROOT)/c/src/crc.c
	$(REFEXE) > $(REFLOG)

cross: sim ref
	@echo "--- C reference ---"; cat $(REFLOG)
	@echo "--- RTL output ---";  cat $(RTLLOG)
	diff -u $(REFLOG) $(RTLLOG) && echo "OK: C and RTL byte streams are identical"

wave: sim
	$(GTKWAVE) $(VCD)

clean:
	rm -f $(VVP_FILE) $(SIMLOG) $(REFLOG) $(RTLLOG) $(VCD) $(REFEXE)
