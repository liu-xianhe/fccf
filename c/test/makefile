CC      ?= gcc
CFLAGS  ?= -std=c99 -Wall -Wextra -I../src
SRC     := ../src

# Windows 下可执行文件带 .exe 后缀, 且 cmd 不认 "./" 前缀
ifeq ($(OS),Windows_NT)
EXE := .exe
RUN :=
else
EXE :=
RUN := ./
endif

SRCS := $(SRC)/fccf.c $(SRC)/crc.c
HDRS := $(SRC)/fccf.h $(SRC)/fccf_master.h $(SRC)/fccf_slave.h $(SRC)/fccf_def.h

all: crc_test$(EXE) fccf_test$(EXE)

crc_test$(EXE): crc_test.c test.h $(SRC)/crc.c $(SRC)/crc.h
	$(CC) $(CFLAGS) crc_test.c $(SRC)/crc.c -o crc_test$(EXE)

fccf_test$(EXE): fccf_test.c test.h $(SRCS) $(HDRS) $(SRC)/crc.h
	$(CC) $(CFLAGS) fccf_test.c $(SRCS) -o fccf_test$(EXE)

# 角色拆分: 同一份 role_test.c 分别按 只从机 / 只主机 编译
role_slave$(EXE): role_test.c test.h $(SRCS) $(HDRS) $(SRC)/crc.h
	$(CC) $(CFLAGS) -DFCCF_FEAT_MASTER=0 role_test.c $(SRCS) -o role_slave$(EXE)

role_master$(EXE): role_test.c test.h $(SRCS) $(HDRS) $(SRC)/crc.h
	$(CC) $(CFLAGS) -DFCCF_FEAT_SLAVE=0 role_test.c $(SRCS) -o role_master$(EXE)

roles: role_slave$(EXE) role_master$(EXE)
	@echo "--- 只做设备端 (FCCF_FEAT_MASTER=0) ---"
	$(RUN)role_slave$(EXE)
	@echo "--- 只做主机 (FCCF_FEAT_SLAVE=0) ---"
	$(RUN)role_master$(EXE)

# 依次运行, 任一失败即中断 (测试程序失败时返回 1)
run: all
	$(RUN)crc_test$(EXE)
	$(RUN)fccf_test$(EXE)

clean:
	rm -f crc_test fccf_test role_slave role_master \
	      crc_test$(EXE) fccf_test$(EXE) role_slave$(EXE) role_master$(EXE)

.PHONY: all run roles clean
