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

all: crc_test$(EXE) fccf_test$(EXE)

crc_test$(EXE): crc_test.c test.h $(SRC)/crc.c $(SRC)/crc.h
	$(CC) $(CFLAGS) crc_test.c $(SRC)/crc.c -o crc_test$(EXE)

fccf_test$(EXE): fccf_test.c test.h $(SRCS) $(SRC)/fccf.h $(SRC)/fccf_def.h $(SRC)/crc.h
	$(CC) $(CFLAGS) fccf_test.c $(SRCS) -o fccf_test$(EXE)

# 依次运行, 任一失败即中断 (测试程序失败时返回 1)
run: all
	$(RUN)crc_test$(EXE)
	$(RUN)fccf_test$(EXE)

clean:
	rm -f crc_test fccf_test crc_test$(EXE) fccf_test$(EXE)

.PHONY: all run clean
