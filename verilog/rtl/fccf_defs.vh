`ifndef FCCF_DEFS_VH
`define FCCF_DEFS_VH

// FCCF v0.5 帧格式 —— 与 c/src/fccf_def.h 逐位一致
// 控制字节按 bit7 -> bit0 排列（高位在前），不使用位域。

`define FCCF_HEAD_FLAG       8'hAF
`define FCCF_CTRL_M_S        8'h80   // bit7: 1 = 额外带 2 字节源地址
`define FCCF_CTRL_CRC        8'h40   // bit6: 1 = 带校验（宽度由 len_size 决定）
`define FCCF_CTRL_ECHO       8'h20   // bit5: 1 = 应答回显指令号
`define FCCF_CTRL_ADDR_EN    8'h10   // bit4: 1 = 携带 2 字节目标地址
`define FCCF_ADDR_BYTES      2

// 帧尾校验宽度：len_size 编码为 4 字节 -> CRC32，否则 CRC16
`define FCCF_CRC16_BYTES     2
`define FCCF_CRC32_BYTES     4

// 协议错误码（只取 RTL 会用到的几个，完整表见 fccf_def.h）
`define FCCF_ERR_NONE        8'h00
`define FCCF_ERR_FRAME       8'h04
`define FCCF_ERR_DISCARD     8'h06
`define FCCF_ERR_UNSUPPORTED 8'h12

// 字段宽度编码：0/1/2/3 -> 无 / 1 / 2 / 4 字节
// 用宏而不是函数，便于在 generate / 常量表达式里使用。
`define FCCF_W_NONE          2'd0
`define FCCF_W_1             2'd1
`define FCCF_W_2             2'd2
`define FCCF_W_4             2'd3

`endif
