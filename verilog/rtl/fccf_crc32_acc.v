`timescale 1ns/1ps
`include "fccf_defs.vh"

// CRC-32/ISO-HDLC 逐字节累加器（zlib 兼容）。
// poly 0xEDB88320（反射），init 0xFFFFFFFF，xorout 0xFFFFFFFF。
// "123456789" 的标准结果为 32'hCBF43926。
//
// 输出 crc 是「标准 CRC 寄存器值」。协议所有多字节字段小端，帧尾按
// {crc[7:0], crc[15:8], crc[23:16], crc[31:24]} 写出（低字节先发），
// 与 C 版 Crc32ISOHDLC() 的返回值一致。
//
// restart=1 时本字节从初值开始算（用于帧头 0xAF）；重同步重放时
// CRC 也能自动重新起算，无需额外清零拍。
module fccf_crc32_acc (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,        // 本拍消费一个字节
    input  wire        restart,   // 本字节从 0xFFFFFFFF 起算
    input  wire [7:0]  din,
    output wire [31:0] crc
);

    reg [31:0] crc_reg;
    // xorout：对外输出标准 CRC 寄存器值（与 C 版返回值一致）
    assign crc = crc_reg ^ 32'hFFFFFFFF;

    // 8 次反射 LFSR 迭代展开成组合逻辑，一个时钟一个字节
    function [31:0] crc_step;
        input [31:0] c;
        input [7:0]  b;
        integer i;
        reg [31:0] x;
        begin
            x = c ^ {24'd0, b};
            for (i = 0; i < 8; i = i + 1) begin
                if (x[0])
                    x = (x >> 1) ^ 32'hEDB88320;
                else
                    x = (x >> 1);
            end
            crc_step = x;
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            crc_reg <= 32'hFFFFFFFF;
        else if (en)
            crc_reg <= crc_step(restart ? 32'hFFFFFFFF : crc_reg, din);
    end

endmodule
