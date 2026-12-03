`timescale 1ns/1ps
`include "fccf_defs.vh"

// CRC16-MODBUS 逐字节累加器（poly 0xA001, init 0xFFFF, LSB first）。
//
// 输出 crc 是「标准 CRC 寄存器值」。协议规定帧尾按**高字节先发**写出：
//   {crc[15:8], crc[7:0]}
// 这与 Modbus RTU（低字节先发）相反，与 C 实现 ModBusCRC16() 的返回值
// 是字节交换关系：C 返回 = {crc[7:0], crc[15:8]}。
//
// 例：AF 65 05 01 00 -> 标准 CRC = 16'h45FF，线上 45 FF，C 返回 0xFF45。
//
// restart=1 时本字节从初值开始算（用于帧头 0xAF），这样不需要额外的
// 清零拍，重同步重放时 CRC 也能自动重新起算。
module fccf_crc16_acc (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,        // 本拍消费一个字节
    input  wire        restart,   // 本字节从 0xFFFF 起算
    input  wire [7:0]  din,
    output reg  [15:0] crc
);

    // 8 次 LFSR 迭代展开成组合逻辑，一个时钟一个字节
    function [15:0] crc_step;
        input [15:0] c;
        input [7:0]  b;
        integer i;
        reg [15:0] x;
        begin
            x = c ^ {8'h00, b};
            for (i = 0; i < 8; i = i + 1) begin
                if (x[0])
                    x = (x >> 1) ^ 16'hA001;
                else
                    x = (x >> 1);
            end
            crc_step = x;
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            crc <= 16'hFFFF;
        else if (en)
            crc <= crc_step(restart ? 16'hFFFF : crc, din);
    end

endmodule
