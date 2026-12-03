`timescale 1ns/1ps
`include "fccf_defs.vh"

// FCCF 帧编码器（可综合）
//
// 把一次「帧描述 + 数据流」请求变成带握手的字节流。字段宽度自动选最小：
//   width_code(0)=无, <=0xFF -> 1B, <=0xFFFF -> 2B, 其它 -> 4B
// 与 C 的 fccf_encode()/width_code() 完全一致，包括 echo 仅在 cmd!=0 时置位、
// prefix（应答错误码）插在数据域首字节、CRC 覆盖除帧尾外的全部字节。
//
// 字节流接口是 valid/ready：只有 dout_valid && dout_ready 才算发出一个字节。
// 数据区直接把 din 透传到 dout，因此 din 必须与 dout 同拍握手。
module fccf_tx #(
    // 功能裁剪: 0 = 关闭。关闭后对应字段/控制位不生成；CRC 累加器按开关例化。
    parameter integer ENABLE_ADDR  = 1,
    parameter integer ENABLE_SRC   = 1,
    parameter integer ENABLE_ECHO  = 1,
    parameter integer ENABLE_CRC16 = 1,
    parameter integer ENABLE_CRC32 = 1,
    parameter integer ENABLE_LONG  = 1
)(
    input  wire        clk,
    input  wire        rst_n,

    // 帧描述（req_valid && req_ready 时锁存）
    input  wire        req_valid,
    output wire        req_ready,
    input  wire [15:0] req_dst,
    input  wire [15:0] req_src,
    input  wire        req_addr_en,      // 1 = 输出 2 字节目标地址
    input  wire        req_with_src,     // 1 = 额外输出 2 字节源地址
    input  wire [31:0] req_cmd,          // 0 = 无指令字段（裸数据帧）
    input  wire        req_echo,
    input  wire        req_crc_en,
    input  wire        req_prefix_en,    // 1 = 数据域首字节插 req_prefix
    input  wire [7:0]  req_prefix,
    input  wire [31:0] req_data_len,     // 不含 prefix 的数据字节数

    // 数据域输入（仅数据区握手）
    input  wire [7:0]  din,
    input  wire        din_valid,
    output wire        din_ready,

    // 编码后的字节流输出
    output reg  [7:0]  dout,
    output reg         dout_valid,
    input  wire        dout_ready,
    output reg         dout_last,

    output wire        busy,
    output reg         done            // 最后一字节发出后的单拍脉冲
);

    localparam [1:0] S_IDLE = 2'd0,
                     S_SEND = 2'd1;

    reg [1:0]  state;
    reg [31:0] tx_cnt;

    // 锁存后的请求与派生的帧布局
    reg [15:0] r_dst, r_src;
    reg        r_addr_en, r_with_src, r_echo, r_crc_en, r_prefix_en;
    reg [7:0]  r_prefix;
    reg [31:0] r_cmd, r_ulen;
    reg [7:0]  r_ctrl;
    reg [31:0] r_crc_bytes;       // 2 (CRC16) 或 4 (CRC32)
    reg [31:0] r_off_src, r_off_cmd, r_off_len, r_off_body, r_off_crc, r_frame_len;

    // CRC 累加器驱动（组合：与输出字节同拍送入，避免时序滞后一拍）
    wire        crc_en, crc_restart;
    wire [7:0]  crc_din;
    wire [15:0] crc16_val;
    wire [31:0] crc32_val;
    wire        byte_taken = (state == S_SEND) && dout_valid && dout_ready;
    assign crc_en      = byte_taken && (tx_cnt < r_off_crc);
    assign crc_restart = byte_taken && (tx_cnt == 32'd0);
    assign crc_din     = cur_byte;

    generate
        if (ENABLE_CRC16) begin : g_crc16
            fccf_crc16_acc u_crc16 (
                .clk(clk), .rst_n(rst_n),
                .en(crc_en), .restart(crc_restart), .din(crc_din), .crc(crc16_val)
            );
        end else begin : g_no_crc16
            assign crc16_val = 16'h0000;
        end
        if (ENABLE_CRC32) begin : g_crc32
            fccf_crc32_acc u_crc32 (
                .clk(clk), .rst_n(rst_n),
                .en(crc_en), .restart(crc_restart), .din(crc_din), .crc(crc32_val)
            );
        end else begin : g_no_crc32
            assign crc32_val = 32'h0000;
        end
    endgenerate

    // 值 -> 宽度编码；编码 3 表示 4 字节
    function [1:0] width_code;
        input [31:0] v;
        begin
            if (v == 32'd0)          width_code = `FCCF_W_NONE;
            else if (v <= 32'hFF)    width_code = `FCCF_W_1;
            else if (v <= 32'hFFFF)  width_code = `FCCF_W_2;
            else                     width_code = `FCCF_W_4;
        end
    endfunction

    function [31:0] width_bytes;
        input [1:0] c;
        begin
            width_bytes = (c == `FCCF_W_4) ? 32'd4 : {30'd0, c};
        end
    endfunction

    // ---- 当前拍该输出哪个字节 ----
    reg [7:0] cur_byte;
    reg       cur_is_data;
    integer   idx;

    always @(*) begin
        cur_byte    = 8'h00;
        cur_is_data = 1'b0;
        idx         = 0;

        if (tx_cnt == 32'd0)
            cur_byte = `FCCF_HEAD_FLAG;
        else if (tx_cnt == 32'd1)
            cur_byte = r_ctrl;
        else if (tx_cnt < r_off_src) begin
            idx = tx_cnt - 32'd2;
            cur_byte = r_dst[8*idx +: 8];
        end
        else if (tx_cnt < r_off_cmd) begin
            idx = tx_cnt - r_off_src;
            cur_byte = r_src[8*idx +: 8];
        end
        else if (tx_cnt < r_off_len) begin
            idx = tx_cnt - r_off_cmd;
            cur_byte = r_cmd[8*idx +: 8];
        end
        else if (tx_cnt < r_off_body) begin
            idx = tx_cnt - r_off_len;
            cur_byte = r_ulen[8*idx +: 8];
        end
        else if (r_prefix_en && tx_cnt == r_off_body)
            cur_byte = r_prefix;
        else if (tx_cnt < r_off_crc) begin
            cur_byte    = din;
            cur_is_data = 1'b1;
        end
        else if (tx_cnt < r_off_crc + r_crc_bytes) begin
            idx = tx_cnt - r_off_crc;
            // 协议：校验字段一律低字节先发（小端）
            if (r_crc_bytes == `FCCF_CRC32_BYTES)
                cur_byte = crc32_val[8*idx +: 8];
            else
                cur_byte = crc16_val[8*idx +: 8];
        end
    end

    assign req_ready = (state == S_IDLE);
    assign busy      = (state != S_IDLE);
    assign din_ready = (state == S_SEND) && cur_is_data && dout_ready;

    always @(*) begin
        dout      = cur_byte;
        dout_last = (state == S_SEND) && (tx_cnt == r_frame_len - 32'd1);
    end

    always @(*) begin
        dout_valid = (state == S_SEND) && (!cur_is_data || din_valid);
    end

    // 锁存请求时用阻塞临时量一次算出整个帧布局
    reg [31:0] ulen_t, us_t, ls_t, crc_bytes_t;
    reg [1:0]  uc_t, lc_t;
    reg [7:0]  ctrl_t;
    reg [31:0] off_src_t, off_cmd_t, off_len_t, off_body_t, off_crc_t, frame_len_t;
    reg        eff_addr, eff_src, eff_echo, eff_crc; // 裁剪降级后的有效标志

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_IDLE;
            tx_cnt       <= 32'd0;
            done         <= 1'b0;
            r_dst        <= 16'd0;
            r_src        <= 16'd0;
            r_addr_en    <= 1'b0;
            r_with_src   <= 1'b0;
            r_echo       <= 1'b0;
            r_crc_en     <= 1'b0;
            r_prefix_en  <= 1'b0;
            r_prefix     <= 8'h00;
            r_cmd        <= 32'd0;
            r_ulen       <= 32'd0;
            r_ctrl       <= 8'h00;
            r_off_src    <= 32'd2;
            r_off_cmd    <= 32'd2;
            r_off_len    <= 32'd2;
            r_off_body   <= 32'd2;
            r_off_crc    <= 32'd2;
            r_frame_len  <= 32'd2;
            r_crc_bytes  <= `FCCF_CRC16_BYTES;
        end
        else begin
            done        <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (req_valid) begin
                        ulen_t = req_data_len + (req_prefix_en ? 32'd1 : 32'd0);
                        uc_t   = width_code(req_cmd);
                        lc_t   = width_code(ulen_t);
                        us_t   = width_bytes(uc_t);
                        ls_t   = width_bytes(lc_t);

                        // TX 降级：被裁剪的功能不生成对应控制位/字段
                        eff_addr = req_addr_en  && ENABLE_ADDR;
                        eff_src  = req_with_src && ENABLE_SRC;
                        eff_echo = req_echo     && ENABLE_ECHO;
                        // 4 字节长度被裁剪时该帧无法编码：长度按 2 字节上限处理（上层约束）
                        eff_crc  = req_crc_en &&
                                   ((ls_t == 32'd4) ? (ENABLE_CRC32 && ENABLE_LONG)
                                                    : ENABLE_CRC16);

                        ctrl_t = 8'h00;
                        if (eff_src)  ctrl_t = ctrl_t | `FCCF_CTRL_M_S;
                        if (eff_crc)  ctrl_t = ctrl_t | `FCCF_CTRL_CRC;
                        if (eff_echo && req_cmd != 32'd0) ctrl_t = ctrl_t | `FCCF_CTRL_ECHO;
                        if (eff_addr) ctrl_t = ctrl_t | `FCCF_CTRL_ADDR_EN;
                        ctrl_t = ctrl_t | ({6'd0, uc_t} << 2) | {6'd0, lc_t};

                        // 长度字段 4 字节 -> CRC32（4 字节），否则 CRC16（2 字节）
                        crc_bytes_t = (ls_t == 32'd4) ? `FCCF_CRC32_BYTES : `FCCF_CRC16_BYTES;

                        off_src_t   = 32'd2 + (eff_addr ? `FCCF_ADDR_BYTES : 32'd0);
                        off_cmd_t   = off_src_t + (eff_src ? `FCCF_ADDR_BYTES : 32'd0);
                        off_len_t   = off_cmd_t + us_t;
                        off_body_t  = off_len_t + ls_t;
                        off_crc_t   = off_body_t + ulen_t;
                        frame_len_t = off_crc_t + (eff_crc ? crc_bytes_t : 32'd0);

                        r_dst        <= req_dst;
                        r_src        <= req_src;
                        r_addr_en    <= eff_addr;
                        r_with_src   <= eff_src;
                        r_echo       <= eff_echo;
                        r_crc_en     <= eff_crc;
                        r_prefix_en  <= req_prefix_en;
                        r_prefix     <= req_prefix;
                        r_cmd        <= req_cmd;
                        r_ulen       <= ulen_t;
                        r_ctrl       <= ctrl_t;
                        r_off_src    <= off_src_t;
                        r_off_cmd    <= off_cmd_t;
                        r_off_len    <= off_len_t;
                        r_off_body   <= off_body_t;
                        r_off_crc    <= off_crc_t;
                        r_frame_len  <= frame_len_t;
                        r_crc_bytes  <= crc_bytes_t;
                        tx_cnt       <= 32'd0;
                        state        <= S_SEND;
                    end
                end

                S_SEND: begin
                    if (dout_valid && dout_ready) begin
                        if (dout_last) begin
                            done  <= 1'b1;
                            state <= S_IDLE;
                        end
                        else
                            tx_cnt <= tx_cnt + 32'd1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
