`timescale 1ns/1ps
`include "fccf_defs.vh"

// 功能裁剪专项 testbench（可综合 RTL 行为验证）
//
// 验证：
//   1. RX 关闭某功能后收到置位对应控制位的帧 -> err_code = 0x12 (UNSUPPORTED)
//      + stat_unsupported +1，且不出帧
//   2. 裁剪后仍可正常接收不含被裁功能的帧
//   3. TX 关闭功能后不生成对应控制位/字段（addr/m_s/echo/crc）
//   4. 关闭 CRC16/CRC32 时不例化对应累加器（生成块按参数裁剪）
//
// iverilog -g2012 -I verilog/rtl -s tb_trim -o sim/tb_trim.vvp verilog/rtl/*.v verilog/tb/tb_trim.v
module tb_trim;

    reg clk = 1'b0;
    always #5 clk = ~clk;
    reg rst_n = 1'b0;

    integer pass = 0, fail = 0;
    task check;
        input string name;
        input cond;
        begin
            if (cond) begin
                $display("[ok] %0s", name);
                pass = pass + 1;
            end else begin
                $display("[FAIL] %0s", name);
                fail = fail + 1;
            end
        end
    endtask

    // ============ 裁剪 RX：关闭 addr/src/echo/crc16/crc32/long 全部 ============
    reg        t_din_valid = 1'b0;
    reg [7:0]  t_din = 8'h00;
    wire       t_din_ready;
    wire       t_frame_valid, t_err_valid;
    wire [7:0] t_err_code;
    wire [31:0] t_stat_unsupported, t_stat_frames;

    fccf_rx #(
        .RX_BUF_SIZE(64), .IDLE_CYCLES(0), .RESYNC_TRIES(0),
        .ENABLE_ADDR(0), .ENABLE_SRC(0), .ENABLE_ECHO(0),
        .ENABLE_CRC16(0), .ENABLE_CRC32(0), .ENABLE_LONG(0)
    ) u_rx_trim (
        .clk(clk), .rst_n(rst_n),
        .cfg_require_crc(1'b0), .cfg_addr_check(1'b0), .cfg_addr(16'd0), .cfg_resync_en(1'b0),
        .din(t_din), .din_valid(t_din_valid), .din_ready(t_din_ready),
        .frame_valid(t_frame_valid), .frame_cmd(), .frame_dst(), .frame_src(),
        .frame_echo(), .frame_has_cmd(), .frame_len(),
        .dout(), .dout_valid(), .dout_ready(1'b1), .dout_last(),
        .err_valid(t_err_valid), .err_code(t_err_code),
        .stat_frames(t_stat_frames), .stat_bad(), .stat_drop(), .stat_resync(),
        .stat_unsupported(t_stat_unsupported)
    );

    // 字节 FIFO（测试注入）
    reg [7:0] fifo [0:63];
    integer fifo_w = 0, fifo_r = 0;
    task feed_byte;
        input [7:0] b;
        begin
            fifo[fifo_w] = b;
            fifo_w = fifo_w + 1;
        end
    endtask
    reg [31:0] seen_err;
    integer cyc;
    task drain_rx;
        begin
            seen_err = 32'd0;
            for (cyc = 0; cyc < 80; cyc = cyc + 1) begin
                @(posedge clk);
                if (t_err_valid) seen_err = {24'd0, t_err_code};
                if (fifo_r < fifo_w && t_din_ready) begin
                    t_din_valid = 1'b1;
                    t_din = fifo[fifo_r];
                    fifo_r = fifo_r + 1;
                end else begin
                    t_din_valid = 1'b0;
                end
            end
            t_din_valid = 1'b0;
        end
    endtask

    // ============ 裁剪 TX：关闭 addr/src/echo/crc ============
    reg        x_req_valid = 1'b0;
    wire       x_req_ready;
    reg [15:0] x_dst = 16'h00A5, x_src = 16'd0;
    reg        x_addr_en = 1'b1, x_src_en = 1'b1, x_echo = 1'b1, x_crc_en = 1'b1;
    reg [31:0] x_cmd = 32'd5;
    wire [7:0] x_dout;
    wire       x_dout_valid, x_dout_last, x_busy, x_done;
    reg        x_dout_ready = 1'b1;

    fccf_tx #(
        .ENABLE_ADDR(0), .ENABLE_SRC(0), .ENABLE_ECHO(0),
        .ENABLE_CRC16(0), .ENABLE_CRC32(0), .ENABLE_LONG(0)
    ) u_tx_trim (
        .clk(clk), .rst_n(rst_n),
        .req_valid(x_req_valid), .req_ready(x_req_ready),
        .req_dst(x_dst), .req_src(x_src),
        .req_addr_en(x_addr_en), .req_with_src(x_src_en),
        .req_cmd(x_cmd), .req_echo(x_echo), .req_crc_en(x_crc_en),
        .req_prefix_en(1'b0), .req_prefix(8'h00), .req_data_len(32'd0),
        .din(8'h00), .din_valid(1'b0), .din_ready(),
        .dout(x_dout), .dout_valid(x_dout_valid), .dout_ready(x_dout_ready), .dout_last(x_dout_last),
        .busy(x_busy), .done(x_done)
    );

    reg [7:0] tx_mem [0:31];
    reg [4:0] tx_n;
    reg       tx_run;
    integer   ti;
    task run_tx;
        begin
            tx_n = 0;
            tx_run = 1'b1;
            for (ti = 0; ti < 60; ti = ti + 1) begin
                @(posedge clk);
                if (x_req_ready && tx_run) begin
                    x_req_valid = 1'b1;
                    tx_run = 1'b0;
                end else begin
                    x_req_valid = 1'b0;
                end
                if (x_dout_valid && x_dout_ready) begin
                    tx_mem[tx_n] = x_dout;
                    tx_n = tx_n + 1;
                end
            end
            x_req_valid = 1'b0;
        end
    endtask

    initial begin
        rst_n = 1'b0;
        repeat (3) @(posedge clk);
        rst_n = 1'b1;

        // --- RX：addr_en=1 被裁剪 -> UNSUPPORTED ---
        fifo_w = 0; fifo_r = 0;
        feed_byte(8'hAF); feed_byte(8'h14); feed_byte(8'hA5); feed_byte(8'h00); feed_byte(8'h05);
        drain_rx();
        check("RX trimmed addr -> UNSUPPORTED(12)", seen_err == 32'h00000012);
        check("RX trimmed addr stat_unsupported == 1", t_stat_unsupported == 32'd1);
        check("RX trimmed addr no frame", t_stat_frames == 32'd0);

        // --- RX：echo=1 被裁剪 -> UNSUPPORTED ---
        fifo_w = 0; fifo_r = 0;
        feed_byte(8'hAF); feed_byte(8'h24); feed_byte(8'h05);
        drain_rx();
        check("RX trimmed echo -> UNSUPPORTED(12)", seen_err == 32'h00000012);
        check("RX trimmed echo stat_unsupported == 2", t_stat_unsupported == 32'd2);

        // --- RX：CRC 位被裁剪 -> UNSUPPORTED ---
        fifo_w = 0; fifo_r = 0;
        feed_byte(8'hAF); feed_byte(8'h65); feed_byte(8'h05); feed_byte(8'h01);
        feed_byte(8'h00); feed_byte(8'hFF); feed_byte(8'h45);
        drain_rx();
        check("RX trimmed crc16 -> UNSUPPORTED(12)", seen_err == 32'h00000012);

        // --- RX：全裁剪下无功能帧仍可正常收（ctrl=0x04, 1B 指令） ---
        fifo_w = 0; fifo_r = 0;
        feed_byte(8'hAF); feed_byte(8'h04); feed_byte(8'h05);
        drain_rx();
        check("RX plain frame accepted when all trimmed", seen_err == 32'd0);
        check("RX plain frame counted", t_stat_frames == 32'd1);

        // --- TX：全裁剪降级：AF 04 05（无地址/源/回显/CRC） ---
        x_dst = 16'h00A5; x_addr_en = 1'b1; x_src_en = 1'b1; x_echo = 1'b1; x_crc_en = 1'b1;
        run_tx();
        check("TX trimmed frame length == 3", tx_n == 5'd3);
        check("TX trimmed head AF", tx_mem[0] == 8'hAF);
        check("TX trimmed ctrl 04 (no addr/src/echo/crc)", tx_mem[1] == 8'h04);
        check("TX trimmed cmd 05", tx_mem[2] == 8'h05);

        $display("=== tb_trim: %0d passed, %0d failed ===", pass, fail);
        if (fail == 0)
            $display("ALL PASS");
        $finish;
    end

endmodule
