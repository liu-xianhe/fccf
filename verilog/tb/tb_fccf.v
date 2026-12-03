`timescale 1ns/1ps
`include "fccf_defs.vh"

// FCCF IP 核统一 testbench
//   iverilog -g2012 -I verilog/rtl -s tb_fccf -o sim/tb.vvp ...
//   vvp sim/tb.vvp
//
// 覆盖：README 全部帧向量、CRC 对错、无效控制字、数据域含 AF、噪声、
// 超长声明、坏帧重同步/关闭、半帧静默超时、TX 编码、TX->RX 回环、
// 小缓冲下「帧尾 CRC 放不下」。TX 字节流同时 dump 到 sim/tx_vectors.log，
// 供 Makefile 的 cross 目标与 C 编码器输出做逐字节 diff。
module tb_fccf;

    reg clk = 1'b0;
    always #5 clk = ~clk;   // 100 MHz, posedge @5/15/25..., negedge @10/20/30...

    reg rst_n = 1'b0;

    // ---------------- 主 DUT ----------------
    reg        rx_require_crc = 1'b0;
    reg        rx_addr_check  = 1'b0;
    reg [15:0] rx_addr        = 16'h00A5;
    reg        rx_resync_en   = 1'b1;
    reg [7:0]  rx_din         = 8'h00;
    reg        rx_din_valid   = 1'b0;
    wire       rx_din_ready;
    wire       rx_frame_valid;
    wire [31:0] rx_frame_cmd;
    wire [15:0] rx_frame_dst, rx_frame_src;
    wire       rx_frame_echo, rx_frame_has_cmd;
    wire [31:0] rx_frame_len;
    wire [7:0] rx_dout;
    wire       rx_dout_valid, rx_dout_last;
    reg        rx_dout_ready = 1'b1;
    wire       rx_err_valid;
    wire [7:0] rx_err_code;
    wire [31:0] rx_stat_frames, rx_stat_bad, rx_stat_drop, rx_stat_resync, rx_stat_unsupported;

    reg        tx_req_valid = 1'b0;
    wire       tx_req_ready;
    reg [15:0] tx_req_dst = 16'd0, tx_req_src = 16'd0;
    reg        tx_req_addr_en = 1'b0, tx_req_with_src = 1'b0;
    reg [31:0] tx_req_cmd = 32'd0;
    reg        tx_req_echo = 1'b0, tx_req_crc_en = 1'b0;
    reg        tx_req_prefix_en = 1'b0;
    reg [7:0]  tx_req_prefix = 8'h00;
    reg [31:0] tx_req_data_len = 32'd0;
    wire       tx_din_ready, tx_dout_valid, tx_dout_last, tx_busy, tx_done;
    wire [7:0] tx_din_w;
    wire       tx_din_valid_w;
    wire [7:0] tx_dout;
    reg        tx_dout_ready = 1'b1;

    fccf_top #(
        .RX_BUF_SIZE  (64),
        .IDLE_CYCLES  (32),
        .RESYNC_TRIES (4)
    ) u_dut (
        .clk(clk), .rst_n(rst_n),
        .rx_require_crc(rx_require_crc), .rx_addr_check(rx_addr_check),
        .rx_addr(rx_addr), .rx_resync_en(rx_resync_en),
        .rx_din(rx_din), .rx_din_valid(rx_din_valid), .rx_din_ready(rx_din_ready),
        .rx_frame_valid(rx_frame_valid), .rx_frame_cmd(rx_frame_cmd),
        .rx_frame_dst(rx_frame_dst), .rx_frame_src(rx_frame_src),
        .rx_frame_echo(rx_frame_echo), .rx_frame_has_cmd(rx_frame_has_cmd),
        .rx_frame_len(rx_frame_len),
        .rx_dout(rx_dout), .rx_dout_valid(rx_dout_valid),
        .rx_dout_ready(rx_dout_ready), .rx_dout_last(rx_dout_last),
        .rx_err_valid(rx_err_valid), .rx_err_code(rx_err_code),
        .rx_stat_frames(rx_stat_frames), .rx_stat_bad(rx_stat_bad),
        .rx_stat_drop(rx_stat_drop), .rx_stat_resync(rx_stat_resync),
        .rx_stat_unsupported(rx_stat_unsupported),
        .tx_req_valid(tx_req_valid), .tx_req_ready(tx_req_ready),
        .tx_req_dst(tx_req_dst), .tx_req_src(tx_req_src),
        .tx_req_addr_en(tx_req_addr_en), .tx_req_with_src(tx_req_with_src),
        .tx_req_cmd(tx_req_cmd), .tx_req_echo(tx_req_echo),
        .tx_req_crc_en(tx_req_crc_en), .tx_req_prefix_en(tx_req_prefix_en),
        .tx_req_prefix(tx_req_prefix), .tx_req_data_len(tx_req_data_len),
        .tx_din(tx_din_w), .tx_din_valid(tx_din_valid_w), .tx_din_ready(tx_din_ready),
        .tx_dout(tx_dout), .tx_dout_valid(tx_dout_valid),
        .tx_dout_ready(tx_dout_ready), .tx_dout_last(tx_dout_last),
        .tx_busy(tx_busy), .tx_done(tx_done)
    );

    // TX 数据源：按消费节拍推进索引
    // 65536 字节数据用于触发 len_size=4 -> CRC32 编码
    reg [7:0]   tx_data_mem [0:65535];
    reg [31:0]  tx_data_idx = 32'd0, tx_dlen = 32'd0;
    reg         tx_active = 1'b0, tx_idx_reset = 1'b0;
    assign tx_din_w       = tx_active ? tx_data_mem[tx_data_idx[15:0]] : 8'h00;
    assign tx_din_valid_w = tx_active && (tx_data_idx < tx_dlen);

    // ---------------- 小缓冲 DUT（帧尾 CRC 无处安放） ----------------
    reg [7:0]  s_din = 8'h00;
    reg        s_din_valid = 1'b0;
    wire       s_din_ready, s_frame_valid, s_err_valid;
    wire [31:0] s_stat_drop;
    fccf_rx #(
        .RX_BUF_SIZE  (11),
        .IDLE_CYCLES  (0),
        .RESYNC_TRIES (0)
    ) u_small (
        .clk(clk), .rst_n(rst_n),
        .cfg_require_crc(1'b0), .cfg_addr_check(1'b0),
        .cfg_addr(16'd0), .cfg_resync_en(1'b0),
        .din(s_din), .din_valid(s_din_valid), .din_ready(s_din_ready),
        .frame_valid(s_frame_valid), .dout_ready(1'b1),
        .err_valid(s_err_valid), .stat_drop(s_stat_drop)
    );

    // ---------------- 捕获与计数 ----------------
    reg        cap_reset = 1'b0;
    reg        got_frame = 1'b0;
    reg [31:0] frame_cnt = 32'd0;
    reg        s_got_frame = 1'b0;
    reg        s_cap_reset = 1'b0;
    reg [31:0] cap_cmd = 32'd0, cap_len = 32'd0;
    reg [15:0] cap_dst = 16'd0, cap_src = 16'd0;
    reg        cap_echo = 1'b0, cap_has_cmd = 1'b0;
    reg [31:0] err_cnt = 32'd0;
    reg [7:0]  last_err = 8'h00;
    reg [7:0]  out_mem [0:255];
    reg [31:0] out_n = 32'd0;

    reg [7:0]  tx_out_mem [0:65551];
    reg [31:0] tx_out_n = 32'd0;

    always @(posedge clk) begin
        if (cap_reset) begin
            got_frame  <= 1'b0;
            frame_cnt  <= 32'd0;
            cap_cmd    <= 32'd0;
            cap_len    <= 32'd0;
            cap_dst    <= 16'd0;
            cap_src    <= 16'd0;
            cap_echo   <= 1'b0;
            cap_has_cmd<= 1'b0;
            err_cnt    <= 32'd0;
            last_err   <= 8'h00;
            out_n      <= 32'd0;
        end
        else begin
            if (rx_frame_valid) begin
                got_frame   <= 1'b1;
                frame_cnt   <= frame_cnt + 32'd1;
                cap_cmd     <= rx_frame_cmd;
                cap_len     <= rx_frame_len;
                cap_dst     <= rx_frame_dst;
                cap_src     <= rx_frame_src;
                cap_echo    <= rx_frame_echo;
                cap_has_cmd <= rx_frame_has_cmd;
            end
            if (rx_dout_valid && rx_dout_ready) begin
                out_mem[out_n] <= rx_dout;
                out_n          <= out_n + 32'd1;
            end
            if (rx_err_valid) begin
                err_cnt  <= err_cnt + 32'd1;
                last_err <= rx_err_code;
            end
        end

        if (tx_idx_reset) begin
            tx_data_idx <= 32'd0;
            tx_out_n    <= 32'd0;
        end
        else if (tx_active && tx_din_ready && tx_dout_valid && tx_data_idx < tx_dlen)
            tx_data_idx <= tx_data_idx + 32'd1;

        if (tx_active && tx_dout_valid && tx_dout_ready) begin
            tx_out_mem[tx_out_n] <= tx_dout;
            tx_out_n             <= tx_out_n + 32'd1;
        end

        if (s_cap_reset)
            s_got_frame <= 1'b0;
        else if (s_frame_valid)
            s_got_frame <= 1'b1;
    end

    // ---------------- 输入缓冲与任务 ----------------
    reg [7:0] input_mem [0:8191];
    integer   in_n = 0;

    task push(input [7:0] v);
        begin input_mem[in_n] = v; in_n = in_n + 1; end
    endtask

    task clear_input;
        begin in_n = 0; end
    endtask

    task clear_cap;
        begin
            cap_reset   = 1'b1;
            s_cap_reset = 1'b1;
            @(negedge clk);
            cap_reset   = 1'b0;
            s_cap_reset = 1'b0;
        end
    endtask

    // 逐字节喂入主 DUT（每字节一个时钟，尊重 din_ready 反压）
    task feed(input integer base, input integer len);
        integer j;
        begin
            for (j = 0; j < len; j = j + 1) begin
                @(negedge clk);
                rx_din       = input_mem[base + j];
                rx_din_valid = 1'b1;
                while (!rx_din_ready) @(negedge clk);
                @(posedge clk);
                @(negedge clk);
                rx_din_valid = 1'b0;
            end
        end
    endtask

    task feed_all;
        begin feed(0, in_n); end
    endtask

    task feed_small(input integer base, input integer len);
        integer j;
        begin
            for (j = 0; j < len; j = j + 1) begin
                @(negedge clk);
                s_din       = input_mem[base + j];
                s_din_valid = 1'b1;
                while (!s_din_ready) @(negedge clk);
                @(posedge clk);
                @(negedge clk);
                s_din_valid = 1'b0;
            end
        end
    endtask

    // 等待若干拍，让帧输出/重同步跑完
    task idle(input integer n);
        integer j;
        begin for (j = 0; j < n; j = j + 1) @(negedge clk); end
    endtask

    integer pass_cnt = 0, fail_cnt = 0;
    task check(input [1023:0] name, input cond);
        begin
            if (cond) begin
                pass_cnt = pass_cnt + 1;
                $display("[ok] %0s", name);
            end
            else begin
                fail_cnt = fail_cnt + 1;
                $display("[FAIL] %0s", name);
            end
        end
    endtask

    task check_frame(input [1023:0] name, input [31:0] cmd, input [31:0] len,
                     input has_cmd, input echo);
        begin
            check(name, got_frame && cap_cmd == cmd && cap_len == len &&
                        cap_has_cmd == has_cmd && cap_echo == echo && out_n == len);
        end
    endtask

    // 收集 TX 一帧；dlen 字节数据从 tx_data_mem[0..] 取
    task tx_send(
        input [15:0] dst, input [15:0] src, input addr_en, input with_src,
        input [31:0] cmd, input echo, input crc_en,
        input prefix_en, input [7:0] prefix, input integer dlen
    );
        begin
            tx_idx_reset = 1'b1;
            @(negedge clk);
            tx_idx_reset = 1'b0;

            while (!tx_req_ready) @(negedge clk);

            tx_req_dst       = dst;
            tx_req_src       = src;
            tx_req_addr_en   = addr_en;
            tx_req_with_src  = with_src;
            tx_req_cmd       = cmd;
            tx_req_echo      = echo;
            tx_req_crc_en    = crc_en;
            tx_req_prefix_en = prefix_en;
            tx_req_prefix    = prefix;
            tx_req_data_len  = dlen;
            tx_dlen          = dlen;
            tx_active        = 1'b1;
            tx_req_valid     = 1'b1;

            @(posedge clk);     // 这一拍锁存请求
            @(negedge clk);
            tx_req_valid = 1'b0;

            while (!tx_done) @(negedge clk);
            @(negedge clk);
            tx_active = 1'b0;
        end
    endtask

    integer fd, j, seed, k;
    integer bad_before, drop_before, resync_before, frames_before;
    reg [7:0] noise_chunk [0:31];
    reg [7:0] tmp_byte;

    task dump_tx(input integer case_no);
        begin
            $fwrite(fd, "#%0d ", case_no);
            for (j = 0; j < tx_out_n; j = j + 1)
                $fwrite(fd, "%02h ", tx_out_mem[j]);
            $fwrite(fd, "\n");
        end
    endtask

    // ---------------- 主流程 ----------------
    initial begin
        $dumpfile("verilog/sim/fccf.vcd");
        $dumpvars(0, tb_fccf);
        fd = $fopen("verilog/sim/tx_vectors.log");

        // 复位 10 拍
        repeat (10) @(negedge clk);
        rst_n = 1'b1;
        @(negedge clk);

        // ===== 1. 最小指令帧 AF 24 05 =====
        clear_cap(); clear_input();
        push(8'hAF); push(8'h24); push(8'h05);
        feed_all(); idle(6);
        check_frame("RX-01 cmd frame AF24 05", 32'd5, 32'd0, 1'b1, 1'b1);
        check("RX-01 no error", err_cnt == 32'd0);

        // ===== 2. 应答帧 AF 25 05 01 00 =====
        clear_cap(); clear_input();
        push(8'hAF); push(8'h25); push(8'h05); push(8'h01); push(8'h00);
        feed_all(); idle(6);
        check_frame("RX-02 reply AF25 05 01 00", 32'd5, 32'd1, 1'b1, 1'b1);
        check("RX-02 data byte 00", out_mem[0] == 8'h00);

        // ===== 3. 带 CRC 应答 AF 65 05 01 00 FF 45 =====
        clear_cap(); clear_input();
        push(8'hAF); push(8'h65); push(8'h05); push(8'h01); push(8'h00);
        push(8'hFF); push(8'h45);
        feed_all(); idle(6);
        check_frame("RX-03 CRC frame AF65..FF45", 32'd5, 32'd1, 1'b1, 1'b1);
        check("RX-03 data byte 00", out_mem[0] == 8'h00);

        // ===== 4. CRC 错一位 =====
        clear_cap(); clear_input();
        bad_before = rx_stat_bad;
        push(8'hAF); push(8'h65); push(8'h05); push(8'h01); push(8'h00);
        push(8'h45); push(8'hFE);
        feed_all(); idle(8);
        check("RX-04 bad CRC yields no frame", !got_frame && out_n == 32'd0);
        check("RX-04 one FRAME error", err_cnt == 32'd1 && last_err == `FCCF_ERR_FRAME);
        check("RX-04 bad counter increments", rx_stat_bad > bad_before);

        // ===== 5. 主从地址帧 AF B4 A5 00 01 00 05 =====
        clear_cap(); clear_input();
        push(8'hAF); push(8'hB4);
        push(8'hA5); push(8'h00);
        push(8'h01); push(8'h00);
        push(8'h05);
        feed_all(); idle(6);
        check_frame("RX-05 master/slave addr frame", 32'd5, 32'd0, 1'b1, 1'b1);
        check("RX-05 dst/src values",
              cap_dst == 16'h00A5 && cap_src == 16'h0001);

        // ===== 6. 裸数据帧 AF 01 04 01 02 03 04 =====
        clear_cap(); clear_input();
        push(8'hAF); push(8'h01); push(8'h04);
        push(8'h01); push(8'h02); push(8'h03); push(8'h04);
        feed_all(); idle(6);
        check_frame("RX-06 raw data frame 4B", 32'd0, 32'd4, 1'b0, 1'b0);
        check("RX-06 payload bytes", out_mem[0] == 8'h01 && out_mem[1] == 8'h02 &&
                              out_mem[2] == 8'h03 && out_mem[3] == 8'h04);

        // ===== 7. 2 字节指令 AF 09 45 52 01 03 =====
        clear_cap(); clear_input();
        push(8'hAF); push(8'h09); push(8'h45); push(8'h52);
        push(8'h01); push(8'h03);
        feed_all(); idle(6);
        check_frame("RX-07 2-byte cmd ER", 32'h5245, 32'd1, 1'b1, 1'b0);
        check("RX-07 error code 03", out_mem[0] == 8'h03);

        // ===== 7b. len_size=4 -> 4 字节 CRC32（小帧手构，长度域非最小也可解析） =====
        clear_cap(); clear_input();
        push(8'hAF); push(8'h47); push(8'h05);
        push(8'h01); push(8'h00); push(8'h00); push(8'h00);
        push(8'h5A);
        push(8'h57); push(8'h61); push(8'hF0); push(8'h71);
        feed_all(); idle(6);
        check_frame("RX-CRC32 good frame", 32'd5, 32'd1, 1'b1, 1'b0);
        check("RX-CRC32 payload", out_mem[0] == 8'h5A && err_cnt == 32'd0);

        clear_cap(); clear_input();
        push(8'hAF); push(8'h47); push(8'h05);
        push(8'h01); push(8'h00); push(8'h00); push(8'h00);
        push(8'h5B);                       // 改数据 -> CRC32 失配
        push(8'h57); push(8'h61); push(8'hF0); push(8'h71);
        feed_all(); idle(6);
        check("RX-CRC32 bad checksum rejected", !got_frame && err_cnt == 32'd1);

        // ===== 8. 无效控制字 AF 00：静默 =====
        clear_cap(); clear_input();
        push(8'hAF); push(8'h00);
        feed_all(); idle(6);
        check("RX-08 AF00 silent", !got_frame && err_cnt == 32'd0 && out_n == 32'd0);

        // ===== 9. AF 00 之后紧跟真帧 =====
        clear_cap(); clear_input();
        push(8'hAF); push(8'h00); push(8'hAF); push(8'h24); push(8'h05);
        feed_all(); idle(6);
        check_frame("RX-09 real frame after AF00", 32'd5, 32'd0, 1'b1, 1'b1);

        // ===== 10. 一包两帧 =====
        clear_cap(); clear_input();
        push(8'hAF); push(8'h24); push(8'h05);
        push(8'hAF); push(8'h25); push(8'h05); push(8'h01); push(8'h00);
        feed_all(); idle(10);
        check("RX-10 two frames in one chunk", frame_cnt == 32'd2 && out_n == 32'd1);

        // ===== 11. 严格模式：无 CRC 帧被拒 =====
        rx_require_crc = 1'b1;
        clear_cap(); clear_input();
        push(8'hAF); push(8'h24); push(8'h05);
        feed_all(); idle(8);
        check("RX-11 strict rejects no-CRC", !got_frame && err_cnt == 32'd1);
        clear_cap(); clear_input();
        push(8'hAF); push(8'h65); push(8'h05); push(8'h01); push(8'h00);
        push(8'hFF); push(8'h45);
        feed_all(); idle(6);
        check_frame("RX-11 strict accepts CRC frame", 32'd5, 32'd1, 1'b1, 1'b1);
        rx_require_crc = 1'b0;

        // ===== 12. 4 KB 伪随机噪声不误启动 =====
        rx_require_crc = 1'b1;
        clear_cap();
        seed = 32'h12345678;
        in_n = 0;
        for (k = 0; k < 4096; k = k + 1) begin
            seed = seed * 32'd1664525 + 32'd1013904223;
            tmp_byte = seed[23:16];
            if ((seed[9:7] == 3'd0)) tmp_byte = 8'hAF;  // 1/8 概率塞帧头
            push(tmp_byte);
        end
        feed_all(); idle(40);
        check("RX-12 4KB noise no false frame", !got_frame && out_n == 32'd0);
        rx_require_crc = 1'b0;

        // ===== 13. 噪声之后仍能正常收帧 =====
        clear_cap(); clear_input();
        push(8'hAF); push(8'h65); push(8'h05); push(8'h01); push(8'h00);
        push(8'hFF); push(8'h45);
        feed_all(); idle(6);
        check_frame("RX-13 clean state after noise", 32'd5, 32'd1, 1'b1, 1'b1);

        // ===== 14. 超长声明不吞后续真帧 =====
        clear_cap(); clear_input();
        drop_before = rx_stat_drop;
        push(8'hAF); push(8'h05); push(8'h05); push(8'hFF);  // 声明 255 字节数据
        push(8'hAF); push(8'h24); push(8'h05);
        feed_all(); idle(10);
        check("RX-14 oversize len then real frame", got_frame && cap_cmd == 32'd5);
        check("RX-14 drop counter increments", rx_stat_drop > drop_before);

        // ===== 15. 坏帧里救出真帧（resync 开） =====
        clear_cap(); clear_input();
        resync_before = rx_stat_resync;
        push(8'hAF); push(8'h65); push(8'h05); push(8'h05);
        push(8'hAF); push(8'h24); push(8'h05);
        push(8'hAA); push(8'hBB); push(8'h00); push(8'h00);
        feed_all(); idle(12);
        check("RX-15 salvage frame inside bad frame", got_frame && cap_cmd == 32'd5);
        check("RX-15 resync counter increments", rx_stat_resync > resync_before);

        // ===== 16. 关闭救帧 =====
        rx_resync_en = 1'b0;
        clear_cap(); clear_input();
        push(8'hAF); push(8'h65); push(8'h05); push(8'h05);
        push(8'hAF); push(8'h24); push(8'h05);
        push(8'hAA); push(8'hBB); push(8'h00); push(8'h00);
        feed_all(); idle(12);
        check("RX-16 resync off, no salvage", !got_frame);
        rx_resync_en = 1'b1;

        // ===== 17. 半帧静默超时后不粘连 =====
        clear_cap(); clear_input();
        drop_before = rx_stat_drop;
        push(8'hAF); push(8'h25); push(8'h05); push(8'h01);  // 少 1 字节数据
        feed_all(); idle(40);
        check("RX-17 half frame dropped", rx_stat_drop > drop_before && !got_frame);
        clear_cap(); clear_input();
        push(8'hAF); push(8'h24); push(8'h05);
        feed_all(); idle(6);
        check_frame("RX-17 next frame not polluted", 32'd5, 32'd0, 1'b1, 1'b1);

        // ===== 18. 地址过滤 =====
        rx_addr_check = 1'b1;
        clear_cap(); clear_input();
        push(8'hAF); push(8'hB4);
        push(8'hA6); push(8'h00);   // 目标 0x00A6 != 本机 0x00A5
        push(8'h01); push(8'h00); push(8'h05);
        feed_all(); idle(6);
        check("RX-18 address filter drops", !got_frame);
        rx_addr_check = 1'b0;

        // ===== 19. 小缓冲：帧尾 CRC 放不下，整帧作废 =====
        clear_cap(); clear_input();
        push(8'hAF); push(8'hDC);
        push(8'h01); push(8'h01); push(8'h01); push(8'h01);
        push(8'h05); push(8'h00); push(8'h00); push(8'h00); push(8'h00);
        push(8'hAF); push(8'h24); push(8'h05);
        feed_small(0, in_n); idle(10);
        check("RX-19 CRC tail no room -> drop", s_stat_drop >= 32'd1);
        check("RX-19 next frame still received", s_got_frame);

        // ===== 20~26. TX 编码向量（同时 dump 给 C 交叉验证） =====
        // T1: 只发指令 5, echo
        tx_send(24'd0, 24'd0, 1'b0, 1'b0, 32'd5, 1'b1, 1'b0, 1'b0, 8'h00, 0);
        dump_tx(1);
        check("TX-01 AF 24 05", tx_out_n == 32'd3 && tx_out_mem[0] == 8'hAF &&
              tx_out_mem[1] == 8'h24 && tx_out_mem[2] == 8'h05);

        // T2: 应答 OK（prefix=00 作为数据首字节）
        tx_send(24'd0, 24'd0, 1'b0, 1'b0, 32'd5, 1'b1, 1'b0, 1'b1, 8'h00, 0);
        dump_tx(2);
        check("TX-02 AF 25 05 01 00", tx_out_n == 32'd5 && tx_out_mem[1] == 8'h25 &&
              tx_out_mem[4] == 8'h00);

        // T3: 带 CRC 应答
        tx_send(24'd0, 24'd0, 1'b0, 1'b0, 32'd5, 1'b1, 1'b1, 1'b1, 8'h00, 0);
        dump_tx(3);
        check("TX-03 AF 65 05 01 00 FF 45", tx_out_n == 32'd7 &&
              tx_out_mem[5] == 8'hFF && tx_out_mem[6] == 8'h45);

        // T4: 裸数据 4 字节
        tx_data_mem[0]=8'h01; tx_data_mem[1]=8'h02;
        tx_data_mem[2]=8'h03; tx_data_mem[3]=8'h04;
        tx_send(24'd0, 24'd0, 1'b0, 1'b0, 32'd0, 1'b0, 1'b0, 1'b0, 8'h00, 4);
        dump_tx(4);
        check("TX-04 AF 01 04 01 02 03 04", tx_out_n == 32'd7 &&
              tx_out_mem[1] == 8'h01 && tx_out_mem[2] == 8'h04 &&
              tx_out_mem[6] == 8'h04);

        // T5: 主从地址帧
        tx_send(16'h00A5, 16'h0001, 1'b1, 1'b1, 32'd5, 1'b1, 1'b0, 1'b0, 8'h00, 0);
        dump_tx(5);
        check("TX-05 AF B4 A5 00 01 00 05", tx_out_n == 32'd7 &&
              tx_out_mem[1] == 8'hB4 && tx_out_mem[6] == 8'h05);

        // T6: 指令 + 数据
        tx_data_mem[0]=8'hDE; tx_data_mem[1]=8'hAD;
        tx_data_mem[2]=8'hBE; tx_data_mem[3]=8'hEF;
        tx_send(24'd0, 24'd0, 1'b0, 1'b0, 32'd5, 1'b1, 1'b0, 1'b0, 8'h00, 4);
        dump_tx(6);
        check("TX-06 AF 25 05 04 DE AD BE EF", tx_out_n == 32'd8 &&
              tx_out_mem[1] == 8'h25 && tx_out_mem[3] == 8'h04);

        // T7: 2 字节指令 + prefix 错误码
        tx_send(24'd0, 24'd0, 1'b0, 1'b0, 32'h5245, 1'b0, 1'b0, 1'b1, 8'h03, 0);
        dump_tx(7);
        check("TX-07 AF 09 45 52 01 03", tx_out_n == 32'd6 &&
              tx_out_mem[1] == 8'h09 && tx_out_mem[5] == 8'h03);

        // T8: 65536 字节数据 -> 4 字节长度字段 + 4 字节 CRC32
        for (j = 0; j < 65536; j = j + 1) tx_data_mem[j] = 8'h5A;
        tx_send(16'd0, 16'd0, 1'b0, 1'b0, 32'd5, 1'b0, 1'b1, 1'b0, 8'h00, 65536);
        dump_tx(8);
        check("TX-08 CRC32 frame length", tx_out_n == 32'd65547);
        check("TX-08 ctrl/len fields", tx_out_mem[1] == 8'h47 &&
              tx_out_mem[2] == 8'h05 && tx_out_mem[5] == 8'h01);
        check("TX-08 CRC32 little endian", tx_out_mem[65543] == 8'hCC &&
              tx_out_mem[65544] == 8'hE6 && tx_out_mem[65545] == 8'hB5 &&
              tx_out_mem[65546] == 8'hB8);

        // ===== 27. TX -> RX 回环：重新发 T4 再把字节喂回解析器 =====
        tx_data_mem[0]=8'h01; tx_data_mem[1]=8'h02;
        tx_data_mem[2]=8'h03; tx_data_mem[3]=8'h04;
        tx_send(24'd0, 24'd0, 1'b0, 1'b0, 32'd0, 1'b0, 1'b0, 1'b0, 8'h00, 4);
        clear_cap();
        for (j = 0; j < tx_out_n; j = j + 1) input_mem[j] = tx_out_mem[j];
        feed(0, tx_out_n); idle(8);
        check_frame("LOOP-01 TX raw data loopback", 32'd0, 32'd4, 1'b0, 1'b0);
        check("LOOP-01 payload matches", out_mem[0] == 8'h01 && out_mem[3] == 8'h04);

        // ===== 28. 数据域含 AF 不切帧（用 TX 造帧再回环） =====
        tx_data_mem[0]=8'hAF; tx_data_mem[1]=8'hAF; tx_data_mem[2]=8'h24;
        tx_data_mem[3]=8'h05; tx_data_mem[4]=8'h00; tx_data_mem[5]=8'hAF;
        tx_send(24'd0, 24'd0, 1'b0, 1'b0, 32'd5, 1'b1, 1'b0, 1'b0, 8'h00, 6);
        clear_cap();
        frames_before = rx_stat_frames;
        for (j = 0; j < tx_out_n; j = j + 1) input_mem[j] = tx_out_mem[j];
        feed(0, tx_out_n); idle(8);
        check_frame("LOOP-02 AF in payload is one frame", 32'd5, 32'd6, 1'b1, 1'b1);
        check("LOOP-02 exactly one frame", frame_cnt == 32'd1 && rx_stat_frames == frames_before + 32'd1);

        // ===== 结果 =====
        $fclose(fd);
        idle(4);
        $display("=== FCCF Verilog testbench: %0d passed, %0d failed ===", pass_cnt, fail_cnt);
        $display("stats: frames=%0d bad=%0d drop=%0d resync=%0d",
                 rx_stat_frames, rx_stat_bad, rx_stat_drop, rx_stat_resync);
        if (fail_cnt == 0)
            $display("ALL PASS");
        else
            $display("SOME TESTS FAILED");
        $finish;
    end

endmodule
