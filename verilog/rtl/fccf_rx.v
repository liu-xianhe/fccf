`timescale 1ns/1ps
`include "fccf_defs.vh"

// FCCF 帧解析器（可综合），行为与 C v0.5 的 rx_byte / fccf_feed / fccf_poll 对齐：
//
//   * 控制字节 0x00 是保留的无效帧：静默丢弃，不触发、不报错、不计数
//   * require_crc：拒收控制字节不带 CRC 的候选帧
//   * 长度域一解出就检查「数据 + 帧尾 CRC」能否装进接收缓冲，装不下立刻判坏帧
//   * 坏帧先重同步（从已收字节里找下一个 0xAF 重放），能救出夹在里面的真帧
//   * 半帧静默超时（IDLE_CYCLES 个时钟）丢弃残帧
//   * 数据域按长度收集，正常解析不扫描 0xAF，数据里的 AF 不会切帧
//   * 帧收齐且 CRC 通过后才把数据从缓冲吐出，因此坏帧永远不会漏出半个数据域
//
// 缓冲 RX_BUF_SIZE 决定允许的最大整帧长度（含帧头与 CRC）。
// din/dout 均为 valid/ready 字节流；dout 输出期间会反压 din（din_ready=0）。
module fccf_rx #(
    parameter integer RX_BUF_SIZE  = 64,   // 最大整帧字节数
    parameter integer IDLE_CYCLES  = 0,   // 半帧静默超时时钟数, 0 = 关闭
    parameter integer RESYNC_TRIES = 4,   // 坏帧内最多重同步几次, 0 = 关闭救帧
    // 功能裁剪: 0 = 关闭。关闭 CRC16/CRC32 时不例化对应累加器(省资源);
    // 收到置位对应控制位的帧 -> err_code = FCCF_ERR_UNSUPPORTED, 整帧丢弃。
    parameter integer ENABLE_ADDR  = 1,
    parameter integer ENABLE_SRC   = 1,
    parameter integer ENABLE_ECHO  = 1,
    parameter integer ENABLE_CRC16 = 1,
    parameter integer ENABLE_CRC32 = 1,
    parameter integer ENABLE_LONG  = 1
)(
    input  wire        clk,
    input  wire        rst_n,

    // 静态配置（可直接绑常量）
    input  wire        cfg_require_crc,
    input  wire        cfg_addr_check,   // 1 = 过滤目标地址
    input  wire [15:0] cfg_addr,
    input  wire        cfg_resync_en,

    // 接收字节流
    input  wire [7:0]  din,
    input  wire        din_valid,
    output wire        din_ready,

    // 帧描述（frame_valid 单拍脉冲，与数据流输出同拍开始）
    output reg         frame_valid,
    output reg  [31:0] frame_cmd,
    output reg  [15:0] frame_dst,
    output reg  [15:0] frame_src,
    output reg         frame_echo,
    output reg         frame_has_cmd,
    output reg  [31:0] frame_len,

    // 数据域输出流
    output reg  [7:0]  dout,
    output reg         dout_valid,
    input  wire        dout_ready,
    output reg         dout_last,

    // 本地错误（一帧只报一次）
    output reg         err_valid,
    output reg  [7:0]  err_code,

    // 抗干扰统计
    output reg  [31:0] stat_frames,
    output reg  [31:0] stat_bad,
    output reg  [31:0] stat_drop,
    output reg  [31:0] stat_resync,
    output reg  [31:0] stat_unsupported
);

    localparam [3:0] ST_HEAD = 4'd0,
                     ST_CTRL = 4'd1,
                     ST_DST  = 4'd2,
                     ST_SRC  = 4'd3,
                     ST_USER = 4'd4,
                     ST_LEN  = 4'd5,
                     ST_DATA = 4'd6,
                     ST_CRC  = 4'd7;

    localparam [1:0] RS_RUN = 2'd0,
                     RS_OUT = 2'd1;

    reg [1:0]  state;
    reg [3:0]  st;
    reg [15:0] pos;                 // 已存入 frame_buf 的字节数
    reg [31:0] need, value, data_len, user_size, len_size;
    reg [7:0]  ctrl;
    reg [31:0] f_cmd, f_len;
    reg [15:0] f_dst, f_src;
    reg [15:0] data_start;
    reg [31:0] idle_cnt;

    reg [7:0]  frame_buf [0:RX_BUF_SIZE-1];

    // 坏帧重同步（重放已收字节）
    reg        replay_active;
    reg [15:0] replay_idx, replay_end;
    reg [7:0]  replay_tries;

    // 数据输出
    reg        out_started;
    reg [15:0] out_idx, out_end, out_base;

    // CRC 累加器：两个宽度同时算，按控制字节选其一比较
    reg        crc_en, crc_restart;
    reg [7:0]  crc_din;
    wire [15:0] crc16_val;
    wire [31:0] crc32_val;

    // 按裁剪开关例化累加器：关闭时输出常量 0，综合器不会生出对应逻辑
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

    function [31:0] width_bytes;
        input [1:0] c;
        begin
            width_bytes = (c == `FCCF_W_4) ? 32'd4 : {30'd0, c};
        end
    endfunction

    // 帧尾校验宽度：长度字段 4 字节 -> CRC32，否则 CRC16；无校验位时为 0
    function [31:0] crc_bytes_from_cb;
        input [7:0] cb;
        begin
            if (!cb[6])
                crc_bytes_from_cb = 32'd0;
            else if (width_bytes(cb[1:0]) == 32'd4)
                crc_bytes_from_cb = `FCCF_CRC32_BYTES;
            else
                crc_bytes_from_cb = `FCCF_CRC16_BYTES;
        end
    endfunction

    // 控制字是否触碰被裁剪掉的功能（功能裁剪开关为 0 的位）
    function ctrl_unsupported;
        input [7:0] cb;
        reg [31:0] ls;
        begin
            ls = width_bytes(cb[1:0]);
            ctrl_unsupported = 1'b0;
            if (!ENABLE_ADDR && cb[4]) ctrl_unsupported = 1'b1;
            if (!ENABLE_SRC  && cb[7]) ctrl_unsupported = 1'b1;
            if (!ENABLE_ECHO && cb[5]) ctrl_unsupported = 1'b1;
            if (!ENABLE_LONG && ls == 32'd4) ctrl_unsupported = 1'b1;
            if (cb[6]) begin
                if (ls == 32'd4 && !ENABLE_CRC32) ctrl_unsupported = 1'b1;
                if (ls != 32'd4 && !ENABLE_CRC16) ctrl_unsupported = 1'b1;
            end
        end
    endfunction

    // ---- 输入字节选择：正常收 din，或重放 frame_buf 里的候选帧 ----
    wire       byte_fire = (state == RS_RUN) && (replay_active || din_valid);
    wire [7:0] b         = replay_active ? frame_buf[replay_idx] : din;
    assign din_ready = (state == RS_RUN) && !replay_active;

    // 临时量（always 内用阻塞赋值当组合中间值）
    reg        fail_pending, fail_is_over, frame_done, unsupported_pending;
    reg [31:0] wvalue;
    reg [15:0] scan_end;
    reg        found;
    reg [15:0] found_idx;
    reg [7:0]  byte_k;
    integer    k, i;

    // ---- 字段收齐后的跳转链：go_src -> go_user -> go_len -> go_data ----
    // 用阻塞临时标志 frame_done / fail_pending 汇报结果，状态寄存器用非阻塞赋值。
    task t_go_data;
        input [7:0]  cb;
        input [15:0] p_after;   // 下一个待写位置 = 当前已收字节数
        input [31:0] dlen;
        reg [31:0] tail, avail;
        begin
            tail  = crc_bytes_from_cb(cb);
            avail = RX_BUF_SIZE - p_after;
            if (dlen + tail > avail) begin
                fail_pending = 1'b1;   // 声明长度/帧尾 CRC 放不下 -> 整帧作废
                fail_is_over = 1'b1;
            end
            else if (dlen != 32'd0) begin
                st         <= ST_DATA;
                need       <= dlen;
                data_start <= p_after;
                f_len      <= dlen;
            end
            else if (cb[6]) begin
                st     <= ST_CRC;
                need   <= crc_bytes_from_cb(cb);
                value  <= 32'd0;
            end
            else
                frame_done = 1'b1;
        end
    endtask

    task t_go_len;
        input [7:0]  cb;
        input [15:0] p_after;
        reg [31:0] ls;
        begin
            ls = width_bytes(cb[1:0]);
            if (ls != 32'd0) begin
                st     <= ST_LEN;
                need   <= ls;
                value  <= 32'd0;
            end
            else
                t_go_data(cb, p_after, 32'd0);
        end
    endtask

    task t_go_user;
        input [7:0]  cb;
        input [15:0] p_after;
        reg [31:0] us;
        begin
            us = width_bytes(cb[3:2]);
            if (us != 32'd0) begin
                st    <= ST_USER;
                need  <= us;
                value <= 32'd0;
            end
            else begin
                f_cmd <= 32'd0;
                t_go_len(cb, p_after);
            end
        end
    endtask

    task t_go_src;
        input [7:0]  cb;
        input [15:0] p_after;
        begin
            if (cb[7]) begin
                st    <= ST_SRC;
                need  <= `FCCF_ADDR_BYTES;
                value <= 32'd0;
            end
            else begin
                f_src <= 16'd0;
                t_go_user(cb, p_after);
            end
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= RS_RUN;
            st           <= ST_HEAD;
            pos          <= 16'd0;
            need         <= 32'd0;
            value        <= 32'd0;
            data_len     <= 32'd0;
            user_size    <= 32'd0;
            len_size     <= 32'd0;
            ctrl         <= 8'h00;
            f_cmd        <= 32'd0;
            f_len        <= 32'd0;
            f_dst        <= 16'd0;
            f_src        <= 16'd0;
            data_start   <= 16'd0;
            idle_cnt     <= 32'd0;
            replay_active<= 1'b0;
            replay_idx   <= 16'd0;
            replay_end   <= 16'd0;
            replay_tries <= 8'd0;
            out_started  <= 1'b0;
            out_idx      <= 16'd0;
            out_end      <= 16'd0;
            out_base     <= 16'd0;
            frame_valid  <= 1'b0;
            frame_cmd    <= 32'd0;
            frame_dst    <= 16'd0;
            frame_src    <= 16'd0;
            frame_echo   <= 1'b0;
            frame_has_cmd<= 1'b0;
            frame_len    <= 32'd0;
            dout         <= 8'h00;
            dout_valid   <= 1'b0;
            dout_last    <= 1'b0;
            err_valid    <= 1'b0;
            err_code     <= 8'h00;
            stat_frames  <= 32'd0;
            stat_bad     <= 32'd0;
            stat_drop    <= 32'd0;
            stat_resync  <= 32'd0;
            stat_unsupported <= 32'd0;
            crc_en       <= 1'b0;
            crc_restart  <= 1'b0;
            crc_din      <= 8'h00;
            for (i = 0; i < RX_BUF_SIZE; i = i + 1)
                frame_buf[i] <= 8'h00;
        end
        else begin
            // 单拍脉冲默认值
            frame_valid <= 1'b0;
            err_valid   <= 1'b0;
            dout_valid  <= 1'b0;
            dout_last   <= 1'b0;
            crc_en      <= 1'b0;
            crc_restart <= 1'b0;

            // 组合临时量
            fail_pending = 1'b0;
            fail_is_over = 1'b0;
            frame_done   = 1'b0;
            unsupported_pending = 1'b0;
            wvalue       = 32'd0;
            scan_end     = pos + 16'd1;
            found        = 1'b0;
            found_idx    = 16'd1;
            byte_k       = 8'h00;

            if (state == RS_RUN) begin
                if (byte_fire) begin
                    idle_cnt <= 32'd0;

                    if (st == ST_HEAD) begin
                        // 帧外字节直接丢弃；只有 0xAF 开帧
                        if (b == `FCCF_HEAD_FLAG) begin
                            frame_buf[0]      <= b;
                            pos         <= 16'd1;
                            st          <= ST_CTRL;
                            crc_en      <= 1'b1;
                            crc_restart <= 1'b1;   // 从初值起算，重放时自动重算
                            crc_din     <= b;
                        end
                    end
                    else if (pos >= RX_BUF_SIZE) begin
                        // 兜底：缓冲已满，绝不允许越界写
                        fail_pending = 1'b1;
                        fail_is_over = 1'b1;
                    end
                    else if (st != ST_CTRL && need == 32'd0) begin
                        // 自检：need 为 0 时做 8*(width-need) 会溢出移位宽度
                        fail_pending = 1'b1;
                        fail_is_over = 1'b0;
                    end
                    else begin
                        frame_buf[pos] <= b;
                        pos      <= pos + 16'd1;
                        crc_en   <= (st != ST_CRC);   // CRC 尾两字节不计入校验
                        crc_din  <= b;

                        case (st)
                            ST_CTRL: begin
                                if (b == 8'h00) begin
                                    // 无效控制字：静默丢弃，不计数、不上报
                                    st        <= ST_HEAD;
                                    pos       <= 16'd0;
                                    need      <= 32'd0;
                                    value     <= 32'd0;
                                    data_len  <= 32'd0;
                                    user_size <= 32'd0;
                                    len_size  <= 32'd0;
                                    ctrl      <= 8'h00;
                                    value     <= 32'd0;
                                    f_cmd     <= 32'd0;
                                    f_dst     <= 16'd0;
                                    f_src     <= 16'd0;
                                    f_len     <= 32'd0;
                                    crc_en    <= 1'b0;
                                end
                                else if (ctrl_unsupported(b)) begin
                                    // 功能裁剪：控制字请求了关闭的功能 -> UNSUPPORTED
                                    // 整帧丢弃，不做坏帧重同步（与软件版 -3 对齐）
                                    unsupported_pending = 1'b1;
                                    st        <= ST_HEAD;
                                    pos       <= 16'd0;
                                    need      <= 32'd0;
                                    value     <= 32'd0;
                                    data_len  <= 32'd0;
                                    user_size <= 32'd0;
                                    len_size  <= 32'd0;
                                    ctrl      <= 8'h00;
                                    f_cmd     <= 32'd0;
                                    f_dst     <= 16'd0;
                                    f_src     <= 16'd0;
                                    f_len     <= 32'd0;
                                    crc_en    <= 1'b0;
                                end
                                else if (cfg_require_crc && !b[6]) begin
                                    fail_pending = 1'b1;
                                    fail_is_over = 1'b0;
                                end
                                else begin
                                    ctrl      <= b;
                                    user_size <= width_bytes(b[3:2]);
                                    len_size  <= width_bytes(b[1:0]);
                                    value     <= 32'd0;
                                    data_len  <= 32'd0;
                                    f_cmd     <= 32'd0;
                                    f_dst     <= 16'd0;
                                    f_src     <= 16'd0;
                                    f_len     <= 32'd0;
                                    if (b[4]) begin
                                        st   <= ST_DST;
                                        need <= `FCCF_ADDR_BYTES;
                                    end
                                    else
                                        t_go_src(b, scan_end);
                                end
                            end

                            ST_DST: begin
                                wvalue = value | ({24'd0, b} << (8 * (`FCCF_ADDR_BYTES - need)));
                                value <= wvalue;
                                if (need == 32'd1) begin
                                    f_dst <= wvalue[15:0];
                                    t_go_src(ctrl, scan_end);
                                end
                                else
                                    need <= need - 32'd1;
                            end

                            ST_SRC: begin
                                wvalue = value | ({24'd0, b} << (8 * (`FCCF_ADDR_BYTES - need)));
                                value <= wvalue;
                                if (need == 32'd1) begin
                                    f_src <= wvalue[15:0];
                                    t_go_user(ctrl, scan_end);
                                end
                                else
                                    need <= need - 32'd1;
                            end

                            ST_USER: begin
                                wvalue = value | ({24'd0, b} << (8 * (user_size - need)));
                                value <= wvalue;
                                if (need == 32'd1) begin
                                    f_cmd <= wvalue;
                                    t_go_len(ctrl, scan_end);
                                end
                                else
                                    need <= need - 32'd1;
                            end

                            ST_LEN: begin
                                wvalue = value | ({24'd0, b} << (8 * (len_size - need)));
                                value <= wvalue;
                                if (need == 32'd1) begin
                                    data_len <= wvalue;
                                    t_go_data(ctrl, scan_end, wvalue);
                                end
                                else
                                    need <= need - 32'd1;
                            end

                            ST_DATA: begin
                                if (need == 32'd1) begin
                                    if (ctrl[6]) begin
                                        st    <= ST_CRC;
                                        need  <= crc_bytes_from_cb(ctrl);
                                        value <= 32'd0;
                                    end
                                    else
                                        frame_done = 1'b1;
                                end
                                else
                                    need <= need - 32'd1;
                            end

                            ST_CRC: begin
                                // 校验字段按小端逐字节累加到 value；CRC 本身不计入校验
                                wvalue = value | ({24'd0, b} <<
                                         (8 * (crc_bytes_from_cb(ctrl) - need)));
                                value <= wvalue;
                                if (need == 32'd1) begin
                                    if ((crc_bytes_from_cb(ctrl) == `FCCF_CRC32_BYTES &&
                                         crc32_val == wvalue) ||
                                        (crc_bytes_from_cb(ctrl) != `FCCF_CRC32_BYTES &&
                                         crc16_val == wvalue[15:0]))
                                        frame_done = 1'b1;
                                    else begin
                                        fail_pending = 1'b1;
                                        fail_is_over = 1'b0;
                                    end
                                end
                                else
                                    need <= need - 32'd1;
                            end

                            default: begin
                                fail_pending = 1'b1;
                                fail_is_over = 1'b0;
                            end
                        endcase
                    end

                    // 重放指针推进（后处理可能覆盖它，启动新一轮重放）
                    if (replay_active) begin
                        if (replay_idx + 16'd1 >= replay_end) begin
                            replay_active <= 1'b0;
                            replay_tries <= 8'd0;
                        end
                        else
                            replay_idx <= replay_idx + 16'd1;
                    end
                end
                else begin
                    // 没有字节：半帧静默超时
                    if (IDLE_CYCLES != 0 && st != ST_HEAD &&
                        idle_cnt >= IDLE_CYCLES - 1) begin
                        idle_cnt     <= 32'd0;
                        st           <= ST_HEAD;
                        pos          <= 16'd0;
                        need         <= 32'd0;
                        value        <= 32'd0;
                        data_len     <= 32'd0;
                        replay_active<= 1'b0;
                        replay_tries <= 8'd0;
                        stat_drop    <= stat_drop + 32'd1;
                    end
                    else
                        idle_cnt <= idle_cnt + 32'd1;
                end
            end
            else begin // RS_OUT：帧已收齐，吐出数据域
                idle_cnt <= 32'd0;
                if (!out_started) begin
                    frame_valid   <= 1'b1;
                    frame_cmd     <= f_cmd;
                    frame_dst     <= f_dst;
                    frame_src     <= f_src;
                    frame_echo    <= ctrl[5];
                    frame_has_cmd <= (user_size != 32'd0);
                    frame_len     <= f_len;
                    if (cfg_addr_check && ctrl[4] && f_dst != cfg_addr) begin
                        frame_valid <= 1'b0;   // 不是发给本机的：静默丢弃
                        state       <= RS_RUN;
                    end
                    else
                        out_started <= 1'b1;
                end
                else if (out_idx < out_end) begin
                    dout       <= frame_buf[out_base + out_idx];
                    dout_valid <= 1'b1;
                    dout_last  <= (out_idx == out_end - 16'd1);
                    if (dout_ready) begin
                        if (out_idx == out_end - 16'd1)
                            state <= RS_RUN;
                        else
                            out_idx <= out_idx + 16'd1;
                    end
                end
                else
                    state <= RS_RUN;
            end

            // ---- 统一后处理：不支持 / 坏帧 / 帧完成 ----
            if (unsupported_pending) begin
                stat_unsupported <= stat_unsupported + 32'd1;
                err_valid <= 1'b1;
                err_code  <= `FCCF_ERR_UNSUPPORTED;
                replay_active <= 1'b0;
                replay_tries  <= 8'd0;
            end

            if (fail_pending) begin
                if (fail_is_over)
                    stat_drop <= stat_drop + 32'd1;
                else
                    stat_bad <= stat_bad + 32'd1;

                // 一个坏帧链只上报一次 FRAME（重放期间的再次失败不重复刷）
                if (!replay_active) begin
                    err_valid <= 1'b1;
                    err_code  <= `FCCF_ERR_FRAME;
                end

                if (cfg_resync_en && RESYNC_TRIES > 0 &&
                    replay_tries < RESYNC_TRIES && scan_end >= 16'd2) begin
                    // 从 frame_buf[1 .. scan_end) 找下一个 0xAF 重放，救出夹在坏帧里的真帧
                    for (k = 1; k < RX_BUF_SIZE; k = k + 1) begin
                        if (!found && k < scan_end) begin
                            byte_k = (k == scan_end - 16'd1) ? b : frame_buf[k];
                            if (byte_k == `FCCF_HEAD_FLAG) begin
                                found     = 1'b1;
                                found_idx = k[15:0];
                            end
                        end
                    end
                    if (found) begin
                        replay_active <= 1'b1;
                        replay_idx    <= found_idx;
                        replay_end    <= scan_end;
                        replay_tries  <= replay_tries + 8'd1;
                        stat_resync   <= stat_resync + 32'd1;
                    end
                    else begin
                        replay_active <= 1'b0;
                        replay_tries  <= 8'd0;
                    end
                end
                else begin
                    replay_active <= 1'b0;
                    replay_tries  <= 8'd0;
                end
                st       <= ST_HEAD;
                pos      <= 16'd0;
                need     <= 32'd0;
                value    <= 32'd0;
                data_len <= 32'd0;
            end

            if (frame_done) begin
                stat_frames   <= stat_frames + 32'd1;
                state         <= RS_OUT;
                out_idx       <= 16'd0;
                out_end       <= f_len[15:0];
                out_base      <= data_start;
                out_started   <= 1'b0;
                replay_active <= 1'b0;
                replay_tries  <= 8'd0;
                st            <= ST_HEAD;
                pos           <= 16'd0;
                need          <= 32'd0;
                value         <= 32'd0;
                data_len      <= 32'd0;
            end
        end
    end

endmodule
