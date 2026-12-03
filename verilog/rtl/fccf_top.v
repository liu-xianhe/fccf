`timescale 1ns/1ps
`include "fccf_defs.vh"

// FCCF IP 核顶层：接收解析器 + 发送编码器，共用时钟/复位，互不干扰。
// 纯封装，不含仲裁逻辑；TX 与 RX 可独立背压，也可把 tx_dout 直连 rx_din 做回环。
module fccf_top #(
    parameter integer RX_BUF_SIZE  = 64,
    parameter integer IDLE_CYCLES  = 0,
    parameter integer RESYNC_TRIES = 4,
    // 功能裁剪（同时作用于 RX 与 TX），0 = 关闭
    parameter integer ENABLE_ADDR  = 1,
    parameter integer ENABLE_SRC   = 1,
    parameter integer ENABLE_ECHO  = 1,
    parameter integer ENABLE_CRC16 = 1,
    parameter integer ENABLE_CRC32 = 1,
    parameter integer ENABLE_LONG  = 1
)(
    input  wire        clk,
    input  wire        rst_n,

    // ---- 接收侧 ----
    input  wire        rx_require_crc,
    input  wire        rx_addr_check,
    input  wire [15:0] rx_addr,
    input  wire        rx_resync_en,
    input  wire [7:0]  rx_din,
    input  wire        rx_din_valid,
    output wire        rx_din_ready,
    output wire        rx_frame_valid,
    output wire [31:0] rx_frame_cmd,
    output wire [15:0] rx_frame_dst,
    output wire [15:0] rx_frame_src,
    output wire        rx_frame_echo,
    output wire        rx_frame_has_cmd,
    output wire [31:0] rx_frame_len,
    output wire [7:0]  rx_dout,
    output wire        rx_dout_valid,
    input  wire        rx_dout_ready,
    output wire        rx_dout_last,
    output wire        rx_err_valid,
    output wire [7:0]  rx_err_code,
    output wire [31:0] rx_stat_frames,
    output wire [31:0] rx_stat_bad,
    output wire [31:0] rx_stat_drop,
    output wire [31:0] rx_stat_resync,
    output wire [31:0] rx_stat_unsupported,

    // ---- 发送侧 ----
    input  wire        tx_req_valid,
    output wire        tx_req_ready,
    input  wire [15:0] tx_req_dst,
    input  wire [15:0] tx_req_src,
    input  wire        tx_req_addr_en,
    input  wire        tx_req_with_src,
    input  wire [31:0] tx_req_cmd,
    input  wire        tx_req_echo,
    input  wire        tx_req_crc_en,
    input  wire        tx_req_prefix_en,
    input  wire [7:0]  tx_req_prefix,
    input  wire [31:0] tx_req_data_len,
    input  wire [7:0]  tx_din,
    input  wire        tx_din_valid,
    output wire        tx_din_ready,
    output wire [7:0]  tx_dout,
    output wire        tx_dout_valid,
    input  wire        tx_dout_ready,
    output wire        tx_dout_last,
    output wire        tx_busy,
    output wire        tx_done
);

    fccf_rx #(
        .RX_BUF_SIZE (RX_BUF_SIZE),
        .IDLE_CYCLES (IDLE_CYCLES),
        .RESYNC_TRIES(RESYNC_TRIES),
        .ENABLE_ADDR (ENABLE_ADDR),
        .ENABLE_SRC  (ENABLE_SRC),
        .ENABLE_ECHO (ENABLE_ECHO),
        .ENABLE_CRC16(ENABLE_CRC16),
        .ENABLE_CRC32(ENABLE_CRC32),
        .ENABLE_LONG (ENABLE_LONG)
    ) u_rx (
        .clk           (clk),
        .rst_n         (rst_n),
        .cfg_require_crc(rx_require_crc),
        .cfg_addr_check (rx_addr_check),
        .cfg_addr       (rx_addr),
        .cfg_resync_en  (rx_resync_en),
        .din            (rx_din),
        .din_valid      (rx_din_valid),
        .din_ready      (rx_din_ready),
        .frame_valid    (rx_frame_valid),
        .frame_cmd      (rx_frame_cmd),
        .frame_dst      (rx_frame_dst),
        .frame_src      (rx_frame_src),
        .frame_echo     (rx_frame_echo),
        .frame_has_cmd  (rx_frame_has_cmd),
        .frame_len      (rx_frame_len),
        .dout           (rx_dout),
        .dout_valid     (rx_dout_valid),
        .dout_ready     (rx_dout_ready),
        .dout_last      (rx_dout_last),
        .err_valid      (rx_err_valid),
        .err_code       (rx_err_code),
        .stat_frames    (rx_stat_frames),
        .stat_bad       (rx_stat_bad),
        .stat_drop      (rx_stat_drop),
        .stat_resync    (rx_stat_resync),
        .stat_unsupported(rx_stat_unsupported)
    );

    fccf_tx #(
        .ENABLE_ADDR (ENABLE_ADDR),
        .ENABLE_SRC  (ENABLE_SRC),
        .ENABLE_ECHO (ENABLE_ECHO),
        .ENABLE_CRC16(ENABLE_CRC16),
        .ENABLE_CRC32(ENABLE_CRC32),
        .ENABLE_LONG (ENABLE_LONG)
    ) u_tx (
        .clk             (clk),
        .rst_n           (rst_n),
        .req_valid       (tx_req_valid),
        .req_ready       (tx_req_ready),
        .req_dst         (tx_req_dst),
        .req_src         (tx_req_src),
        .req_addr_en     (tx_req_addr_en),
        .req_with_src    (tx_req_with_src),
        .req_cmd         (tx_req_cmd),
        .req_echo        (tx_req_echo),
        .req_crc_en      (tx_req_crc_en),
        .req_prefix_en   (tx_req_prefix_en),
        .req_prefix      (tx_req_prefix),
        .req_data_len    (tx_req_data_len),
        .din             (tx_din),
        .din_valid       (tx_din_valid),
        .din_ready       (tx_din_ready),
        .dout            (tx_dout),
        .dout_valid      (tx_dout_valid),
        .dout_ready      (tx_dout_ready),
        .dout_last       (tx_dout_last),
        .busy            (tx_busy),
        .done            (tx_done)
    );

endmodule
