// spi_master_top.v
// SPI master with an 8-entry transaction queue and two chip selects.
//
//   wr_en/wr_data -> command FIFO (8) -> spi_engine -> pins
//                                            |
//                                     result FIFO (8)
//                                            |
//                                res_valid / res_ready
//
// The queue is shared by both devices; each command carries its device.
// Push and pop in the same clk are both accepted, including while full.
//
// Word length and chip select follow the accepted command: device, length,
// timeout and data are read from the queue head in the clk the frame
// starts, sampled by the engine, and the head is popped in that same clk.
// Nothing is read from the queue again while the frame is on the wire, so
// a command written while the previous frame is finishing cannot change it.
//
// Command word (42 bits) on wr_data:
//   [0]      device (0 = CS0, 1 = CS1)
//   [8:1]    tag, echoed in the result
//   [13:9]   frame length in bits, 1..16, MSB first
//   [25:14]  frame timeout in clk cycles, 0 = disabled
//   [41:26]  MOSI data, right aligned in the low `len` bits
//
// Result word (32 bits) on res_data:
//   [0]      device
//   [8:1]    tag
//   [10:9]   code (0 ok, 1 device error, 2 timeout, 3 aborted)
//   [15:11]  frame length
//   [31:16]  received MISO data, right aligned in the low `len` bits
//
// Per-device reset (dev_rst_n, active low, synchronous to clk):
//   * Commands queued for that device before the reset become stale and
//     are dropped at the queue head, at most one per clk.  They cannot
//     block or consume commands for the other device.
//   * If the device is selected when its reset asserts, the frame in
//     progress is aborted and reported with code 3.
//   * New commands for that device are not accepted while its reset is low.
//   * The other device, its queue entries, and the result FIFO are not
//     affected: completed results are retained.
//
// The result FIFO is never flushed by a device reset.
//
// Generation-tag note: one bit per device is enough only if all stale
// entries of a device are dropped before that device is reset again.  The
// documented use model satisfies this (the queue drains at one entry per
// clk while the device is held in reset).

`default_nettype none
`timescale 1ns/1ps

module spi_master_top #(
    parameter integer SCLK_HALF = 2,       // clk cycles per SCLK half period
    parameter integer CMD_DEPTH = 8,       // must be 8 (q_level is 4 bits)
    parameter integer RES_DEPTH = 8
) (
    input  wire        clk,
    input  wire        rst_n,

    // Command write port.
    input  wire        wr_en,
    input  wire [41:0] wr_data,
    output wire        wr_ready,       // a write is accepted this clk
    output wire        full,
    output wire [3:0]  q_level,

    // Per-device reset, active low, synchronous.
    input  wire [1:0]  dev_rst_n,

    // SPI pins.  spi_miso and spi_err must be the selected device's
    // signals (device select/mux logic lives outside this module).
    output wire        spi_sclk,
    output wire        spi_mosi,
    output wire [1:0]  spi_cs_n,
    input  wire        spi_miso,
    input  wire        spi_err,

    // Result read port.
    output wire        res_valid,
    input  wire        res_ready,
    output wire [31:0] res_data,

    output wire        busy
);

    localparam [1:0] C_OK  = 2'd0,
                     C_DEV = 2'd1,
                     C_TMO = 2'd2,
                     C_ABT = 2'd3;

    // ------------------------------------------------------------------
    // Command queue word:
    // {gen, tmo[11:0], data[15:0], len[4:0], tag[7:0], dev}
    // ------------------------------------------------------------------
    wire [42:0] q_dout;
    wire        q_empty;
    wire        q_full;
    wire [3:0]  q_cnt;

    wire        cmd_dev  = q_dout[0];
    wire [7:0]  cmd_tag  = q_dout[8:1];
    wire [4:0]  cmd_len  = q_dout[13:9];
    wire [15:0] cmd_data = q_dout[29:14];
    wire [11:0] cmd_tmo  = q_dout[41:30];
    wire        cmd_gen  = q_dout[42];

    // ------------------------------------------------------------------
    // Engine interface
    // ------------------------------------------------------------------
    wire        eng_ready;
    wire        eng_cs_active;
    wire        eng_result_valid;
    wire        eng_ack;
    wire [15:0] eng_rx_data;
    wire [1:0]  eng_code;

    reg         cur_dev;
    reg  [7:0]  cur_tag;
    reg  [4:0]  cur_len;

    // ------------------------------------------------------------------
    // Result FIFO
    // ------------------------------------------------------------------
    wire        res_fifo_full;
    wire        res_fifo_empty;
    wire [31:0] res_fifo_dout;

    wire [31:0] res_word = {eng_rx_data, cur_len, eng_code, cur_tag, cur_dev};

    // ------------------------------------------------------------------
    // Queue control
    // ------------------------------------------------------------------
    reg        gen0, gen1;       // per-device generation (flip on reset)
    reg  [1:0] dev_rst_d;        // reset edge detect (previous value)

    wire wr_dev = wr_data[0];
    wire wr_dev_held_rst = (wr_dev == 1'b0) ? ~dev_rst_n[0] : ~dev_rst_n[1];

    // A command is offered only when its device is not held in reset.
    wire q_wr = wr_en && !wr_dev_held_rst;

    wire wr_gen = wr_dev ? gen1 : gen0;

    wire [42:0] q_din = {wr_gen, wr_data[25:14], wr_data[41:26],
                         wr_data[13:9], wr_data[8:1], wr_data[0]};

    wire head_gen_now = (cmd_dev == 1'b0) ? gen0 : gen1;

    // The head is stale when it was queued before its device's last reset.
    wire head_stale = !q_empty && (cmd_gen != head_gen_now);

    // Never start a frame for a device that is held in reset, even in the
    // clk before its generation bump.
    wire head_dev_rst = (cmd_dev == 1'b0) ? ~dev_rst_n[0] : ~dev_rst_n[1];

    // Drop one stale entry per clk; this never starts a frame.
    wire q_discard = head_stale;

    // Accept a frame only for a live, non-reset head, and only when the
    // engine can take it this clk.
    wire frame_start = !q_empty && !head_stale && !head_dev_rst && eng_ready;

    wire q_rd = q_discard || frame_start;

    // Abort the frame in progress if its own device is reset.
    wire eng_abort = eng_cs_active &&
                     ((cur_dev == 1'b0) ? ~dev_rst_n[0] : ~dev_rst_n[1]);

    // Accept the engine result exactly when the result FIFO has room.
    wire res_push = eng_result_valid && !res_fifo_full;
    assign eng_ack = res_push;

    assign full     = q_full;
    assign q_level  = q_cnt;
    assign wr_ready = !wr_dev_held_rst && (!q_full || q_rd);
    assign busy    = eng_cs_active || !q_empty;

    assign res_valid = !res_fifo_empty;
    assign res_data  = res_fifo_dout;

    assign spi_cs_n[0] = ~(eng_cs_active && (cur_dev == 1'b0));
    assign spi_cs_n[1] = ~(eng_cs_active && (cur_dev == 1'b1));

    // ------------------------------------------------------------------
    // Instances
    // ------------------------------------------------------------------
    fifo_sync #(
        .WIDTH (43),
        .DEPTH (CMD_DEPTH)
    ) u_cmd_fifo (
        .clk     (clk),
        .rst_n   (rst_n),
        .wr_en   (q_wr),
        .wr_data (q_din),
        .rd_en   (q_rd),
        .rd_data (q_dout),
        .empty   (q_empty),
        .full    (q_full),
        .count   (q_cnt)
    );

    fifo_sync #(
        .WIDTH (32),
        .DEPTH (RES_DEPTH)
    ) u_res_fifo (
        .clk     (clk),
        .rst_n   (rst_n),
        .wr_en   (res_push),
        .wr_data (res_word),
        .rd_en   (res_valid && res_ready),
        .rd_data (res_fifo_dout),
        .empty   (res_fifo_empty),
        .full    (res_fifo_full),
        .count   ()
    );

    spi_engine #(
        .SCLK_HALF (SCLK_HALF)
    ) u_engine (
        .clk          (clk),
        .rst_n        (rst_n),
        .start        (frame_start),
        .tx_data      (cmd_data),
        .tx_len       (cmd_len),
        .tx_timeout   (cmd_tmo),
        .abort        (eng_abort),
        .miso         (spi_miso),
        .dev_err      (spi_err),
        .result_valid (eng_result_valid),
        .result_ack   (eng_ack),
        .rx_data      (eng_rx_data),
        .result_code  (eng_code),
        .ready        (eng_ready),
        .cs_active    (eng_cs_active),
        .sclk         (spi_sclk),
        .mosi         (spi_mosi)
    );

    // ------------------------------------------------------------------
    // Latched frame context, per-device generations, reset edge detect
    // ------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cur_dev   <= 1'b0;
            cur_tag   <= 8'd0;
            cur_len   <= 5'd0;
            gen0      <= 1'b0;
            gen1      <= 1'b0;
            dev_rst_d <= 2'b11;
        end else begin
            dev_rst_d <= dev_rst_n;

            // Flip a device's generation on the falling edge of its reset.
            if (!dev_rst_n[0] && dev_rst_d[0]) gen0 <= ~gen0;
            if (!dev_rst_n[1] && dev_rst_d[1]) gen1 <= ~gen1;

            if (frame_start) begin
                cur_dev <= cmd_dev;
                cur_tag <= cmd_tag;
                cur_len <= cmd_len;
            end
        end
    end

endmodule

`default_nettype wire
