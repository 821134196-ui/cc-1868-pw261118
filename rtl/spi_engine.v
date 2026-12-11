// spi_engine.v
// SPI master bit engine, mode 0 only (CPOL = 0, CPHA = 0).
//
// Mode 0 definition used throughout this design:
//   * SCLK idles low while CS is high.
//   * CS falls while SCLK is low, at least one clk before the first rising
//     edge.
//   * MOSI is launched once at CS assertion and then on every SCLK falling
//     edge; the slave samples MOSI on SCLK rising edges.
//   * The slave presents MISO while SCLK is low; the master samples MISO
//     on SCLK rising edges.
//   * The master samples dev_err on every clk while the frame is selected.
//   * CS rises while SCLK is low, on the clk after the last falling edge.
//
// SCLK = clk / (2*SCLK_HALF).  One frame of N bits takes
// 1 + 2*N*SCLK_HALF clk cycles from start to the last falling edge.
//
// Frame parameters are latched on the start clk.  Nothing is read from
// outside again while the frame is on the wire, so a command accepted
// during the previous frame's last bit can never alter it.  This is the
// fix for the "lost one bit when the next request is issued right after
// the previous frame" hazard.
//
// result_valid is held until result_ack: a completed result is never lost.
// A new start is accepted on the same clk the previous result is
// acknowledged, so two back-to-back frames have one clk of CS high.
//
// Timeout: a watchdog on the whole frame, in clk cycles from the start
// clk (0 disables).  It stops SCLK and reports code 2.  `abort` (the
// selected device was reset) stops SCLK and reports code 3.
//
// Result codes: 0 ok, 1 device error, 2 timeout, 3 aborted.

`default_nettype none
`timescale 1ns/1ps

module spi_engine #(
    parameter integer SCLK_HALF = 2
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,
    input  wire [15:0] tx_data,        // right aligned, low tx_len bits
    input  wire [4:0]  tx_len,         // 1..16, MSB first
    input  wire [11:0] tx_timeout,     // clk cycles, 0 = disabled
    input  wire        abort,
    input  wire        miso,
    input  wire        dev_err,

    output reg         result_valid,
    input  wire        result_ack,
    output reg  [15:0] rx_data,        // first bit lands at bit (len-1)
    output reg  [1:0]  result_code,

    output wire        ready,
    output wire        cs_active,

    output reg         sclk,
    output reg         mosi
);

    localparam [1:0] S_IDLE  = 2'd0,
                     S_XFER  = 2'd1,
                     S_ABORT = 2'd2,
                     S_RES   = 2'd3;

    localparam [1:0] C_OK  = 2'd0,
                     C_DEV = 2'd1,
                     C_TMO = 2'd2,
                     C_ABT = 2'd3;

    localparam integer HALF_LAST = SCLK_HALF - 1;

    reg [1:0]  state;
    reg [15:0] sh_tx;
    reg [15:0] sh_rx;
    reg [4:0]  nbits;
    reg [11:0] tmo;
    reg        tmo_en;
    reg        err_lat;
    reg        abt_tmo;     // 1 = the abort is a timeout, 0 = device reset
    reg        ph;          // 0 = low half in progress, 1 = high half
    reg [7:0]  pcnt;        // clk within the current half

    wire [4:0] len_q = (tx_len == 5'd0) ? 5'd1 :
                       (tx_len > 5'd16) ? 5'd16 : tx_len;

    // Left-align so bit 15 is transmitted first.
    wire [15:0] tx_aligned = tx_data << (5'd16 - len_q);

    wire tmo_hit = (tmo == 12'd0);

    // The current clk completes the frame; it must not time out.
    wire finish_cycle = ph && (nbits == 5'd1) && (pcnt == HALF_LAST);

    wire do_start = start && ((state == S_IDLE) ||
                              ((state == S_RES) && result_ack));

    assign ready     = (state == S_IDLE) ||
                       ((state == S_RES) && result_ack);
    assign cs_active = (state == S_XFER) || (state == S_ABORT);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_IDLE;
            sclk         <= 1'b0;
            mosi         <= 1'b0;
            sh_tx        <= 16'd0;
            sh_rx        <= 16'd0;
            nbits        <= 5'd0;
            tmo          <= 12'd0;
            tmo_en       <= 1'b0;
            err_lat      <= 1'b0;
            abt_tmo      <= 1'b0;
            ph           <= 1'b0;
            pcnt         <= 8'd0;
            result_valid <= 1'b0;
            rx_data      <= 16'd0;
            result_code  <= C_OK;
        end else if (do_start) begin
            state        <= S_XFER;
            sclk         <= 1'b0;
            mosi         <= tx_aligned[15];
            sh_tx        <= tx_aligned;
            sh_rx        <= 16'd0;
            nbits        <= len_q;
            tmo          <= tx_timeout;
            tmo_en       <= (tx_timeout != 12'd0);
            err_lat      <= 1'b0;
            abt_tmo      <= 1'b0;
            ph           <= 1'b0;
            pcnt         <= 8'd0;
            result_valid <= 1'b0;
        end else begin
            case (state)
                S_IDLE: begin
                    sclk         <= 1'b0;
                    mosi         <= 1'b0;
                    result_valid <= 1'b0;
                end

                S_XFER: begin
                    if (abort) begin
                        // Selected device reset: stop the clock and hold CS
                        // low for one more clk so CS rises with SCLK low.
                        sclk    <= 1'b0;
                        abt_tmo <= 1'b0;
                        state   <= S_ABORT;
                    end else if (tmo_en && tmo_hit && !finish_cycle) begin
                        sclk    <= 1'b0;
                        abt_tmo <= 1'b1;
                        state   <= S_ABORT;
                    end else begin
                        err_lat <= err_lat | dev_err;
                        if (tmo_en && !tmo_hit) tmo <= tmo - 12'd1;

                        if (pcnt != HALF_LAST) begin
                            pcnt <= pcnt + 8'd1;
                        end else begin
                            pcnt <= 8'd0;
                            if (!ph) begin
                                // Low half ends: rising edge, sample MISO.
                                sclk  <= 1'b1;
                                ph    <= 1'b1;
                                sh_rx <= {sh_rx[14:0], miso};
                            end else begin
                                // High half ends: falling edge.
                                sclk <= 1'b0;
                                if (nbits == 5'd1) begin
                                    // Last falling edge: publish the
                                    // result at this clk.  CS rises here
                                    // too.
                                    state        <= S_RES;
                                    rx_data      <= sh_rx;
                                    result_code  <= (err_lat | dev_err)
                                                    ? C_DEV : C_OK;
                                    result_valid <= 1'b1;
                                end else begin
                                    ph    <= 1'b0;
                                    nbits <= nbits - 5'd1;
                                    sh_tx <= sh_tx << 1;
                                    mosi  <= sh_tx[14];
                                end
                            end
                        end
                    end
                end

                S_ABORT: begin
                    // SCLK is already low; this is the last CS-low clk.
                    sclk         <= 1'b0;
                    rx_data      <= sh_rx;
                    result_code  <= abt_tmo ? C_TMO : C_ABT;
                    result_valid <= 1'b1;
                    state        <= S_RES;
                end

                S_RES: begin
                    sclk <= 1'b0;
                    if (result_ack) begin
                        result_valid <= 1'b0;
                        state        <= S_IDLE;
                    end
                end

                default: begin
                    state <= S_IDLE;
                    sclk  <= 1'b0;
                end
            endcase
        end
    end

endmodule

`default_nettype wire
