`timescale 1ns/1ps
// spi_dev_model.v -- behavioural SPI slave for the self-checking testbench.
// NOT synthesizable.  One instance per device.
//
// Mode 0 (CPOL=0, CPHA=0), matching rtl/spi_engine.v:
//   * SCLK idles low.
//   * The slave drives MISO while SCLK is low: the first bit is presented
//     when CS falls, later bits on falling edges.
//   * The slave samples MOSI on rising edges.
//
// The reply is a fixed 16-bit word per device, independent of the received
// data, so the testbench can predict every MISO bit the master samples.
// For a frame of N bits the master receives the top N bits of REPLY, i.e.
// REPLY[15], REPLY[14], ...  The model does not enforce a length.
//
// inject_err is testbench control: while a device is selected and
// inject_err is high, err is driven high and the master must report result
// code 1 (device error).

module spi_dev_model #(
    parameter [15:0] REPLY   = 16'hC3A5,
    parameter integer DEV_ID = 0
) (
    input  wire        sclk,
    input  wire        cs_n,
    input  wire        mosi,
    input  wire        inject_err,
    output wire        miso,
    output wire        err,
    output reg  [15:0] last_rx,
    output reg  [4:0]  last_edge_cnt
);

    reg [15:0] sr;          // reply shift register
    reg [15:0] rx;          // received MOSI bits
    reg [4:0]  edge_cnt;    // rising edges seen in this frame
    reg        miso_r;

    assign miso = miso_r;
    assign err  = !cs_n && inject_err;

    initial begin
        sr           = 16'd0;
        rx           = 16'd0;
        edge_cnt     = 5'd0;
        miso_r       = 1'b0;
        last_rx      = 16'd0;
        last_edge_cnt= 5'd0;
    end

    // CS assertion: present the first reply bit before the first rising
    // edge.  Also reset the frame state.
    always @(negedge cs_n) begin
        sr       = REPLY;
        rx       = 16'd0;
        edge_cnt = 5'd0;
        miso_r  <= sr[15];
    end

    // Rising edge: the master samples MISO (already presented); the slave
    // samples MOSI here.
    always @(posedge sclk) begin
        if (!cs_n) begin
            rx       <= {rx[14:0], mosi};
            edge_cnt <= edge_cnt + 5'd1;
        end
    end

    // Falling edge: present the next reply bit and shift.
    always @(negedge sclk) begin
        if (!cs_n) begin
            miso_r <= sr[14];
            sr     <= {sr[14:0], 1'b0};
        end
    end

    // CS deassertion: publish debug info and release MISO.
    always @(posedge cs_n) begin
        last_rx       <= rx;
        last_edge_cnt <= edge_cnt;
        miso_r        <= 1'b0;
    end

endmodule
