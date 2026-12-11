// fifo_sync.v
// Synchronous FIFO with a combinational head output.
//
// - Push and pop may happen in the same clk.
// - While full, a push is accepted only if a pop happens in that clk.
// - No fall-through: a word written in cycle N appears on rd_data in
//   cycle N+1.  Combined with the master latching frame parameters on the
//   start clk, the queue head and the frame on the wire always agree.
// - DEPTH must be a power of two and AW must equal $clog2(DEPTH).
//
// Verilog-2001, synthesizable, no latches.

`default_nettype none
`timescale 1ns/1ps

module fifo_sync #(
    parameter integer WIDTH = 33,
    parameter integer DEPTH = 8,
    parameter integer AW    = 3
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             wr_en,
    input  wire [WIDTH-1:0] wr_data,
    input  wire             rd_en,
    output wire [WIDTH-1:0] rd_data,
    output wire             empty,
    output wire             full,
    output wire [AW:0]      count
);

    generate
        if (DEPTH != (1 << AW)) begin : g_bad_depth
            // Elaboration-time error for a mismatched parameter set.
            unsupported_fifo_depth ERROR_DEPTH_must_equal_2_pow_AW ();
        end
    endgenerate

    localparam [AW:0] DEPTH_V = DEPTH;

    reg [WIDTH-1:0] mem [0:DEPTH-1];

    reg [AW-1:0] head;
    reg [AW-1:0] tail;
    reg [AW:0]   cnt;

    wire do_wr;
    wire do_rd;

    assign do_wr = wr_en && (!full || rd_en);
    assign do_rd = rd_en && !empty;

    assign rd_data = mem[head];
    assign empty   = (cnt == {(AW+1){1'b0}});
    assign full    = (cnt == DEPTH_V);
    assign count   = cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            head <= {AW{1'b0}};
            tail <= {AW{1'b0}};
            cnt  <= {(AW+1){1'b0}};
        end else begin
            if (do_wr) begin
                mem[tail] <= wr_data;
                tail      <= tail + 1'b1;
            end
            if (do_rd) begin
                head <= head + 1'b1;
            end
            case ({do_wr, do_rd})
                2'b10:   cnt <= cnt + 1'b1;
                2'b01:   cnt <= cnt - 1'b1;
                default: cnt <= cnt;
            endcase
        end
    end

endmodule

`default_nettype wire
