`timescale 1ns/1ps
// tb_spi_master.v -- self-checking testbench for rtl/spi_master_top.v
//
// clk = 10 ns; SCLK = clk/4 (SCLK_HALF = 2).  Mode 0; every sample edge is
// checked.  See README.md for the edge definitions and acceptance matrix.
//
// Checks
// ------
// * Bus monitor, free running:
//     - SCLK may toggle only while exactly one CS is low;
//     - per frame: rising-edge count, MOSI bits, MISO bits, CS-low length,
//       and the CS-high gap to the previous frame;
//     - no more than 16 rising edges per CS-low frame.
// * Result monitor: device, tag, length, code and receive data of every
//   result word.
// * Order scoreboard: frames appear in command order and match the
//   intended device, length, MOSI and MISO.
//
// Scenarios
// ---------
//   T1  16-bit -> 8-bit adjacency, alternating devices
//   T2  longest old frame (16 bits) followed by the shortest new frame
//       (8 bits), request issued during the old frame's last bit
//   T3  queue full: a push accepted in the same clk as the head pop
//   T4  device error reported on the affected frame only
//   T5  shortest word lengths (1 and 2 bits) on both devices
//   T6  timeout of an old frame does not consume the next device's command
//   T7  per-device reset: other device alive, result retained, stale
//       commands dropped, new commands for the reset device refused
//   T8  reset of the currently selected device aborts the frame (code 3)
//       with CS rising while SCLK is low

module tb_spi_master;

    localparam integer CLK_PERIOD = 10;
    localparam integer SCLK_HALF  = 2;

    localparam [15:0] REPLY0 = 16'hC3A5;
    localparam [15:0] REPLY1 = 16'h5A96;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #(CLK_PERIOD/2) clk = ~clk;

    // Waveform capture: run with +dump to write build/tb_spi_master.vcd.
    initial begin
        if ($test$plusargs("dump")) begin
            $dumpfile("build/tb_spi_master.vcd");
            $dumpvars(0, tb_spi_master);
        end
    end

    // ---------------------------------------------------------------- DUT
    reg         wr_en;
    reg  [41:0] wr_data;
    wire        wr_ready;
    wire        full;
    wire [3:0]  q_level;
    reg  [1:0]  dev_rst_n;
    wire        spi_sclk;
    wire        spi_mosi;
    wire [1:0]  spi_cs_n;
    wire        spi_miso;
    wire        spi_err;
    reg         res_ready;
    wire        res_valid;
    wire [31:0] res_data;
    wire        busy;

    wire miso0, miso1, err0, err1;
    reg  [1:0] inject_err;

    assign spi_miso = (spi_cs_n[0] == 1'b0) ? miso0 :
                      (spi_cs_n[1] == 1'b0) ? miso1 : 1'b0;
    assign spi_err  = (spi_cs_n[0] == 1'b0) ? err0 :
                      (spi_cs_n[1] == 1'b0) ? err1 : 1'b0;

    spi_master_top #(
        .SCLK_HALF (SCLK_HALF),
        .CMD_DEPTH (8),
        .RES_DEPTH (8)
    ) u_dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .wr_en      (wr_en),
        .wr_data    (wr_data),
        .wr_ready   (wr_ready),
        .full       (full),
        .q_level    (q_level),
        .dev_rst_n  (dev_rst_n),
        .spi_sclk   (spi_sclk),
        .spi_mosi   (spi_mosi),
        .spi_cs_n   (spi_cs_n),
        .spi_miso   (spi_miso),
        .spi_err    (spi_err),
        .res_valid  (res_valid),
        .res_ready  (res_ready),
        .res_data   (res_data),
        .busy       (busy)
    );

    spi_dev_model #(.REPLY(REPLY0), .DEV_ID(0)) u_dev0 (
        .sclk       (spi_sclk),
        .cs_n       (spi_cs_n[0]),
        .mosi       (spi_mosi),
        .inject_err (inject_err[0]),
        .miso       (miso0),
        .err        (err0),
        .last_rx    (),
        .last_edge_cnt()
    );

    spi_dev_model #(.REPLY(REPLY1), .DEV_ID(1)) u_dev1 (
        .sclk       (spi_sclk),
        .cs_n       (spi_cs_n[1]),
        .mosi       (spi_mosi),
        .inject_err (inject_err[1]),
        .miso       (miso1),
        .err        (err1),
        .last_rx    (),
        .last_edge_cnt()
    );

    // ------------------------------------------------------------- errors
    integer errors = 0;
    integer checks = 0;
    reg     monitor_en = 1'b0;

    // Debug traces are enabled with +verbose.
    wire verbose = $test$plusargs("verbose");

    task automatic fail;
        input [8*160-1:0] msg;
        begin
            errors = errors + 1;
            $display("ERROR @%0t: %0s", $time, msg);
        end
    endtask

    // ------------------------------------------------------------ helpers
    function automatic [41:0] make_cmd;
        input        dev;
        input [4:0]  len;
        input [15:0] data;
        input [7:0]  tag;
        input [11:0] tmo;
        begin
            make_cmd = {data, tmo, len, tag, dev};
        end
    endfunction

    // Expected MISO seen by the master (first `len` reply bits, right aligned).
    function automatic [15:0] rx_value;
        input        dev;
        input [4:0]  len;
        reg   [15:0] rep;
        begin
            rep = dev ? REPLY1 : REPLY0;
            rx_value = rep >> (16 - len);
        end
    endfunction

    // Expected MOSI seen by the slave (first bit at position len-1).
    function automatic [15:0] tx_value;
        input [15:0] data;
        input [4:0]  len;
        begin
            tx_value = data & ((len == 5'd16) ? 16'hFFFF
                                             : ((16'h0001 << len) - 16'h0001));
        end
    endfunction

    // Handshake push on the write port; never silently drops.
    // wr_ready is combinational; it is sampled on the clk edge that
    // actually accepts the write, and wr_en is deasserted on the following
    // negedge so exactly one command is enqueued per call.
    task automatic push_cmd;
        input [41:0] cmd;
        integer guard;
        begin
            guard = 0;
            @(negedge clk);
            wr_en   = 1'b1;
            wr_data = cmd;
            @(posedge clk);
            while (!wr_ready && guard < 5000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            if (guard >= 5000) fail("push_cmd: wr_ready never asserted");
            @(negedge clk);
            wr_en   = 1'b0;
            wr_data = 42'd0;
        end
    endtask

    // Push a command and require that it is accepted while the engine is
    // still driving the previous frame (the regression condition).
    task automatic push_cmd_during_frame;
        input [41:0] cmd;
        input integer expect_cs;      // 0 or 1: which CS must be low
        integer guard;
        reg ok;
        begin
            guard = 0;
            ok    = 1'b0;
            @(negedge clk);
            wr_en   = 1'b1;
            wr_data = cmd;
            while (guard < 5000) begin
                @(posedge clk);
                if (wr_ready) begin
                    if (spi_cs_n[expect_cs] !== 1'b0 || !u_dut.eng_cs_active)
                        fail("push during frame: command accepted after the frame ended");
                    ok = 1'b1;
                    guard = 5000;
                end else begin
                    guard = guard + 1;
                end
            end
            if (!ok) fail("push during frame: never accepted");
            @(negedge clk);
            wr_en   = 1'b0;
            wr_data = 42'd0;
        end
    endtask

    // Push and require the queue to be full at the accepting clk (the
    // same-clk push/pop case).
    task automatic push_cmd_while_full;
        input [41:0] cmd;
        integer guard;
        reg was_full;
        begin
            guard    = 0;
            was_full = 1'b0;
            @(negedge clk);
            wr_en   = 1'b1;
            wr_data = cmd;
            while (guard < 5000) begin
                if (full !== 1'b1)
                    fail("push while full: queue was not full at accept");
                was_full = 1'b1;
                @(posedge clk);
                if (wr_ready) guard = 5000;
                else          guard = guard + 1;
            end
            if (!was_full) fail("push while full: never attempted");
            @(negedge clk);
            wr_en   = 1'b0;
            wr_data = 42'd0;
        end
    endtask

    // ------------------------------------------------------------- records
    localparam integer MAXF = 256;

    integer    seen_n = 0;
    integer    seen_dev  [0:MAXF-1];
    integer    seen_bits [0:MAXF-1];
    reg [15:0] seen_mosi [0:MAXF-1];
    reg [15:0] seen_miso [0:MAXF-1];
    integer    seen_gap  [0:MAXF-1];
    integer    seen_low  [0:MAXF-1];
    time       seen_t    [0:MAXF-1];

    integer    ex_n = 0;
    integer    ex_dev   [0:MAXF-1];
    integer    ex_bits  [0:MAXF-1];
    reg [15:0] ex_mosi  [0:MAXF-1];
    reg [15:0] ex_miso  [0:MAXF-1];
    integer    ex_gapmax[0:MAXF-1];

    integer    er_n = 0, er_rd = 0;
    integer    er_dev [0:MAXF-1];
    integer    er_len [0:MAXF-1];
    reg [15:0] er_rx  [0:MAXF-1];
    reg [1:0]  er_code[0:MAXF-1];
    reg [7:0]  er_tag [0:MAXF-1];

    // ------------------------------------------------------- bus monitor
    integer    in_frame = 0;
    integer    f_dev;
    integer    f_bits;
    reg [15:0] f_mosi, f_miso;
    time       f_start_t;
    time       last_cs_rise_t = 0;
    integer    have_prev_frame = 0;

    task automatic frame_begin;
        input integer dev;
        begin
            if (in_frame) fail("new CS assertion while a frame is active");
            in_frame  = 1;
            f_dev     = dev;
            f_bits    = 0;
            f_mosi    = 16'd0;
            f_miso    = 16'd0;
            f_start_t = $time;
        end
    endtask

    task automatic frame_end;
        input integer dev;
        begin
            if (!in_frame) begin
                fail("CS deassertion without an active frame");
            end else if (f_dev != dev) begin
                fail("frame ended on the wrong device");
            end else begin
                seen_dev [seen_n] = f_dev;
                seen_bits[seen_n] = f_bits;
                seen_mosi[seen_n] = f_mosi;
                seen_miso[seen_n] = f_miso;
                seen_t   [seen_n] = f_start_t;
                seen_low [seen_n] = ($time - f_start_t) / CLK_PERIOD;
                if (have_prev_frame)
                    seen_gap[seen_n] = (f_start_t - last_cs_rise_t) / CLK_PERIOD;
                else
                    seen_gap[seen_n] = -1;
                if (verbose)
                    $display("  [wire] %0t CS%0d bits=%0d mosi=%04x miso=%04x gap=%0d",
                             $time, f_dev, f_bits, f_mosi, f_miso,
                             have_prev_frame ? (f_start_t-last_cs_rise_t)/CLK_PERIOD : -1);
                seen_n = seen_n + 1;
                last_cs_rise_t  = $time;
                have_prev_frame = 1;
            end
            in_frame = 0;
        end
    endtask

    always @(negedge spi_cs_n[0]) if (monitor_en) begin
        if (spi_sclk !== 1'b0) fail("CS0 fell while SCLK was high");
        frame_begin(0);
    end
    always @(negedge spi_cs_n[1]) if (monitor_en) begin
        if (spi_sclk !== 1'b0) fail("CS1 fell while SCLK was high");
        frame_begin(1);
    end
    always @(posedge spi_cs_n[0]) if (monitor_en) begin
        if (spi_sclk !== 1'b0) fail("CS0 rose while SCLK was high");
        frame_end(0);
    end
    always @(posedge spi_cs_n[1]) if (monitor_en) begin
        if (spi_sclk !== 1'b0) fail("CS1 rose while SCLK was high");
        frame_end(1);
    end

    // Sample the bus a fraction of a clk after the rising edge.  In mode 0
    // the master samples MISO at the rising edge; MOSI has been stable
    // since the previous falling edge.  The 1 ns settle removes
    // zero-delay simulator ordering between the slave model and this
    // monitor without moving the sample outside the SCLK high phase
    // (SCLK high lasts 2 clk = 20 ns).
    always @(posedge spi_sclk) if (monitor_en) begin
        #1;
        if (spi_cs_n == 2'b11) fail("SCLK rising edge with CS deasserted");
        f_mosi = {f_mosi[14:0], spi_mosi};
        f_miso = {f_miso[14:0], spi_miso};
        f_bits = f_bits + 1;
        if (f_bits > 16) fail("more than 16 SCLK rising edges in one frame");
    end

    always @(negedge spi_sclk) if (monitor_en) begin
        if (!in_frame) fail("SCLK falling edge with no chip select");
    end

    always @(posedge clk) if (monitor_en && verbose) begin
        if (u_dut.q_wr || u_dut.q_rd)
            $display("  [fifo] %0t wr=%b rd=%b din_dev=%0d din_tag=%02x din_len=%0d stale=%b start=%b cnt=%0d",
                     $time, u_dut.q_wr, u_dut.q_rd, u_dut.wr_data[0],
                     u_dut.wr_data[8:1], u_dut.wr_data[13:9],
                     u_dut.head_stale, u_dut.frame_start, u_dut.q_cnt);
    end

    // ------------------------------------------------------ result monitor
    always @(posedge clk) if (monitor_en) begin
        if (res_valid && res_ready) begin
            if (er_rd >= er_n) begin
                fail("unexpected result word");
            end else begin
                checks = checks + 1;
                if (verbose)
                    $display("  [res ] %0t dev=%0d tag=%02x len=%0d code=%0d rx=%04x",
                             $time, res_data[0], res_data[8:1], res_data[15:11],
                             res_data[10:9], res_data[31:16]);
                if (res_data[0] !== er_dev[er_rd][0])
                    fail("result: wrong device bit");
                if (res_data[8:1] !== er_tag[er_rd])
                    fail("result: wrong tag");
                if (res_data[15:11] !== er_len[er_rd][4:0])
                    fail("result: wrong length");
                if (res_data[10:9] !== er_code[er_rd])
                    fail("result: wrong code");
                if ((er_code[er_rd] == 2'd0 || er_code[er_rd] == 2'd1) &&
                    (res_data[31:16] !== er_rx[er_rd]))
                    fail("result: wrong receive data");
                er_rd = er_rd + 1;
            end
        end
    end

    // ---------------------------------------------------- expectation API
    // len < 0 marks a truncated frame: the wire payload is not compared.
    task automatic expect_frame;
        input integer dev;
        input integer len;
        input [15:0]  data;
        input [15:0]  rx;
        input [1:0]   code;
        input [7:0]   tag;
        input integer gapmax;    // max CS-high clks before this frame, -1 off
        begin
            ex_dev [ex_n] = dev;
            ex_bits[ex_n] = len;
            ex_mosi[ex_n] = (len < 0) ? 16'hxxxx : tx_value(data, len[4:0]);
            ex_miso[ex_n] = rx;
            ex_gapmax[ex_n] = gapmax;
            ex_n = ex_n + 1;

            er_dev [er_n] = dev;
            er_len [er_n] = (len < 0) ? 16 : len;
            er_rx  [er_n] = rx;
            er_code[er_n] = code;
            er_tag [er_n] = tag;
            er_n = er_n + 1;
        end
    endtask

    task automatic match_all;
        input integer check_gap;
        integer i;
        begin
            checks = checks + 1;
            if (seen_n != ex_n) begin
                $display("ERROR: %0d frames on the wire, %0d expected",
                         seen_n, ex_n);
                errors = errors + 1;
            end
            if (er_rd != er_n) begin
                $display("ERROR: %0d results checked, %0d expected",
                         er_rd, er_n);
                errors = errors + 1;
            end
            for (i = 0; i < seen_n && i < ex_n; i = i + 1) begin
                checks = checks + 1;
                if (seen_dev[i] != ex_dev[i]) begin
                    $display("ERROR @%0t: frame %0d: CS%0d, expected CS%0d",
                             seen_t[i], i, seen_dev[i], ex_dev[i]);
                    errors = errors + 1;
                end
                if (ex_bits[i] >= 0) begin
                    if (seen_bits[i] != ex_bits[i]) begin
                        $display("ERROR @%0t: frame %0d: %0d SCLK edges, expected %0d",
                                 seen_t[i], i, seen_bits[i], ex_bits[i]);
                        errors = errors + 1;
                    end
                    if (seen_mosi[i] !== ex_mosi[i]) begin
                        $display("ERROR @%0t: frame %0d: MOSI %04x, expected %04x",
                                 seen_t[i], i, seen_mosi[i], ex_mosi[i]);
                        errors = errors + 1;
                    end
                    if (seen_miso[i] !== ex_miso[i]) begin
                        $display("ERROR @%0t: frame %0d: MISO %04x, expected %04x",
                                 seen_t[i], i, seen_miso[i], ex_miso[i]);
                        errors = errors + 1;
                    end
                end
                // Hard requirement: with back-to-back legal requests the
                // CS-high gap is at most 2 clk.  gapmax >= 0 tightens it
                // further; gapmax == -1 means "only the hard limit";
                // gapmax == -2 disables the check (deliberately stalled
                // result channel).
                if (check_gap && ex_gapmax[i] != -2) begin
                    if ((seen_gap[i] > 2) ||
                        (ex_gapmax[i] >= 0 && seen_gap[i] > ex_gapmax[i])) begin
                        $display("ERROR @%0t: frame %0d: CS-high gap %0d clk, max %0d (hard 2)",
                                 seen_t[i], i, seen_gap[i], ex_gapmax[i]);
                        errors = errors + 1;
                    end
                end
            end
            seen_n = 0;
            ex_n   = 0;
            er_n   = 0;
            er_rd  = 0;
            have_prev_frame = 0;
        end
    endtask

    task automatic wait_idle;
        integer guard;
        begin
            guard = 0;
            @(posedge clk);
            while (!(q_level == 0 && spi_cs_n == 2'b11 && !res_valid && !busy)
                   && guard < 40000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            if (guard >= 40000) fail("wait_idle: DUT did not go idle");
            repeat (4) @(posedge clk);
        end
    endtask

    task automatic wait_sclk_rises;
        input integer n;
        integer k;
        begin
            k = 0;
            while (k < n) begin
                @(posedge spi_sclk);
                k = k + 1;
            end
        end
    endtask

    // =========================================================== stimulus
    integer i;
    reg [15:0] d16;
    reg [4:0]  len;

    initial begin
        wr_en      = 1'b0;
        wr_data    = 42'd0;
        dev_rst_n  = 2'b11;
        res_ready  = 1'b1;
        inject_err = 2'b00;

        repeat (5) @(posedge clk);
        rst_n = 1'b0;
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        if (spi_cs_n !== 2'b11) fail("CS not deasserted after reset");
        if (spi_sclk !== 1'b0)  fail("SCLK not low after reset");
        monitor_en = 1'b1;

        // =========================================================== T1
        // 16-bit then 8-bit adjacent frames, mixed devices and lengths.
        $display("T1: 16-bit / 8-bit adjacency");
        expect_frame(0, 16, 16'hBEEF, rx_value(0,5'd16), 2'd0, 8'h10, 2);
        push_cmd(make_cmd(1'b0, 5'd16, 16'hBEEF, 8'h10, 12'd0));

        expect_frame(1, 8, 16'h005A, rx_value(1,5'd8), 2'd0, 8'h11, 2);
        push_cmd(make_cmd(1'b1, 5'd8, 16'h005A, 8'h11, 12'd0));

        expect_frame(0, 8, 16'h00A5, rx_value(0,5'd8), 2'd0, 8'h12, 2);
        push_cmd(make_cmd(1'b0, 5'd8, 16'h00A5, 8'h12, 12'd0));

        expect_frame(1, 16, 16'h1234, rx_value(1,5'd16), 2'd0, 8'h13, 2);
        push_cmd(make_cmd(1'b1, 5'd16, 16'h1234, 8'h13, 12'd0));

        wait_idle;
        match_all(1);
        $display("T1 done: %0d errors so far", errors);

        // =========================================================== T2
        // Longest old frame (16 bits) -> shortest new frame (8 bits), with
        // the new request issued while the old frame's last bits are on the
        // wire.  This is the reported failure: a fresh request at the tail
        // of the old frame used to change the word length mid-frame.
        $display("T2: 16-bit frame, new request during its last bits");
        expect_frame(0, 16, 16'hDEAD, rx_value(0,5'd16), 2'd0, 8'h20, 2);
        push_cmd(make_cmd(1'b0, 5'd16, 16'hDEAD, 8'h20, 12'd0));

        wait_sclk_rises(14);          // 14 of 16 bits already sent
        expect_frame(1, 8, 16'h0099, rx_value(1,5'd8), 2'd0, 8'h21, 2);
        push_cmd_during_frame(make_cmd(1'b1, 5'd8, 16'h0099, 8'h21, 12'd0), 0);

        // Same regression with the absolute shortest new word: 16 -> 1 bit.
        expect_frame(0, 16, 16'hCAFE, rx_value(0,5'd16), 2'd0, 8'h22, 2);
        push_cmd(make_cmd(1'b0, 5'd16, 16'hCAFE, 8'h22, 12'd0));

        wait_sclk_rises(15);          // one bit still to send
        expect_frame(1, 1, 16'h0001, rx_value(1,5'd1), 2'd0, 8'h23, 2);
        push_cmd_during_frame(make_cmd(1'b1, 5'd1, 16'h0001, 8'h23, 12'd0), 0);

        wait_idle;
        match_all(1);
        $display("T2 done: %0d errors so far", errors);

        // =========================================================== T3
        // Queue full, then a ninth command pushed in the same clk the
        // engine pops the head.  All nine must run, in order.
        $display("T3: queue full, push and pop in the same clk");
        // Starter command is consumed at once by the idle engine; the next
        // eight fill the queue while the starter frame is on the wire.
        expect_frame(0, 16, 16'h1000, rx_value(0,5'd16), 2'd0, 8'h30, 2);
        push_cmd(make_cmd(1'b0, 5'd16, 16'h1000, 8'h30, 12'd0));
        for (i = 0; i < 8; i = i + 1) begin
            d16 = 16'h1001 + i;
            len = (i[0]) ? 5'd8 : 5'd16;
            expect_frame(i[0], len, d16, rx_value(i[0], len), 2'd0,
                         8'h31 + i, 2);
            push_cmd(make_cmd(i[0], len, d16, 8'h31 + i, 12'd0));
        end
        if (full !== 1'b1) fail("T3: queue did not report full");
        if (q_level != 4'd8) fail("T3: queue level is not 8 when full");

        // Ninth command: push exactly on the clk the head is consumed.
        // wr_ready stays high while full only because of the same-clk pop.
        expect_frame(1, 8, 16'h00EE, rx_value(1,5'd8), 2'd0, 8'h39, 2);
        push_cmd_while_full(make_cmd(1'b1, 5'd8, 16'h00EE, 8'h39, 12'd0));

        wait_idle;
        match_all(1);
        $display("T3 done: %0d errors so far", errors);

        // =========================================================== T4
        // Device 0 flags an error on one frame; only that frame reports
        // code 1.  The following frames on both devices are unaffected.
        $display("T4: device error");
        // All three frames are queued up front so the CS-high gap stays
        // <= 2 clk.  Only device 0 is flagged, so clearing inject_err[0]
        // during device 1's frame is harmless.
        inject_err[0] = 1'b1;
        expect_frame(0, 16, 16'hAAAA, rx_value(0,5'd16), 2'd1, 8'h40, 2);
        push_cmd(make_cmd(1'b0, 5'd16, 16'hAAAA, 8'h40, 12'd0));
        expect_frame(1, 8, 16'h0055, rx_value(1,5'd8), 2'd0, 8'h41, 2);
        push_cmd(make_cmd(1'b1, 5'd8, 16'h0055, 8'h41, 12'd0));
        expect_frame(0, 8, 16'h0066, rx_value(0,5'd8), 2'd0, 8'h42, 2);
        push_cmd(make_cmd(1'b0, 5'd8, 16'h0066, 8'h42, 12'd0));

        // Clear the injected error once device 0's flagged frame is over.
        @(posedge spi_cs_n[0]);
        inject_err[0] = 1'b0;

        wait_idle;
        match_all(1);
        $display("T4 done: %0d errors so far", errors);

        // =========================================================== T5
        // The two shortest word lengths on both devices.
        $display("T5: 1-bit and 2-bit frames");
        expect_frame(0, 1, 16'h0001, rx_value(0,5'd1), 2'd0, 8'h50, 2);
        push_cmd(make_cmd(1'b0, 5'd1, 16'h0001, 8'h50, 12'd0));
        expect_frame(1, 1, 16'h0000, rx_value(1,5'd1), 2'd0, 8'h51, 2);
        push_cmd(make_cmd(1'b1, 5'd1, 16'h0000, 8'h51, 12'd0));
        expect_frame(0, 2, 16'h0002, rx_value(0,5'd2), 2'd0, 8'h52, 2);
        push_cmd(make_cmd(1'b0, 5'd2, 16'h0002, 8'h52, 12'd0));
        expect_frame(1, 2, 16'h0003, rx_value(1,5'd2), 2'd0, 8'h53, 2);
        push_cmd(make_cmd(1'b1, 5'd2, 16'h0003, 8'h53, 12'd0));
        wait_idle;
        match_all(1);
        $display("T5 done: %0d errors so far", errors);

        // =========================================================== T6
        // A device-0 frame with a short timeout is truncated; the queued
        // device-1 frame must still run, and not be consumed by the
        // timed-out frame.
        // 16 bits at clk/4 takes 1 + 2*16*2 = 65 clk; the timeout is 30.
        $display("T6: timeout of an old frame does not consume the next request");
        expect_frame(0, -16, 16'h0000, 16'hxxxx, 2'd2, 8'h60, 2);
        push_cmd(make_cmd(1'b0, 5'd16, 16'hB00B, 8'h60, 12'd30));

        // Queue the next device's command *while* the doomed frame is on
        // the wire: the timeout must not swallow it.
        expect_frame(1, 8, 16'h0077, rx_value(1,5'd8), 2'd0, 8'h61, 2);
        push_cmd_during_frame(make_cmd(1'b1, 5'd8, 16'h0077, 8'h61, 12'd0), 0);

        expect_frame(0, 8, 16'h0088, rx_value(0,5'd8), 2'd0, 8'h62, 2);
        push_cmd(make_cmd(1'b0, 5'd8, 16'h0088, 8'h62, 12'd0));

        wait_idle;
        match_all(1);
        $display("T6 done: %0d errors so far", errors);

        // =========================================================== T7
        // Per-device reset.
        $display("T7: per-device reset");

        // (a) Complete a device-0 frame while the result read port is
        //     stalled (res_ready = 0), so the result is held in the result
        //     FIFO, then reset device 0.  The completed result must be
        //     retained and read out later.  The CS-high gap limit does not
        //     apply while the result channel is deliberately stalled, so
        //     this scenario uses gapmax = -2.
        res_ready = 1'b0;
        expect_frame(0, 16, 16'h1357, rx_value(0,5'd16), 2'd0, 8'h70, -2);
        push_cmd(make_cmd(1'b0, 5'd16, 16'h1357, 8'h70, 12'd0));
        @(posedge spi_cs_n[0]);
        repeat (4) @(posedge clk);

        // (b) Fill the engine with device-1 work so the two device-0
        //     commands must sit in the queue, then reset device 0.
        //     Frames are queued up front; the stale entries are in place
        //     while device 1 is on the wire.
        expect_frame(1, 16, 16'h2468, rx_value(1,5'd16), 2'd0, 8'h71, -2);
        push_cmd(make_cmd(1'b1, 5'd16, 16'h2468, 8'h71, 12'd0));
        expect_frame(1, 8, 16'h0042, rx_value(1,5'd8), 2'd0, 8'h75, -2);
        push_cmd(make_cmd(1'b1, 5'd8, 16'h0042, 8'h75, 12'd0));
        // These two device-0 commands now sit behind the device-1 work.
        push_cmd(make_cmd(1'b0, 5'd16, 16'h0BAD, 8'h72, 12'd0));
        push_cmd(make_cmd(1'b0, 5'd8,  16'h00BA, 8'h73, 12'd0));
        @(negedge spi_cs_n[1]);           // device-1 frame is on the wire
        repeat (4) @(posedge clk);

        // Assert device 0's reset while its two commands are still queued.
        @(negedge clk);
        dev_rst_n[0] = 1'b0;
        repeat (2) @(posedge clk);

        // (c) A device-0 write must be refused while the reset is low,
        //     but a device-1 write in the same window must be accepted.
        //     wr_en is deasserted on the very next negedge so exactly one
        //     command is accepted.
        @(negedge clk);
        wr_en   = 1'b1;
        wr_data = make_cmd(1'b0, 5'd8, 16'h00FF, 8'h74, 12'd0);
        @(negedge clk);
        if (wr_ready !== 1'b0) fail("T7: device-0 write accepted during reset");
        wr_data = make_cmd(1'b1, 5'd8, 16'h00C8, 8'h78, 12'd0);
        @(posedge clk);
        if (wr_ready !== 1'b1) fail("T7: device-1 write refused during device-0 reset");
        @(negedge clk);
        wr_en   = 1'b0;
        wr_data = 42'd0;

        // The device-1 write accepted while device 0 was in reset runs
        // normally.
        expect_frame(1, 8, 16'h00C8, rx_value(1,5'd8), 2'd0, 8'h78, -2);

        // (d) The stale device-0 entries are dropped and do not block
        //     device 1.  Queue one more device-1 frame behind them.
        expect_frame(1, 8, 16'h00C7, rx_value(1,5'd8), 2'd0, 8'h77, -1);
        push_cmd(make_cmd(1'b1, 5'd8, 16'h00C7, 8'h77, 12'd0));

        // (e) Release device 0; it must run new commands again.
        @(negedge clk);
        dev_rst_n[0] = 1'b1;
        repeat (4) @(posedge clk);
        expect_frame(0, 8, 16'h0033, rx_value(0,5'd8), 2'd0, 8'h76, -1);
        push_cmd(make_cmd(1'b0, 5'd8, 16'h0033, 8'h76, 12'd0));

        // Drain: the retained result (frame a) must come out first.
        repeat (4) @(posedge clk);
        res_ready = 1'b1;
        wait_idle;
        repeat (200) @(posedge clk);
        match_all(1);
        $display("T7 done: %0d errors so far", errors);

        // =========================================================== T8
        // Reset a device that is *currently selected*: the frame is
        // aborted with code 3, CS rises with SCLK low, and the next
        // request on the other device still runs correctly.
        $display("T8: reset of the selected device aborts its frame");
        expect_frame(0, -16, 16'h0000, 16'hxxxx, 2'd3, 8'h80, 2);
        push_cmd(make_cmd(1'b0, 5'd16, 16'hF00D, 8'h80, 12'd0));
        wait_sclk_rises(5);              // frame is mid-flight
        @(negedge clk);
        dev_rst_n[0] = 1'b0;             // reset the selected device
        // CS0 must rise with SCLK low and no further MOSI activity.
        @(posedge spi_cs_n[0]);
        if (spi_sclk !== 1'b0) fail("T8: CS rose while SCLK was high");

        // Another device request queued during the abort still runs.
        expect_frame(1, 8, 16'h005A, rx_value(1,5'd8), 2'd0, 8'h81, -1);
        push_cmd(make_cmd(1'b1, 5'd8, 16'h005A, 8'h81, 12'd0));

        @(negedge clk);
        dev_rst_n[0] = 1'b1;
        repeat (4) @(posedge clk);
        expect_frame(0, 8, 16'h00CB, rx_value(0,5'd8), 2'd0, 8'h82, -1);
        push_cmd(make_cmd(1'b0, 5'd8, 16'h00CB, 8'h82, 12'd0));

        wait_idle;
        match_all(1);
        $display("T8 done: %0d errors so far", errors);

        // =========================================================== done
        repeat (20) @(posedge clk);
        if (seen_n != 0) begin
            $display("ERROR: %0d frames left over at end of test", seen_n);
            errors = errors + 1;
        end
        if (errors == 0) begin
            $display("PASS: all checks passed (%0d checks)", checks);
            $finish;
        end else begin
            $display("FAIL: %0d errors (%0d checks)", errors, checks);
            $fatal(1);
        end
    end

    initial begin
        #(100_000_000);
        $display("FAIL: global watchdog timeout");
        $fatal(1);
    end

endmodule
