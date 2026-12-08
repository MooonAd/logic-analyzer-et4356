`timescale 1ns/1ps

module tb_sampler_16ch;

    reg         clk_sys;
    reg         rst_sys;
    reg         run;
    reg  [15:0] sample_div;
    reg  [15:0] ch_in;
    wire [15:0] sample_data;
    wire        sample_valid;

    integer errors;
    integer valid_cnt;

    sampler_16ch dut (
        .clk_sys      (clk_sys),
        .rst_sys      (rst_sys),
        .run          (run),
        .ext_clk_en   (1'b0),
        .sample_div   (sample_div),
        .ch_in        (ch_in),
        .sample_data  (sample_data),
        .sample_valid (sample_valid)
    );

    // 120 MHz clock (~8.333 ns period)
    initial begin
        clk_sys = 1'b0;
        forever #4.167 clk_sys = ~clk_sys;
    end

    task expect_eq16;
        input [15:0] got;
        input [15:0] exp;
        input [255:0] label;
        begin
            if (got !== exp) begin
                $display("FAIL [%0s]: got=0x%04h exp=0x%04h", label, got, exp);
                errors = errors + 1;
            end
        end
    endtask

    initial begin
        errors     = 0;
        rst_sys    = 1'b1;
        run        = 1'b1;
        sample_div = 16'd0;
        ch_in      = 16'hA55A;

        repeat (3) @(posedge clk_sys);
        @(negedge clk_sys);
        rst_sys = 1'b0;

        // First 2 cycles after reset: pipe_ready not full -> sample_valid must be 0
        @(posedge clk_sys); #1;
        if (sample_valid !== 1'b0) begin
            $display("FAIL: sample_valid asserted on cycle 1 after reset");
            errors = errors + 1;
        end
        @(posedge clk_sys); #1;
        if (sample_valid !== 1'b0) begin
            $display("FAIL: sample_valid asserted on cycle 2 after reset");
            errors = errors + 1;
        end

        // Cycle 3: pipe_ready[1] == 1 -> must capture 0xA55A
        @(posedge clk_sys); #1;
        if (sample_valid !== 1'b1) begin
            $display("FAIL: sample_valid not asserted once pipeline filled");
            errors = errors + 1;
        end
        expect_eq16(sample_data, 16'hA55A, "div0_A55A");

        // Drive new 16-bit value 0x8001, wait 2-FF sync + 1 capture cycle
        @(negedge clk_sys);
        ch_in = 16'h8001;
        repeat (3) @(posedge clk_sys);
        #1;
        expect_eq16(sample_data, 16'h8001, "div0_8001");

        // Test sample_div = 4 (every 5th clock) over 20 clocks -> exactly 4 valid pulses
        @(negedge clk_sys);
        run        = 1'b0;
        sample_div = 16'd4;
        ch_in      = 16'h1234;
        repeat (3) @(posedge clk_sys);

        @(negedge clk_sys);
        run       = 1'b1;
        valid_cnt = 0;
        repeat (20) begin
            @(posedge clk_sys);
            #1;
            if (sample_valid) begin
                valid_cnt = valid_cnt + 1;
                expect_eq16(sample_data, 16'h1234, "div4_1234");
            end
        end
        if (valid_cnt !== 4) begin
            $display("FAIL: div4 valid_cnt=%0d exp=4", valid_cnt);
            errors = errors + 1;
        end else begin
            $display("PASS: div4 produced 4 valid samples in 20 clocks");
        end

        // Test run = 0 holds sample_data and suppresses sample_valid
        @(negedge clk_sys);
        run   = 1'b0;
        ch_in = 16'hFFFF;
        repeat (5) begin
            @(posedge clk_sys);
            #1;
            if (sample_valid !== 1'b0) begin
                $display("FAIL: sample_valid high while run=0");
                errors = errors + 1;
            end
        end
        expect_eq16(sample_data, 16'h1234, "hold_when_stopped");

        // Reset clears outputs
        @(negedge clk_sys);
        rst_sys = 1'b1;
        @(posedge clk_sys); #1;
        expect_eq16(sample_data, 16'h0000, "reset_clear");

        if (errors == 0) begin
            $display("ALL SAMPLER_16CH TESTS PASSED");
        end else begin
            $display("FAIL: tb_sampler_16ch finished with %0d errors", errors);
        end
        $finish;
    end

endmodule
