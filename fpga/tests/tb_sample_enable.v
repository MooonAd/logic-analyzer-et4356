`timescale 1ns/1ps

module tb_sample_enable;

    reg        clk_50m;
    reg        reset;
    reg        run;
    reg  [2:0] rate_sel;
    wire       sample_en;

    integer pulse_total;
    integer error_count;
    integer before_count;

    sample_enable dut (
        .clk_50m   (clk_50m),
        .reset     (reset),
        .run       (run),
        .rate_sel  (rate_sel),
        .sample_en (sample_en)
    );

    // Clock 50 MHz: chu kỳ 20 ns
    initial begin
        clk_50m = 1'b0;
        forever #10 clk_50m = ~clk_50m;
    end

    // Đếm số cạnh clock mà sample_en đang bật
    always @(posedge clk_50m) begin
        if (sample_en)
            pulse_total = pulse_total + 1;
    end

    task check_rate;
        input [2:0] sel;
        input integer expected_pulses;

        integer start_pulses;
        integer observed_pulses;

        begin
            // Chỉ đổi tốc độ khi run = 0
            @(negedge clk_50m);
            run      = 1'b0;
            rate_sel = sel;

            // Cho bộ đếm trở về 0
            @(posedge clk_50m);
            @(negedge clk_50m);

            start_pulses = pulse_total;
            run = 1'b1;

            // Quan sát trong đúng 500 chu kỳ clock 50 MHz
            repeat (500)
                @(posedge clk_50m);

            @(negedge clk_50m);
            observed_pulses = pulse_total - start_pulses;

            if (observed_pulses == expected_pulses) begin
                $display(
                    "PASS: rate_sel=%0d, observed=%0d, expected=%0d",
                    sel, observed_pulses, expected_pulses
                );
            end
            else begin
                $display(
                    "FAIL: rate_sel=%0d, observed=%0d, expected=%0d",
                    sel, observed_pulses, expected_pulses
                );
                error_count = error_count + 1;
            end

            run = 1'b0;
            @(posedge clk_50m);
        end
    endtask

    initial begin
        reset        = 1'b1;
        run          = 1'b0;
        rate_sel     = 3'd0;
        pulse_total  = 0;
        error_count  = 0;
        before_count = 0;

        // Dùng được với Icarus Verilog/GTKWave
        $dumpfile("tb_sample_enable.vcd");
        $dumpvars(0, tb_sample_enable);

        // Giữ reset trong vài chu kỳ
        repeat (4)
            @(posedge clk_50m);

        @(negedge clk_50m);
        reset = 1'b0;

        // 500 chu kỳ clock = 10 us
        check_rate(3'd0,  10);   // 1 MS/s,  chia 50
        check_rate(3'd1,  50);   // 5 MS/s,  chia 10
        check_rate(3'd2, 100);   // 10 MS/s, chia 5
        check_rate(3'd3, 250);   // 25 MS/s, chia 2
        check_rate(3'd4, 500);   // 50 MS/s, chia 1

        // Kiểm tra run = 0
        @(negedge clk_50m);
        run          = 1'b0;
        rate_sel     = 3'd4;
        before_count = pulse_total;

        repeat (20)
            @(posedge clk_50m);

        @(negedge clk_50m);
        if (pulse_total == before_count)
            $display("PASS: no sample when run=0");
        else begin
            $display("FAIL: sample appeared when run=0");
            error_count = error_count + 1;
        end

        // Kiểm tra reset = 1
        @(negedge clk_50m);
        run          = 1'b1;
        rate_sel     = 3'd4;
        reset        = 1'b1;
        before_count = pulse_total;

        repeat (20)
            @(posedge clk_50m);

        @(negedge clk_50m);
        if (pulse_total == before_count)
            $display("PASS: no sample during reset");
        else begin
            $display("FAIL: sample appeared during reset");
            error_count = error_count + 1;
        end

        // Kiểm tra rate_sel không hợp lệ
        @(negedge clk_50m);
        reset        = 1'b0;
        run          = 1'b1;
        rate_sel     = 3'd5;
        before_count = pulse_total;

        repeat (20)
            @(posedge clk_50m);

        @(negedge clk_50m);
        if (pulse_total == before_count)
            $display("PASS: invalid rate is disabled");
        else begin
            $display("FAIL: invalid rate generated samples");
            error_count = error_count + 1;
        end

        run = 1'b0;

        if (error_count == 0)
            $display("ALL SAMPLE ENABLE TESTS PASSED");
        else
            $display("TEST FAILED: %0d error(s)", error_count);

        #20;
        $finish;
    end

endmodule