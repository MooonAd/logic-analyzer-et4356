`timescale 1ns/1ps

module tb_reset_controller;

    reg clk_27m;
    reg clk_50m;
    reg rst_n;
    reg pll_locked;

    wire reset;
    wire sample_en;

    integer error_count;

    // Giảm xuống 8 chu kỳ để mô phỏng nhanh.
    // Khi tổng hợp FPGA vẫn dùng giá trị mặc định 54000.
    reset_controller #(
        .LOCK_STABLE_CYCLES(8)
    ) dut_reset (
        .clk_27m    (clk_27m),
        .clk_50m    (clk_50m),
        .rst_n      (rst_n),
        .pll_locked (pll_locked),
        .reset      (reset)
    );

    // Chọn 50 MS/s để dễ kiểm tra:
    // reset = 0 thì sample_en phải bằng 1.
    sample_enable dut_enable (
        .clk_50m   (clk_50m),
        .reset     (reset),
        .run       (1'b1),
        .rate_sel  (3'd4),
        .sample_en (sample_en)
    );

    initial begin
        clk_27m = 1'b0;
        forever #18.5185 clk_27m = ~clk_27m;
    end

    initial begin
        clk_50m = 1'b0;
        forever #10 clk_50m = ~clk_50m;
    end

    task check_value;
        input actual;
        input expected;
        input [8*80-1:0] message;

        begin
            if (actual === expected)
                $display("PASS: %0s", message);
            else begin
                $display(
                    "FAIL: %0s, actual=%b expected=%b",
                    message, actual, expected
                );
                error_count = error_count + 1;
            end
        end
    endtask

    initial begin
        error_count = 0;

        // Tạo một cạnh assert reset rõ ràng
        rst_n       = 1'b1;
        pll_locked  = 1'b1;

        #1;
        rst_n       = 1'b0;
        pll_locked  = 1'b0;

        #50;
        check_value(reset,     1'b1, "reset asserted by external reset");
        check_value(sample_en, 1'b0, "no sample during external reset");

        // Nhả nút reset nhưng PLL vẫn chưa khóa
        rst_n = 1'b1;

        #100;
        check_value(reset,     1'b1, "reset remains asserted while PLL unlocked");
        check_value(sample_en, 1'b0, "no sample while PLL unlocked");

        // PLL bắt đầu khóa
        pll_locked = 1'b1;

        // Chờ đồng bộ, bộ đếm ổn định và reset 50 MHz được nhả
        repeat (15) @(posedge clk_27m);
        repeat (3)  @(posedge clk_50m);
        #1;

        check_value(reset,     1'b0, "reset released after stable PLL lock");
        check_value(sample_en, 1'b1, "sampling enabled after reset release");

        // Giả lập PLL mất khóa khi hệ thống đang chạy
        @(negedge clk_50m);
        pll_locked = 1'b0;
        #1;

        check_value(reset,     1'b1, "reset reasserted after PLL lock loss");
        check_value(sample_en, 1'b0, "sampling stopped after PLL lock loss");

        if (error_count == 0)
            $display("ALL RESET AND PLL TESTS PASSED");
        else
            $display("RESET TEST FAILED: %0d error(s)", error_count);

        #20;
        $finish;
    end

endmodule