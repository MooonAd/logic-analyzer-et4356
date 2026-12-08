`timescale 1ns/1ps

module tb_sampler_8ch;

    reg        clk_50m;
    reg        reset;
    reg        sample_en;
    reg  [7:0] channels_async;

    wire [7:0] sample_data;
    wire       sample_valid;

    integer error_count;

    sampler_8ch dut (
        .clk_50m        (clk_50m),
        .reset          (reset),
        .sample_en      (sample_en),
        .channels_async (channels_async),
        .sample_data    (sample_data),
        .sample_valid   (sample_valid)
    );

    // Clock 50 MHz: chu kỳ 20 ns
    initial begin
        clk_50m = 1'b0;
        forever #10 clk_50m = ~clk_50m;
    end

    task take_sample;
        input [7:0] expected_data;

        begin
            // Bật sample_en trước cạnh lên tiếp theo
            @(negedge clk_50m);
            sample_en = 1'b1;

            @(posedge clk_50m);
            #1;

            if ((sample_valid === 1'b1) &&
                (sample_data === expected_data)) begin
                $display(
                    "PASS: sampled data = 0x%02h",
                    sample_data
                );
            end
            else begin
                $display(
                    "FAIL: sampled=0x%02h expected=0x%02h valid=%b",
                    sample_data,
                    expected_data,
                    sample_valid
                );
                error_count = error_count + 1;
            end

            // Tắt sample_en
            @(negedge clk_50m);
            sample_en = 1'b0;

            @(posedge clk_50m);
            #1;

            if (sample_valid !== 1'b0) begin
                $display("FAIL: sample_valid did not return to zero");
                error_count = error_count + 1;
            end
        end
    endtask

    initial begin
        reset          = 1'b1;
        sample_en      = 1'b0;
        channels_async = 8'h00;
        error_count    = 0;

        // Giữ reset trong ba chu kỳ
        repeat (3)
            @(posedge clk_50m);

        // Nhả reset và đưa dữ liệu đầu tiên
        @(negedge clk_50m);
        reset          = 1'b0;
        channels_async = 8'hA5;

        // Chờ pipeline hai tầng ổn định
        repeat (4)
            @(posedge clk_50m);

        take_sample(8'hA5);

        // Thay đổi đầu vào nhưng không lấy mẫu
        @(negedge clk_50m);
        channels_async = 8'h3C;

        repeat (4)
            @(posedge clk_50m);

        #1;

        if ((sample_data === 8'hA5) &&
            (sample_valid === 1'b0)) begin
            $display("PASS: sample_data holds when sample_en=0");
        end
        else begin
            $display("FAIL: sample_data changed while sample_en=0");
            error_count = error_count + 1;
        end

        // Chốt mẫu 3C
        take_sample(8'h3C);

        // Kiểm tra tất cả 8 kênh bằng 1
        @(negedge clk_50m);
        channels_async = 8'hFF;

        repeat (4)
            @(posedge clk_50m);

        take_sample(8'hFF);

        // Kiểm tra dữ liệu xen kẽ
        @(negedge clk_50m);
        channels_async = 8'h5A;

        repeat (4)
            @(posedge clk_50m);

        take_sample(8'h5A);

        // Kiểm tra reset bất đồng bộ
        @(negedge clk_50m);
        reset = 1'b1;
        #1;

        if ((sample_data === 8'h00) &&
            (sample_valid === 1'b0)) begin
            $display("PASS: reset clears sampler outputs");
        end
        else begin
            $display("FAIL: reset did not clear sampler outputs");
            error_count = error_count + 1;
        end

        if (error_count == 0)
            $display("ALL SAMPLER TESTS PASSED");
        else
            $display(
                "SAMPLER TEST FAILED: %0d error(s)",
                error_count
            );

        #20;
        $finish;
    end

endmodule