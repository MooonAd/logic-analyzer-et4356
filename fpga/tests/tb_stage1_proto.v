`timescale 1ns/1ps

module tb_stage1_proto;

    localparam integer SIM_BAUD_DIV = 16;   // Fast exact UART bit-time for sim
    localparam integer SIM_US10     = 10;   // Prescaler for sim timeout
    localparam integer SIM_TIMEOUT  = 40;   // 40 * 10 = 400 cycles resync timeout
    localparam integer SIM_DEBOUNCE = 20;   // Short debounce for sim

    reg         clk_sys;
    reg         rst_sys;
    reg         btn_trig_n;
    reg         uart_rx_pin;
    wire        uart_tx_pin;
    wire        cal_1m;
    wire        cal_15m;
    wire        s1_pressed;

    wire [7:0]  rx_data;
    wire        rx_valid;
    wire [7:0]  tx_data;
    wire        tx_valid;
    wire        tx_ready;
    wire        cmd_abort_pulse;
    wire        uart_activity;

    reg  [15:0] cap_entries;
    integer     errors;

    // Standalone CRC-8 test instance
    reg  [7:0]  crc_in_tb;
    reg  [7:0]  crc_data_tb;
    wire [7:0]  crc_out_tb;

    crc8 u_crc8_tb (
        .crc_in  (crc_in_tb),
        .data_in (crc_data_tb),
        .crc_out (crc_out_tb)
    );

    cal_gen #(
        .BASE_CLK_MHZ    (90),
        .DEBOUNCE_CYCLES (SIM_DEBOUNCE)
    ) u_cal_gen (
        .clk_sys    (clk_sys),
        .rst_sys    (rst_sys),
        .btn_trig_n (btn_trig_n),
        .cal_1m     (cal_1m),
        .cal_15m    (cal_15m),
        .s1_pressed (s1_pressed)
    );

    uart_rx #(
        .BAUD_DIV (SIM_BAUD_DIV)
    ) u_uart_rx (
        .clk_sys  (clk_sys),
        .rst_sys  (rst_sys),
        .rx_pin   (uart_rx_pin),
        .rx_data  (rx_data),
        .rx_valid (rx_valid)
    );

    uart_tx #(
        .BAUD_DIV (SIM_BAUD_DIV)
    ) u_uart_tx (
        .clk_sys  (clk_sys),
        .rst_sys  (rst_sys),
        .tx_data  (tx_data),
        .tx_valid (tx_valid),
        .tx_ready (tx_ready),
        .tx_pin   (uart_tx_pin)
    );

    proto_ctrl #(
        .BASE_CLK_MHZ  (90),
        .US10_DIV      (SIM_US10),
        .TIMEOUT_TICKS (SIM_TIMEOUT),
        .FW_MAJOR      (8'd1),
        .FW_MINOR      (8'd2),
        .FEATURE_FLAGS (8'h0B)
    ) u_proto_ctrl (
        .clk_sys           (clk_sys),
        .rst_sys           (rst_sys),
        .rx_data           (rx_data),
        .rx_valid          (rx_valid),
        .tx_data           (tx_data),
        .tx_valid          (tx_valid),
        .tx_ready          (tx_ready),
        .pll_locked        (1'b1),
        .cap_state         (3'd0),
        .cap_rle_en        (1'b0),
        .cap_triggered     (1'b0),
        .cap_oldest_ptr    (14'd0),
        .cap_entries       (cap_entries),
        .cap_trig_offset   (16'h0000),
        .bram_rd_en        (),
        .bram_rd_row       (),
        .bram_rd_lane      (),
        .bram_rd_data_lo   (16'h0000),
        .bram_rd_data_hi   (16'h0000),
        .bram_rd_valid     (1'b0),
        .bram_rd_lane_d1   (1'b0),
        .cfg_sample_div    (),
        .cfg_rle_en        (),
        .cfg_ext_clk_en    (),
        .cfg_force_trig    (),
        .cfg_edge_mode     (),
        .cfg_trig_ch       (),
        .cfg_trig_mask     (),
        .cfg_trig_val      (),
        .cfg_total_entries (),
        .cfg_pre_trig      (),
        .cmd_arm_pulse     (),
        .cmd_abort_pulse   (cmd_abort_pulse),
        .uart_activity     (uart_activity)
    );

    // Host-side receiver using same uart_rx to decode FPGA replies from uart_tx_pin
    wire [7:0] host_rx_data;
    wire       host_rx_valid;
    uart_rx #(
        .BAUD_DIV (SIM_BAUD_DIV)
    ) u_host_rx (
        .clk_sys  (clk_sys),
        .rst_sys  (rst_sys),
        .rx_pin   (uart_tx_pin),
        .rx_data  (host_rx_data),
        .rx_valid (host_rx_valid)
    );

    // Capture incoming host reply bytes into a buffer
    reg [7:0] reply_buf [0:31];
    integer   reply_cnt;

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            reply_cnt <= 0;
        end else if (host_rx_valid) begin
            if (reply_cnt < 32)
                reply_buf[reply_cnt] <= host_rx_data;
            reply_cnt <= reply_cnt + 1;
        end
    end

    // 120 MHz clock
    initial begin
        clk_sys = 1'b0;
        forever #4.167 clk_sys = ~clk_sys;
    end

    // Bit-bang 1 UART 8N1 byte into FPGA uart_rx_pin
    task send_uart_byte;
        input [7:0] b;
        integer bit_i;
        begin
            // Start bit
            @(negedge clk_sys);
            uart_rx_pin = 1'b0;
            repeat (SIM_BAUD_DIV) @(posedge clk_sys);
            // 8 data bits LSB-first
            for (bit_i = 0; bit_i < 8; bit_i = bit_i + 1) begin
                @(negedge clk_sys);
                uart_rx_pin = b[bit_i];
                repeat (SIM_BAUD_DIV) @(posedge clk_sys);
            end
            // Stop bit
            @(negedge clk_sys);
            uart_rx_pin = 1'b1;
            repeat (SIM_BAUD_DIV) @(posedge clk_sys);
        end
    endtask

    task wait_for_reply_bytes;
        input integer expected_n;
        integer guard;
        begin
            guard = 0;
            while (reply_cnt < expected_n && guard < 10000) begin
                @(posedge clk_sys);
                guard = guard + 1;
            end
            if (reply_cnt < expected_n) begin
                $display("FAIL: timeout waiting for %0d reply bytes (got %0d)", expected_n, reply_cnt);
                errors = errors + 1;
            end
            // Extra settle cycles
            repeat (SIM_BAUD_DIV * 2) @(posedge clk_sys);
        end
    endtask

    function [7:0] sw_crc8_step;
        input [7:0] c_in;
        input [7:0] d_in;
        integer k;
        reg [7:0] tmp;
        begin
            tmp = c_in ^ d_in;
            for (k = 0; k < 8; k = k + 1) begin
                if (tmp[7]) tmp = {tmp[6:0], 1'b0} ^ 8'h07;
                else        tmp = {tmp[6:0], 1'b0};
            end
            sw_crc8_step = tmp;
        end
    endfunction

    task verify_reply_crc;
        input integer total_len;
        input [255:0] label;
        integer idx;
        reg [7:0] c;
        begin
            if (reply_cnt !== total_len) begin
                $display("FAIL [%0s]: reply_cnt=%0d exp=%0d", label, reply_cnt, total_len);
                errors = errors + 1;
            end else if (reply_buf[0] !== 8'hAA || reply_buf[1] !== 8'h55) begin
                $display("FAIL [%0s]: bad header %02h %02h", label, reply_buf[0], reply_buf[1]);
                errors = errors + 1;
            end else begin
                c = 8'h00;
                for (idx = 2; idx < total_len - 1; idx = idx + 1)
                    c = sw_crc8_step(c, reply_buf[idx]);
                if (c !== reply_buf[total_len - 1]) begin
                    $display("FAIL [%0s]: CRC mismatch got=%02h exp=%02h", label, reply_buf[total_len-1], c);
                    errors = errors + 1;
                end else begin
                    $display("PASS [%0s]: frame %0d bytes, CRC=0x%02h OK", label, total_len, c);
                end
            end
        end
    endtask

    reg [7:0] test_crc;
    integer   j;
    integer   cal10_edges;
    reg       cal10_prev;
    integer   s1_pulse_cnt;

    initial begin
        errors      = 0;
        rst_sys     = 1'b1;
        btn_trig_n  = 1'b1;
        uart_rx_pin = 1'b1;
        cap_entries = 16'hCAFE;
        crc_in_tb   = 8'h00;
        crc_data_tb = 8'h00;

        // ---------------------------------------------------------------------
        // Test 1: CRC-8 Golden Vectors ("123456789" -> 0xF4; [01,00] -> 0x15)
        // ---------------------------------------------------------------------
        test_crc = 8'h00;
        for (j = 0; j < 9; j = j + 1) begin
            crc_in_tb   = test_crc;
            crc_data_tb = 8'h31 + j[7:0]; // '1'..'9'
            #1;
            test_crc = crc_out_tb;
        end
        if (test_crc !== 8'hF4) begin
            $display("FAIL: CRC8('123456789') = 0x%02h exp 0xF4", test_crc);
            errors = errors + 1;
        end else begin
            $display("PASS: CRC8('123456789') = 0xF4");
        end

        crc_in_tb = 8'h00; crc_data_tb = 8'h01; #1;
        crc_in_tb = crc_out_tb; crc_data_tb = 8'h00; #1;
        if (crc_out_tb !== 8'h15) begin
            $display("FAIL: CRC8([01,00]) = 0x%02h exp 0x15", crc_out_tb);
            errors = errors + 1;
        end else begin
            $display("PASS: CRC8(CMD_PING [01,00]) = 0x15");
        end

        // Release reset
        repeat (5) @(posedge clk_sys);
        @(negedge clk_sys);
        rst_sys = 1'b0;
        repeat (5) @(posedge clk_sys);

        // ---------------------------------------------------------------------
        // Test 2: cal_gen 10 MHz edges & S1 debounce (reject glitch, accept press)
        // ---------------------------------------------------------------------
        cal10_edges  = 0;
        cal10_prev   = cal_15m;
        s1_pulse_cnt = 0;
        // Glitch shorter than SIM_DEBOUNCE (5 cycles) -> must NOT fire s1_pressed
        @(negedge clk_sys); btn_trig_n = 1'b0;
        repeat (5) begin
            @(posedge clk_sys);
            if (cal_15m !== cal10_prev) cal10_edges = cal10_edges + 1;
            cal10_prev = cal_15m;
            if (s1_pressed) s1_pulse_cnt = s1_pulse_cnt + 1;
        end
        @(negedge clk_sys); btn_trig_n = 1'b1;
        repeat (10) begin
            @(posedge clk_sys);
            if (cal_15m !== cal10_prev) cal10_edges = cal10_edges + 1;
            cal10_prev = cal_15m;
            if (s1_pressed) s1_pulse_cnt = s1_pulse_cnt + 1;
        end
        if (s1_pulse_cnt !== 0) begin
            $display("FAIL: S1 glitch falsely triggered s1_pressed");
            errors = errors + 1;
        end

        // Valid press (> SIM_DEBOUNCE cycles) -> must fire exactly 1 pulse
        @(negedge clk_sys); btn_trig_n = 1'b0;
        repeat (SIM_DEBOUNCE + 10) begin
            @(posedge clk_sys);
            if (cal_15m !== cal10_prev) cal10_edges = cal10_edges + 1;
            cal10_prev = cal_15m;
            if (s1_pressed) s1_pulse_cnt = s1_pulse_cnt + 1;
        end
        @(negedge clk_sys); btn_trig_n = 1'b1;
        if (s1_pulse_cnt !== 1) begin
            $display("FAIL: S1 valid press pulse_cnt=%0d exp=1", s1_pulse_cnt);
            errors = errors + 1;
        end else begin
            $display("PASS: S1 debounce rejected glitch and fired 1 pulse");
        end
        if (cal10_edges < 5) begin
            $display("FAIL: cal_15m did not toggle as expected (edges=%0d)", cal10_edges);
            errors = errors + 1;
        end else begin
            $display("PASS: cal_15m toggling cleanly (edges=%0d)", cal10_edges);
        end

        // ---------------------------------------------------------------------
        // Test 3: CMD_PING Golden Frame (AA 55 01 00 15) -> RSP_PING ("LA16", 1, 1, 120, 1)
        // ---------------------------------------------------------------------
        reply_cnt = 0;
        send_uart_byte(8'hAA);
        send_uart_byte(8'h55);
        send_uart_byte(8'h01);
        send_uart_byte(8'h00);
        send_uart_byte(8'h15);
        wait_for_reply_bytes(13);
        verify_reply_crc(13, "CMD_PING");
        if (reply_buf[2] !== 8'h81 || reply_buf[3] !== 8'h08 ||
            reply_buf[4] !== 8'h4C || reply_buf[5] !== 8'h41 ||
            reply_buf[6] !== 8'h31 || reply_buf[7] !== 8'h36 ||
            reply_buf[8] !== 8'd1  || reply_buf[9] !== 8'd2  ||
            reply_buf[10] !== 8'd90 || reply_buf[11] !== 8'h0B) begin
            $display("FAIL: RSP_PING payload mismatch");
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 4: CMD_STATUS -> verifies live cap_entries=0xCAFE & pll_locked=1
        // ---------------------------------------------------------------------
        reply_cnt = 0;
        test_crc = sw_crc8_step(sw_crc8_step(8'h00, 8'h05), 8'h00);
        send_uart_byte(8'hAA);
        send_uart_byte(8'h55);
        send_uart_byte(8'h05);
        send_uart_byte(8'h00);
        send_uart_byte(test_crc);
        wait_for_reply_bytes(11);
        verify_reply_crc(11, "CMD_STATUS");
        if (reply_buf[2] !== 8'h85 || reply_buf[5] !== 8'h01 ||
            reply_buf[6] !== 8'hFE || reply_buf[7] !== 8'hCA) begin
            $display("FAIL: RSP_STATUS payload mismatch (%02h %02h %02h)", reply_buf[5], reply_buf[6], reply_buf[7]);
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 5: CMD_READ_DATA in Stage 1 -> 0xFF RSP_ERROR [0x06, 0x03 NOT_READY]
        // ---------------------------------------------------------------------
        reply_cnt = 0;
        test_crc = sw_crc8_step(sw_crc8_step(8'h00, 8'h06), 8'h00);
        send_uart_byte(8'hAA);
        send_uart_byte(8'h55);
        send_uart_byte(8'h06);
        send_uart_byte(8'h00);
        send_uart_byte(test_crc);
        wait_for_reply_bytes(7);
        verify_reply_crc(7, "CMD_READ_NOT_READY");
        if (reply_buf[2] !== 8'hFF || reply_buf[4] !== 8'h06 || reply_buf[5] !== 8'h03) begin
            $display("FAIL: RSP_ERROR NOT_READY mismatch");
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 6: Bad CRC -> 0xFF RSP_ERROR [0x01, 0xFE CRC_ERR]
        // ---------------------------------------------------------------------
        reply_cnt = 0;
        send_uart_byte(8'hAA);
        send_uart_byte(8'h55);
        send_uart_byte(8'h01);
        send_uart_byte(8'h00);
        send_uart_byte(8'hFF); // deliberately wrong CRC
        wait_for_reply_bytes(7);
        verify_reply_crc(7, "BAD_CRC");
        if (reply_buf[2] !== 8'hFF || reply_buf[4] !== 8'h01 || reply_buf[5] !== 8'hFE) begin
            $display("FAIL: RSP_ERROR CRC_ERR mismatch");
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 7: Truncated frame + timeout resync -> next valid CMD_PING succeeds
        // ---------------------------------------------------------------------
        reply_cnt = 0;
        send_uart_byte(8'hAA);
        send_uart_byte(8'h55);
        send_uart_byte(8'h01); // stalled mid-frame!
        repeat (SIM_US10 * SIM_TIMEOUT + 50) @(posedge clk_sys);
        // Now send fresh valid CMD_PING
        send_uart_byte(8'hAA);
        send_uart_byte(8'h55);
        send_uart_byte(8'h01);
        send_uart_byte(8'h00);
        send_uart_byte(8'h15);
        wait_for_reply_bytes(13);
        verify_reply_crc(13, "RESYNC_AFTER_TIMEOUT");

        if (errors == 0) begin
            $display("ALL STAGE1 PROTO TESTS PASSED");
        end else begin
            $display("FAIL: tb_stage1_proto finished with %0d errors", errors);
        end
        $finish;
    end

endmodule
