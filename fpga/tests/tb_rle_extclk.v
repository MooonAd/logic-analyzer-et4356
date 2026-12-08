`timescale 1ns/1ps

module tb_rle_extclk;

    localparam integer SIM_BAUD_DIV = 8;
    localparam integer SIM_US10     = 10;
    localparam integer SIM_TIMEOUT  = 20;

    reg         clk_sys;
    reg         rst_sys;
    reg         s1_pressed;
    reg  [15:0] ch_in;
    reg         uart_rx_pin;
    wire        uart_tx_pin;

    integer     errors;

    wire [15:0] cfg_sample_div;
    wire        cfg_rle_en;
    wire        cfg_ext_clk_en;
    wire        cfg_force_trig;
    wire [1:0]  cfg_edge_mode;
    wire [3:0]  cfg_trig_ch;
    wire [15:0] cfg_trig_mask;
    wire [15:0] cfg_trig_val;
    wire [14:0] cfg_total_entries;
    wire [14:0] cfg_pre_trig;
    wire        cmd_arm_pulse;
    wire        cmd_abort_pulse;
    wire        uart_activity;

    wire [2:0]  cap_state;
    wire        cap_active;
    wire        cap_triggered;
    wire        cap_rle_latched;
    wire [13:0] cap_oldest_ptr;
    wire [15:0] cap_entries;
    wire [15:0] cap_trig_offset;

    wire sampler_run = (cap_state == 3'd1) || (cap_state == 3'd2) || (cap_state == 3'd3);

    wire [15:0] raw_data;
    wire        raw_valid;
    sampler_16ch u_sampler (
        .clk_sys(clk_sys), .rst_sys(rst_sys), .run(sampler_run),
        .ext_clk_en(cfg_ext_clk_en), .sample_div(cfg_sample_div),
        .ch_in(ch_in), .sample_data(raw_data), .sample_valid(raw_valid)
    );

    wire [15:0] trig_data;
    wire        trig_valid, trig_hit;
    wire        trig_same;
    trigger_unit u_trig (
        .clk_sys(clk_sys), .rst_sys(rst_sys),
        .arm_pulse(cmd_arm_pulse), .abort_pulse(cmd_abort_pulse),
        .cap_active(cap_active), .s1_pressed(s1_pressed),
        .cfg_force_trig(cfg_force_trig), .cfg_edge_mode(cfg_edge_mode),
        .cfg_trig_ch(cfg_trig_ch), .cfg_trig_mask(cfg_trig_mask), .cfg_trig_val(cfg_trig_val),
        .sample_in(raw_data), .sample_valid(raw_valid),
        .sample_out(trig_data), .valid_out(trig_valid), .same_as_prev(trig_same), .trig_hit(trig_hit)
    );

    wire [12:0] wr_row;
    wire        we_lo, we_hi;
    wire [15:0] wr_lo, wr_hi;
    capture_engine u_cap (
        .clk_sys(clk_sys), .rst_sys(rst_sys),
        .arm_pulse(cmd_arm_pulse), .abort_pulse(cmd_abort_pulse),
        .cfg_rle_en(cfg_rle_en), .cfg_total_entries(cfg_total_entries), .cfg_pre_trig(cfg_pre_trig),
        .sample_in(trig_data), .sample_valid(trig_valid), .sample_same(trig_same), .trig_hit(trig_hit),
        .wr_row_addr(wr_row), .we_lo(we_lo), .we_hi(we_hi),
        .wr_data_lo(wr_lo), .wr_data_hi(wr_hi),
        .cap_state(cap_state), .cap_active(cap_active), .cap_triggered(cap_triggered),
        .cap_rle_latched(cap_rle_latched), .oldest_ptr(cap_oldest_ptr),
        .captured_entries(cap_entries), .trig_offset(cap_trig_offset)
    );

    wire        rd_en, rd_lane, rd_valid, rd_lane_d1;
    wire [12:0] rd_row;
    wire [15:0] rd_lo, rd_hi;
    capture_bram_32k u_bram (
        .clk_sys(clk_sys),
        .wr_row_addr(wr_row), .we_lo(we_lo), .we_hi(we_hi),
        .wr_data_lo(wr_lo), .wr_data_hi(wr_hi),
        .clk_rd(clk_sys), .rst_rd(rst_sys),
        .rd_en(rd_en), .rd_row_addr(rd_row), .rd_lane_sel(rd_lane),
        .rd_data_lo(rd_lo), .rd_data_hi(rd_hi),
        .rd_valid(rd_valid), .rd_lane_sel_d1(rd_lane_d1)
    );

    wire [7:0] rx_data, tx_data;
    wire       rx_valid, tx_valid, tx_ready;
    uart_rx #(.BAUD_DIV(SIM_BAUD_DIV)) u_urx (.clk_sys(clk_sys), .rst_sys(rst_sys), .rx_pin(uart_rx_pin), .rx_data(rx_data), .rx_valid(rx_valid));
    uart_tx #(.BAUD_DIV(SIM_BAUD_DIV)) u_utx (.clk_sys(clk_sys), .rst_sys(rst_sys), .tx_data(tx_data), .tx_valid(tx_valid), .tx_ready(tx_ready), .tx_pin(uart_tx_pin));

    proto_ctrl #(.BASE_CLK_MHZ(90), .US10_DIV(SIM_US10), .TIMEOUT_TICKS(SIM_TIMEOUT)) u_proto (
        .clk_sys(clk_sys), .rst_sys(rst_sys),
        .rx_data(rx_data), .rx_valid(rx_valid), .tx_data(tx_data), .tx_valid(tx_valid), .tx_ready(tx_ready),
        .pll_locked(1'b1), .cap_state(cap_state), .cap_rle_en(cap_rle_latched), .cap_triggered(cap_triggered),
        .cap_oldest_ptr(cap_oldest_ptr), .cap_entries(cap_entries), .cap_trig_offset(cap_trig_offset),
        .bram_rd_en(rd_en), .bram_rd_row(rd_row), .bram_rd_lane(rd_lane),
        .bram_rd_data_lo(rd_lo), .bram_rd_data_hi(rd_hi), .bram_rd_valid(rd_valid), .bram_rd_lane_d1(rd_lane_d1),
        .cfg_sample_div(cfg_sample_div), .cfg_rle_en(cfg_rle_en), .cfg_ext_clk_en(cfg_ext_clk_en),
        .cfg_force_trig(cfg_force_trig), .cfg_edge_mode(cfg_edge_mode), .cfg_trig_ch(cfg_trig_ch),
        .cfg_trig_mask(cfg_trig_mask), .cfg_trig_val(cfg_trig_val),
        .cfg_total_entries(cfg_total_entries), .cfg_pre_trig(cfg_pre_trig),
        .cmd_arm_pulse(cmd_arm_pulse), .cmd_abort_pulse(cmd_abort_pulse), .uart_activity(uart_activity)
    );

    wire [7:0] host_rx_data;
    wire       host_rx_valid;
    uart_rx #(.BAUD_DIV(SIM_BAUD_DIV)) u_host_rx (.clk_sys(clk_sys), .rst_sys(rst_sys), .rx_pin(uart_tx_pin), .rx_data(host_rx_data), .rx_valid(host_rx_valid));

    reg [7:0] rbuf [0:255];
    integer   rcnt;
    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) rcnt <= 0;
        else if (host_rx_valid) begin
            if (rcnt < 256) rbuf[rcnt] <= host_rx_data;
            rcnt <= rcnt + 1;
        end
    end

    initial begin
        clk_sys = 1'b0;
        forever #5.555 clk_sys = ~clk_sys; // 90 MHz
    end

    function [7:0] sw_crc8;
        input [7:0] c_in, d_in;
        integer k; reg [7:0] t;
        begin
            t = c_in ^ d_in;
            for (k = 0; k < 8; k = k + 1) t = t[7] ? ({t[6:0], 1'b0} ^ 8'h07) : {t[6:0], 1'b0};
            sw_crc8 = t;
        end
    endfunction

    function [15:0] sw_crc16;
        input [15:0] c_in; input [7:0] d_in;
        integer k; reg [15:0] t;
        begin
            t = c_in ^ {d_in, 8'h00};
            for (k = 0; k < 8; k = k + 1) t = t[15] ? ({t[14:0], 1'b0} ^ 16'h1021) : {t[14:0], 1'b0};
            sw_crc16 = t;
        end
    endfunction

    task send_byte;
        input [7:0] b; integer bi;
        begin
            @(negedge clk_sys); uart_rx_pin = 1'b0; repeat (SIM_BAUD_DIV) @(posedge clk_sys);
            for (bi = 0; bi < 8; bi = bi + 1) begin
                @(negedge clk_sys); uart_rx_pin = b[bi]; repeat (SIM_BAUD_DIV) @(posedge clk_sys);
            end
            @(negedge clk_sys); uart_rx_pin = 1'b1; repeat (SIM_BAUD_DIV) @(posedge clk_sys);
        end
    endtask

    task wait_rx;
        input integer n; integer g;
        begin
            g = 0;
            while (rcnt < n && g < 200000) begin @(posedge clk_sys); g = g + 1; end
            if (rcnt < n) begin $display("FAIL: timeout waiting %0d bytes (got %0d)", n, rcnt); errors = errors + 1; end
            repeat (SIM_BAUD_DIV * 2) @(posedge clk_sys);
        end
    endtask

    task send_cmd0;
        input [7:0] cmd; reg [7:0] c;
        begin
            rcnt = 0; c = sw_crc8(sw_crc8(8'h00, cmd), 8'h00);
            send_byte(8'hAA); send_byte(8'h55); send_byte(cmd); send_byte(8'h00); send_byte(c);
        end
    endtask

    task send_cfg;
        input [15:0] div; input [7:0] flags; input [7:0] tch;
        input [15:0] n_ent, p_pre; input [7:0] exp_ack; input [255:0] lbl;
        reg [7:0] c;
        begin
            rcnt = 0; c = 8'h00;
            c = sw_crc8(c, 8'h02); c = sw_crc8(c, 8'd15);
            c = sw_crc8(c, div[7:0]); c = sw_crc8(c, div[15:8]);
            c = sw_crc8(c, flags);    c = sw_crc8(c, tch);
            c = sw_crc8(c, 8'h00);    c = sw_crc8(c, 8'h00);
            c = sw_crc8(c, 8'h00);    c = sw_crc8(c, 8'h00);
            c = sw_crc8(c, 8'h00);    c = sw_crc8(c, 8'h00);
            c = sw_crc8(c, n_ent[7:0]); c = sw_crc8(c, n_ent[15:8]);
            c = sw_crc8(c, p_pre[7:0]); c = sw_crc8(c, p_pre[15:8]);
            c = sw_crc8(c, 8'h00);
            send_byte(8'hAA); send_byte(8'h55); send_byte(8'h02); send_byte(8'd15);
            send_byte(div[7:0]); send_byte(div[15:8]); send_byte(flags); send_byte(tch);
            send_byte(8'h00); send_byte(8'h00); send_byte(8'h00); send_byte(8'h00);
            send_byte(8'h00); send_byte(8'h00);
            send_byte(n_ent[7:0]); send_byte(n_ent[15:8]); send_byte(p_pre[7:0]); send_byte(p_pre[15:8]);
            send_byte(8'h00); send_byte(c);
            wait_rx(6);
            if (rbuf[4] !== exp_ack) begin $display("FAIL [%0s]: ack=%02h exp=%02h", lbl, rbuf[4], exp_ack); errors = errors + 1; end
        end
    endtask

    task check_rle_dump;
        input integer exp_n, exp_p; input [255:0] lbl;
        integer tot, idx; reg [15:0] c16, rx16, mn, mp;
        begin
            tot = 3 + 8 + exp_n * 4 + 2;
            wait_rx(tot);
            mn = {rbuf[6], rbuf[5]}; mp = {rbuf[8], rbuf[7]};
            c16 = 16'hFFFF;
            for (idx = 2; idx < tot - 2; idx = idx + 1) c16 = sw_crc16(c16, rbuf[idx]);
            rx16 = {rbuf[tot-1], rbuf[tot-2]};
            if (rbuf[2] !== 8'h86 || rbuf[3] !== 8'h01 || mn !== exp_n[15:0] || mp !== exp_p[15:0] || c16 !== rx16) begin
                $display("FAIL [%0s]: mode=%02h N=%0d P=%0d crc=%04h(exp %04h)", lbl, rbuf[3], mn, mp, rx16, c16);
                errors = errors + 1;
            end else begin
                $display("PASS [%0s]: RLE mode=1 N=%0d P=%0d CRC16=0x%04h OK", lbl, mn, mp, c16);
            end
        end
    endtask

    integer k;
    reg [15:0] rv, rc;

    initial begin
        errors = 0; rst_sys = 1'b1; s1_pressed = 1'b0; ch_in = 16'h0000; uart_rx_pin = 1'b1;
        repeat (5) @(posedge clk_sys);
        @(negedge clk_sys); rst_sys = 1'b0;
        repeat (5) @(posedge clk_sys);

        // Reject RLE N > 8192
        send_cfg(16'd0, 8'h01, 8'd0, 16'd8193, 16'd0, 8'h01, "RLE_REJECT_8193");

        // RLE Case 1: N=4, P=1, Q=2, Rising edge on CH0 (flags = b0=RLE | b2=RISE = 0x05)
        ch_in = 16'h0010;
        send_cfg(16'd0, 8'h05, 8'd0, 16'd4, 16'd1, 8'h00, "RLE_CASE1");
        send_cmd0(8'h03); wait_rx(6);
        // Pre-run 1: 0x0010 for 10 ticks
        repeat (10) @(posedge clk_sys);
        // Pre-run 2: 0x0020 for 8 ticks (commits 0x0010 -> completes PREFILL -> ARMED)
        @(negedge clk_sys); ch_in = 16'h0020; repeat (8) @(posedge clk_sys);
        // Trigger run (CH0 rises!): 0x0031 for 12 ticks (flushes 0x0020, starts 0x0031 at idx=1!)
        @(negedge clk_sys); ch_in = 16'h0031; repeat (12) @(posedge clk_sys);
        // Post-run 1: 0x0040 for 6 ticks
        @(negedge clk_sys); ch_in = 16'h0040; repeat (6) @(posedge clk_sys);
        // Final post-run 2: 0x0050 (triggers S_RLE_FLUSH -> S_DONE!)
        @(negedge clk_sys); ch_in = 16'h0050; repeat (10) @(posedge clk_sys);
        if (cap_state !== 3'd4) begin $display("FAIL [RLE_CASE1]: state=%0d exp 4", cap_state); errors = errors + 1; end
        send_cmd0(8'h06);
        check_rle_dump(4, 1, "RLE_CASE1_DUMP");
        // Verify record[1] (trigger record) has value 0x0031 & count == 12!
        rv = {rbuf[11 + 1*4 + 1], rbuf[11 + 1*4]};
        rc = {rbuf[11 + 1*4 + 3], rbuf[11 + 1*4 + 2]};
        if (rv !== 16'h0031 || rc !== 16'd12) begin
            $display("FAIL [RLE_CASE1]: rec[1] val=0x%04h(exp 0031) cnt=%0d(exp 12)", rv, rc);
            errors = errors + 1;
        end else $display("PASS [RLE_CASE1]: trigger rec[1] = {0x0031, 12} exact");

        // RLE Case 2: P=0, Q=0, N=1 (single trigger record flushed via S_RLE_FLUSH)
        ch_in = 16'h0000;
        send_cfg(16'd0, 8'h05, 8'd0, 16'd1, 16'd0, 8'h00, "RLE_CASE2_N1");
        send_cmd0(8'h03); wait_rx(6);
        repeat (5) @(posedge clk_sys);
        @(negedge clk_sys); ch_in = 16'h0071;
        repeat (10) @(posedge clk_sys);
        send_cmd0(8'h06);
        check_rle_dump(1, 0, "RLE_CASE2_DUMP");
        rv = {rbuf[12], rbuf[11]}; rc = {rbuf[14], rbuf[13]};
        if (rv !== 16'h0071 || rc !== 16'd1) begin
            $display("FAIL [RLE_CASE2]: rec[0] val=0x%04h cnt=%0d", rv, rc); errors = errors + 1;
        end else $display("PASS [RLE_CASE2]: N=1 RLE flush {0x0071, 1} exact");

        // RLE Case 3: Back-to-back toggle EVERY SINGLE TICK (N=6, P=2, Force=1 -> flags=0x03)
        ch_in = 16'h1000;
        send_cfg(16'd0, 8'h03, 8'd0, 16'd6, 16'd2, 8'h00, "RLE_CASE3_B2B");
        send_cmd0(8'h03); wait_rx(6);
        for (k = 1; k <= 12; k = k + 1) begin
            @(negedge clk_sys); ch_in = 16'h1000 + k[15:0];
            @(posedge clk_sys);
        end
        repeat (10) @(posedge clk_sys);
        send_cmd0(8'h06);
        check_rle_dump(6, 2, "RLE_CASE3_DUMP");

        // Case 4: External Clock State Mode (flags = b7=EXT_CLK | b1=FORCE = 0x82, Raw N=4, P=0)
        ch_in = 16'h0000;
        send_cfg(16'd0, 8'h82, 8'd0, 16'd4, 16'd0, 8'h00, "EXTCLK_CASE4");
        send_cmd0(8'h03); wait_rx(6);
        // Change lower bits with CH15=0 -> must NOT be sampled!
        @(negedge clk_sys); ch_in = 16'h00FF; repeat (5) @(posedge clk_sys);
        // Pulse CH15 rising edge 4 times with payloads 0x80A1 .. 0x80A4
        for (k = 1; k <= 4; k = k + 1) begin
            @(negedge clk_sys); ch_in = 16'h00A0 + k[15:0]; repeat (3) @(posedge clk_sys);
            @(negedge clk_sys); ch_in = 16'h80A0 + k[15:0]; repeat (3) @(posedge clk_sys);
        end
        repeat (10) @(posedge clk_sys);
        if (cap_state !== 3'd4) begin $display("FAIL [EXTCLK]: state=%0d exp 4", cap_state); errors = errors + 1; end
        send_cmd0(8'h06);
        wait_rx(3 + 8 + 8 + 2);
        if ({rbuf[12], rbuf[11]} !== 16'h80A1 || {rbuf[18], rbuf[17]} !== 16'h80A4) begin
            $display("FAIL [EXTCLK]: got first=%04h last=%04h", {rbuf[12], rbuf[11]}, {rbuf[18], rbuf[17]});
            errors = errors + 1;
        end else $display("PASS [EXTCLK_CASE4]: captured exact 4 rising-edge CH15 states 0x80A1..0x80A4!");

        // Case 5: RLE 65,535 Rollover + Trigger Coinciding with Rollover
        // N=3, P=1, Q=1, Rising Edge on CH0 (flags=0x05).
        // Hold 0x0000 for 65,535 ticks (fills pre-record 0x0000 cnt=65535 -> PREFILL->ARMED on rollover!),
        // then immediately on tick 65,536 raise CH0 (0x0001) for 65,540 ticks -> splits into
        // rec[1]={0x0001, 65535} + rec[2]={0x0001, 5} (flushed on transition to 0x0002)!
        ch_in = 16'h0000;
        send_cfg(16'd0, 8'h05, 8'd0, 16'd3, 16'd1, 8'h00, "RLE_CASE5_ROLLOVER");
        send_cmd0(8'h03); wait_rx(6);
        repeat (65536) @(posedge clk_sys); // commits pre-run {0x0000, 65535} -> enters S_ARMED
        @(negedge clk_sys); ch_in = 16'h0001;
        repeat (65540) @(posedge clk_sys); // trigger run rolls over at 65535 + 5 ticks -> post-run
        @(negedge clk_sys); ch_in = 16'h0002;
        repeat (10) @(posedge clk_sys);
        if (cap_state !== 3'd4) begin $display("FAIL [RLE_CASE5]: state=%0d exp 4", cap_state); errors = errors + 1; end
        send_cmd0(8'h06);
        check_rle_dump(3, 1, "RLE_CASE5_DUMP");
        rv = {rbuf[11 + 1*4 + 1], rbuf[11 + 1*4]};
        rc = {rbuf[11 + 1*4 + 3], rbuf[11 + 1*4 + 2]};
        if (rv !== 16'h0001 || rc !== 16'd65535) begin
            $display("FAIL [RLE_CASE5]: rec[1] val=0x%04h cnt=%0d (exp 0001, 65535)", rv, rc);
            errors = errors + 1;
        end else $display("PASS [RLE_CASE5]: 65,535 rollover & trigger-at-rollover exact!");

        // Case 6: RLE Circular Ring Wrap 8191 -> 0 (N=4, P=2, Q=1, Rising Edge on CH0)
        // Push 8,200 alternating pre-runs (CH1 toggles, CH0=0) so wr_ptr wraps past 8191->0,
        // then trigger on CH0 rising!
        ch_in = 16'h0000;
        send_cfg(16'd0, 8'h05, 8'd0, 16'd4, 16'd2, 8'h00, "RLE_CASE6_WRAP8192");
        send_cmd0(8'h03); wait_rx(6);
        for (k = 0; k < 8200; k = k + 1) begin
            @(negedge clk_sys); ch_in = (k[0]) ? 16'h0002 : 16'h0004;
            @(posedge clk_sys);
        end
        // Trigger on CH0 rising (0x00A1 for 4 ticks), then post-run 0x00B0
        @(negedge clk_sys); ch_in = 16'h00A1; repeat (4) @(posedge clk_sys);
        @(negedge clk_sys); ch_in = 16'h00B0; repeat (10) @(posedge clk_sys);
        if (cap_state !== 3'd4) begin $display("FAIL [RLE_CASE6]: state=%0d exp 4", cap_state); errors = errors + 1; end
        send_cmd0(8'h06);
        check_rle_dump(4, 2, "RLE_CASE6_DUMP");
        rv = {rbuf[11 + 2*4 + 1], rbuf[11 + 2*4]};
        rc = {rbuf[11 + 2*4 + 3], rbuf[11 + 2*4 + 2]};
        if (rv !== 16'h00A1 || rc !== 16'd4) begin
            $display("FAIL [RLE_CASE6]: wrap rec[2] val=0x%04h cnt=%0d (exp 00A1, 4)", rv, rc);
            errors = errors + 1;
        end else $display("PASS [RLE_CASE6]: RLE circular wrap 8191->0 exact ({0x00A1, 4})!");

        if (errors == 0) $display("ALL RLE AND EXTCLK TESTS PASSED");
        else $display("FAIL: tb_rle_extclk finished with %0d errors", errors);
        $finish;
    end

endmodule
