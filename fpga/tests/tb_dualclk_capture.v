`timescale 1ns/1ps

// =============================================================================
// tb_dualclk_capture.v — Self-checking testbench for 2:1 synchronous clock split
//   clk_sys (capture core + BSRAM write) = 2x frequency of
//   clk_ctrl (proto_ctrl + UART + BSRAM read) with aligned rising edges.
// =============================================================================
module tb_dualclk_capture;

    localparam integer SIM_BAUD_DIV = 8;    // Fast UART in clk_ctrl cycles
    localparam integer SIM_US10     = 5;
    localparam integer SIM_TIMEOUT  = 40;

    reg         clk_sys;
    reg         clk_ctrl;
    reg         rst_sys;
    reg         rst_ctrl;
    reg         s1_pressed;
    reg  [15:0] ch_in;
    reg         uart_rx_pin;
    wire        uart_tx_pin;

    // 100 MHz clk_sys (#5 half-period), 50 MHz phase-aligned clk_ctrl (toggles on posedge clk_sys)
    initial begin
        clk_sys  = 1'b0;
        clk_ctrl = 1'b0;
        forever #5 clk_sys = ~clk_sys;
    end
    always @(posedge clk_sys) begin
        clk_ctrl <= ~clk_ctrl;
    end

    // Configuration & control wires (clk_ctrl domain -> clk_sys domain)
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

    // Exact 1-cycle clk_sys pulse converter from la_top.v
    reg arm_ctrl_d1, arm_ctrl_d2;
    reg abort_ctrl_d1, abort_ctrl_d2;
    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            arm_ctrl_d1   <= 1'b0;
            arm_ctrl_d2   <= 1'b0;
            abort_ctrl_d1 <= 1'b0;
            abort_ctrl_d2 <= 1'b0;
        end else begin
            arm_ctrl_d1   <= cmd_arm_pulse;
            arm_ctrl_d2   <= arm_ctrl_d1;
            abort_ctrl_d1 <= cmd_abort_pulse;
            abort_ctrl_d2 <= abort_ctrl_d1;
        end
    end
    wire arm_pulse_sys   = arm_ctrl_d1   && !arm_ctrl_d2;
    wire abort_pulse_sys = abort_ctrl_d1 && !abort_ctrl_d2;

    wire [2:0]  cap_state;
    wire        cap_active;
    wire        cap_triggered;
    wire        cap_rle_latched;
    wire [13:0] cap_oldest_ptr;
    wire [15:0] cap_entries;
    wire [15:0] cap_trig_offset;

    wire sampler_run = (cap_state == 3'd1) || (cap_state == 3'd2) || (cap_state == 3'd3);

    // Mirror la_top.v quasi-static cfg_* CDC register stage
    reg [15:0] cfg_sample_div_sys;
    reg        cfg_ext_clk_en_sys;
    reg        cfg_force_trig_sys;
    reg [1:0]  cfg_edge_mode_sys;
    reg [3:0]  cfg_trig_ch_sys;
    reg [15:0] cfg_trig_mask_sys;
    reg [15:0] cfg_trig_val_sys;
    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            cfg_sample_div_sys <= 16'd0;
            cfg_ext_clk_en_sys <= 1'b0;
            cfg_force_trig_sys <= 1'b0;
            cfg_edge_mode_sys  <= 2'd0;
            cfg_trig_ch_sys    <= 4'd0;
            cfg_trig_mask_sys  <= 16'h0000;
            cfg_trig_val_sys   <= 16'h0000;
        end else begin
            cfg_sample_div_sys <= cfg_sample_div;
            cfg_ext_clk_en_sys <= cfg_ext_clk_en;
            cfg_force_trig_sys <= cfg_force_trig;
            cfg_edge_mode_sys  <= cfg_edge_mode;
            cfg_trig_ch_sys    <= cfg_trig_ch;
            cfg_trig_mask_sys  <= cfg_trig_mask;
            cfg_trig_val_sys   <= cfg_trig_val;
        end
    end

    wire [15:0] raw_data;
    wire        raw_valid;
    sampler_16ch u_sampler (
        .clk_sys      (clk_sys),
        .rst_sys      (rst_sys),
        .run          (sampler_run),
        .ext_clk_en   (cfg_ext_clk_en_sys),
        .sample_div   (cfg_sample_div_sys),
        .ch_in        (ch_in),
        .sample_data  (raw_data),
        .sample_valid (raw_valid)
    );

    wire [15:0] trig_data;
    wire        trig_valid;
    wire        trig_same;
    wire        trig_hit;
    trigger_unit u_trig (
        .clk_sys        (clk_sys),
        .rst_sys        (rst_sys),
        .arm_pulse      (arm_pulse_sys),
        .abort_pulse    (abort_pulse_sys),
        .cap_active     (cap_active),
        .s1_pressed     (s1_pressed),
        .cfg_force_trig (cfg_force_trig_sys),
        .cfg_edge_mode  (cfg_edge_mode_sys),
        .cfg_trig_ch    (cfg_trig_ch_sys),
        .cfg_trig_mask  (cfg_trig_mask_sys),
        .cfg_trig_val   (cfg_trig_val_sys),
        .sample_in      (raw_data),
        .sample_valid   (raw_valid),
        .sample_out     (trig_data),
        .valid_out      (trig_valid),
        .same_as_prev   (trig_same),
        .trig_hit       (trig_hit)
    );

    wire [12:0] wr_row;
    wire        we_lo, we_hi;
    wire [15:0] wr_lo, wr_hi;
    capture_engine u_cap (
        .clk_sys           (clk_sys),
        .rst_sys           (rst_sys),
        .arm_pulse         (arm_pulse_sys),
        .abort_pulse       (abort_pulse_sys),
        .cfg_rle_en        (cfg_rle_en),
        .cfg_total_entries (cfg_total_entries),
        .cfg_pre_trig      (cfg_pre_trig),
        .sample_in         (trig_data),
        .sample_valid      (trig_valid),
        .sample_same       (trig_same),
        .trig_hit          (trig_hit),
        .wr_row_addr       (wr_row),
        .we_lo             (we_lo),
        .we_hi             (we_hi),
        .wr_data_lo        (wr_lo),
        .wr_data_hi        (wr_hi),
        .cap_state         (cap_state),
        .cap_active        (cap_active),
        .cap_triggered     (cap_triggered),
        .cap_rle_latched   (cap_rle_latched),
        .oldest_ptr        (cap_oldest_ptr),
        .captured_entries  (cap_entries),
        .trig_offset       (cap_trig_offset)
    );

    wire        rd_en, rd_lane, rd_valid, rd_lane_d1;
    wire [12:0] rd_row;
    wire [15:0] rd_lo, rd_hi;
    capture_bram_32k u_bram (
        .clk_sys        (clk_sys),
        .wr_row_addr    (wr_row),
        .we_lo          (we_lo),
        .we_hi          (we_hi),
        .wr_data_lo     (wr_lo),
        .wr_data_hi     (wr_hi),
        .clk_rd         (clk_ctrl),
        .rst_rd         (rst_ctrl),
        .rd_en          (rd_en),
        .rd_row_addr    (rd_row),
        .rd_lane_sel    (rd_lane),
        .rd_data_lo     (rd_lo),
        .rd_data_hi     (rd_hi),
        .rd_valid       (rd_valid),
        .rd_lane_sel_d1 (rd_lane_d1)
    );

    wire [7:0] rx_data, tx_data;
    wire       rx_valid, tx_valid, tx_ready;
    uart_rx #(.BAUD_DIV(SIM_BAUD_DIV)) u_urx (
        .clk_sys(clk_ctrl), .rst_sys(rst_ctrl), .rx_pin(uart_rx_pin),
        .rx_data(rx_data), .rx_valid(rx_valid)
    );
    uart_tx #(.BAUD_DIV(SIM_BAUD_DIV)) u_utx (
        .clk_sys(clk_ctrl), .rst_sys(rst_ctrl), .tx_data(tx_data),
        .tx_valid(tx_valid), .tx_ready(tx_ready), .tx_pin(uart_tx_pin)
    );

    // Register capture status/metadata into clk_ctrl (matching la_top.v)
    reg [2:0]  cap_state_ctrl;
    reg        cap_rle_ctrl;
    reg        cap_triggered_ctrl;
    reg [13:0] cap_oldest_ptr_ctrl;
    reg [15:0] cap_entries_ctrl;
    reg [15:0] cap_trig_offset_ctrl;
    always @(posedge clk_ctrl or posedge rst_ctrl) begin
        if (rst_ctrl) begin
            cap_state_ctrl       <= 3'd0;
            cap_rle_ctrl         <= 1'b0;
            cap_triggered_ctrl   <= 1'b0;
            cap_oldest_ptr_ctrl  <= 14'd0;
            cap_entries_ctrl     <= 16'd0;
            cap_trig_offset_ctrl <= 16'd0;
        end else begin
            cap_state_ctrl       <= cap_state;
            cap_rle_ctrl         <= cap_rle_latched;
            cap_triggered_ctrl   <= cap_triggered;
            cap_oldest_ptr_ctrl  <= cap_oldest_ptr;
            cap_entries_ctrl     <= cap_entries;
            cap_trig_offset_ctrl <= cap_trig_offset;
        end
    end

    proto_ctrl #(
        .BASE_CLK_MHZ  (108),
        .US10_DIV      (SIM_US10),
        .TIMEOUT_TICKS (SIM_TIMEOUT),
        .FW_MAJOR      (8'd1),
        .FW_MINOR      (8'd2),
        .FEATURE_FLAGS (8'h0B)
    ) u_proto (
        .clk_sys           (clk_ctrl),
        .rst_sys           (rst_ctrl),
        .rx_data           (rx_data),
        .rx_valid          (rx_valid),
        .tx_data           (tx_data),
        .tx_valid          (tx_valid),
        .tx_ready          (tx_ready),
        .pll_locked        (1'b1),
        .cap_state         (cap_state_ctrl),
        .cap_rle_en        (cap_rle_ctrl),
        .cap_triggered     (cap_triggered_ctrl),
        .cap_oldest_ptr    (cap_oldest_ptr_ctrl),
        .cap_entries       (cap_entries_ctrl),
        .cap_trig_offset   (cap_trig_offset_ctrl),
        .bram_rd_en        (rd_en),
        .bram_rd_row       (rd_row),
        .bram_rd_lane      (rd_lane),
        .bram_rd_data_lo   (rd_lo),
        .bram_rd_data_hi   (rd_hi),
        .bram_rd_valid     (rd_valid),
        .bram_rd_lane_d1   (rd_lane_d1),
        .cfg_sample_div    (cfg_sample_div),
        .cfg_rle_en        (cfg_rle_en),
        .cfg_ext_clk_en    (cfg_ext_clk_en),
        .cfg_force_trig    (cfg_force_trig),
        .cfg_edge_mode     (cfg_edge_mode),
        .cfg_trig_ch       (cfg_trig_ch),
        .cfg_trig_mask     (cfg_trig_mask),
        .cfg_trig_val      (cfg_trig_val),
        .cfg_total_entries (cfg_total_entries),
        .cfg_pre_trig      (cfg_pre_trig),
        .cmd_arm_pulse     (cmd_arm_pulse),
        .cmd_abort_pulse   (cmd_abort_pulse),
        .uart_activity     (uart_activity)
    );

    // Host UART receiver (clk_ctrl domain)
    wire [7:0] host_rx_data;
    wire       host_rx_valid;
    uart_rx #(.BAUD_DIV(SIM_BAUD_DIV)) u_host_rx (
        .clk_sys(clk_ctrl), .rst_sys(rst_ctrl), .rx_pin(uart_tx_pin),
        .rx_data(host_rx_data), .rx_valid(host_rx_valid)
    );

    reg [7:0] rbuf [0:255];
    integer   rcnt;
    integer   errors;
    always @(posedge clk_ctrl or posedge rst_ctrl) begin
        if (rst_ctrl) begin
            rcnt <= 0;
        end else if (host_rx_valid) begin
            if (rcnt < 256) rbuf[rcnt] <= host_rx_data;
            rcnt <= rcnt + 1;
        end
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
            @(negedge clk_ctrl); uart_rx_pin = 1'b0; repeat (SIM_BAUD_DIV) @(posedge clk_ctrl);
            for (bi = 0; bi < 8; bi = bi + 1) begin
                @(negedge clk_ctrl); uart_rx_pin = b[bi]; repeat (SIM_BAUD_DIV) @(posedge clk_ctrl);
            end
            @(negedge clk_ctrl); uart_rx_pin = 1'b1; repeat (SIM_BAUD_DIV) @(posedge clk_ctrl);
        end
    endtask

    task wait_rx;
        input integer n; integer g;
        begin
            g = 0;
            while (rcnt < n && g < 200000) begin @(posedge clk_ctrl); g = g + 1; end
            if (rcnt < n) begin
                $display("FAIL: timeout waiting %0d bytes (got %0d)", n, rcnt);
                errors = errors + 1;
            end
            repeat (SIM_BAUD_DIV * 2) @(posedge clk_ctrl);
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
            if (rbuf[4] !== exp_ack) begin
                $display("FAIL [%0s]: ack=%02h exp=%02h", lbl, rbuf[4], exp_ack);
                errors = errors + 1;
            end
        end
    endtask

    task check_dump;
        input integer exp_rle, exp_n, exp_p; input [255:0] lbl;
        integer tot, idx; reg [15:0] c16, rx16, mn, mp;
        begin
            tot = 3 + 8 + exp_n * (exp_rle ? 4 : 2) + 2;
            wait_rx(tot);
            mn = {rbuf[6], rbuf[5]};
            mp = {rbuf[8], rbuf[7]};
            c16 = 16'hFFFF;
            for (idx = 2; idx < tot - 2; idx = idx + 1) c16 = sw_crc16(c16, rbuf[idx]);
            rx16 = {rbuf[tot-1], rbuf[tot-2]};
            if (rbuf[2] !== 8'h86 || rbuf[3] !== exp_rle[7:0] || mn !== exp_n[15:0] || mp !== exp_p[15:0] || c16 !== rx16) begin
                $display("FAIL [%0s]: type=%02h mode=%02h N=%0d P=%0d crc=%04h(exp %04h)",
                         lbl, rbuf[2], rbuf[3], mn, mp, rx16, c16);
                errors = errors + 1;
            end else begin
                $display("PASS [%0s]: mode=%0d N=%0d P=%0d CRC16=0x%04h OK", lbl, rbuf[3], mn, mp, c16);
            end
        end
    endtask

    wire        cal_1m_108;
    wire        cal_18m_108;
    wire        cal_s1_unused;
    cal_gen #(
        .BASE_CLK_MHZ    (108),
        .DEBOUNCE_CYCLES (20)
    ) u_cal_108 (
        .clk_sys    (clk_sys),
        .rst_sys    (rst_sys),
        .btn_trig_n (1'b1),
        .cal_1m     (cal_1m_108),
        .cal_15m    (cal_18m_108),
        .s1_pressed (cal_s1_unused)
    );

    integer k, half_cyc, edge_i;
    reg     cal_prev;
    reg [15:0] smp, rv, rc;

    initial begin
        errors = 0; rst_sys = 1'b1; rst_ctrl = 1'b1; s1_pressed = 1'b0;
        ch_in = 16'h0000; uart_rx_pin = 1'b1;
        repeat (6) @(posedge clk_ctrl);
        @(negedge clk_sys);  rst_sys  = 1'b0;
        @(negedge clk_ctrl); rst_ctrl = 1'b0;
        repeat (6) @(posedge clk_ctrl);

        // ---------------------------------------------------------------------
        // Test 1: CMD_PING -> BASE_CLK_MHZ == 108, FEATURE_FLAGS == 0x0B, FW == 1.2
        // ---------------------------------------------------------------------
        send_cmd0(8'h01);
        wait_rx(13);
        if (rbuf[2] !== 8'h81 || rbuf[4] !== 8'h4C || rbuf[8] !== 8'd1 ||
            rbuf[9] !== 8'd2  || rbuf[10] !== 8'd108 || rbuf[11] !== 8'h0B) begin
            $display("FAIL [PING_108]: base_clk=%0d fw=%0d.%0d flags=%02h",
                     rbuf[10], rbuf[8], rbuf[9], rbuf[11]);
            errors = errors + 1;
        end else begin
            $display("PASS [PING_108]: BASE_CLK_MHZ=108 FW=1.2 FLAGS=0x0B OK");
        end

        // ---------------------------------------------------------------------
        // Test 2: Raw Capture (N=16, P=5, rising CH0) across dual-clock BSRAM
        // ---------------------------------------------------------------------
        ch_in = 16'hA000;
        send_cfg(16'd0, 8'h04, 8'd0, 16'd16, 16'd5, 8'h00, "DUAL_RAW_CFG");
        send_cmd0(8'h03); wait_rx(6);
        // Push 7 pre-trigger samples with CH0=0 so pre-fill completes & circularly wraps
        for (k = 0; k < 7; k = k + 1) begin
            @(negedge clk_sys); ch_in = 16'hA000 + (k[15:0] << 1);
            @(posedge clk_sys);
        end
        // Trigger sample (CH0=1 -> 0xB001) + 12 post-trigger samples
        @(negedge clk_sys); ch_in = 16'hB001; @(posedge clk_sys);
        for (k = 1; k <= 12; k = k + 1) begin
            @(negedge clk_sys); ch_in = 16'hB000 + (k[15:0] << 1);
            @(posedge clk_sys);
        end
        repeat (10) @(posedge clk_sys);
        if (cap_state !== 3'd4) begin
            $display("FAIL [DUAL_RAW]: cap_state=%0d exp 4", cap_state);
            errors = errors + 1;
        end
        send_cmd0(8'h06);
        check_dump(0, 16, 5, "DUAL_RAW_DUMP");
        // Verify sample[5] (trigger index P=5) is 0xB001 and sample[15] is 0xB014 (k=10 -> 10<<1 = 20 = 0x14)
        smp = {rbuf[11 + 5*2 + 1], rbuf[11 + 5*2]};
        if (smp !== 16'hB001) begin
            $display("FAIL [DUAL_RAW]: sample[5]=0x%04h exp 0xB001", smp);
            errors = errors + 1;
        end
        smp = {rbuf[11 + 15*2 + 1], rbuf[11 + 15*2]};
        if (smp !== 16'hB014) begin
            $display("FAIL [DUAL_RAW]: sample[15]=0x%04h exp 0xB014", smp);
            errors = errors + 1;
        end else begin
            $display("PASS [DUAL_RAW]: trig_sample[5]=0xB001 & tail[15]=0xB014 exact");
        end

        // ---------------------------------------------------------------------
        // Test 3: RLE Capture (N=4, P=1, Rule B flush) across dual-clock BSRAM
        // ---------------------------------------------------------------------
        ch_in = 16'h0110;
        send_cfg(16'd0, 8'h05, 8'd0, 16'd4, 16'd1, 8'h00, "DUAL_RLE_CFG");
        send_cmd0(8'h03); wait_rx(6);
        repeat (8)  @(posedge clk_sys);
        @(negedge clk_sys); ch_in = 16'h0120; repeat (6)  @(posedge clk_sys);
        @(negedge clk_sys); ch_in = 16'h0131; repeat (10) @(posedge clk_sys); // trigger!
        @(negedge clk_sys); ch_in = 16'h0140; repeat (5)  @(posedge clk_sys);
        @(negedge clk_sys); ch_in = 16'h0150; repeat (10) @(posedge clk_sys); // S_RLE_FLUSH trigger
        if (cap_state !== 3'd4) begin
            $display("FAIL [DUAL_RLE]: cap_state=%0d exp 4", cap_state);
            errors = errors + 1;
        end
        send_cmd0(8'h06);
        check_dump(1, 4, 1, "DUAL_RLE_DUMP");
        rv = {rbuf[11 + 1*4 + 1], rbuf[11 + 1*4]};
        rc = {rbuf[11 + 1*4 + 3], rbuf[11 + 1*4 + 2]};
        if (rv !== 16'h0131 || rc !== 16'd10) begin
            $display("FAIL [DUAL_RLE]: rec[1] val=0x%04h cnt=%0d exp {0x0131, 10}", rv, rc);
            errors = errors + 1;
        end else begin
            $display("PASS [DUAL_RLE]: rec[1]={0x0131, 10} across clk_sys/clk_ctrl OK");
        end

        // ---------------------------------------------------------------------
        // Test 4: ExtClk Mode (CH15 rising edge, N=4, P=0)
        // ---------------------------------------------------------------------
        ch_in = 16'h0000;
        send_cfg(16'd0, 8'h82, 8'd0, 16'd4, 16'd0, 8'h00, "DUAL_EXTCLK_CFG");
        send_cmd0(8'h03); wait_rx(6);
        @(negedge clk_sys); ch_in = 16'h00FF; repeat (5) @(posedge clk_sys); // CH15=0 ignored
        for (k = 1; k <= 4; k = k + 1) begin
            @(negedge clk_sys); ch_in = 16'h0C00 + k[15:0]; repeat (3) @(posedge clk_sys);
            @(negedge clk_sys); ch_in = 16'h8C00 + k[15:0]; repeat (3) @(posedge clk_sys);
        end
        repeat (10) @(posedge clk_sys);
        send_cmd0(8'h06);
        check_dump(0, 4, 0, "DUAL_EXTCLK_DUMP");
        if ({rbuf[12], rbuf[11]} !== 16'h8C01 || {rbuf[18], rbuf[17]} !== 16'h8C04) begin
            $display("FAIL [DUAL_EXTCLK]: first=0x%04h last=0x%04h", {rbuf[12], rbuf[11]}, {rbuf[18], rbuf[17]});
            errors = errors + 1;
        end else begin
            $display("PASS [DUAL_EXTCLK]: exact CH15 edges 0x8C01..0x8C04");
        end

        // ---------------------------------------------------------------------
        // Test 5: CMD_ABORT crossing clk_ctrl -> clk_sys while armed, then re-arm
        // ---------------------------------------------------------------------
        ch_in = 16'h0000;
        send_cfg(16'd0, 8'h04, 8'd0, 16'd8, 16'd0, 8'h00, "DUAL_ABORT_CFG");
        send_cmd0(8'h03); wait_rx(6); // armed, waiting for CH0 rising
        repeat (4) @(posedge clk_ctrl);
        if (cap_state !== 3'd2) begin
            $display("FAIL [DUAL_ABORT]: expected ARMED(2), got %0d", cap_state);
            errors = errors + 1;
        end
        send_cmd0(8'h04); wait_rx(6); // CMD_ABORT (0x04)
        repeat (4) @(posedge clk_sys);
        if (cap_state !== 3'd0) begin
            $display("FAIL [DUAL_ABORT]: expected IDLE(0) after abort, got %0d", cap_state);
            errors = errors + 1;
        end
        // Clean re-arm + force capture N=4 P=0
        send_cfg(16'd0, 8'h02, 8'd0, 16'd4, 16'd0, 8'h00, "DUAL_REARM_CFG");
        ch_in = 16'h55AA;
        send_cmd0(8'h03); wait_rx(6);
        repeat (16) @(posedge clk_sys);
        send_cmd0(8'h06);
        check_dump(0, 4, 0, "DUAL_REARM_DUMP");
        if ({rbuf[12], rbuf[11]} !== 16'h55AA) begin
            $display("FAIL [DUAL_REARM]: got 0x%04h exp 0x55AA", {rbuf[12], rbuf[11]});
            errors = errors + 1;
        end else begin
            $display("PASS [DUAL_ABORT_REARM]: abort CDC & clean re-arm OK");
        end

        // ---------------------------------------------------------------------
        // Test 6: cal_gen @ 108 MHz -> exact 1.000 MHz (/108) & 18.000 MHz (/6)
        // ---------------------------------------------------------------------
        @(posedge cal_1m_108);
        cal_prev = cal_1m_108;
        for (edge_i = 0; edge_i < 2; edge_i = edge_i + 1) begin
            half_cyc = 0;
            while (cal_1m_108 === cal_prev && half_cyc < 200) begin
                @(posedge clk_sys);
                #1;
                half_cyc = half_cyc + 1;
            end
            cal_prev = cal_1m_108;
            if (half_cyc !== 54) begin
                $display("FAIL [CAL_108M_1M]: half_period=%0d exp 54 clk_sys", half_cyc);
                errors = errors + 1;
            end
        end
        @(posedge cal_18m_108);
        cal_prev = cal_18m_108;
        for (edge_i = 0; edge_i < 4; edge_i = edge_i + 1) begin
            half_cyc = 0;
            while (cal_18m_108 === cal_prev && half_cyc < 32) begin
                @(posedge clk_sys);
                #1;
                half_cyc = half_cyc + 1;
            end
            cal_prev = cal_18m_108;
            if (half_cyc !== 3) begin
                $display("FAIL [CAL_108M_18M]: half_period=%0d exp 3 clk_sys", half_cyc);
                errors = errors + 1;
            end
        end
        $display("PASS [CAL_108M]: cal_1m=54/54 clk (/108) & cal_15m=3/3 clk (/6) exact");

        // ---------------------------------------------------------------------
        // Test 7: Protocol Guards (pw_mode BAD_PARAM, UNKNOWN_CMD 0xFD, BUSY 0x02)
        // ---------------------------------------------------------------------
        // pw_mode = 2'b01 -> flags = 8'h10 -> expect BAD_PARAM (0x01)
        send_cfg(16'd0, 8'h10, 8'd0, 16'd8, 16'd0, 8'h01, "PW_BAD_PARAM");
        // UNKNOWN_CMD (0x77) -> expect 0xFF RSP_ERROR [0x77, 0xFD]
        send_cmd0(8'h77);
        wait_rx(7);
        if (rbuf[2] !== 8'hFF || rbuf[4] !== 8'h77 || rbuf[5] !== 8'hFD) begin
            $display("FAIL [UNKNOWN_CMD]: rsp=%02h orig=%02h err=%02h", rbuf[2], rbuf[4], rbuf[5]);
            errors = errors + 1;
        end else begin
            $display("PASS [UNKNOWN_CMD]: RSP_ERROR [0x77, 0xFD] OK");
        end
        // Arm CH0 rising edge with ch_in=0 -> stays in ARMED -> CONFIG & ARM must return BUSY (0x02)
        ch_in = 16'h0000;
        send_cfg(16'd0, 8'h04, 8'd0, 16'd8, 16'd0, 8'h00, "BUSY_SETUP");
        send_cmd0(8'h03); wait_rx(6);
        repeat (6) @(posedge clk_ctrl);
        if (cap_state !== 3'd2) begin
            $display("FAIL [BUSY_GUARD]: expected ARMED(2), got %0d", cap_state);
            errors = errors + 1;
        end
        send_cfg(16'd0, 8'h02, 8'd0, 16'd4, 16'd0, 8'h02, "CFG_WHILE_BUSY");
        send_cmd0(8'h03); wait_rx(6);
        if (rbuf[2] !== 8'h83 || rbuf[4] !== 8'h02) begin
            $display("FAIL [ARM_WHILE_BUSY]: rsp=%02h ack=%02h exp 83/02", rbuf[2], rbuf[4]);
            errors = errors + 1;
        end else begin
            $display("PASS [PROTO_GUARDS]: pw BAD_PARAM, UNKNOWN_CMD 0xFD, & BUSY 0x02 OK");
        end
        send_cmd0(8'h04); wait_rx(6); // CMD_ABORT back to IDLE
        repeat (6) @(posedge clk_sys);
        if (cap_state !== 3'd0) begin
            $display("FAIL [BUSY_ABORT]: expected IDLE(0), got %0d", cap_state);
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 8: RLE Constant-Value Trigger (Rule B splits constant run on trigger)
        // ---------------------------------------------------------------------
        ch_in = 16'h0000;
        send_cfg(16'd0, 8'h03, 8'd0, 16'd3, 16'd1, 8'h00, "RLE_CONST_CFG");
        send_cmd0(8'h03); wait_rx(6);
        repeat (6)  @(posedge clk_sys);
        // Switch to 0x1234: commits 0x0000 (completes PREFILL=1), starts 0x1234 -> force triggers on constant 0x1234!
        @(negedge clk_sys); ch_in = 16'h1234;
        repeat (20) @(posedge clk_sys);
        @(negedge clk_sys); ch_in = 16'h5678;
        repeat (8)  @(posedge clk_sys);
        if (cap_state !== 3'd4) begin
            $display("FAIL [RLE_CONST_TRIG]: expected DONE(4), got %0d", cap_state);
            errors = errors + 1;
        end
        send_cmd0(8'h06);
        check_dump(1, 3, 1, "RLE_CONST_TRIG_DUMP");
        rv = {rbuf[11 + 1*4 + 1], rbuf[11 + 1*4]};
        if (rv !== 16'h1234) begin
            $display("FAIL [RLE_CONST_TRIG]: rec[1] val=0x%04h exp 0x1234", rv);
            errors = errors + 1;
        end else begin
            $display("PASS [RLE_CONST_TRIG]: Rule B split constant run at rec[1]=0x1234 OK");
        end

        // ---------------------------------------------------------------------
        // Test 9: EDGE_ANY (both falling and rising edges on CH0 in Raw dual-clk)
        // ---------------------------------------------------------------------
        ch_in = 16'h0001;
        send_cfg(16'd0, 8'h0C, 8'd0, 16'd8, 16'd2, 8'h00, "EDGE_ANY_FALL_CFG");
        send_cmd0(8'h03); wait_rx(6);
        repeat (6) @(posedge clk_sys);
        @(negedge clk_sys); ch_in = 16'h0000;
        repeat (12) @(posedge clk_sys);
        send_cmd0(8'h06);
        check_dump(0, 8, 2, "EDGE_ANY_FALL_DUMP");
        smp = {rbuf[11 + 2*2 + 1], rbuf[11 + 2*2]};
        if (smp !== 16'h0000) begin
            $display("FAIL [EDGE_ANY_FALL]: sample[2]=0x%04h exp 0x0000", smp);
            errors = errors + 1;
        end

        ch_in = 16'h0000;
        send_cfg(16'd0, 8'h0C, 8'd0, 16'd8, 16'd2, 8'h00, "EDGE_ANY_RISE_CFG");
        send_cmd0(8'h03); wait_rx(6);
        repeat (6) @(posedge clk_sys);
        @(negedge clk_sys); ch_in = 16'h0001;
        repeat (12) @(posedge clk_sys);
        send_cmd0(8'h06);
        check_dump(0, 8, 2, "EDGE_ANY_RISE_DUMP");
        smp = {rbuf[11 + 2*2 + 1], rbuf[11 + 2*2]};
        if (smp !== 16'h0001) begin
            $display("FAIL [EDGE_ANY_RISE]: sample[2]=0x%04h exp 0x0001", smp);
            errors = errors + 1;
        end else begin
            $display("PASS [EDGE_ANY_DUAL]: falling (0x0000) & rising (0x0001) both triggered OK");
        end

        if (errors == 0)
            $display("ALL DUALCLK CAPTURE TESTS PASSED");
        else
            $display("FAIL: tb_dualclk_capture finished with %0d errors", errors);
        $finish;
    end

endmodule
