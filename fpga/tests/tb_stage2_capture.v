`timescale 1ns/1ps

module tb_stage2_capture;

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

    // Standalone CRC-16 golden vector check
    reg  [15:0] crc16_in_tb;
    reg  [7:0]  crc16_data_tb;
    wire [15:0] crc16_out_tb;
    crc16 u_crc16_tb (
        .crc_in  (crc16_in_tb),
        .data_in (crc16_data_tb),
        .crc_out (crc16_out_tb)
    );

    // Full Tier-1 datapath (excluding rPLL)
    wire [15:0] cfg_sample_div;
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
    wire [13:0] cap_oldest_ptr;
    wire [15:0] cap_entries;
    wire [15:0] cap_trig_offset;

    wire sampler_run = (cap_state == 3'd1) || (cap_state == 3'd2) || (cap_state == 3'd3);

    wire [15:0] raw_data;
    wire        raw_valid;
    sampler_16ch u_sampler (
        .clk_sys      (clk_sys),
        .rst_sys      (rst_sys),
        .run          (sampler_run),
        .ext_clk_en   (1'b0),
        .sample_div   (cfg_sample_div),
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
        .arm_pulse      (cmd_arm_pulse),
        .abort_pulse    (cmd_abort_pulse),
        .cap_active     (cap_active),
        .s1_pressed     (s1_pressed),
        .cfg_force_trig (cfg_force_trig),
        .cfg_edge_mode  (cfg_edge_mode),
        .cfg_trig_ch    (cfg_trig_ch),
        .cfg_trig_mask  (cfg_trig_mask),
        .cfg_trig_val   (cfg_trig_val),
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
        .arm_pulse         (cmd_arm_pulse),
        .abort_pulse       (cmd_abort_pulse),
        .cfg_rle_en        (1'b0),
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
        .cap_rle_latched   (),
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
        .clk_rd         (clk_sys),
        .rst_rd         (rst_sys),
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
        .clk_sys(clk_sys), .rst_sys(rst_sys), .rx_pin(uart_rx_pin),
        .rx_data(rx_data), .rx_valid(rx_valid)
    );
    uart_tx #(.BAUD_DIV(SIM_BAUD_DIV)) u_utx (
        .clk_sys(clk_sys), .rst_sys(rst_sys), .tx_data(tx_data),
        .tx_valid(tx_valid), .tx_ready(tx_ready), .tx_pin(uart_tx_pin)
    );

    proto_ctrl #(
        .BASE_CLK_MHZ  (120),
        .US10_DIV      (SIM_US10),
        .TIMEOUT_TICKS (SIM_TIMEOUT)
    ) u_proto (
        .clk_sys(clk_sys), .rst_sys(rst_sys),
        .rx_data(rx_data), .rx_valid(rx_valid),
        .tx_data(tx_data), .tx_valid(tx_valid), .tx_ready(tx_ready),
        .pll_locked(1'b1),
        .cap_state(cap_state), .cap_rle_en(1'b0), .cap_triggered(cap_triggered),
        .cap_oldest_ptr(cap_oldest_ptr), .cap_entries(cap_entries),
        .cap_trig_offset(cap_trig_offset),
        .bram_rd_en(rd_en), .bram_rd_row(rd_row), .bram_rd_lane(rd_lane),
        .bram_rd_data_lo(rd_lo), .bram_rd_data_hi(rd_hi),
        .bram_rd_valid(rd_valid), .bram_rd_lane_d1(rd_lane_d1),
        .cfg_sample_div(cfg_sample_div), .cfg_rle_en(), .cfg_ext_clk_en(),
        .cfg_force_trig(cfg_force_trig),
        .cfg_edge_mode(cfg_edge_mode), .cfg_trig_ch(cfg_trig_ch),
        .cfg_trig_mask(cfg_trig_mask), .cfg_trig_val(cfg_trig_val),
        .cfg_total_entries(cfg_total_entries), .cfg_pre_trig(cfg_pre_trig),
        .cmd_arm_pulse(cmd_arm_pulse), .cmd_abort_pulse(cmd_abort_pulse),
        .uart_activity(uart_activity)
    );

    // Host UART RX
    wire [7:0] host_rx_data;
    wire       host_rx_valid;
    uart_rx #(.BAUD_DIV(SIM_BAUD_DIV)) u_host_rx (
        .clk_sys(clk_sys), .rst_sys(rst_sys), .rx_pin(uart_tx_pin),
        .rx_data(host_rx_data), .rx_valid(host_rx_valid)
    );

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
        forever #4.167 clk_sys = ~clk_sys;
    end

    function [7:0] sw_crc8;
        input [7:0] c_in;
        input [7:0] d_in;
        integer k;
        reg [7:0] t;
        begin
            t = c_in ^ d_in;
            for (k = 0; k < 8; k = k + 1)
                t = t[7] ? ({t[6:0], 1'b0} ^ 8'h07) : {t[6:0], 1'b0};
            sw_crc8 = t;
        end
    endfunction

    function [15:0] sw_crc16;
        input [15:0] c_in;
        input [7:0]  d_in;
        integer k;
        reg [15:0] t;
        begin
            t = c_in ^ {d_in, 8'h00};
            for (k = 0; k < 8; k = k + 1)
                t = t[15] ? ({t[14:0], 1'b0} ^ 16'h1021) : {t[14:0], 1'b0};
            sw_crc16 = t;
        end
    endfunction

    task send_byte;
        input [7:0] b;
        integer bi;
        begin
            @(negedge clk_sys); uart_rx_pin = 1'b0;
            repeat (SIM_BAUD_DIV) @(posedge clk_sys);
            for (bi = 0; bi < 8; bi = bi + 1) begin
                @(negedge clk_sys); uart_rx_pin = b[bi];
                repeat (SIM_BAUD_DIV) @(posedge clk_sys);
            end
            @(negedge clk_sys); uart_rx_pin = 1'b1;
            repeat (SIM_BAUD_DIV) @(posedge clk_sys);
        end
    endtask

    task wait_rx;
        input integer n;
        integer g;
        begin
            g = 0;
            while (rcnt < n && g < 200000) begin
                @(posedge clk_sys);
                g = g + 1;
            end
            if (rcnt < n) begin
                $display("FAIL: timeout waiting for %0d bytes (got %0d)", n, rcnt);
                errors = errors + 1;
            end
            repeat (SIM_BAUD_DIV * 2) @(posedge clk_sys);
        end
    endtask

    task send_simple_cmd;
        input [7:0] cmd;
        reg [7:0] c;
        begin
            rcnt = 0;
            c = sw_crc8(sw_crc8(8'h00, cmd), 8'h00);
            send_byte(8'hAA); send_byte(8'h55);
            send_byte(cmd);   send_byte(8'h00); send_byte(c);
        end
    endtask

    task send_config;
        input [15:0] div;
        input [7:0]  flags;
        input [7:0]  tch;
        input [15:0] tmask;
        input [15:0] tval;
        input [15:0] n_ent;
        input [15:0] p_pre;
        input [7:0]  exp_ack;
        input [255:0] lbl;
        reg [7:0] c;
        begin
            rcnt = 0;
            c = 8'h00;
            c = sw_crc8(c, 8'h02); c = sw_crc8(c, 8'd15);
            c = sw_crc8(c, div[7:0]);   c = sw_crc8(c, div[15:8]);
            c = sw_crc8(c, flags);      c = sw_crc8(c, tch);
            c = sw_crc8(c, tmask[7:0]); c = sw_crc8(c, tmask[15:8]);
            c = sw_crc8(c, tval[7:0]);  c = sw_crc8(c, tval[15:8]);
            c = sw_crc8(c, 8'h00);      c = sw_crc8(c, 8'h00); // pw_thresh=0
            c = sw_crc8(c, n_ent[7:0]); c = sw_crc8(c, n_ent[15:8]);
            c = sw_crc8(c, p_pre[7:0]); c = sw_crc8(c, p_pre[15:8]);
            c = sw_crc8(c, 8'h00);
            send_byte(8'hAA); send_byte(8'h55);
            send_byte(8'h02); send_byte(8'd15);
            send_byte(div[7:0]);   send_byte(div[15:8]);
            send_byte(flags);      send_byte(tch);
            send_byte(tmask[7:0]); send_byte(tmask[15:8]);
            send_byte(tval[7:0]);  send_byte(tval[15:8]);
            send_byte(8'h00);      send_byte(8'h00);
            send_byte(n_ent[7:0]); send_byte(n_ent[15:8]);
            send_byte(p_pre[7:0]); send_byte(p_pre[15:8]);
            send_byte(8'h00);      send_byte(c);
            wait_rx(6);
            if (rbuf[2] !== 8'h82 || rbuf[4] !== exp_ack) begin
                $display("FAIL [%0s]: CMD_CONFIG ack=0x%02h exp=0x%02h", lbl, rbuf[4], exp_ack);
                errors = errors + 1;
            end else begin
                $display("PASS [%0s]: CMD_CONFIG ack=0x%02h", lbl, exp_ack);
            end
        end
    endtask

    task check_dump_crc16;
        input integer exp_n;
        input integer exp_p;
        input [255:0] lbl;
        integer total_bytes;
        integer idx;
        reg [15:0] c16;
        reg [15:0] rx_c16;
        reg [15:0] meta_n, meta_p;
        begin
            total_bytes = 3 + 8 + (exp_n * 2) + 2;
            wait_rx(total_bytes);
            if (rbuf[0] !== 8'hAA || rbuf[1] !== 8'h55 || rbuf[2] !== 8'h86) begin
                $display("FAIL [%0s]: bad RSP_DATA header %02h %02h %02h", lbl, rbuf[0], rbuf[1], rbuf[2]);
                errors = errors + 1;
            end else begin
                meta_n = {rbuf[6], rbuf[5]};
                meta_p = {rbuf[8], rbuf[7]};
                c16 = 16'hFFFF;
                for (idx = 2; idx < total_bytes - 2; idx = idx + 1)
                    c16 = sw_crc16(c16, rbuf[idx]);
                rx_c16 = {rbuf[total_bytes-1], rbuf[total_bytes-2]};
                if (meta_n !== exp_n[15:0] || meta_p !== exp_p[15:0] || c16 !== rx_c16) begin
                    $display("FAIL [%0s]: meta_n=%0d(exp %0d) meta_p=%0d(exp %0d) crc=%04h(exp %04h)",
                             lbl, meta_n, exp_n, meta_p, exp_p, rx_c16, c16);
                    errors = errors + 1;
                end else begin
                    $display("PASS [%0s]: RSP_DATA N=%0d P=%0d CRC16=0x%04h OK", lbl, meta_n, meta_p, c16);
                end
            end
        end
    endtask

    reg [15:0] c16_test;
    reg [15:0] word_got;
    integer    k;

    initial begin
        errors        = 0;
        rst_sys       = 1'b1;
        s1_pressed    = 1'b0;
        ch_in         = 16'h0000;
        uart_rx_pin   = 1'b1;
        crc16_in_tb   = 16'hFFFF;
        crc16_data_tb = 8'h00;

        // 1. Golden CRC-16-CCITT-FALSE ("123456789" -> 0x29B1)
        c16_test = 16'hFFFF;
        for (k = 0; k < 9; k = k + 1) begin
            crc16_in_tb   = c16_test;
            crc16_data_tb = 8'h31 + k[7:0];
            #1;
            c16_test = crc16_out_tb;
        end
        if (c16_test !== 16'h29B1) begin
            $display("FAIL: CRC16('123456789') = 0x%04h exp 0x29B1", c16_test);
            errors = errors + 1;
        end else begin
            $display("PASS: CRC16('123456789') = 0x29B1");
        end

        repeat (5) @(posedge clk_sys);
        @(negedge clk_sys); rst_sys = 1'b0;
        repeat (5) @(posedge clk_sys);

        // 2. CMD_CONFIG rejection tests (RLE N>8192, P > 0.9*N, N=0)
        send_config(16'd0, 8'h01, 8'd0, 16'd0, 16'd0, 16'd8193, 16'd0,  8'h01, "CFG_REJECT_RLE_N8193");
        send_config(16'd0, 8'h00, 8'd0, 16'd0, 16'd0, 16'd100, 16'd91, 8'h01, "CFG_REJECT_P91");
        send_config(16'd0, 8'h00, 8'd0, 16'd0, 16'd0, 16'd0,  16'd0,  8'h01, "CFG_REJECT_N0");

        // 3. Case A: N=1, P=0, Q=0, Rising Edge on CH3 (flags=0x04 -> edge=RISE)
        ch_in = 16'h0000;
        send_config(16'd0, 8'h04, 8'd3, 16'h0000, 16'h0000, 16'd1, 16'd0, 8'h00, "CASE_A_N1_P0");
        send_simple_cmd(8'h03); // ARM
        wait_rx(6);
        repeat (6) @(posedge clk_sys);
        @(negedge clk_sys); ch_in = 16'hBEE8; // CH3 rises 0->1!
        repeat (10) @(posedge clk_sys);
        if (cap_state !== 3'd4) begin
            $display("FAIL [CASE_A]: cap_state=%0d exp 4 (DONE)", cap_state);
            errors = errors + 1;
        end
        send_simple_cmd(8'h06); // READ_DATA
        check_dump_crc16(1, 0, "CASE_A_DUMP");
        word_got = {rbuf[12], rbuf[11]};
        if (word_got !== 16'hBEE8) begin
            $display("FAIL [CASE_A]: sample=0x%04h exp 0xBEE8", word_got);
            errors = errors + 1;
        end else $display("PASS [CASE_A]: N=1 trigger sample=0xBEE8 exact");

        // Verify READ_DATA retry in S_DONE returns identical data
        send_simple_cmd(8'h06);
        check_dump_crc16(1, 0, "CASE_A_RETRY");

        // 4. Case B: N=10, P=9, Q=0 (I2C START: CH0 falling while CH1==1, flags=0x08)
        ch_in = 16'h0003; // SDA=1, SCL=1
        send_config(16'd0, 8'h08, 8'd0, 16'h0002, 16'h0002, 16'd10, 16'd9, 8'h00, "CASE_B_Q0_I2C");
        send_simple_cmd(8'h03); // ARM
        wait_rx(6);
        // Feed 12 pre-trigger samples with unique upper bits while SDA=1, SCL=1
        for (k = 0; k < 12; k = k + 1) begin
            @(negedge clk_sys); ch_in = {k[11:0], 4'b0011};
            @(posedge clk_sys);
        end
        // Trigger sample: SDA falls 1->0 while SCL=1 (value = 0x5552)
        @(negedge clk_sys); ch_in = 16'h5552;
        @(posedge clk_sys);
        @(negedge clk_sys); ch_in = 16'h9999; // post-trigger noise (must NOT overwrite since Q=0)
        repeat (10) @(posedge clk_sys);
        if (cap_state !== 3'd4) begin
            $display("FAIL [CASE_B]: cap_state=%0d exp 4 (DONE)", cap_state);
            errors = errors + 1;
        end
        send_simple_cmd(8'h06);
        check_dump_crc16(10, 9, "CASE_B_DUMP");
        word_got = {rbuf[11 + 9*2 + 1], rbuf[11 + 9*2]};
        if (word_got !== 16'h5552) begin
            $display("FAIL [CASE_B]: trig sample[9]=0x%04h exp 0x5552", word_got);
            errors = errors + 1;
        end else $display("PASS [CASE_B]: Q=0 I2C START sample[9]=0x5552 exact");

        // 5. Case C: S1 Force-Trigger pressed DURING S_PREFILL (N=16, P=5, Q=10, div=3)
        ch_in = 16'h1111;
        send_config(16'd3, 8'h00, 8'd0, 16'h0000, 16'h0000, 16'd16, 16'd5, 8'h00, "CASE_C_S1_PREFILL");
        send_simple_cmd(8'h03); // ARM (Wait-for-Force mode!)
        // Press S1 immediately while still in S_PREFILL
        repeat (5) @(posedge clk_sys);
        @(negedge clk_sys); s1_pressed = 1'b1;
        @(posedge clk_sys);
        @(negedge clk_sys); s1_pressed = 1'b0;
        wait_rx(6); // finish reading ARM ACK
        repeat (100) @(posedge clk_sys);
        if (cap_state !== 3'd4) begin
            $display("FAIL [CASE_C]: S1 during PREFILL did not complete capture (state=%0d)", cap_state);
            errors = errors + 1;
        end
        send_simple_cmd(8'h06);
        check_dump_crc16(16, 5, "CASE_C_DUMP");

        // 6. Case D: Full Physical Ring Wrap across 16383 -> 0 (N=20, P=6, Q=13)
        // Trigger on exact pattern 0x4004 (mask=0xFFFF, val=0x4004, EDGE_NONE)
        ch_in = 16'h0000;
        send_config(16'd0, 8'h00, 8'd0, 16'hFFFF, 16'h4004, 16'd20, 16'd6, 8'h00, "CASE_D_RING_WRAP");
        send_simple_cmd(8'h03); // ARM
        wait_rx(6);
        // Stream 16,420 consecutive values 0x0000..0x4023 (wraps 16384-deep BSRAM!)
        for (k = 0; k < 16420; k = k + 1) begin
            @(negedge clk_sys);
            ch_in = k[15:0];
            @(posedge clk_sys);
        end
        repeat (10) @(posedge clk_sys);
        if (cap_state !== 3'd4) begin
            $display("FAIL [CASE_D]: ring wrap did not reach DONE (state=%0d)", cap_state);
            errors = errors + 1;
        end
        send_simple_cmd(8'h06);
        check_dump_crc16(20, 6, "CASE_D_WRAP_DUMP");
        // Verify all 20 returned 16-bit samples are consecutive 0x3FFE .. 0x4011
        for (k = 0; k < 20; k = k + 1) begin
            word_got = {rbuf[11 + k*2 + 1], rbuf[11 + k*2]};
            if (word_got !== (16'h3FFE + k[15:0])) begin
                $display("FAIL [CASE_D]: idx=%0d got=0x%04h exp=0x%04h", k, word_got, 16'h3FFE + k[15:0]);
                errors = errors + 1;
            end
        end
        if (errors == 0)
            $display("PASS [CASE_D]: all 20 samples across 16383->0 ring wrap bit-exact!");

        if (errors == 0) begin
            $display("ALL STAGE2 CAPTURE TESTS PASSED");
        end else begin
            $display("FAIL: tb_stage2_capture finished with %0d errors", errors);
        end
        $finish;
    end

endmodule
