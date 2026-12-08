// =============================================================================
// la_top.v — Top-Level 16-Channel 108 MS/s Logic Analyzer (Raw + RLE + ExtClk)
//   2:1 synchronous clock split: clk_sys (108 MHz capture) / clk_ctrl (54 MHz UART+ctrl)
//   Target: Sipeed Tang Nano 9K (GW1NR-LV9QN88PC6/I5)
//   Spec:   Docs/SPEC.md v1.2
// =============================================================================
module la_top #(
    parameter integer PLL_IDIV_SEL  = 0,       // /1 -> f_PFD = 27.000 MHz
    parameter integer PLL_FBDIV_SEL = 3,       // x4 -> clk_sys = 108.000 MHz
    parameter integer PLL_ODIV_SEL  = 8,       // f_VCO = 864.000 MHz
    parameter integer BASE_CLK_MHZ  = 108,
    parameter integer UART_BAUD_DIV = 59,      // 915,254 bps @ 54.000 MHz (-0.69%)
    parameter integer LOCK_CYCLES   = 54000,   // 2.0 ms @ 27 MHz
    parameter integer DEBOUNCE_CYC  = 1080000, // 10 ms @ 108 MHz
    parameter integer US10_DIV      = 540,     // 10 us @ 54.000 MHz
    parameter integer TIMEOUT_TICKS = 1000     // 10 ms parser resync timeout
)(
    input  wire        clk_27m,
    input  wire        rst_n,
    input  wire        btn_trig_n,
    input  wire [15:0] ch_in,
    input  wire        uart_rx,
    output wire        uart_tx,
    output wire        cal_1m,
    output wire        cal_15m,
    output wire [5:0]  led_n
);

    wire clk_sys;
    wire clk_ctrl;
    wire rst_sys;
    wire rst_ctrl;
    wire pll_locked;

    la_clock_reset #(
        .LOCK_STABLE_CYCLES (LOCK_CYCLES),
        .PLL_IDIV_SEL       (PLL_IDIV_SEL),
        .PLL_FBDIV_SEL      (PLL_FBDIV_SEL),
        .PLL_ODIV_SEL       (PLL_ODIV_SEL)
    ) u_clock_reset (
        .clk_27m    (clk_27m),
        .rst_n      (rst_n),
        .clk_sys    (clk_sys),
        .clk_ctrl   (clk_ctrl),
        .rst_sys    (rst_sys),
        .rst_ctrl   (rst_ctrl),
        .pll_locked (pll_locked)
    );

    wire s1_pressed;
    cal_gen #(
        .BASE_CLK_MHZ    (BASE_CLK_MHZ),
        .DEBOUNCE_CYCLES (DEBOUNCE_CYC)
    ) u_cal_gen (
        .clk_sys    (clk_sys),
        .rst_sys    (rst_sys),
        .btn_trig_n (btn_trig_n),
        .cal_1m     (cal_1m),
        .cal_15m    (cal_15m),
        .s1_pressed (s1_pressed)
    );

    // Configuration & control wires from proto_ctrl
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

    // Capture FSM status
    wire [2:0]  cap_state;
    wire        cap_active;
    wire        cap_triggered;
    wire        cap_rle_latched;
    wire [13:0] cap_oldest_ptr;
    wire [15:0] cap_entries;
    wire [15:0] cap_trig_offset;

    wire sampler_run = (cap_state == 3'd1) || (cap_state == 3'd2) || (cap_state == 3'd3);

    // Register quasi-static cfg_* inputs into clk_sys before sampler_16ch / trigger_unit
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

    wire [15:0] raw_sample_data;
    wire        raw_sample_valid;
    sampler_16ch u_sampler_16ch (
        .clk_sys      (clk_sys),
        .rst_sys      (rst_sys),
        .run          (sampler_run),
        .ext_clk_en   (cfg_ext_clk_en_sys),
        .sample_div   (cfg_sample_div_sys),
        .ch_in        (ch_in),
        .sample_data  (raw_sample_data),
        .sample_valid (raw_sample_valid)
    );

    // Synchronous clk_ctrl -> clk_sys 1-cycle pulse converter (1 clk_ctrl = 2 clk_sys)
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

    wire [15:0] trig_sample_data;
    wire        trig_sample_valid;
    wire        trig_sample_same;
    wire        trig_hit;
    trigger_unit u_trigger_unit (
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
        .sample_in      (raw_sample_data),
        .sample_valid   (raw_sample_valid),
        .sample_out     (trig_sample_data),
        .valid_out      (trig_sample_valid),
        .same_as_prev   (trig_sample_same),
        .trig_hit       (trig_hit)
    );

    wire [12:0] wr_row_addr;
    wire        we_lo;
    wire        we_hi;
    wire [15:0] wr_data_lo;
    wire [15:0] wr_data_hi;

    capture_engine u_capture_engine (
        .clk_sys           (clk_sys),
        .rst_sys           (rst_sys),
        .arm_pulse         (arm_pulse_sys),
        .abort_pulse       (abort_pulse_sys),
        .cfg_rle_en        (cfg_rle_en),
        .cfg_total_entries (cfg_total_entries),
        .cfg_pre_trig      (cfg_pre_trig),
        .sample_in         (trig_sample_data),
        .sample_valid      (trig_sample_valid),
        .sample_same       (trig_sample_same),
        .trig_hit          (trig_hit),
        .wr_row_addr       (wr_row_addr),
        .we_lo             (we_lo),
        .we_hi             (we_hi),
        .wr_data_lo        (wr_data_lo),
        .wr_data_hi        (wr_data_hi),
        .cap_state         (cap_state),
        .cap_active        (cap_active),
        .cap_triggered     (cap_triggered),
        .cap_rle_latched   (cap_rle_latched),
        .oldest_ptr        (cap_oldest_ptr),
        .captured_entries  (cap_entries),
        .trig_offset       (cap_trig_offset)
    );

    wire        bram_rd_en;
    wire [12:0] bram_rd_row;
    wire        bram_rd_lane;
    wire [15:0] bram_rd_data_lo;
    wire [15:0] bram_rd_data_hi;
    wire        bram_rd_valid;
    wire        bram_rd_lane_d1;

    capture_bram_32k u_capture_bram (
        .clk_sys        (clk_sys),
        .wr_row_addr    (wr_row_addr),
        .we_lo          (we_lo),
        .we_hi          (we_hi),
        .wr_data_lo     (wr_data_lo),
        .wr_data_hi     (wr_data_hi),
        .clk_rd         (clk_ctrl),
        .rst_rd         (rst_ctrl),
        .rd_en          (bram_rd_en),
        .rd_row_addr    (bram_rd_row),
        .rd_lane_sel    (bram_rd_lane),
        .rd_data_lo     (bram_rd_data_lo),
        .rd_data_hi     (bram_rd_data_hi),
        .rd_valid       (bram_rd_valid),
        .rd_lane_sel_d1 (bram_rd_lane_d1)
    );

    wire [7:0] rx_data;
    wire       rx_valid;
    uart_rx #(
        .BAUD_DIV (UART_BAUD_DIV)
    ) u_uart_rx (
        .clk_sys  (clk_ctrl),
        .rst_sys  (rst_ctrl),
        .rx_pin   (uart_rx),
        .rx_data  (rx_data),
        .rx_valid (rx_valid)
    );

    wire [7:0] tx_data;
    wire       tx_valid;
    wire       tx_ready;
    uart_tx #(
        .BAUD_DIV (UART_BAUD_DIV)
    ) u_uart_tx (
        .clk_sys  (clk_ctrl),
        .rst_sys  (rst_ctrl),
        .tx_data  (tx_data),
        .tx_valid (tx_valid),
        .tx_ready (tx_ready),
        .tx_pin   (uart_tx)
    );

    // Register capture status/metadata into clk_ctrl before proto_ctrl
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
        .BASE_CLK_MHZ  (BASE_CLK_MHZ),
        .US10_DIV      (US10_DIV),
        .TIMEOUT_TICKS (TIMEOUT_TICKS),
        .FW_MAJOR      (8'd1),
        .FW_MINOR      (8'd2),
        .FEATURE_FLAGS (8'h0B)
    ) u_proto_ctrl (
        .clk_sys           (clk_ctrl),
        .rst_sys           (rst_ctrl),
        .rx_data           (rx_data),
        .rx_valid          (rx_valid),
        .tx_data           (tx_data),
        .tx_valid          (tx_valid),
        .tx_ready          (tx_ready),
        .pll_locked        (pll_locked),
        .cap_state         (cap_state_ctrl),
        .cap_rle_en        (cap_rle_ctrl),
        .cap_triggered     (cap_triggered_ctrl),
        .cap_oldest_ptr    (cap_oldest_ptr_ctrl),
        .cap_entries       (cap_entries_ctrl),
        .cap_trig_offset   (cap_trig_offset_ctrl),
        .bram_rd_en        (bram_rd_en),
        .bram_rd_row       (bram_rd_row),
        .bram_rd_lane      (bram_rd_lane),
        .bram_rd_data_lo   (bram_rd_data_lo),
        .bram_rd_data_hi   (bram_rd_data_hi),
        .bram_rd_valid     (bram_rd_valid),
        .bram_rd_lane_d1   (bram_rd_lane_d1),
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

    // Visible ~55 ms LED pulse stretcher for UART activity (LED6, clk_ctrl domain)
    reg        uart_act_d1;
    reg [22:0] uart_led_cnt;
    always @(posedge clk_ctrl or posedge rst_ctrl) begin
        if (rst_ctrl) begin
            uart_act_d1  <= 1'b0;
            uart_led_cnt <= 23'd0;
        end else begin
            uart_act_d1 <= uart_activity;
            if (uart_act_d1)
                uart_led_cnt <= 23'd3000000;
            else if (uart_led_cnt != 23'd0)
                uart_led_cnt <= uart_led_cnt - 23'd1;
        end
    end

    // Active-low onboard LEDs per Docs/SPEC.md §3:
    //   led_n[0] = PLL_LOCKED
    //   led_n[1] = STATE_IDLE
    //   led_n[2] = STATE_PREFILL
    //   led_n[3] = STATE_ARMED
    //   led_n[4] = STATE_POSTFILL / STATE_DONE
    //   led_n[5] = UART_ACTIVE
    assign led_n[0] = ~pll_locked;
    assign led_n[1] = ~(cap_state == 3'd0);
    assign led_n[2] = ~(cap_state == 3'd1);
    assign led_n[3] = ~(cap_state == 3'd2);
    assign led_n[4] = ~((cap_state == 3'd3) || (cap_state == 3'd4));
    assign led_n[5] = ~(uart_led_cnt != 23'd0);

endmodule
