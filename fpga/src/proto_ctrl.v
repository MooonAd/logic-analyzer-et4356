// =============================================================================
// proto_ctrl.v — Full Tier-1 Binary Protocol & BSRAM Streamer (Docs/SPEC.md v1.1)
//   Commands: 0x01 PING, 0x02 CONFIG, 0x03 ARM, 0x04 ABORT, 0x05 STATUS, 0x06 READ_DATA
//   Short Replies: 0x81..0x85, 0xFF RSP_ERROR (CRC-8 poly=0x07)
//   Bulk Dump: 0x86 RSP_DATA (META 8B + N*2B Raw LE + CRC-16-CCITT-FALSE LE)
// =============================================================================
module proto_ctrl #(
    parameter integer BASE_CLK_MHZ   = 120,
    parameter integer US10_DIV       = 1200,  // 10 us @ 120 MHz
    parameter integer TIMEOUT_TICKS  = 1000,  // 1000 * 10 us = 10 ms
    parameter [7:0]   FW_MAJOR       = 8'd1,
    parameter [7:0]   FW_MINOR       = 8'd2,
    parameter [7:0]   FEATURE_FLAGS  = 8'h0B  // b0=Raw, b1=RLE, b3=ExtClk
)(
    input  wire        clk_sys,
    input  wire        rst_sys,

    // UART interface
    input  wire [7:0]  rx_data,
    input  wire        rx_valid,
    output reg  [7:0]  tx_data,
    output reg         tx_valid,
    input  wire        tx_ready,

    // Capture status & metadata inputs
    input  wire        pll_locked,
    input  wire [2:0]  cap_state,
    input  wire        cap_rle_en,
    input  wire        cap_triggered,
    input  wire [13:0] cap_oldest_ptr,
    input  wire [15:0] cap_entries,
    input  wire [15:0] cap_trig_offset,

    // BSRAM read port (driven ONLY while dumping from S_DONE)
    output reg         bram_rd_en,
    output reg  [12:0] bram_rd_row,
    output reg         bram_rd_lane,
    input  wire [15:0] bram_rd_data_lo,
    input  wire [15:0] bram_rd_data_hi,
    input  wire        bram_rd_valid,
    input  wire        bram_rd_lane_d1,

    // Latched configuration outputs
    output reg  [15:0] cfg_sample_div,
    output reg         cfg_rle_en,
    output reg         cfg_ext_clk_en,
    output reg         cfg_force_trig,
    output reg  [1:0]  cfg_edge_mode,
    output reg  [3:0]  cfg_trig_ch,
    output reg  [15:0] cfg_trig_mask,
    output reg  [15:0] cfg_trig_val,
    output reg  [14:0] cfg_total_entries,
    output reg  [14:0] cfg_pre_trig,

    // Control pulses out
    output reg         cmd_arm_pulse,
    output reg         cmd_abort_pulse,
    output wire        uart_activity
);

    // Capture states (must match capture_engine.v)
    localparam [2:0] CAP_IDLE = 3'd0;
    localparam [2:0] CAP_DONE = 3'd4;

    // Command codes
    localparam [7:0] CMD_PING      = 8'h01;
    localparam [7:0] CMD_CONFIG    = 8'h02;
    localparam [7:0] CMD_ARM       = 8'h03;
    localparam [7:0] CMD_ABORT     = 8'h04;
    localparam [7:0] CMD_STATUS    = 8'h05;
    localparam [7:0] CMD_READ_DATA = 8'h06;

    // Response codes
    localparam [7:0] RSP_PING       = 8'h81;
    localparam [7:0] RSP_CONFIG_ACK = 8'h82;
    localparam [7:0] RSP_ARM_ACK    = 8'h83;
    localparam [7:0] RSP_ABORT_ACK  = 8'h84;
    localparam [7:0] RSP_STATUS     = 8'h85;
    localparam [7:0] RSP_DATA       = 8'h86;
    localparam [7:0] RSP_ERROR      = 8'hFF;

    // Error / status codes
    localparam [7:0] ERR_OK          = 8'h00;
    localparam [7:0] ERR_BAD_PARAM   = 8'h01;
    localparam [7:0] ERR_BUSY        = 8'h02;
    localparam [7:0] ERR_NOT_READY   = 8'h03;
    localparam [7:0] ERR_UNKNOWN_CMD = 8'hFD;
    localparam [7:0] ERR_CRC         = 8'hFE;

    // -------------------------------------------------------------------------
    // RX Frame Parser with 2-Stage Prescaled 10 ms Timeout (>150 MHz Fmax)
    // -------------------------------------------------------------------------
    localparam [2:0] RX_WAIT_AA = 3'd0;
    localparam [2:0] RX_WAIT_55 = 3'd1;
    localparam [2:0] RX_CMD     = 3'd2;
    localparam [2:0] RX_LEN     = 3'd3;
    localparam [2:0] RX_PAYLOAD = 3'd4;
    localparam [2:0] RX_CRC     = 3'd5;

    reg [2:0]  rx_state;
    reg [11:0] us10_cnt;
    reg [10:0] ms10_cnt;
    reg [7:0]  rx_cmd;
    reg [7:0]  rx_len;
    reg [4:0]  rx_idx;
    reg [7:0]  rx_crc;

    // Explicit payload registers (avoids single-port RAM inference on CMD_CONFIG)
    reg [7:0]  pb0,  pb1,  pb2,  pb3,  pb4,  pb5,  pb6,  pb7;
    reg [7:0]  pb8,  pb9,  pb10, pb11, pb12, pb13, pb14;

    // Local registered RX input stage (breaks long u_uart_rx -> proto_ctrl fanout)
    reg                         rx_valid_r;
    (* syn_preserve = 1 *) reg [7:0] rx_data_fsm;
    (* syn_preserve = 1 *) reg [7:0] rx_data_pb;
    reg                         rx_is_aa_r;
    reg                         rx_is_55_r;
    reg                         rx_is_zero_r;
    reg                         rx_le_15_r;

    wire [7:0] rx_crc_next;
    crc8 u_rx_crc8 (
        .crc_in  (rx_crc),
        .data_in (rx_data_fsm),
        .crc_out (rx_crc_next)
    );

    reg        cmd_fire;
    reg [7:0]  cmd_fire_code;
    reg [7:0]  cmd_fire_len;
    reg        cmd_fire_crc_err;

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            rx_state         <= RX_WAIT_AA;
            us10_cnt         <= US10_DIV - 2;
            ms10_cnt         <= TIMEOUT_TICKS - 2;
            rx_cmd           <= 8'h00;
            rx_len           <= 8'h00;
            rx_idx           <= 5'd0;
            rx_crc           <= 8'h00;
            rx_valid_r       <= 1'b0;
            rx_data_fsm      <= 8'h00;
            rx_data_pb       <= 8'h00;
            rx_is_aa_r       <= 1'b0;
            rx_is_55_r       <= 1'b0;
            rx_is_zero_r     <= 1'b0;
            rx_le_15_r       <= 1'b0;
            cmd_fire         <= 1'b0;
            cmd_fire_code    <= 8'h00;
            cmd_fire_len     <= 8'h00;
            cmd_fire_crc_err <= 1'b0;
            pb0 <= 8'd0; pb1 <= 8'd0; pb2 <= 8'd0; pb3 <= 8'd0; pb4 <= 8'd0;
            pb5 <= 8'd0; pb6 <= 8'd0; pb7 <= 8'd0; pb8 <= 8'd0; pb9 <= 8'd0;
            pb10 <= 8'd0; pb11 <= 8'd0; pb12 <= 8'd0; pb13 <= 8'd0; pb14 <= 8'd0;
        end else begin
            cmd_fire     <= 1'b0;
            rx_valid_r   <= rx_valid;
            rx_data_fsm  <= rx_data;
            rx_data_pb   <= rx_data;
            rx_is_aa_r   <= (rx_data == 8'hAA);
            rx_is_55_r   <= (rx_data == 8'h55);
            rx_is_zero_r <= (rx_data == 8'd0);
            rx_le_15_r   <= (rx_data <= 8'd15);

            if (rx_valid_r) begin
                us10_cnt <= US10_DIV - 2;
                ms10_cnt <= TIMEOUT_TICKS - 2;

                case (rx_state)
                    RX_WAIT_AA: begin
                        if (rx_is_aa_r)
                            rx_state <= RX_WAIT_55;
                    end

                    RX_WAIT_55: begin
                        if (rx_is_55_r) begin
                            rx_state <= RX_CMD;
                            rx_crc   <= 8'h00;
                        end else if (rx_is_aa_r) begin
                            rx_state <= RX_WAIT_55;
                        end else begin
                            rx_state <= RX_WAIT_AA;
                        end
                    end

                    RX_CMD: begin
                        rx_cmd   <= rx_data_fsm;
                        rx_crc   <= rx_crc_next;
                        rx_state <= RX_LEN;
                    end

                    RX_LEN: begin
                        rx_len <= rx_data_fsm;
                        rx_crc <= rx_crc_next;
                        rx_idx <= 5'd0;
                        if (rx_is_zero_r) begin
                            rx_state <= RX_CRC;
                        end else if (rx_le_15_r) begin
                            rx_state <= RX_PAYLOAD;
                        end else begin
                            rx_state         <= RX_WAIT_AA;
                            cmd_fire         <= 1'b1;
                            cmd_fire_code    <= rx_cmd;
                            cmd_fire_len     <= rx_data_fsm;
                            cmd_fire_crc_err <= 1'b0;
                        end
                    end

                    RX_PAYLOAD: begin
                        case (rx_idx[3:0])
                            4'd0:  pb0  <= rx_data_pb;
                            4'd1:  pb1  <= rx_data_pb;
                            4'd2:  pb2  <= rx_data_pb;
                            4'd3:  pb3  <= rx_data_pb;
                            4'd4:  pb4  <= rx_data_pb;
                            4'd5:  pb5  <= rx_data_pb;
                            4'd6:  pb6  <= rx_data_pb;
                            4'd7:  pb7  <= rx_data_pb;
                            4'd8:  pb8  <= rx_data_pb;
                            4'd9:  pb9  <= rx_data_pb;
                            4'd10: pb10 <= rx_data_pb;
                            4'd11: pb11 <= rx_data_pb;
                            4'd12: pb12 <= rx_data_pb;
                            4'd13: pb13 <= rx_data_pb;
                            4'd14: pb14 <= rx_data_pb;
                            default: ;
                        endcase
                        rx_crc <= rx_crc_next;
                        if (rx_idx + 5'd1 >= rx_len[4:0])
                            rx_state <= RX_CRC;
                        else
                            rx_idx <= rx_idx + 5'd1;
                    end

                    RX_CRC: begin
                        rx_state         <= RX_WAIT_AA;
                        cmd_fire         <= 1'b1;
                        cmd_fire_code    <= rx_cmd;
                        cmd_fire_len     <= rx_len;
                        cmd_fire_crc_err <= (rx_crc != rx_data_fsm);
                    end

                    default: rx_state <= RX_WAIT_AA;
                endcase
            end else if (rx_state != RX_WAIT_AA) begin
                if (us10_cnt[11]) begin
                    us10_cnt <= US10_DIV - 2;
                    if (ms10_cnt[10]) begin
                        rx_state <= RX_WAIT_AA;
                        ms10_cnt <= TIMEOUT_TICKS - 2;
                    end else begin
                        ms10_cnt <= ms10_cnt - 11'd1;
                    end
                end else begin
                    us10_cnt <= us10_cnt - 12'd1;
                end
            end else begin
                us10_cnt <= US10_DIV - 2;
                ms10_cnt <= TIMEOUT_TICKS - 2;
            end
        end
    end

    // -------------------------------------------------------------------------
    // CMD_CONFIG Parameter Validation (2-stage registered while RX_CRC arrives)
    //   pb0..pb14 are stable for ~1300 clocks before cmd_fire -> zero timing impact
    // -------------------------------------------------------------------------
    wire [15:0] cand_n = {pb11, pb10};
    wire [15:0] cand_p = {pb13, pb12};
    wire        cand_rle_en = pb2[0];
    wire [1:0]  cand_pw_mod = pb2[5:4];
    wire [7:0]  cand_ch     = pb3;

    reg [19:0]  ten_p_r;
    reg [19:0]  nine_n_r;
    reg         cfg_basic_ok_r;
    reg         cfg_params_ok_r;

    reg         cap_idle_or_done_r;
    reg         cap_ready_dump_r;

    wire [15:0] cand_max_n = cand_rle_en ? 16'd8192 : 16'd16384;

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            ten_p_r            <= 20'd0;
            nine_n_r           <= 20'd0;
            cfg_basic_ok_r     <= 1'b0;
            cfg_params_ok_r    <= 1'b0;
            cap_idle_or_done_r <= 1'b1;
            cap_ready_dump_r   <= 1'b0;
        end else begin
            ten_p_r            <= {1'b0, cand_p, 3'b000} + {3'b000, cand_p, 1'b0};
            nine_n_r           <= {1'b0, cand_n, 3'b000} + {4'b0000, cand_n};
            cfg_basic_ok_r     <= (cand_pw_mod == 2'b00) &&
                                  (cand_ch < 8'd16) &&
                                  (cand_n >= 16'd1) &&
                                  (cand_n <= cand_max_n) &&
                                  (cand_p < cand_n);
            cfg_params_ok_r    <= cfg_basic_ok_r && (ten_p_r <= nine_n_r);
            cap_idle_or_done_r <= (cap_state == CAP_IDLE) || (cap_state == CAP_DONE);
            cap_ready_dump_r   <= (cap_state == CAP_DONE) && (cap_entries != 16'd0);
        end
    end

    wire cfg_params_ok = cfg_params_ok_r;
    wire cap_idle_or_done = cap_idle_or_done_r;

    // -------------------------------------------------------------------------
    // TX Reply & Bulk 0x86 BSRAM Streamer
    // -------------------------------------------------------------------------
    localparam [3:0] TX_IDLE        = 4'd0;
    localparam [3:0] TX_SEND_AA     = 4'd1;
    localparam [3:0] TX_SEND_55     = 4'd2;
    localparam [3:0] TX_SEND_RSP    = 4'd3;
    localparam [3:0] TX_SEND_LEN    = 4'd4;
    localparam [3:0] TX_SEND_PAY    = 4'd5;
    localparam [3:0] TX_SEND_CRC8   = 4'd6;
    // Bulk 0x86 RSP_DATA states
    localparam [3:0] TX_DUMP_AA     = 4'd7;
    localparam [3:0] TX_DUMP_55     = 4'd8;
    localparam [3:0] TX_DUMP_RSP    = 4'd9;
    localparam [3:0] TX_DUMP_META   = 4'd10;
    localparam [3:0] TX_DUMP_RD     = 4'd11;
    localparam [3:0] TX_DUMP_WAIT   = 4'd12;
    localparam [3:0] TX_DUMP_LO     = 4'd13;
    localparam [3:0] TX_DUMP_HI     = 4'd14;
    localparam [3:0] TX_DUMP_CRC16  = 4'd15;

    (* syn_encoding = "onehot" *) reg [3:0] tx_state;
    reg [7:0]  tx_rsp_code;
    reg [3:0]  tx_pay_len;
    reg [3:0]  tx_pay_idx;
    reg [7:0]  tx_pay_buf [0:7];

    // CRC-8 & CRC-16 update 1 cycle after tx_data is registered
    reg [7:0]  tx_crc8;
    reg        tx_crc8_en;
    wire [7:0] tx_crc8_next;
    crc8 u_tx_crc8 (
        .crc_in  (tx_crc8),
        .data_in (tx_data),
        .crc_out (tx_crc8_next)
    );

    reg [15:0]  tx_crc16;
    reg         tx_crc16_en;
    wire [15:0] tx_crc16_next;
    crc16 u_tx_crc16 (
        .crc_in  (tx_crc16),
        .data_in (tx_data),
        .crc_out (tx_crc16_next)
    );

    // -------------------------------------------------------------------------
    // Stage-1 Registered Command Pre-Decode (breaks cmd_fire_code -> tx_state)
    // -------------------------------------------------------------------------
    reg       disp_fire;
    reg [7:0] disp_code;
    reg       disp_crc_err;
    reg       disp_len_gt15;
    reg       disp_len_eq0;
    reg       disp_len_eq15;
    reg       disp_is_ping;
    reg       disp_is_cfg;
    reg       disp_is_arm;
    reg       disp_is_abort;
    reg       disp_is_status;
    reg       disp_is_read;

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            disp_fire      <= 1'b0;
            disp_code      <= 8'h00;
            disp_crc_err   <= 1'b0;
            disp_len_gt15  <= 1'b0;
            disp_len_eq0   <= 1'b0;
            disp_len_eq15  <= 1'b0;
            disp_is_ping   <= 1'b0;
            disp_is_cfg    <= 1'b0;
            disp_is_arm    <= 1'b0;
            disp_is_abort  <= 1'b0;
            disp_is_status <= 1'b0;
            disp_is_read   <= 1'b0;
        end else begin
            disp_fire      <= cmd_fire;
            disp_code      <= cmd_fire_code;
            disp_crc_err   <= cmd_fire_crc_err;
            disp_len_gt15  <= (cmd_fire_len > 8'd15);
            disp_len_eq0   <= (cmd_fire_len == 8'd0);
            disp_len_eq15  <= (cmd_fire_len == 8'd15);
            disp_is_ping   <= (cmd_fire_code == CMD_PING);
            disp_is_cfg    <= (cmd_fire_code == CMD_CONFIG);
            disp_is_arm    <= (cmd_fire_code == CMD_ARM);
            disp_is_abort  <= (cmd_fire_code == CMD_ABORT);
            disp_is_status <= (cmd_fire_code == CMD_STATUS);
            disp_is_read   <= (cmd_fire_code == CMD_READ_DATA);
        end
    end

    // Dump bookkeeping
    reg [13:0] dump_ptr;
    reg [15:0] dump_rem;
    reg [15:0] dump_word;
    reg [15:0] dump_cnt;
    reg [1:0]  dump_byte_idx;
    reg        dump_rle_mode;
    reg        dump_crc_hi;

    // Registered TX ready-to-launch flag: breaks tx_valid -> tx_data/tx_crc16 loop!
    reg        tx_can_send;
    // Decoupled CMD_CONFIG apply pulse: breaks tx_state -> cfg_* high fanout!
    reg        cfg_apply_r;
    reg [7:0]  tx_pay_data_r;
    reg        tx_pay_last_r;
    reg        tx_meta_last_r;

    // UART launches are at least three clocks apart. Prepare the payload
    // mux and terminal-index compare between launches, rather than routing
    // an indexed buffer mux / add / compare through the serializer FSM.
    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            tx_pay_data_r  <= 8'd0;
            tx_pay_last_r  <= 1'b0;
            tx_meta_last_r <= 1'b0;
        end else begin
            tx_pay_data_r  <= tx_pay_buf[tx_pay_idx[2:0]];
            tx_pay_last_r  <= (tx_pay_idx + 4'd1 >= tx_pay_len);
            tx_meta_last_r <= (tx_pay_idx == 4'd7);
        end
    end

    assign uart_activity = rx_valid || rx_valid_r || (tx_state != TX_IDLE);

    // Independent config register latch (isolated from tx_state fanout)
    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            cfg_sample_div    <= 16'd0;
            cfg_rle_en        <= 1'b0;
            cfg_ext_clk_en    <= 1'b0;
            cfg_force_trig    <= 1'b1;
            cfg_edge_mode     <= 2'd0;
            cfg_trig_ch       <= 4'd0;
            cfg_trig_mask     <= 16'h0000;
            cfg_trig_val      <= 16'h0000;
            cfg_total_entries <= 15'd1024;
            cfg_pre_trig      <= 15'd0;
        end else if (cfg_apply_r) begin
            cfg_sample_div    <= {pb1, pb0};
            cfg_rle_en        <= pb2[0];
            cfg_force_trig    <= pb2[1];
            cfg_edge_mode     <= pb2[3:2];
            cfg_ext_clk_en    <= pb2[7];
            cfg_trig_ch       <= pb3[3:0];
            cfg_trig_mask     <= {pb5, pb4};
            cfg_trig_val      <= {pb7, pb6};
            cfg_total_entries <= cand_n[14:0];
            cfg_pre_trig      <= cand_p[14:0];
        end
    end

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            tx_state        <= TX_IDLE;
            tx_data         <= 8'h00;
            tx_valid        <= 1'b0;
            tx_can_send     <= 1'b0;
            cfg_apply_r     <= 1'b0;
            tx_rsp_code     <= 8'h00;
            tx_pay_len      <= 4'd0;
            tx_pay_idx      <= 4'd0;
            tx_crc8         <= 8'h00;
            tx_crc8_en      <= 1'b0;
            tx_crc16        <= 16'hFFFF;
            tx_crc16_en     <= 1'b0;
            bram_rd_en      <= 1'b0;
            bram_rd_row     <= 13'd0;
            bram_rd_lane    <= 1'b0;
            dump_ptr        <= 14'd0;
            dump_rem        <= 16'd0;
            dump_word       <= 16'h0000;
            dump_cnt        <= 16'h0000;
            dump_byte_idx   <= 2'd0;
            dump_rle_mode   <= 1'b0;
            dump_crc_hi     <= 1'b0;
            cmd_arm_pulse   <= 1'b0;
            cmd_abort_pulse <= 1'b0;
        end else begin
            tx_valid        <= 1'b0;
            tx_can_send     <= tx_ready && !tx_valid && !tx_can_send;
            cfg_apply_r     <= 1'b0;
            tx_crc8_en      <= 1'b0;
            tx_crc16_en     <= 1'b0;
            bram_rd_en      <= 1'b0;
            cmd_arm_pulse   <= 1'b0;
            cmd_abort_pulse <= 1'b0;

            if (tx_crc8_en)
                tx_crc8 <= tx_crc8_next;
            if (tx_crc16_en)
                tx_crc16 <= tx_crc16_next;

            case (tx_state)
                TX_IDLE: begin
                    if (disp_fire) begin
                        if (disp_crc_err) begin
                            tx_state      <= TX_SEND_AA;
                            tx_rsp_code   <= RSP_ERROR;
                            tx_pay_len    <= 4'd2;
                            tx_pay_buf[0] <= disp_code;
                            tx_pay_buf[1] <= ERR_CRC;
                        end else if (disp_len_gt15) begin
                            tx_state      <= TX_SEND_AA;
                            tx_rsp_code   <= RSP_ERROR;
                            tx_pay_len    <= 4'd2;
                            tx_pay_buf[0] <= disp_code;
                            tx_pay_buf[1] <= ERR_BAD_PARAM;
                        end else if (disp_is_ping) begin
                            tx_state <= TX_SEND_AA;
                            if (disp_len_eq0) begin
                                tx_rsp_code   <= RSP_PING;
                                tx_pay_len    <= 4'd8;
                                tx_pay_buf[0] <= 8'h4C; // 'L'
                                tx_pay_buf[1] <= 8'h41; // 'A'
                                tx_pay_buf[2] <= 8'h31; // '1'
                                tx_pay_buf[3] <= 8'h36; // '6'
                                tx_pay_buf[4] <= FW_MAJOR;
                                tx_pay_buf[5] <= FW_MINOR;
                                tx_pay_buf[6] <= BASE_CLK_MHZ[7:0];
                                tx_pay_buf[7] <= FEATURE_FLAGS;
                            end else begin
                                tx_rsp_code   <= RSP_ERROR;
                                tx_pay_len    <= 4'd2;
                                tx_pay_buf[0] <= CMD_PING;
                                tx_pay_buf[1] <= ERR_BAD_PARAM;
                            end
                        end else if (disp_is_cfg) begin
                            tx_state    <= TX_SEND_AA;
                            tx_rsp_code <= RSP_CONFIG_ACK;
                            tx_pay_len  <= 4'd1;
                            if (!disp_len_eq15) begin
                                tx_pay_buf[0] <= ERR_BAD_PARAM;
                            end else if (!cap_idle_or_done) begin
                                tx_pay_buf[0] <= ERR_BUSY;
                            end else if (!cfg_params_ok) begin
                                tx_pay_buf[0] <= ERR_BAD_PARAM;
                            end else begin
                                cfg_apply_r   <= 1'b1;
                                tx_pay_buf[0] <= ERR_OK;
                            end
                        end else if (disp_is_arm) begin
                            tx_state    <= TX_SEND_AA;
                            tx_rsp_code <= RSP_ARM_ACK;
                            tx_pay_len  <= 4'd1;
                            if (!disp_len_eq0) begin
                                tx_pay_buf[0] <= ERR_BAD_PARAM;
                            end else if (!cap_idle_or_done) begin
                                tx_pay_buf[0] <= ERR_BUSY;
                            end else begin
                                cmd_arm_pulse <= 1'b1;
                                tx_pay_buf[0] <= ERR_OK;
                            end
                        end else if (disp_is_abort) begin
                            tx_state <= TX_SEND_AA;
                            if (disp_len_eq0) begin
                                cmd_abort_pulse <= 1'b1;
                                tx_rsp_code     <= RSP_ABORT_ACK;
                                tx_pay_len      <= 4'd1;
                                tx_pay_buf[0]   <= ERR_OK;
                            end else begin
                                tx_rsp_code   <= RSP_ERROR;
                                tx_pay_len    <= 4'd2;
                                tx_pay_buf[0] <= CMD_ABORT;
                                tx_pay_buf[1] <= ERR_BAD_PARAM;
                            end
                        end else if (disp_is_status) begin
                            tx_state <= TX_SEND_AA;
                            if (disp_len_eq0) begin
                                tx_rsp_code   <= RSP_STATUS;
                                tx_pay_len    <= 4'd6;
                                tx_pay_buf[0] <= {5'd0, cap_state};
                                tx_pay_buf[1] <= {5'd0, cap_triggered, cap_rle_en, pll_locked};
                                tx_pay_buf[2] <= cap_entries[7:0];
                                tx_pay_buf[3] <= cap_entries[15:8];
                                tx_pay_buf[4] <= cap_trig_offset[7:0];
                                tx_pay_buf[5] <= cap_trig_offset[15:8];
                            end else begin
                                tx_rsp_code   <= RSP_ERROR;
                                tx_pay_len    <= 4'd2;
                                tx_pay_buf[0] <= CMD_STATUS;
                                tx_pay_buf[1] <= ERR_BAD_PARAM;
                            end
                        end else if (disp_is_read) begin
                            if (!disp_len_eq0) begin
                                tx_state      <= TX_SEND_AA;
                                tx_rsp_code   <= RSP_ERROR;
                                tx_pay_len    <= 4'd2;
                                tx_pay_buf[0] <= CMD_READ_DATA;
                                tx_pay_buf[1] <= ERR_BAD_PARAM;
                            end else if (!cap_ready_dump_r) begin
                                tx_state      <= TX_SEND_AA;
                                tx_rsp_code   <= RSP_ERROR;
                                tx_pay_len    <= 4'd2;
                                tx_pay_buf[0] <= CMD_READ_DATA;
                                tx_pay_buf[1] <= ERR_NOT_READY;
                            end else begin
                                tx_pay_buf[0] <= {7'd0, cap_rle_en}; // mode: 0=Raw, 1=RLE
                                tx_pay_buf[1] <= {7'd0, cfg_ext_clk_en}; // flags: b0=ext_clk
                                tx_pay_buf[2] <= cap_entries[7:0];
                                tx_pay_buf[3] <= cap_entries[15:8];
                                tx_pay_buf[4] <= cap_trig_offset[7:0];
                                tx_pay_buf[5] <= cap_trig_offset[15:8];
                                tx_pay_buf[6] <= cfg_sample_div[7:0];
                                tx_pay_buf[7] <= cfg_sample_div[15:8];
                                tx_state      <= TX_DUMP_AA;
                            end
                        end else begin
                            tx_state      <= TX_SEND_AA;
                            tx_rsp_code   <= RSP_ERROR;
                            tx_pay_len    <= 4'd2;
                            tx_pay_buf[0] <= disp_code;
                            tx_pay_buf[1] <= ERR_UNKNOWN_CMD;
                        end
                    end
                end

                // --- Short Reply Serializer (CRC-8) ---
                TX_SEND_AA: begin
                    if (tx_can_send) begin
                        tx_data  <= 8'hAA;
                        tx_valid <= 1'b1;
                        tx_state <= TX_SEND_55;
                    end
                end

                TX_SEND_55: begin
                    if (tx_can_send) begin
                        tx_data  <= 8'h55;
                        tx_valid <= 1'b1;
                        tx_crc8  <= 8'h00;
                        tx_state <= TX_SEND_RSP;
                    end
                end

                TX_SEND_RSP: begin
                    if (tx_can_send) begin
                        tx_data    <= tx_rsp_code;
                        tx_valid   <= 1'b1;
                        tx_crc8_en <= 1'b1;
                        tx_state   <= TX_SEND_LEN;
                    end
                end

                TX_SEND_LEN: begin
                    if (tx_can_send) begin
                        tx_data    <= {4'd0, tx_pay_len};
                        tx_valid   <= 1'b1;
                        tx_crc8_en <= 1'b1;
                        tx_pay_idx <= 4'd0;
                        if (tx_pay_len == 4'd0)
                            tx_state <= TX_SEND_CRC8;
                        else
                            tx_state <= TX_SEND_PAY;
                    end
                end

                TX_SEND_PAY: begin
                    if (tx_can_send) begin
                        tx_data    <= tx_pay_data_r;
                        tx_valid   <= 1'b1;
                        tx_crc8_en <= 1'b1;
                        if (tx_pay_last_r)
                            tx_state <= TX_SEND_CRC8;
                        else
                            tx_pay_idx <= tx_pay_idx + 4'd1;
                    end
                end

                TX_SEND_CRC8: begin
                    if (tx_can_send && !tx_crc8_en) begin
                        tx_data  <= tx_crc8;
                        tx_valid <= 1'b1;
                        tx_state <= TX_IDLE;
                    end
                end

                // --- Bulk 0x86 RSP_DATA Streamer (CRC-16-CCITT-FALSE) ---
                TX_DUMP_AA: begin
                    dump_ptr      <= cap_oldest_ptr;
                    dump_rem      <= cap_entries;
                    dump_rle_mode <= cap_rle_en;
                    tx_pay_idx    <= 4'd0;
                    dump_crc_hi   <= 1'b0;
                    if (tx_can_send) begin
                        tx_data  <= 8'hAA;
                        tx_valid <= 1'b1;
                        tx_state <= TX_DUMP_55;
                    end
                end

                TX_DUMP_55: begin
                    if (tx_can_send) begin
                        tx_data  <= 8'h55;
                        tx_valid <= 1'b1;
                        tx_crc16 <= 16'hFFFF;
                        tx_state <= TX_DUMP_RSP;
                    end
                end

                TX_DUMP_RSP: begin
                    if (tx_can_send) begin
                        tx_data     <= RSP_DATA;
                        tx_valid    <= 1'b1;
                        tx_crc16_en <= 1'b1;
                        tx_pay_idx  <= 4'd0;
                        tx_state    <= TX_DUMP_META;
                    end
                end

                TX_DUMP_META: begin
                    if (tx_can_send) begin
                        tx_data     <= tx_pay_data_r;
                        tx_valid    <= 1'b1;
                        tx_crc16_en <= 1'b1;
                        if (tx_meta_last_r)
                            tx_state <= TX_DUMP_RD;
                        else
                            tx_pay_idx <= tx_pay_idx + 4'd1;
                    end
                end

                TX_DUMP_RD: begin
                    bram_rd_en   <= 1'b1;
                    bram_rd_row  <= dump_rle_mode ? dump_ptr[12:0] : dump_ptr[13:1];
                    bram_rd_lane <= dump_ptr[0];
                    tx_state     <= TX_DUMP_WAIT;
                end

                TX_DUMP_WAIT: begin
                    if (bram_rd_valid) begin
                        if (dump_rle_mode) begin
                            dump_word <= bram_rd_data_lo;
                            dump_cnt  <= bram_rd_data_hi;
                        end else begin
                            dump_word <= bram_rd_lane_d1 ? bram_rd_data_hi : bram_rd_data_lo;
                            dump_cnt  <= 16'd0;
                        end
                        dump_byte_idx <= 2'd0;
                        tx_state      <= TX_DUMP_LO;
                    end
                end

                TX_DUMP_LO: begin
                    if (tx_can_send) begin
                        case (dump_byte_idx)
                            2'd0: tx_data <= dump_word[7:0];
                            2'd1: tx_data <= dump_word[15:8];
                            2'd2: tx_data <= dump_cnt[7:0];
                            2'd3: tx_data <= dump_cnt[15:8];
                        endcase
                        tx_valid    <= 1'b1;
                        tx_crc16_en <= 1'b1;
                        if ((!dump_rle_mode && dump_byte_idx == 2'd1) ||
                            ( dump_rle_mode && dump_byte_idx == 2'd3)) begin
                            if (dump_rle_mode)
                                dump_ptr <= {1'b0, dump_ptr[12:0] + 13'd1};
                            else
                                dump_ptr <= dump_ptr + 14'd1;

                            if (dump_rem == 16'd1) begin
                                dump_rem    <= 16'd0;
                                dump_crc_hi <= 1'b0;
                                tx_state    <= TX_DUMP_CRC16;
                            end else begin
                                dump_rem <= dump_rem - 16'd1;
                                tx_state <= TX_DUMP_RD;
                            end
                        end else begin
                            dump_byte_idx <= dump_byte_idx + 2'd1;
                        end
                    end
                end

                TX_DUMP_CRC16: begin
                    if (tx_can_send && !tx_crc16_en) begin
                        if (!dump_crc_hi) begin
                            tx_data     <= tx_crc16[7:0];  // CRC16 LSB first
                            tx_valid    <= 1'b1;
                            dump_crc_hi <= 1'b1;
                        end else begin
                            tx_data  <= tx_crc16[15:8];    // CRC16 MSB second
                            tx_valid <= 1'b1;
                            tx_state <= TX_IDLE;
                        end
                    end
                end

                default: tx_state <= TX_IDLE;
            endcase
        end
    end

endmodule
