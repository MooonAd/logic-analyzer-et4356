// =============================================================================
// capture_engine.v — Dual-Mode Raw & RLE Circular Capture FSM (Docs/SPEC.md v1.1)
//   Raw Mode (cfg_rle_en = 0):
//     N = 1..16384 samples, P = 0..14745, Q = N - P - 1.
//     Single-lane 16-bit writes (we_lo / we_hi), oldest_ptr = (trig - P) mod 16384.
//   RLE Mode (cfg_rle_en = 1):
//     N = 1..8192 records, P = 0..7372, Q = N - P - 1.
//     Dual-lane 32-bit writes {run_count[15:0], sample_val[15:0]} in 1 cycle.
//     Trigger tick ALWAYS flushes any open pre-trigger run and starts a new record
//     (trig_offset = P). Dedicated S_RLE_FLUSH writes final record before S_DONE.
// =============================================================================
module capture_engine (
    input  wire        clk_sys,
    input  wire        rst_sys,

    // Control & configuration
    input  wire        arm_pulse,
    input  wire        abort_pulse,
    input  wire        cfg_rle_en,
    input  wire [14:0] cfg_total_entries, // N: 1..16384 (Raw) / 1..8192 (RLE)
    input  wire [14:0] cfg_pre_trig,      // P: 0..14745 (Raw) / 0..7372 (RLE)

    // Pipelined sample + trigger input from trigger_unit
    input  wire [15:0] sample_in,
    input  wire        sample_valid,
    input  wire        sample_same,
    input  wire        trig_hit,

    // BSRAM write port (active ONLY in capture/flush states)
    output reg  [12:0] wr_row_addr,
    output reg         we_lo,
    output reg         we_hi,
    output reg  [15:0] wr_data_lo,
    output reg  [15:0] wr_data_hi,

    // Status & metadata for readout
    (* syn_maxfan = 12 *) output reg [2:0] cap_state,
    output wire        cap_active,
    output reg         cap_triggered,
    output reg         cap_rle_latched,
    output reg  [13:0] oldest_ptr,
    output reg  [15:0] captured_entries,
    output reg  [15:0] trig_offset
);

    localparam [2:0] S_IDLE      = 3'd0;
    localparam [2:0] S_PREFILL   = 3'd1;
    localparam [2:0] S_ARMED     = 3'd2;
    localparam [2:0] S_POSTFILL  = 3'd3;
    localparam [2:0] S_DONE      = 3'd4;
    localparam [2:0] S_RLE_FLUSH = 3'd5;

    // Explicit internal 1-hot state FFs + active-sampling flag to flatten CE logic
    (* syn_maxfan = 16 *) reg st_idle;
    (* syn_maxfan = 16 *) reg st_prefill;
    (* syn_maxfan = 16 *) reg st_armed;
    (* syn_maxfan = 16 *) reg st_postfill;
    (* syn_maxfan = 16 *) reg st_done;
    (* syn_maxfan = 16 *) reg st_flush;
    (* syn_maxfan = 16 *) reg st_sampling;

    // Replicated mode FFs to eliminate high-fanout cap_rle_latched bottleneck
    (* syn_preserve = 1 *) reg rle_mode_wr;
    (* syn_preserve = 1 *) reg rle_mode_fsm;

    reg [13:0] wr_ptr;
    reg [13:0] wr_ptr_sub_p;
    reg [12:0] wr_ptr_sub_p_p1;
    reg [14:0] pre_rem;
    reg [14:0] post_rem;
    reg        pre_rem_is_1;
    reg        post_rem_is_1;
    reg        post_rem_is_0;
    reg [14:0] latched_n;
    reg [14:0] latched_p;

    // RLE active run state
    reg        rle_open;
    reg [15:0] rle_val;
    reg [15:0] rle_cnt;
    reg        rle_cnt_full;

    // 3-stage quasi-static cfg_* CDC + pre-decode pipeline (clk_ctrl -> clk_sys)
    reg        cfg_rle_en_r;
    reg [14:0] cfg_total_entries_r;
    reg [14:0] cfg_pre_trig_r;
    reg        init_pre_is_0_r;
    reg        init_pre_is_1_r;
    reg [14:0] init_post_rem_r;
    reg        init_post_is_0_r;
    reg        init_post_is_1_r;
    reg [13:0] init_neg_p_r;
    reg [12:0] init_neg_p_p1_r;

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            cfg_rle_en_r        <= 1'b0;
            cfg_total_entries_r <= 15'd16384;
            cfg_pre_trig_r      <= 15'd0;
            init_pre_is_0_r     <= 1'b1;
            init_pre_is_1_r     <= 1'b0;
            init_post_rem_r     <= 15'd0;
            init_post_is_0_r    <= 1'b1;
            init_post_is_1_r    <= 1'b0;
            init_neg_p_r        <= 14'd0;
            init_neg_p_p1_r     <= 13'd1;
        end else begin
            cfg_rle_en_r        <= cfg_rle_en;
            cfg_total_entries_r <= cfg_total_entries;
            cfg_pre_trig_r      <= cfg_pre_trig;

            init_pre_is_0_r     <= (cfg_pre_trig_r == 15'd0);
            init_pre_is_1_r     <= (cfg_pre_trig_r == 15'd1);
            init_post_rem_r     <= cfg_total_entries_r - cfg_pre_trig_r - 15'd1;
            init_neg_p_r        <= 14'd0 - cfg_pre_trig_r[13:0];
            init_neg_p_p1_r     <= 13'd1 - cfg_pre_trig_r[12:0];

            init_post_is_0_r    <= (init_post_rem_r == 15'd0);
            init_post_is_1_r    <= (init_post_rem_r == 15'd1);
        end
    end

    wire [12:0] wr_ptr_rle_plus1 = wr_ptr[12:0] + 13'd1;

    // Flattened datapath / BSRAM-write control wires (2 LUT levels max)
    wire arm_ok      = arm_pulse && (st_idle || st_done);
    wire rle_run_inc = rle_open && sample_same && !rle_cnt_full && !(st_armed && trig_hit);
    wire rle_commit  = (sample_valid && st_sampling && rle_mode_wr && rle_open && !rle_run_inc) || st_flush;
    wire raw_write   = sample_valid && st_sampling && !rle_mode_wr;
    wire fsm_step    = sample_valid && rle_mode_fsm ? (rle_open && !rle_run_inc) : sample_valid;

    assign cap_active = st_prefill || st_armed;

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            cap_state        <= S_IDLE;
            st_idle          <= 1'b1;
            st_prefill       <= 1'b0;
            st_armed         <= 1'b0;
            st_postfill      <= 1'b0;
            st_done          <= 1'b0;
            st_flush         <= 1'b0;
            st_sampling      <= 1'b0;
            cap_triggered    <= 1'b0;
            cap_rle_latched  <= 1'b0;
            rle_mode_wr      <= 1'b0;
            rle_mode_fsm     <= 1'b0;
            oldest_ptr       <= 14'd0;
            captured_entries <= 16'd0;
            trig_offset      <= 16'd0;
            wr_ptr           <= 14'd0;
            wr_ptr_sub_p     <= 14'd0;
            wr_ptr_sub_p_p1  <= 13'd0;
            pre_rem          <= 15'd0;
            post_rem         <= 15'd0;
            pre_rem_is_1     <= 1'b0;
            post_rem_is_1    <= 1'b0;
            post_rem_is_0    <= 1'b0;
            latched_n        <= 15'd16384;
            latched_p        <= 15'd0;
            rle_open         <= 1'b0;
            rle_val          <= 16'h0000;
            rle_cnt          <= 16'd0;
            rle_cnt_full     <= 1'b0;
            wr_row_addr      <= 13'd0;
            we_lo            <= 1'b0;
            we_hi            <= 1'b0;
            wr_data_lo       <= 16'h0000;
            wr_data_hi       <= 16'h0000;
        end else begin
            // 1. BSRAM write strobes & registered write bus
            wr_row_addr <= rle_mode_wr ? wr_ptr[12:0] : wr_ptr[13:1];
            wr_data_lo  <= rle_mode_wr ? rle_val      : sample_in;
            wr_data_hi  <= rle_mode_wr ? rle_cnt      : sample_in;
            we_lo       <= (!abort_pulse && !arm_ok) && (rle_commit || (raw_write && ~wr_ptr[0]));
            we_hi       <= (!abort_pulse && !arm_ok) && (rle_commit || (raw_write &&  wr_ptr[0]));

            // 2. Write pointers
            if (arm_ok) begin
                wr_ptr          <= 14'd0;
                wr_ptr_sub_p    <= init_neg_p_r;
                wr_ptr_sub_p_p1 <= init_neg_p_p1_r;
            end else if (!abort_pulse) begin
                if (rle_commit) begin
                    wr_ptr          <= {1'b0, wr_ptr_rle_plus1};
                    wr_ptr_sub_p    <= {1'b0, wr_ptr_sub_p[12:0] + 13'd1};
                    wr_ptr_sub_p_p1 <= wr_ptr_sub_p_p1 + 13'd1;
                end else if (raw_write) begin
                    wr_ptr       <= wr_ptr + 14'd1;
                    wr_ptr_sub_p <= wr_ptr_sub_p + 14'd1;
                end
            end

            // 3. RLE active run accumulator
            if (abort_pulse || arm_ok) begin
                rle_open     <= 1'b0;
                rle_cnt_full <= 1'b0;
                if (arm_ok) begin
                    rle_val <= 16'h0000;
                    rle_cnt <= 16'd0;
                end
            end else if (st_flush) begin
                rle_open <= 1'b0;
            end else if (sample_valid && st_sampling && rle_mode_fsm) begin
                if (rle_run_inc) begin
                    rle_cnt      <= rle_cnt + 16'd1;
                    rle_cnt_full <= (rle_cnt == 16'hFFFE);
                end else begin
                    rle_open     <= 1'b1;
                    rle_val      <= sample_in;
                    rle_cnt      <= 16'd1;
                    rle_cnt_full <= 1'b0;
                end
            end

            // 4. Capture FSM & metadata
            if (abort_pulse) begin
                cap_state     <= S_IDLE;
                st_idle       <= 1'b1;
                st_prefill    <= 1'b0;
                st_armed      <= 1'b0;
                st_postfill   <= 1'b0;
                st_done       <= 1'b0;
                st_flush      <= 1'b0;
                st_sampling   <= 1'b0;
                cap_triggered <= 1'b0;
            end else if (arm_ok) begin
                latched_n        <= cfg_total_entries_r;
                latched_p        <= cfg_pre_trig_r;
                pre_rem          <= cfg_pre_trig_r;
                post_rem         <= init_post_rem_r;
                pre_rem_is_1     <= init_pre_is_1_r;
                post_rem_is_1    <= init_post_is_1_r;
                post_rem_is_0    <= init_post_is_0_r;
                cap_rle_latched  <= cfg_rle_en_r;
                rle_mode_wr      <= cfg_rle_en_r;
                rle_mode_fsm     <= cfg_rle_en_r;
                cap_triggered    <= 1'b0;
                captured_entries <= 16'd0;
                trig_offset      <= 16'd0;
                st_idle          <= 1'b0;
                st_done          <= 1'b0;
                st_sampling      <= 1'b1;
                if (init_pre_is_0_r) begin
                    st_armed  <= 1'b1;
                    cap_state <= S_ARMED;
                end else begin
                    st_prefill <= 1'b1;
                    cap_state  <= S_PREFILL;
                end
            end else if (st_prefill) begin
                if (fsm_step) begin
                    if (pre_rem_is_1) begin
                        pre_rem      <= 15'd0;
                        pre_rem_is_1 <= 1'b0;
                        st_prefill   <= 1'b0;
                        st_armed     <= 1'b1;
                        cap_state    <= S_ARMED;
                    end else begin
                        pre_rem      <= pre_rem - 15'd1;
                        pre_rem_is_1 <= (pre_rem == 15'd2);
                    end
                end
            end else if (st_armed) begin
                if (sample_valid && trig_hit) begin
                    cap_triggered    <= 1'b1;
                    trig_offset      <= {1'b0, latched_p};
                    captured_entries <= {1'b0, latched_n};
                    if (!rle_mode_fsm) begin
                        oldest_ptr <= wr_ptr_sub_p;
                    end else if (rle_open) begin
                        oldest_ptr <= {1'b0, wr_ptr_sub_p_p1};
                    end else begin
                        oldest_ptr <= {1'b0, wr_ptr_sub_p[12:0]};
                    end
                    st_armed <= 1'b0;
                    if (post_rem_is_0) begin
                        if (rle_mode_fsm) begin
                            st_flush    <= 1'b1;
                            st_sampling <= 1'b0;
                            cap_state   <= S_RLE_FLUSH;
                        end else begin
                            st_done     <= 1'b1;
                            st_sampling <= 1'b0;
                            cap_state   <= S_DONE;
                        end
                    end else begin
                        st_postfill <= 1'b1;
                        cap_state   <= S_POSTFILL;
                    end
                end
            end else if (st_postfill) begin
                if (fsm_step) begin
                    if (post_rem_is_1) begin
                        post_rem      <= 15'd0;
                        post_rem_is_1 <= 1'b0;
                        st_postfill   <= 1'b0;
                        st_sampling   <= 1'b0;
                        if (rle_mode_fsm) begin
                            st_flush  <= 1'b1;
                            cap_state <= S_RLE_FLUSH;
                        end else begin
                            st_done   <= 1'b1;
                            cap_state <= S_DONE;
                        end
                    end else begin
                        post_rem      <= post_rem - 15'd1;
                        post_rem_is_1 <= (post_rem == 15'd2);
                    end
                end
            end else if (st_flush) begin
                st_flush    <= 1'b0;
                st_done     <= 1'b1;
                st_sampling <= 1'b0;
                cap_state   <= S_DONE;
            end else if (!st_idle && !st_done) begin
                st_idle     <= 1'b1;
                st_prefill  <= 1'b0;
                st_armed    <= 1'b0;
                st_postfill <= 1'b0;
                st_done     <= 1'b0;
                st_flush    <= 1'b0;
                st_sampling <= 1'b0;
                cap_state   <= S_IDLE;
            end
        end
    end

endmodule
