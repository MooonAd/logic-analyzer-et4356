// =============================================================================
// trigger_unit.v — 1-Stage Pipelined Trigger Engine (Docs/SPEC.md v1.1 §4.2)
//   Tier-1 MVP: Force / Debounced S1 + Edge (NONE/RISE/FALL/ANY) + 16b Pattern
//   Aligns sample_out[15:0], valid_out, and trig_hit to the exact same cycle.
// =============================================================================
module trigger_unit (
    input  wire        clk_sys,
    input  wire        rst_sys,

    // Capture lifecycle & manual trigger
    input  wire        arm_pulse,
    input  wire        abort_pulse,
    input  wire        cap_active,    // 1 during S_PREFILL or S_ARMED
    input  wire        s1_pressed,

    // Trigger configuration (latched by proto_ctrl before ARM)
    input  wire        cfg_force_trig,
    input  wire [1:0]  cfg_edge_mode, // 0=NONE, 1=RISE, 2=FALL, 3=ANY
    input  wire [3:0]  cfg_trig_ch,
    input  wire [15:0] cfg_trig_mask,
    input  wire [15:0] cfg_trig_val,

    // Sample stream in
    input  wire [15:0] sample_in,
    input  wire        sample_valid,

    // Pipelined sample stream + trigger pulse out
    output reg  [15:0] sample_out,
    output reg         valid_out,
    output reg         same_as_prev,
    output reg         trig_hit
);

    localparam [1:0] EDGE_NONE = 2'd0;
    localparam [1:0] EDGE_RISE = 2'd1;
    localparam [1:0] EDGE_FALL = 2'd2;
    localparam [1:0] EDGE_ANY  = 2'd3;

    reg        has_prev;
    reg [15:0] prev_sample;
    reg        force_pending;

    // Stage-1 registered condition evaluations & aligned sample stream
    reg [15:0] sample_d1;
    reg        valid_d1;
    reg        same_d1;
    reg        pat_ok_d1;
    reg        edge_ok_d1;
    reg        has_cond_d1;

    wire       b_curr = sample_in[cfg_trig_ch];
    wire       b_prev = prev_sample[cfg_trig_ch];
    wire       pat_match = (((sample_in ^ cfg_trig_val) & cfg_trig_mask) == 16'h0000);
    wire       has_cond  = (cfg_trig_mask != 16'h0000) || (cfg_edge_mode != EDGE_NONE);

    reg        edge_match;
    always @(*) begin
        case (cfg_edge_mode)
            EDGE_NONE: edge_match = 1'b1;
            EDGE_RISE: edge_match = has_prev && (~b_prev & b_curr);
            EDGE_FALL: edge_match = has_prev && (b_prev & ~b_curr);
            EDGE_ANY:  edge_match = has_prev && (b_prev ^ b_curr);
            default:   edge_match = 1'b0;
        endcase
    end

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            has_prev      <= 1'b0;
            prev_sample   <= 16'h0000;
            force_pending <= 1'b0;
            sample_d1     <= 16'h0000;
            valid_d1      <= 1'b0;
            same_d1       <= 1'b0;
            sample_out    <= 16'h0000;
            valid_out     <= 1'b0;
            same_as_prev  <= 1'b0;
            trig_hit      <= 1'b0;
            pat_ok_d1     <= 1'b0;
            edge_ok_d1    <= 1'b0;
            has_cond_d1   <= 1'b0;
        end else begin
            valid_d1  <= 1'b0;
            valid_out <= 1'b0;
            trig_hit  <= 1'b0;

            if (arm_pulse || abort_pulse) begin
                has_prev      <= 1'b0;
                force_pending <= 1'b0;
                valid_d1      <= 1'b0;
                same_d1       <= 1'b0;
                same_as_prev  <= 1'b0;
            end else begin
                if (!cap_active)
                    force_pending <= 1'b0;
                else if (s1_pressed)
                    force_pending <= 1'b1;

                if (sample_valid) begin
                    prev_sample <= sample_in;
                    has_prev    <= 1'b1;

                    sample_d1   <= sample_in;
                    valid_d1    <= 1'b1;
                    same_d1     <= has_prev && (sample_in == prev_sample);
                    pat_ok_d1   <= pat_match;
                    edge_ok_d1  <= edge_match;
                    has_cond_d1 <= has_cond;
                end

                // Stage-2 output register keeps trig_hit off BSRAM write mux paths
                sample_out   <= sample_d1;
                valid_out    <= valid_d1;
                same_as_prev <= same_d1;
                trig_hit     <= valid_d1 && (cfg_force_trig || force_pending || (has_cond_d1 && pat_ok_d1 && edge_ok_d1));
            end
        end
    end

endmodule
