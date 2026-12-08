// =============================================================================
// sampler_16ch.v — 16-Channel 2-FF Synchronizer + Timing/State Mode Sampler
//   ext_clk_en = 0 (Timing Mode): f_sample = f_sys / (sample_div + 1)
//   ext_clk_en = 1 (State Mode) : sample on synchronized rising edge of ch_in[15]
// =============================================================================
module sampler_16ch (
    input  wire        clk_sys,
    input  wire        rst_sys,
    input  wire        run,
    input  wire        ext_clk_en,
    input  wire [15:0] sample_div,
    input  wire [15:0] ch_in,
    output reg  [15:0] sample_data,
    output reg         sample_valid
);

    (* syn_preserve = 1 *) reg [15:0] sync_ff1;
    (* syn_preserve = 1 *) reg [15:0] sync_ff2;
    reg [1:0]  pipe_ready;
    reg [16:0] div_cnt; // Down-counter: bit[16]==1 means reload & sample
    reg        div_is_zero;
    reg        ext_clk_prev;
    reg [16:0] div_reload;

    wire div_tick     = div_is_zero | div_cnt[16];
    wire ext_clk_rise = (~ext_clk_prev) & sync_ff2[15];

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            sync_ff1     <= 16'h0000;
            sync_ff2     <= 16'h0000;
            pipe_ready   <= 2'b00;
            div_cnt      <= 17'd0;
            div_is_zero  <= 1'b1;
            div_reload   <= 17'h1FFFF;
            ext_clk_prev <= 1'b0;
            sample_data  <= 16'h0000;
            sample_valid <= 1'b0;
        end else begin
            // Always synchronize all 16 external inputs at full clk_sys rate
            sync_ff1     <= ch_in;
            sync_ff2     <= sync_ff1;
            pipe_ready   <= {pipe_ready[0], 1'b1};
            div_is_zero  <= (sample_div == 16'd0);
            // Configuration settles before ARM. Precompute the reload so the
            // config subtractor is no longer cascaded with the counter mux.
            div_reload   <= {1'b0, sample_div} - 17'd1;
            ext_clk_prev <= sync_ff2[15];

            sample_valid <= 1'b0;

            if (!run) begin
                div_cnt <= div_reload;
            end else if (ext_clk_en) begin
                // State Mode: latch all 16 channels on rising edge of CH15
                if (pipe_ready[1] && ext_clk_rise) begin
                    sample_data  <= sync_ff2;
                    sample_valid <= 1'b1;
                end
            end else begin
                // Timing Mode: internal programmable divider
                if (div_tick) begin
                    div_cnt <= div_reload;
                    if (pipe_ready[1]) begin
                        sample_data  <= sync_ff2;
                        sample_valid <= 1'b1;
                    end
                end else begin
                    div_cnt <= div_cnt - 17'd1;
                end
            end
        end
    end

endmodule
