// =============================================================================
// la_clock_reset.v — 27 MHz -> clk_sys / clk_ctrl (= clk_sys/2) + Lock-Qualified Reset
// =============================================================================
module la_clock_reset #(
    parameter integer LOCK_STABLE_CYCLES = 54000,
    parameter integer PLL_IDIV_SEL       = 0,
    parameter integer PLL_FBDIV_SEL      = 3,
    parameter integer PLL_ODIV_SEL       = 8
)(
    input  wire clk_27m,
    input  wire rst_n,
    output wire clk_sys,
    output wire clk_ctrl,
    output wire rst_sys,
    output wire rst_ctrl,
    output wire pll_locked
);

    pll_120m #(
        .IDIV_SEL  (PLL_IDIV_SEL),
        .FBDIV_SEL (PLL_FBDIV_SEL),
        .ODIV_SEL  (PLL_ODIV_SEL)
    ) u_pll_120m (
        .clkout  (clk_sys),
        .clkoutd (clk_ctrl),
        .lock    (pll_locked),
        .reset   (~rst_n),
        .clkin   (clk_27m)
    );

    reset_controller #(
        .LOCK_STABLE_CYCLES (LOCK_STABLE_CYCLES)
    ) u_reset_controller (
        .clk_27m    (clk_27m),
        .clk_50m    (clk_sys),
        .rst_n      (rst_n),
        .pll_locked (pll_locked),
        .reset      (rst_sys)
    );

    // Async-assert / sync-deassert 2-FF reset bridge for clk_ctrl
    (* syn_preserve = 1 *) reg [1:0] rst_ctrl_sync;
    always @(posedge clk_ctrl or posedge rst_sys) begin
        if (rst_sys)
            rst_ctrl_sync <= 2'b11;
        else
            rst_ctrl_sync <= {rst_ctrl_sync[0], 1'b0};
    end
    assign rst_ctrl = rst_ctrl_sync[1];

endmodule
