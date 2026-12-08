module la_clock_control (
    input  wire       clk_27m,
    input  wire       rst_n,
    input  wire       run,
    input  wire [2:0] rate_sel,

    output wire       clk_50m,
    output wire       reset,
    output wire       sample_en,
    output wire       pll_locked
);

    wire clk_150m_unused;

    // 27 MHz -> 150 MHz -> CLKOUTD3 / 3 = 50 MHz
    pll_50m u_pll (
        .clkout   (clk_150m_unused),
        .lock     (pll_locked),
        .clkoutd3 (clk_50m),
        .reset    (~rst_n),
        .clkin    (clk_27m)
    );

    reset_controller u_reset_controller (
        .clk_27m    (clk_27m),
        .clk_50m    (clk_50m),
        .rst_n      (rst_n),
        .pll_locked (pll_locked),
        .reset      (reset)
    );

    sample_enable u_sample_enable (
        .clk_50m   (clk_50m),
        .reset     (reset),
        .run       (run),
        .rate_sel  (rate_sel),
        .sample_en (sample_en)
    );

endmodule