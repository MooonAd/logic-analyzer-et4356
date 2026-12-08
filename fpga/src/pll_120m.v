// =============================================================================
// pll_120m.v — Gowin GW1NR-9C rPLL: 27.000 MHz -> clkout (default 108.000 MHz)
//   Also exposes synchronous CLKOUTD = clkout / 2 (default 54.000 MHz).
// =============================================================================
module pll_120m #(
    parameter integer IDIV_SEL  = 0,  // /1 -> f_PFD = 27.000 MHz
    parameter integer FBDIV_SEL = 3,  // x4 -> CLKOUT = 108.000 MHz
    parameter integer ODIV_SEL  = 8   // f_VCO = 864.000 MHz
)(
    output wire clkout,
    output wire clkoutd,
    output wire lock,
    input  wire reset,
    input  wire clkin
);

    wire clkoutp_o;
    wire clkoutd3_o;
    wire gw_gnd;

    assign gw_gnd = 1'b0;

    rPLL rpll_inst (
        .CLKOUT   (clkout),
        .LOCK     (lock),
        .CLKOUTP  (clkoutp_o),
        .CLKOUTD  (clkoutd),
        .CLKOUTD3 (clkoutd3_o),
        .RESET    (reset),
        .RESET_P  (gw_gnd),
        .CLKIN    (clkin),
        .CLKFB    (gw_gnd),
        .FBDSEL   (6'b000000),
        .IDSEL    (6'b000000),
        .ODSEL    (6'b000000),
        .PSDA     (4'b0000),
        .DUTYDA   (4'b0000),
        .FDLY     (4'b0000)
    );

    defparam rpll_inst.FCLKIN           = "27";
    defparam rpll_inst.DYN_IDIV_SEL     = "false";
    defparam rpll_inst.IDIV_SEL         = IDIV_SEL;
    defparam rpll_inst.DYN_FBDIV_SEL    = "false";
    defparam rpll_inst.FBDIV_SEL        = FBDIV_SEL;
    defparam rpll_inst.DYN_ODIV_SEL     = "false";
    defparam rpll_inst.ODIV_SEL         = ODIV_SEL;
    defparam rpll_inst.PSDA_SEL         = "0000";
    defparam rpll_inst.DYN_DA_EN        = "false";
    defparam rpll_inst.DUTYDA_SEL       = "1000";
    defparam rpll_inst.CLKOUT_FT_DIR    = 1'b1;
    defparam rpll_inst.CLKOUTP_FT_DIR   = 1'b1;
    defparam rpll_inst.CLKOUT_DLY_STEP  = 0;
    defparam rpll_inst.CLKOUTP_DLY_STEP = 0;
    defparam rpll_inst.CLKFB_SEL        = "internal";
    defparam rpll_inst.CLKOUT_BYPASS    = "false";
    defparam rpll_inst.CLKOUTP_BYPASS   = "false";
    defparam rpll_inst.CLKOUTD_BYPASS   = "false";
    defparam rpll_inst.DYN_SDIV_SEL     = 2;
    defparam rpll_inst.CLKOUTD_SRC      = "CLKOUT";
    defparam rpll_inst.CLKOUTD3_SRC     = "CLKOUT";
    defparam rpll_inst.DEVICE           = "GW1NR-9C";

endmodule
