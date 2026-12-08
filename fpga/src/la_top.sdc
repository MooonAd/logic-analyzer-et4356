// =============================================================================
// ET4356 16-Channel Logic Analyzer — Timing Constraints (la_top.sdc)
// =============================================================================

// Onboard 27.000 MHz crystal oscillator (Pin 52)
create_clock -name clk_27m -period 37.037 -waveform {0 18.518} [get_ports {clk_27m}]

// PLL-derived 2:1 synchronous clocks (Milestone C: 108.000 MHz / 54.000 MHz)
create_generated_clock -name clk_sys  -source [get_ports {clk_27m}] -master_clock clk_27m -multiply_by 4 -divide_by 1 [get_nets {clk_sys}]
create_generated_clock -name clk_ctrl -source [get_ports {clk_27m}] -master_clock clk_27m -multiply_by 2 -divide_by 1 [get_nets {clk_ctrl}]

// Asynchronous external inputs: exclude ONLY pad -> first synchronizer FF.
// Keep sync_ff1 -> sync_ff2 paths constrained under clk_sys / clk_ctrl.
set_false_path -from [get_ports {ch_in[*]}]
set_false_path -from [get_ports {rst_n}]
set_false_path -from [get_ports {btn_trig_n}]
set_false_path -from [get_ports {uart_rx}]

// Async-assert / sync-deassert 2-FF reset bridge CDC:
// Exclude ONLY clk_27m -> PRESET of reset_sync and clk_sys -> PRESET of rst_ctrl_sync.
set_false_path -from [get_clocks {clk_27m}] -to [get_pins {u_clock_reset/u_reset_controller/reset_sync_*/PRESET}]
set_false_path -from [get_clocks {clk_sys}] -to [get_pins {u_clock_reset/rst_ctrl_sync_*/PRESET}]

// Non-timing-critical status/UART/cal outputs
set_false_path -to [get_ports {led_n[*]}]
set_false_path -to [get_ports {uart_tx}]
set_false_path -to [get_ports {cal_1m}]
set_false_path -to [get_ports {cal_15m}]
