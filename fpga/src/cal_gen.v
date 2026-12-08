// =============================================================================
// cal_gen.v — 1 MHz & 15 MHz Self-Test Outputs + Debounced S1 Force-Trigger
// =============================================================================
module cal_gen #(
    parameter integer BASE_CLK_MHZ    = 90,
    parameter integer DEBOUNCE_CYCLES = 900000  // 10 ms @ 90 MHz
)(
    input  wire clk_sys,
    input  wire rst_sys,
    input  wire btn_trig_n,
    output reg  cal_1m,
    output reg  cal_15m,
    output reg  s1_pressed
);

    // 1 MHz half-period = BASE_CLK_MHZ / 2 cycles (45 @ 90 MHz, 60 @ 120 MHz)
    localparam integer HALF_1M  = (BASE_CLK_MHZ / 2) - 1;
    // 15 MHz half-period = BASE_CLK_MHZ / 30 cycles (3 @ 90 MHz -> 15.000 MHz, 50% duty)
    localparam integer HALF_15M = (BASE_CLK_MHZ / 30) - 1;

    reg [6:0] cnt_1m;
    reg [3:0] cnt_15m;

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            cnt_1m  <= 7'd0;
            cal_1m  <= 1'b0;
            cnt_15m <= 4'd0;
            cal_15m <= 1'b0;
        end else begin
            if (cnt_1m >= HALF_1M[6:0]) begin
                cnt_1m <= 7'd0;
                cal_1m <= ~cal_1m;
            end else begin
                cnt_1m <= cnt_1m + 7'd1;
            end

            if (cnt_15m >= HALF_15M[3:0]) begin
                cnt_15m <= 4'd0;
                cal_15m <= ~cal_15m;
            end else begin
                cnt_15m <= cnt_15m + 4'd1;
            end
        end
    end

    // 2-FF synchronizer + 10 ms debounce for active-low button S1
    reg [1:0]  btn_sync;
    reg        btn_stable;
    reg        btn_stable_prev;
    reg [20:0] db_cnt;

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            btn_sync        <= 2'b11;
            btn_stable      <= 1'b1;
            btn_stable_prev <= 1'b1;
            db_cnt          <= 21'd0;
            s1_pressed      <= 1'b0;
        end else begin
            btn_sync <= {btn_sync[0], btn_trig_n};

            if (btn_sync[1] == btn_stable) begin
                db_cnt <= 21'd0;
            end else begin
                if (db_cnt >= DEBOUNCE_CYCLES - 1) begin
                    btn_stable <= btn_sync[1];
                    db_cnt     <= 21'd0;
                end else begin
                    db_cnt <= db_cnt + 21'd1;
                end
            end

            btn_stable_prev <= btn_stable;
            // 1-cycle pulse on debounced falling edge (button press)
            s1_pressed <= (btn_stable_prev == 1'b1) && (btn_stable == 1'b0);
        end
    end

endmodule
