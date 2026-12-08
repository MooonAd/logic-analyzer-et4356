module la_clock_test (
    input  wire clk,
    input  wire rst_n,
    output reg  led
);

    wire clk_50m;
    wire reset;
    wire sample_en;
    wire pll_locked;

    la_clock_control u_clock_control (
        .clk_27m    (clk),
        .rst_n      (rst_n),
        .run        (1'b1),
        .rate_sel   (3'd0),     // 1 MS/s
        .clk_50m    (clk_50m),
        .reset      (reset),
        .sample_en  (sample_en),
        .pll_locked (pll_locked)
    );

    // 500000 mẫu tại 1 MS/s = 0,5 giây
    reg [18:0] led_count;

    always @(posedge clk_50m or posedge reset) begin
        if (reset) begin
            led_count <= 19'd0;
            led       <= 1'b1;     // LED Tang Nano 9K active-low
        end
        else if (sample_en) begin
            if (led_count == 19'd499999) begin
                led_count <= 19'd0;
                led       <= ~led;
            end
            else begin
                led_count <= led_count + 1'b1;
            end
        end
    end

endmodule