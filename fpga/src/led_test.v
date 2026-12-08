module led_test (
    input  wire clk,
    input  wire rst_n,
    output reg  led
);

    reg [23:0] counter;

    // Clock 27 MHz: 13.500.000 chu ky = 0,5 giay
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            counter <= 24'd0;
            led     <= 1'b1;
        end
        else if (counter == 24'd13_499_999) begin
            counter <= 24'd0;
            led     <= ~led;
        end
        else begin
            counter <= counter + 1'b1;
        end
    end

endmodule