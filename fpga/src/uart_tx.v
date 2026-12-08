// =============================================================================
// uart_tx.v — 8N1 UART Transmitter (default 921,600 bps @ 120 MHz -> BAUD_DIV=130)
// =============================================================================
module uart_tx #(
    parameter integer BAUD_DIV = 130
)(
    input  wire       clk_sys,
    input  wire       rst_sys,
    input  wire [7:0] tx_data,
    input  wire       tx_valid,
    output wire       tx_ready,
    output reg        tx_pin
);

    reg        busy;
    reg [10:0] baud_cnt; // Down-counter: bit[10]==1 means bit period done (up to BAUD_DIV=1024)
    reg [3:0]  bit_cnt;
    reg [9:0]  shift_reg;

    assign tx_ready = ~busy;

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            busy      <= 1'b0;
            baud_cnt  <= 11'd0;
            bit_cnt   <= 4'd0;
            shift_reg <= 10'h3FF;
            tx_pin    <= 1'b1;
        end else begin
            if (!busy) begin
                tx_pin <= 1'b1;
                if (tx_valid) begin
                    busy      <= 1'b1;
                    baud_cnt  <= BAUD_DIV - 2;
                    bit_cnt   <= 4'd0;
                    // Frame: {stop=1, data[7:0], start=0}
                    shift_reg <= {1'b1, tx_data, 1'b0};
                    tx_pin    <= 1'b0;
                end
            end else begin
                if (baud_cnt[10]) begin
                    baud_cnt <= BAUD_DIV - 2;
                    if (bit_cnt == 4'd9) begin
                        busy   <= 1'b0;
                        tx_pin <= 1'b1;
                    end else begin
                        bit_cnt   <= bit_cnt + 4'd1;
                        shift_reg <= {1'b1, shift_reg[9:1]};
                        tx_pin    <= shift_reg[1];
                    end
                end else begin
                    baud_cnt <= baud_cnt - 11'd1;
                end
            end
        end
    end

endmodule
