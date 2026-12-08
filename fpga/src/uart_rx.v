// =============================================================================
// uart_rx.v — 8N1 UART Receiver (default 921,600 bps @ 120 MHz -> BAUD_DIV=130)
//   2-FF input sync (init=1), mid-start check at BAUD_DIV/2, stop-bit check.
// =============================================================================
module uart_rx #(
    parameter integer BAUD_DIV = 130
)(
    input  wire       clk_sys,
    input  wire       rst_sys,
    input  wire       rx_pin,
    output reg  [7:0] rx_data,
    output reg        rx_valid
);

    localparam integer HALF_DIV = BAUD_DIV / 2;

    localparam [1:0] S_IDLE  = 2'd0;
    localparam [1:0] S_START = 2'd1;
    localparam [1:0] S_DATA  = 2'd2;
    localparam [1:0] S_STOP  = 2'd3;

    reg [1:0]  rx_sync;
    reg        rx_prev;
    reg [1:0]  state;
    reg [15:0] baud_cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  shift_reg;

    wire rx_curr = rx_sync[1];

    always @(posedge clk_sys or posedge rst_sys) begin
        if (rst_sys) begin
            rx_sync   <= 2'b11;
            rx_prev   <= 1'b1;
            state     <= S_IDLE;
            baud_cnt  <= 16'd0;
            bit_idx   <= 3'd0;
            shift_reg <= 8'h00;
            rx_data   <= 8'h00;
            rx_valid  <= 1'b0;
        end else begin
            rx_sync  <= {rx_sync[0], rx_pin};
            rx_prev  <= rx_curr;
            rx_valid <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (rx_prev == 1'b1 && rx_curr == 1'b0) begin
                        state    <= S_START;
                        baud_cnt <= 16'd0;
                    end
                end

                S_START: begin
                    if (baud_cnt >= HALF_DIV - 1) begin
                        if (rx_curr == 1'b0) begin
                            state    <= S_DATA;
                            baud_cnt <= 16'd0;
                            bit_idx  <= 3'd0;
                        end else begin
                            state <= S_IDLE;
                        end
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                S_DATA: begin
                    if (baud_cnt >= BAUD_DIV - 1) begin
                        baud_cnt           <= 16'd0;
                        shift_reg[bit_idx] <= rx_curr;
                        if (bit_idx == 3'd7) begin
                            state <= S_STOP;
                        end else begin
                            bit_idx <= bit_idx + 3'd1;
                        end
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                S_STOP: begin
                    if (baud_cnt >= BAUD_DIV - 1) begin
                        state <= S_IDLE;
                        if (rx_curr == 1'b1) begin
                            rx_data  <= shift_reg;
                            rx_valid <= 1'b1;
                        end
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
