module reset_controller #(
    parameter integer LOCK_STABLE_CYCLES = 54000
)(
    input  wire clk_27m,
    input  wire clk_50m,
    input  wire rst_n,
    input  wire pll_locked,
    output wire reset
);

    // Lỗi bất đồng bộ: nút reset hoặc PLL mất khóa
    wire async_fault;
    assign async_fault = (~rst_n) | (~pll_locked);

    // Đồng bộ trạng thái PLL sang miền 27 MHz
    reg [1:0] lock_sync;

    always @(posedge clk_27m or posedge async_fault) begin
        if (async_fault)
            lock_sync <= 2'b00;
        else
            lock_sync <= {lock_sync[0], 1'b1};
    end

    // Chờ PLL khóa ổn định 2 ms:
    // 27 MHz × 2 ms = 54000 chu kỳ
    reg [15:0] lock_count;
    reg        lock_stable;

    always @(posedge clk_27m or posedge async_fault) begin
        if (async_fault) begin
            lock_count  <= 16'd0;
            lock_stable <= 1'b0;
        end
        else if (!lock_sync[1]) begin
            lock_count  <= 16'd0;
            lock_stable <= 1'b0;
        end
        else if (!lock_stable) begin
            if (lock_count >= LOCK_STABLE_CYCLES - 1) begin
                lock_count  <= lock_count;
                lock_stable <= 1'b1;
            end
            else begin
                lock_count <= lock_count + 1'b1;
            end
        end
    end

    // Reset nội bộ:
    // - Assert bất đồng bộ
    // - Deassert đồng bộ với clock 50 MHz
    wire reset_request;
    reg  [1:0] reset_sync;

    assign reset_request = async_fault | (~lock_stable);

    always @(posedge clk_50m or posedge reset_request) begin
        if (reset_request)
            reset_sync <= 2'b11;
        else
            reset_sync <= {reset_sync[0], 1'b0};
    end

    assign reset = reset_sync[1];

endmodule