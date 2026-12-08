module sample_enable (
    input  wire       clk_50m,
    input  wire       reset,       // 1 = reset
    input  wire       run,         // 1 = cho phep lay mau
    input  wire [2:0] rate_sel,
    output wire       sample_en
);

    reg [5:0] count;
    reg [5:0] terminal_count;
    reg       rate_valid;

    // Dem tu 0 den N-1.
    always @(*) begin
        rate_valid = 1'b1;

        case (rate_sel)
            3'd0: terminal_count = 6'd49; // Chia 50
            3'd1: terminal_count = 6'd9;  // Chia 10
            3'd2: terminal_count = 6'd4;  // Chia 5
            3'd3: terminal_count = 6'd1;  // Chia 2
            3'd4: terminal_count = 6'd0;  // Chia 1

            default: begin
                terminal_count = 6'd0;
                rate_valid     = 1'b0;
            end
        endcase
    end

    // Tin hieu cho phep, khong phai clock moi.
    assign sample_en = (!reset)
                     && run
                     && rate_valid
                     && (count == terminal_count);

    always @(posedge clk_50m or posedge reset) begin
        if (reset)
            count <= 6'd0;
        else if (!run || !rate_valid)
            count <= 6'd0;
        else if (count >= terminal_count)
            count <= 6'd0;
        else
            count <= count + 1'b1;
    end

endmodule