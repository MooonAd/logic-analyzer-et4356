module sampler_8ch (
    input  wire       clk_50m,
    input  wire       reset,
    input  wire       sample_en,
    input  wire [7:0] channels_async,

    output reg  [7:0] sample_data,
    output reg        sample_valid
);

    // Tầng đồng bộ thứ nhất:
    // Có thể chịu ảnh hưởng metastability từ đầu vào bất đồng bộ.
    reg [7:0] sync_ff1;

    // Tầng đồng bộ thứ hai:
    // Cung cấp dữ liệu ổn định cho logic bên trong FPGA.
    reg [7:0] sync_ff2;

    // Cho biết pipeline đã được nạp đủ dữ liệu sau reset.
    reg [1:0] pipeline_valid;

    always @(posedge clk_50m or posedge reset) begin
        if (reset) begin
            sync_ff1       <= 8'h00;
            sync_ff2       <= 8'h00;
            pipeline_valid <= 2'b00;
            sample_data    <= 8'h00;
            sample_valid   <= 1'b0;
        end
        else begin
            // Hai tầng đồng bộ chạy ở mọi cạnh clock 50 MHz.
            sync_ff1 <= channels_async;
            sync_ff2 <= sync_ff1;

            // Sau hai chu kỳ, dữ liệu đồng bộ được coi là hợp lệ.
            pipeline_valid <= {pipeline_valid[0], 1'b1};

            // Mặc định không có mẫu mới.
            sample_valid <= 1'b0;

            // Chốt đồng thời cả 8 kênh khi có sample_en.
            if (sample_en && pipeline_valid[1]) begin
                sample_data  <= sync_ff2;
                sample_valid <= 1'b1;
            end
        end
    end

endmodule