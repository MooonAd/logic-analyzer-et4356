// =============================================================================
// capture_bram_32k.v — 32 KiB Dual-Lane Simple Dual-Port BSRAM (16 BSRAM blocks)
//   mem_lo: 8,192 x 16-bit (8 BSRAMs) — even raw samples (or RLE data)
//   mem_hi: 8,192 x 16-bit (8 BSRAMs) — odd  raw samples (or RLE count)
//   Strict rule: rd_en only asserts when writes are frozen (S_DONE).
//   Synchronous 1-cycle read latency with registered rd_valid & rd_lane_sel_d1.
// =============================================================================
module capture_bram_32k (
    input  wire        clk_sys,

    // Write port (active only during capture states, clk_sys domain)
    input  wire [12:0] wr_row_addr,
    input  wire        we_lo,
    input  wire        we_hi,
    input  wire [15:0] wr_data_lo,
    input  wire [15:0] wr_data_hi,

    // Read port (active only when capture is frozen in S_DONE, clk_rd domain)
    input  wire        clk_rd,
    input  wire        rst_rd,
    input  wire        rd_en,
    input  wire [12:0] rd_row_addr,
    input  wire        rd_lane_sel,
    output reg  [15:0] rd_data_lo,
    output reg  [15:0] rd_data_hi,
    output reg         rd_valid,
    output reg         rd_lane_sel_d1
);

    // No async reset on memory arrays -> clean Gowin SDPB BSRAM inference
    reg [15:0] mem_lo [0:8191];
    reg [15:0] mem_hi [0:8191];

    always @(posedge clk_sys) begin
        if (we_lo)
            mem_lo[wr_row_addr] <= wr_data_lo;
        if (we_hi)
            mem_hi[wr_row_addr] <= wr_data_hi;
    end

    always @(posedge clk_rd) begin
        if (rd_en) begin
            rd_data_lo <= mem_lo[rd_row_addr];
            rd_data_hi <= mem_hi[rd_row_addr];
        end
    end

    always @(posedge clk_rd or posedge rst_rd) begin
        if (rst_rd) begin
            rd_valid       <= 1'b0;
            rd_lane_sel_d1 <= 1'b0;
        end else begin
            rd_valid       <= rd_en;
            rd_lane_sel_d1 <= rd_lane_sel;
        end
    end

endmodule
