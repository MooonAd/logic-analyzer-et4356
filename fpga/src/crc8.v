// =============================================================================
// crc8.v — Combinational Byte-Wise CRC-8-ATM/ITU
//   poly = 0x07, init = 0x00, refin = false, refout = false, xorout = 0x00
//   Golden vectors: "123456789" -> 0xF4; [0x01, 0x00] -> 0x15
// =============================================================================
module crc8 (
    input  wire [7:0] crc_in,
    input  wire [7:0] data_in,
    output reg  [7:0] crc_out
);

    integer i;
    reg [7:0] c;

    always @(*) begin
        c = crc_in ^ data_in;
        for (i = 0; i < 8; i = i + 1) begin
            if (c[7])
                c = {c[6:0], 1'b0} ^ 8'h07;
            else
                c = {c[6:0], 1'b0};
        end
        crc_out = c;
    end

endmodule
