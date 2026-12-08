// =============================================================================
// crc16.v — Combinational Byte-Wise CRC-16-CCITT-FALSE
//   poly = 0x1021, init = 0xFFFF, refin = false, refout = false, xorout = 0x0000
//   Golden vector: "123456789" -> 0x29B1 (wire LE: 0xB1, 0x29)
// =============================================================================
module crc16 (
    input  wire [15:0] crc_in,
    input  wire [7:0]  data_in,
    output reg  [15:0] crc_out
);

    integer i;
    reg [15:0] c;

    always @(*) begin
        c = crc_in ^ {data_in, 8'h00};
        for (i = 0; i < 8; i = i + 1) begin
            if (c[15])
                c = {c[14:0], 1'b0} ^ 16'h1021;
            else
                c = {c[14:0], 1'b0};
        end
        crc_out = c;
    end

endmodule
