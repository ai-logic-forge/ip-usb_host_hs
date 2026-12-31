//-----------------------------------------------------------------
// CRC5 of a token, as sent: crc_o[0] is the first bit on the bus
//-----------------------------------------------------------------
module usb_crc5
(
     input  [10:0] data_i
    ,output [4:0]  crc_o
);

logic [4:0] crc_w;

always_comb
begin
    crc_w = 5'h1f;

    for (int i = 0; i < 11; i++)
        crc_w = {crc_w[3:0], 1'b0} ^ ((crc_w[4] ^ data_i[i]) ? 5'h05 : 5'h00);
end

for (genvar i = 0; i < 5; i++)
begin : g_out
    assign crc_o[i] = ~crc_w[4 - i];
end

endmodule
