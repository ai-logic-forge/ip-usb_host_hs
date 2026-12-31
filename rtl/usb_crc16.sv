//-----------------------------------------------------------------
// CRC16 of packet data, one byte per step. Starts at 16'hffff. The
// complement is sent, low byte first. A good packet, with its CRC, leaves
// 16'hb001.
//-----------------------------------------------------------------
module usb_crc16
(
     input  [15:0] crc_i
    ,input  [7:0]  data_i
    ,output [15:0] crc_o
);

logic [15:0] crc_w;

always_comb
begin
    crc_w = crc_i;

    for (int i = 0; i < 8; i++)
        crc_w = {1'b0, crc_w[15:1]} ^ ((crc_w[0] ^ data_i[i]) ? 16'ha001 : 16'h0000);
end

assign crc_o = crc_w;

endmodule
