//-----------------------------------------------------------------
// Packet buffers: two of 1 KB each way. One clock writes, the other reads.
//
// A packet starts at the byte offset in its first word that it has in
// memory, so neither side has to shift bytes. It wraps around at the end
// of its buffer, into the bytes that were skipped at the start.
//-----------------------------------------------------------------
module usb_packet_ram
(
    // To USB
     input         sys_clk_i
    ,input  [7:0]  fill_addr_i      // {buffer, word}
    ,input  [7:0]  fill_strb_i
    ,input  [63:0] fill_data_i
    ,input         drain_read_i
    ,input  [7:0]  drain_addr_i
    ,output [63:0] drain_data_o

    // From USB
    ,input         usb_clk_i
    ,input  [7:0]  tx_addr_i
    ,output [63:0] tx_data_o
    ,input         rx_write_i
    ,input  [10:0] rx_addr_i        // {buffer, byte}
    ,input  [7:0]  rx_data_i
);

usb_packet_ram_half
u_tx
(
     .wr_clk_i(sys_clk_i)
    ,.wr_addr_i(fill_addr_i)
    ,.wr_strb_i(fill_strb_i)
    ,.wr_data_i(fill_data_i)
    ,.rd_clk_i(usb_clk_i)
    ,.rd_en_i(1'b1)
    ,.rd_addr_i(tx_addr_i)
    ,.rd_data_o(tx_data_o)
);

usb_packet_ram_half
u_rx
(
     .wr_clk_i(usb_clk_i)
    ,.wr_addr_i(rx_addr_i[10:3])
    ,.wr_strb_i({7'd0, rx_write_i} << rx_addr_i[2:0])
    ,.wr_data_i({8{rx_data_i}})
    ,.rd_clk_i(sys_clk_i)
    ,.rd_en_i(drain_read_i)
    ,.rd_addr_i(drain_addr_i)
    ,.rd_data_o(drain_data_o)
);

endmodule

module usb_packet_ram_half
(
     input         wr_clk_i
    ,input  [7:0]  wr_addr_i
    ,input  [7:0]  wr_strb_i
    ,input  [63:0] wr_data_i
    ,input         rd_clk_i
    ,input         rd_en_i
    ,input  [7:0]  rd_addr_i
    ,output [63:0] rd_data_o
);

for (genvar i = 0; i < 2; i++)
begin : g_word
    logic [31:0] ram_q [256];
    logic [31:0] rd_data_q;

    always_ff @ (posedge wr_clk_i)
    for (int b = 0; b < 4; b++)
        if (wr_strb_i[i*4 + b])
            ram_q[wr_addr_i][b*8 +: 8] <= wr_data_i[i*32 + b*8 +: 8];

    always_ff @ (posedge rd_clk_i)
    if (rd_en_i)
        rd_data_q <= ram_q[rd_addr_i];

    assign rd_data_o[i*32 +: 32] = rd_data_q;
end

endmodule
