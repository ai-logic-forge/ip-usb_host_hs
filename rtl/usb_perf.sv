//-----------------------------------------------------------------
// Performance counters, in one small RAM that is walked all the time.
// Events wait for their turn: they are further apart than one round.
//-----------------------------------------------------------------
module usb_perf
    import usb_host_pkg::*;
(
     input               clk_i
    ,input               rst_i
    ,input  perf_event_t event_i
    ,input               sof_i
    ,input               dma_stall_i    // Level, counted in clocks
    ,input  [3:0]        addr_i
    ,output [31:0]       data_o
);

logic [31:0] ram_q [16];
logic [3:0]  index_q;
logic        clear_q;               // First round
logic [11:0] event_q;
logic [10:0] bytes_q;
logic [4:0]  clocks_q [4];

wire [11:0] event_w  = {1'b0, event_i.timeout, event_i.crc_error, event_i.retry, event_i.ping, event_i.nyet,
                        event_i.nak, event_i.rx_packet, event_i.tx_packet, event_i.rx_packet, event_i.tx_packet, sof_i};
wire [3:0]  level_w  = {event_i.idle, event_i.tx_stall, event_i.rx_stall, dma_stall_i};

logic [10:0] add_w;

always_comb
begin
    if (index_q[3:2] == 2'd3)
        add_w = 11'(clocks_q[index_q[1:0]]);
    else if (!event_q[index_q])
        add_w = '0;
    else
        add_w = (index_q == 4'd1 || index_q == 4'd2) ? bytes_q : 11'd1;
end

always_ff @ (posedge clk_i)
if (rst_i)
begin
    index_q <= '0;
    clear_q <= 1'b1;
    event_q <= '0;
end
else
begin
    index_q <= index_q + 4'd1;
    clear_q <= clear_q && (index_q != '1);

    for (int i = 0; i < 12; i++)
        event_q[i] <= event_w[i] || (event_q[i] && index_q != 4'(i));
end

always_ff @ (posedge clk_i)
begin
    for (int i = 0; i < 4; i++)
        clocks_q[i] <= ((clear_q || index_q == 4'(12 + i)) ? 5'd0 : clocks_q[i]) + 5'(level_w[i]);

    if (event_i.tx_packet || event_i.rx_packet)
        bytes_q <= event_i.tx_packet ? event_i.tx_bytes : event_i.rx_bytes;
end

always_ff @ (posedge clk_i)
    ram_q[index_q] <= clear_q ? 32'd0 : (ram_q[index_q] + 32'(add_w));

assign data_o = ram_q[addr_i];

endmodule
