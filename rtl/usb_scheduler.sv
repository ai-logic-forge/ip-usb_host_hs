//-----------------------------------------------------------------
// Picks a channel for the next transaction and one for the next fetch,
// each in turn after the last one. Periodic channels go first.
//-----------------------------------------------------------------
module usb_scheduler
//-----------------------------------------------------------------
// Params
//-----------------------------------------------------------------
#(
     parameter int CHANNELS = 8
    ,parameter int CHAN_W   = 3
)
//-----------------------------------------------------------------
// Ports
//-----------------------------------------------------------------
(
     input  [CHANNELS-1:0] xact_i           // Can have a transaction now
    ,input  [CHANNELS-1:0] periodic_i
    ,input  [CHAN_W-1:0]   xact_last_i
    ,output                xact_valid_o
    ,output [CHAN_W-1:0]   xact_chan_o

    ,input  [CHANNELS-1:0] fetch_first_i    // Have nothing to send yet
    ,input  [CHANNELS-1:0] fetch_i          // Could have a packet more
    ,input  [CHAN_W-1:0]   fetch_last_i
    ,output                fetch_valid_o
    ,output [CHAN_W-1:0]   fetch_chan_o
);

wire [CHANNELS-1:0] urgent_w     = xact_i & periodic_i;
wire [CHANNELS-1:0] xact_mask_w  = (urgent_w != '0) ? urgent_w : xact_i;
wire [CHANNELS-1:0] fetch_mask_w = (fetch_first_i != '0) ? fetch_first_i : fetch_i;

usb_round_robin
#(
     .CHANNELS(CHANNELS)
    ,.CHAN_W(CHAN_W)
)
u_xact
(
     .request_i(xact_mask_w)
    ,.last_i(xact_last_i)
    ,.chan_o(xact_chan_o)
);

usb_round_robin
#(
     .CHANNELS(CHANNELS)
    ,.CHAN_W(CHAN_W)
)
u_fetch
(
     .request_i(fetch_mask_w)
    ,.last_i(fetch_last_i)
    ,.chan_o(fetch_chan_o)
);

assign xact_valid_o  = (xact_i != '0);
assign fetch_valid_o = (fetch_mask_w != '0);

endmodule

//-----------------------------------------------------------------
// The first request above last_i, or else the first of all
//-----------------------------------------------------------------
module usb_round_robin
#(
     parameter int CHANNELS = 8
    ,parameter int CHAN_W   = 3
)
(
     input  [CHANNELS-1:0] request_i
    ,input  [CHAN_W-1:0]   last_i
    ,output [CHAN_W-1:0]   chan_o
);

logic [CHANNELS-1:0] above_w;
logic [CHANNELS-1:0] mask_w;
logic [CHAN_W-1:0]   chan_w;

always_comb
begin
    for (int i = 0; i < CHANNELS; i++)
        above_w[i] = request_i[i] && (CHAN_W'(i) > last_i);

    mask_w = (above_w != '0) ? above_w : request_i;
    chan_w = '0;

    for (int i = CHANNELS - 1; i >= 0; i--)
        if (mask_w[i])
            chan_w = CHAN_W'(i);
end

assign chan_o = chan_w;

endmodule
