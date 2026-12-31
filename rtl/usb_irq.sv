//-----------------------------------------------------------------
// Interrupt status. Events win over a clear in the same cycle.
//-----------------------------------------------------------------
module usb_irq
    import usb_host_pkg::*;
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
     input                             clk_i
    ,input                             rst_i

    // Events
    ,input  port_event_t               port_event_i
    ,input                             dma_error_i
    ,input  [CHANNELS-1:0]             chan_done_i
    ,input  channel_result_t [CHANNELS-1:0] chan_result_i
    ,input  [CHANNELS-1:0]             chan_start_i

    // Registers
    ,input  [31:0]                     wdata_i
    ,input                             status_write_i
    ,input                             enable_write_i
    ,input                             change_write_i
    ,input                             chan_status_write_i
    ,input                             chan_enable_write_i
    ,input  [CHAN_W-1:0]               chan_i
    ,output [8:0]                      status_o
    ,output [8:0]                      enable_o
    ,output [4:0]                      change_o
    ,output [7:0]                      chan_status_o
    ,output [7:0]                      chan_enable_o
    ,output [CHANNELS-1:0]             chan_irq_o
    ,output                            irq_o
);

//-----------------------------------------------------------------
// Global
//-----------------------------------------------------------------
logic [8:0] status_q;
logic [8:0] enable_q;
logic [4:0] change_q;

wire [8:0] event_w  = {port_event_i.resumed, port_event_i.sof, dma_error_i, port_event_i.overcurrent, port_event_i.error,
                       port_event_i.enabled, port_event_i.reset_done, port_event_i.disconnect, port_event_i.connect};
wire [4:0] change_w = {port_event_i.reset_done, port_event_i.overcurrent, port_event_i.resumed,
                       port_event_i.disconnect || port_event_i.error, port_event_i.connect || port_event_i.disconnect};

always_ff @ (posedge clk_i)
if (rst_i)
begin
    status_q <= '0;
    enable_q <= '0;
    change_q <= '0;
end
else
begin
    status_q <= (status_q & ~(status_write_i ? wdata_i[8:0] : 9'd0)) | event_w;
    change_q <= (change_q & ~(change_write_i ? wdata_i[4:0] : 5'd0)) | change_w;

    if (enable_write_i)
        enable_q <= wdata_i[8:0];
end

//-----------------------------------------------------------------
// Channels. The end of a transfer is one event, by its result
//-----------------------------------------------------------------
logic [CHANNELS-1:0] pending_q;
logic [2:0]          kind_q [CHANNELS];
logic [7:0]          chan_enable_q [CHANNELS];
logic [CHANNELS-1:0] chan_irq_w;

function automatic logic [2:0] kind(input channel_result_t result);
    case (result.code)
    RES_OK:                          kind = result.short_packet ? 3'd1 : 3'd0;
    RES_CANCELLED, RES_DISCONNECTED: kind = 3'd2;
    RES_STALL:                       kind = 3'd3;
    RES_BABBLE:                      kind = 3'd5;
    RES_OVERFLOW:                    kind = 3'd6;
    RES_DMA:                         kind = 3'd7;
    default:                         kind = 3'd4;
    endcase
endfunction

always_ff @ (posedge clk_i)
if (rst_i)
begin
    pending_q <= '0;

    for (int i = 0; i < CHANNELS; i++)
        chan_enable_q[i] <= '0;
end
else
begin
    for (int i = 0; i < CHANNELS; i++)
    begin
        if (chan_done_i[i])
            pending_q[i] <= 1'b1;
        else if (chan_start_i[i] || (chan_status_write_i && chan_i == CHAN_W'(i) && wdata_i[{2'd0, kind_q[i]}]))
            pending_q[i] <= 1'b0;
    end

    if (chan_enable_write_i)
        chan_enable_q[chan_i] <= wdata_i[7:0];
end

always_ff @ (posedge clk_i)
for (int i = 0; i < CHANNELS; i++)
    if (chan_done_i[i])
        kind_q[i] <= kind(chan_result_i[i]);

always_comb
for (int i = 0; i < CHANNELS; i++)
    chan_irq_w[i] = pending_q[i] && chan_enable_q[i][kind_q[i]];

assign status_o      = status_q;
assign enable_o      = enable_q;
assign change_o      = change_q;
assign chan_status_o = {7'd0, pending_q[chan_i]} << kind_q[chan_i];
assign chan_enable_o = chan_enable_q[chan_i];
assign chan_irq_o    = chan_irq_w;

//-----------------------------------------------------------------
// Output
//-----------------------------------------------------------------
logic irq_q;

always_ff @ (posedge clk_i)
if (rst_i)
    irq_q <= 1'b0;
else
    irq_q <= ((status_q & enable_q) != '0) || (chan_irq_w != '0);

assign irq_o = irq_q;

endmodule
