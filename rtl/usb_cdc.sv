//-----------------------------------------------------------------
// Two flop synchroniser for unrelated single bits
//-----------------------------------------------------------------
module usb_cdc_sync
#(
     parameter int WIDTH = 1
)
(
     input              clk_i
    ,input              rst_i
    ,input  [WIDTH-1:0] async_i
    ,output [WIDTH-1:0] sync_o
);

(* ASYNC_REG = "TRUE" *) logic [WIDTH-1:0] meta_q;
(* ASYNC_REG = "TRUE" *) logic [WIDTH-1:0] sync_q;

always_ff @ (posedge clk_i)
if (rst_i)
begin
    meta_q <= '0;
    sync_q <= '0;
end
else
begin
    meta_q <= async_i;
    sync_q <= meta_q;
end

assign sync_o = sync_q;

endmodule

//-----------------------------------------------------------------
// Single cycle events to another clock. Events of one bit have to be at
// least three cycles of the slower clock apart.
//-----------------------------------------------------------------
module usb_cdc_pulse
#(
     parameter int WIDTH = 1
)
(
     input              src_clk_i
    ,input              src_rst_i
    ,input  [WIDTH-1:0] pulse_i
    ,input              dst_clk_i
    ,input              dst_rst_i
    ,output [WIDTH-1:0] pulse_o
);

logic [WIDTH-1:0] toggle_q;
logic [WIDTH-1:0] last_q;
wire  [WIDTH-1:0] sync_w;

always_ff @ (posedge src_clk_i)
if (src_rst_i)
    toggle_q <= '0;
else
    toggle_q <= toggle_q ^ pulse_i;

usb_cdc_sync
#(
    .WIDTH(WIDTH)
)
u_sync
(
     .clk_i(dst_clk_i)
    ,.rst_i(dst_rst_i)
    ,.async_i(toggle_q)
    ,.sync_o(sync_w)
);

always_ff @ (posedge dst_clk_i)
if (dst_rst_i)
    last_q <= '0;
else
    last_q <= sync_w;

assign pulse_o = sync_w ^ last_q;

endmodule

//-----------------------------------------------------------------
// Register accesses to another clock, one at a time. Address and data
// are still while their toggle crosses, and so is the read data on the
// way back, so a value is always read as a whole.
//
// req_i is held until ack_o, which has the read data with it. On the
// other side access_o is a single cycle, with rdata_i in the same one.
//-----------------------------------------------------------------
module usb_cdc_access
#(
     parameter int ADDR_W = 10
)
(
     input               clk_i
    ,input               rst_i
    ,input               req_i
    ,input               write_i
    ,input  [ADDR_W-1:0] addr_i
    ,input  [31:0]       wdata_i
    ,output              ack_o
    ,output [31:0]       rdata_o

    ,input               dst_clk_i
    ,input               dst_rst_i
    ,output              access_o
    ,output              write_o
    ,output [ADDR_W-1:0] addr_o
    ,output [31:0]       wdata_o
    ,input  [31:0]       rdata_i
);

logic              busy_q;
logic              req_q;
logic              write_q;
logic [ADDR_W-1:0] addr_q;
logic [31:0]       wdata_q;
wire               ack_sync_w;

logic              ack_q;
logic [31:0]       rdata_q;
wire               req_sync_w;

//-----------------------------------------------------------------
// Source
//-----------------------------------------------------------------
wire start_w = req_i && !busy_q;
wire done_w  = busy_q && (ack_sync_w == req_q);

always_ff @ (posedge clk_i)
if (rst_i)
begin
    busy_q <= 1'b0;
    req_q  <= 1'b0;
end
else
begin
    busy_q <= start_w || (busy_q && !done_w);
    req_q  <= req_q ^ start_w;
end

always_ff @ (posedge clk_i)
if (start_w)
begin
    write_q <= write_i;
    addr_q  <= addr_i;
    wdata_q <= wdata_i;
end

usb_cdc_sync u_ack (.clk_i(clk_i), .rst_i(rst_i), .async_i(ack_q), .sync_o(ack_sync_w));

assign ack_o   = done_w;
assign rdata_o = rdata_q;

//-----------------------------------------------------------------
// Destination
//-----------------------------------------------------------------
usb_cdc_sync u_req (.clk_i(dst_clk_i), .rst_i(dst_rst_i), .async_i(req_q), .sync_o(req_sync_w));

always_ff @ (posedge dst_clk_i)
if (dst_rst_i)
    ack_q <= 1'b0;
else
    ack_q <= req_sync_w;

always_ff @ (posedge dst_clk_i)
if (access_o)
    rdata_q <= rdata_i;

assign access_o = (req_sync_w != ack_q);
assign write_o  = write_q;
assign addr_o   = addr_q;
assign wdata_o  = wdata_q;

endmodule
