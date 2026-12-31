//-----------------------------------------------------------------
// SBM64 to 64-bit AXI4 master.
//
// Bursts map one to one: btype is AxBURST (0 = fixed, 1 = incr,
// 2 = wrap), len and size are AxLEN and AxSIZE. A read is a single
// command beat; a write carries one command beat per data beat.
// Nothing is buffered: both directions pass straight through at one
// beat per cycle. Add register slices outside to cut the timing paths.
//
// AXI does not order reads against writes, whatever their IDs: a master
// must wait for the response of a write before it reads the same address,
// and for read data before it overwrites it. Any number of bursts can be
// outstanding.
//
// Bursts must obey the AXI4 rules (e.g. not cross a 4KB boundary), they
// are not split. This is checked by assertions.
//-----------------------------------------------------------------
module sbm_axi4
    import sbm_pkg::*;
//-----------------------------------------------------------------
// Params
//-----------------------------------------------------------------
#(
     parameter int         ID_W       = 16      // 1 to 16, unused upper SBM ID bits must be 0
    ,parameter logic [3:0] AXI_CACHE  = 4'b0011 // AxCACHE: normal, non-cacheable, bufferable
    ,parameter logic [2:0] AXI_PROT   = 3'b000  // AxPROT
)
//-----------------------------------------------------------------
// Ports
//-----------------------------------------------------------------
(
     input             clk_i
    ,input             rst_i

    // SBM64 target
    ,input             inport_cvalid_i
    ,output            inport_cready_o
    ,input  sbm_cmd_t  inport_cmd_i
    ,output            inport_rvalid_o
    ,input             inport_rready_i
    ,output sbm_rsp_t  inport_rsp_o

    // AXI4 write address
    ,output            outport_awvalid_o
    ,input             outport_awready_i
    ,output [ID_W-1:0] outport_awid_o
    ,output [31:0]     outport_awaddr_o
    ,output [7:0]      outport_awlen_o
    ,output [2:0]      outport_awsize_o
    ,output [1:0]      outport_awburst_o
    ,output            outport_awlock_o
    ,output [3:0]      outport_awcache_o
    ,output [2:0]      outport_awprot_o
    ,output [3:0]      outport_awqos_o

    // AXI4 write data
    ,output            outport_wvalid_o
    ,input             outport_wready_i
    ,output [63:0]     outport_wdata_o
    ,output [7:0]      outport_wstrb_o
    ,output            outport_wlast_o

    // AXI4 write response
    ,input             outport_bvalid_i
    ,output            outport_bready_o
    ,input  [ID_W-1:0] outport_bid_i
    ,input  [1:0]      outport_bresp_i

    // AXI4 read address
    ,output            outport_arvalid_o
    ,input             outport_arready_i
    ,output [ID_W-1:0] outport_arid_o
    ,output [31:0]     outport_araddr_o
    ,output [7:0]      outport_arlen_o
    ,output [2:0]      outport_arsize_o
    ,output [1:0]      outport_arburst_o
    ,output            outport_arlock_o
    ,output [3:0]      outport_arcache_o
    ,output [2:0]      outport_arprot_o
    ,output [3:0]      outport_arqos_o

    // AXI4 read data
    ,input             outport_rvalid_i
    ,output            outport_rready_o
    ,input  [ID_W-1:0] outport_rid_i
    ,input  [63:0]     outport_rdata_i
    ,input  [1:0]      outport_rresp_i
    ,input             outport_rlast_i
);

//-----------------------------------------------------------------
// Command. The first beat of a write goes to AW and W, which may
// accept it in different cycles.
//-----------------------------------------------------------------
logic aw_done_q;
logic w_done_q;

wire [ID_W-1:0] cmd_id_w = inport_cmd_i.id[ID_W-1:0];

wire write_w   = inport_cvalid_i && inport_cmd_i.write;
wire aw_done_w = aw_done_q || !inport_cmd_i.first || outport_awready_i;
wire w_done_w  = w_done_q  || outport_wready_i;

assign inport_cready_o = inport_cmd_i.write ? (aw_done_w && w_done_w) : outport_arready_i;

always_ff @ (posedge clk_i)
if (rst_i)
begin
    aw_done_q <= 1'b0;
    w_done_q  <= 1'b0;
end
else if (write_w)
begin
    aw_done_q <= aw_done_w && !inport_cready_o;
    w_done_q  <= w_done_w  && !inport_cready_o;
end

assign outport_awvalid_o = write_w && inport_cmd_i.first && !aw_done_q;
assign outport_awid_o    = cmd_id_w;
assign outport_awaddr_o  = inport_cmd_i.addr;
assign outport_awlen_o   = inport_cmd_i.len;
assign outport_awsize_o  = inport_cmd_i.size;
assign outport_awburst_o = inport_cmd_i.btype[1:0];
assign outport_awlock_o  = 1'b0;
assign outport_awcache_o = AXI_CACHE;
assign outport_awprot_o  = AXI_PROT;
assign outport_awqos_o   = 4'd0;

assign outport_wvalid_o  = write_w && !w_done_q;
assign outport_wdata_o   = inport_cmd_i.data;
assign outport_wstrb_o   = inport_cmd_i.strb;
assign outport_wlast_o   = inport_cmd_i.last;

assign outport_arvalid_o = inport_cvalid_i && !inport_cmd_i.write;
assign outport_arid_o    = cmd_id_w;
assign outport_araddr_o  = inport_cmd_i.addr;
assign outport_arlen_o   = inport_cmd_i.len;
assign outport_arsize_o  = inport_cmd_i.size;
assign outport_arburst_o = inport_cmd_i.btype[1:0];
assign outport_arlock_o  = 1'b0;
assign outport_arcache_o = AXI_CACHE;
assign outport_arprot_o  = AXI_PROT;
assign outport_arqos_o   = 4'd0;

//-----------------------------------------------------------------
// Response select: B and R alternate when both are waiting. The
// selection is kept while a beat is stalled.
//-----------------------------------------------------------------
logic stalled_q;
logic sel_b_q;      // last selection

wire sel_b_w = stalled_q ? sel_b_q : (outport_bvalid_i && (!outport_rvalid_i || !sel_b_q));

always_ff @ (posedge clk_i)
if (rst_i)
    stalled_q <= 1'b0;
else
    stalled_q <= inport_rvalid_o && !inport_rready_i;

always_ff @ (posedge clk_i)
if (rst_i)
    sel_b_q <= 1'b0;
else if (inport_rvalid_o)
    sel_b_q <= sel_b_w;

wire [ID_W-1:0] rsp_id_w = sel_b_w ? outport_bid_i : outport_rid_i;

assign inport_rvalid_o  = sel_b_w ? outport_bvalid_i : outport_rvalid_i;
assign outport_bready_o =  sel_b_w && inport_rready_i;
assign outport_rready_o = !sel_b_w && inport_rready_i;

// Write responses carry zero data, as RDATA may change under a stalled B
assign inport_rsp_o.write = sel_b_w;
assign inport_rsp_o.data  = sel_b_w ? 64'd0 : outport_rdata_i;
assign inport_rsp_o.resp  = sel_b_w ? outport_bresp_i : outport_rresp_i;
assign inport_rsp_o.id    = 16'(rsp_id_w);
assign inport_rsp_o.last  = sel_b_w || outport_rlast_i;

//-----------------------------------------------------------------
// Assertions
//-----------------------------------------------------------------
`ifdef VERILATOR
initial assert (ID_W >= 1 && ID_W <= 16);

// Command: upper ID bits unused, no reserved burst types or sizes
assert property (@(posedge clk_i) disable iff (rst_i)
    inport_cvalid_i |-> 16'(cmd_id_w) == inport_cmd_i.id);

assert property (@(posedge clk_i) disable iff (rst_i)
    inport_cvalid_i |-> inport_cmd_i.btype <= 3'd2 && inport_cmd_i.size <= 3'd3);

assert property (@(posedge clk_i) disable iff (rst_i)
    inport_cvalid_i && !inport_cmd_i.write |-> inport_cmd_i.first && inport_cmd_i.last);

// AXI4: incrementing bursts stay within 4KB
wire [2:0]  size_mask_w = 3'((4'd1 << inport_cmd_i.size[1:0]) - 4'd1);
wire [12:0] end_w       = {1'b0, inport_cmd_i.addr[11:3], inport_cmd_i.addr[2:0] & ~size_mask_w} +
                          (13'(inport_cmd_i.len) << inport_cmd_i.size[1:0]);

assert property (@(posedge clk_i) disable iff (rst_i)
    inport_cvalid_i && inport_cmd_i.first && inport_cmd_i.btype == 3'd1 |-> !end_w[12]);

// AXI4: fixed bursts have up to 16 beats
assert property (@(posedge clk_i) disable iff (rst_i)
    inport_cvalid_i && inport_cmd_i.first && inport_cmd_i.btype == 3'd0 |-> inport_cmd_i.len < 8'd16);

// AXI4: wrapping bursts are aligned and have 2, 4, 8 or 16 beats
assert property (@(posedge clk_i) disable iff (rst_i)
    inport_cvalid_i && inport_cmd_i.first && inport_cmd_i.btype == 3'd2 |->
    (inport_cmd_i.len inside {8'd1, 8'd3, 8'd7, 8'd15}) &&
    (inport_cmd_i.addr[2:0] & size_mask_w) == 3'd0);

// Write bursts: first and last agree with the length
logic       burst_q;
logic [7:0] left_q;

wire [7:0] left_w = inport_cmd_i.first ? inport_cmd_i.len : left_q;

always_ff @ (posedge clk_i)
if (rst_i)
    burst_q <= 1'b0;
else if (inport_cvalid_i && inport_cready_o)
    burst_q <= !inport_cmd_i.last;

always_ff @ (posedge clk_i)
if (inport_cvalid_i && inport_cready_o)
    left_q <= left_w - 8'd1;

assert property (@(posedge clk_i) disable iff (rst_i)
    inport_cvalid_i |-> inport_cmd_i.first == !burst_q);

assert property (@(posedge clk_i) disable iff (rst_i)
    inport_cvalid_i && inport_cmd_i.write |-> inport_cmd_i.last == (left_w == 8'd0));

// Stalled beats hold steady
assert property (@(posedge clk_i) disable iff (rst_i)
    inport_cvalid_i && !inport_cready_o |=>
    inport_cvalid_i && $stable(inport_cmd_i));

assert property (@(posedge clk_i) disable iff (rst_i)
    inport_rvalid_o && !inport_rready_i |=>
    inport_rvalid_o && $stable(inport_rsp_o));
`endif

endmodule
