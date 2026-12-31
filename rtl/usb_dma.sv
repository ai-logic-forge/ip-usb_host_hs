//-----------------------------------------------------------------
// DMA between the packet buffers and an SBM64 bus, one buffer at a time.
//
// A packet has the same byte offset in its buffer as in memory, so whole
// words are copied, with byte strobes for the first and the last one.
// Bursts do not cross 64 bytes. Several can be outstanding: they have the
// same ID, so their responses are in order.
//
// A buffer is acknowledged after the last response, of reads and writes.
//-----------------------------------------------------------------
module usb_dma
    import sbm_pkg::*;
    import usb_host_pkg::*;
//-----------------------------------------------------------------
// Params
//-----------------------------------------------------------------
#(
     parameter int BURSTS = 4   // Outstanding, up to 7
)
//-----------------------------------------------------------------
// Ports
//-----------------------------------------------------------------
(
     input             clk_i
    ,input             rst_i

    ,input             enable_i     // Low while the USB side is in reset, which has all toggles at 0

    // Buffers: 0 and 1 are filled from memory, 2 and 3 are drained to it
    ,input  [3:0]      req_toggle_i
    ,output [3:0]      ack_toggle_o
    ,output [3:0]      error_o
    ,output [1:0]      buffer_o
    ,input  dma_desc_t desc_i
    ,output            busy_o
    ,output            error_event_o
    ,output            stall_o

    // Packet RAM
    ,output [7:0]      fill_addr_o
    ,output [7:0]      fill_strb_o
    ,output [63:0]     fill_data_o
    ,output            drain_read_o
    ,output [7:0]      drain_addr_o
    ,input  [63:0]     drain_data_i

    // SBM64
    ,output            outport_cvalid_o
    ,input             outport_cready_i
    ,output sbm_cmd_t  outport_cmd_o
    ,input             outport_rvalid_i
    ,output            outport_rready_o
    ,input  sbm_rsp_t  outport_rsp_i
);

typedef enum logic [1:0] {IDLE, LOAD, RUN, DONE} state_t;

state_t      state_q;
state_t      state_d;
logic [3:0]  ack_q;
logic [3:0]  error_q;
logic [1:0]  buffer_q;
logic [2:0]  head_q;        // Bytes before the packet in its first word
logic [2:0]  tail_q;        // Bytes in its last word, 0 is 8
logic [28:0] addr_q;        // Of the next command, in words
logic [7:0]  cmd_left_q;    // Words without a command
logic [7:0]  ram_left_q;    // Words not yet written to or read from the RAM
logic        ram_first_q;
logic [6:0]  ram_ptr_q;
logic [2:0]  pending_q;     // Bursts without their last response
logic        valid_q;       // Drain: a word is waiting for the bus
logic        begin_q;       // Drain: it begins a burst
logic [2:0]  beat_q;        // Drain: beats left in its burst after it
logic [2:0]  burst_q;

//-----------------------------------------------------------------
// Next buffer, in turn
//-----------------------------------------------------------------
wire [3:0]   request_w = enable_i ? (req_toggle_i ^ ack_q) : 4'd0;
logic [1:0]  next_w;

always_comb
begin
    next_w = buffer_q;

    for (int i = 4; i > 0; i--)
        if (request_w[buffer_q + 2'(i)])
            next_w = buffer_q + 2'(i);
end

wire         drain_w = buffer_q[1];
wire [10:0]  span_w  = desc_i.length + 11'(desc_i.addr[2:0]);
wire [7:0]   words_w = 8'((12'(span_w) + 12'd7) >> 3);

//-----------------------------------------------------------------
// Handshakes
//-----------------------------------------------------------------
wire         run_w       = (state_q == RUN);
wire         room_w      = (pending_q != 3'(BURSTS));
wire         cmd_w       = outport_cvalid_o && outport_cready_i;
wire         rsp_w       = outport_rvalid_i && outport_rready_o;
wire         burst_end_w = cmd_w && outport_cmd_o.last;
wire         rsp_last_w  = rsp_w && outport_rsp_i.last;
wire         rsp_error_w = rsp_w && (outport_rsp_i.resp != 2'd0);
wire         fill_w      = rsp_w && !drain_w;
wire         read_w      = run_w && drain_w && (ram_left_q != '0) && (!valid_q || cmd_w);
wire         ram_step_w  = fill_w || read_w;

// Up to the next 64 bytes, less one
wire [2:0]   to_line_w   = ~addr_q[2:0];
wire [2:0]   burst_w     = (cmd_left_q > 8'(to_line_w)) ? to_line_w : 3'(cmd_left_q - 8'd1);

always_comb
begin
    state_d = state_q;

    case (state_q)
    IDLE:
        if (request_w != '0)
            state_d = LOAD;
    LOAD:
        state_d = RUN;
    RUN:
        if (cmd_left_q == '0 && pending_q == '0 && !valid_q)
            state_d = DONE;
    default:
        state_d = IDLE;
    endcase
end

always_ff @ (posedge clk_i)
if (rst_i)
    state_q <= IDLE;
else
    state_q <= state_d;

always_ff @ (posedge clk_i)
if (rst_i)
begin
    ack_q    <= '0;
    error_q  <= '0;
    buffer_q <= '0;
end
else
begin
    if (state_q == IDLE)
        buffer_q <= next_w;

    if (state_q == LOAD)
        error_q[buffer_q] <= 1'b0;
    else if (rsp_error_w)
        error_q[buffer_q] <= 1'b1;

    if (!enable_i)
        ack_q <= '0;
    else if (state_q == DONE)
        ack_q[buffer_q] <= !ack_q[buffer_q];
end

//-----------------------------------------------------------------
// Commands
//-----------------------------------------------------------------
wire [7:0] cmd_step_w = drain_w ? 8'd1 : (8'(burst_w) + 8'd1);

always_ff @ (posedge clk_i)
if (state_q == LOAD)
begin
    head_q     <= desc_i.addr[2:0];
    tail_q     <= span_w[2:0];
    addr_q     <= desc_i.addr[31:3];
    cmd_left_q <= words_w;
end
else if (cmd_w)
begin
    addr_q     <= addr_q + 29'(cmd_step_w);
    cmd_left_q <= cmd_left_q - cmd_step_w;
end

always_ff @ (posedge clk_i)
if (rst_i)
    pending_q <= '0;
else
    pending_q <= pending_q + 3'(burst_end_w) - 3'(rsp_last_w);

always_ff @ (posedge clk_i)
if (rst_i)
    valid_q <= 1'b0;
else if (read_w)
    valid_q <= 1'b1;
else if (cmd_w)
    valid_q <= 1'b0;

// Place in the burst
always_ff @ (posedge clk_i)
if (state_q == LOAD)
    begin_q <= 1'b1;
else if (cmd_w && drain_w)
begin
    begin_q <= outport_cmd_o.last;
    burst_q <= outport_cmd_o.len[2:0];
    beat_q  <= (begin_q ? burst_w : beat_q) - 3'd1;
end


wire       cmd_final_w  = (cmd_left_q == 8'd1);
logic      cmd_first_q;

always_ff @ (posedge clk_i)
if (state_q == LOAD)
    cmd_first_q <= 1'b1;
else if (cmd_w)
    cmd_first_q <= 1'b0;

function automatic logic [7:0] strobes(input logic first, input logic last, input logic [2:0] head, input logic [2:0] tail);
    strobes = (first ? (8'hff << head) : 8'hff) & (last ? (8'hff >> (3'd0 - tail)) : 8'hff);
endfunction

assign outport_cvalid_o    = run_w && (cmd_left_q != '0) && (drain_w ? (valid_q && (room_w || !begin_q)) : room_w);
assign outport_cmd_o.addr  = {addr_q, 3'b000};
assign outport_cmd_o.data  = drain_data_i;
assign outport_cmd_o.strb  = drain_w ? strobes(cmd_first_q, cmd_final_w, head_q, tail_q) : 8'hff;
assign outport_cmd_o.id    = 16'd0;
assign outport_cmd_o.len   = {5'd0, (drain_w && !begin_q) ? burst_q : burst_w};
assign outport_cmd_o.write = drain_w;
assign outport_cmd_o.first = !drain_w || begin_q;
assign outport_cmd_o.last  = !drain_w || (begin_q ? (burst_w == '0) : (beat_q == '0));
assign outport_cmd_o.btype = 3'd1;
assign outport_cmd_o.size  = 3'd3;
assign outport_rready_o    = run_w;

//-----------------------------------------------------------------
// Packet RAM
//-----------------------------------------------------------------
always_ff @ (posedge clk_i)
if (state_q == LOAD)
begin
    ram_left_q  <= words_w;
    ram_first_q <= 1'b1;
    ram_ptr_q   <= '0;
end
else if (ram_step_w)
begin
    ram_left_q  <= ram_left_q - 8'd1;
    ram_first_q <= 1'b0;
    ram_ptr_q   <= ram_ptr_q + 7'd1;
end

assign fill_addr_o  = {buffer_q[0], ram_ptr_q};
assign fill_strb_o  = fill_w ? strobes(ram_first_q, ram_left_q == 8'd1, head_q, tail_q) : 8'h00;
assign fill_data_o  = outport_rsp_i.data;
assign drain_read_o = read_w;
assign drain_addr_o = {buffer_q[0], ram_ptr_q};

assign ack_toggle_o  = ack_q;
assign error_o       = error_q;
assign buffer_o      = buffer_q;
assign busy_o        = (state_q != IDLE);
assign error_event_o = rsp_error_w;
assign stall_o       = outport_cvalid_o && !outport_cready_i;

//-----------------------------------------------------------------
// Assertions
//-----------------------------------------------------------------
`ifdef VERILATOR
logic [31:0] check_start_q;
logic [31:0] check_end_q;

always_ff @ (posedge clk_i)
if (state_q == LOAD)
begin
    check_start_q <= {desc_i.addr[31:3], 3'b000};
    check_end_q   <= desc_i.addr + 32'(desc_i.length);
end

assert property (@(posedge clk_i) disable iff (rst_i)
    outport_cvalid_o |-> outport_cmd_o.addr >= check_start_q && outport_cmd_o.addr < check_end_q);

assert property (@(posedge clk_i) disable iff (rst_i)
    outport_cvalid_o && !outport_cready_i |=> outport_cvalid_o && $stable(outport_cmd_o));

assert property (@(posedge clk_i) disable iff (rst_i)
    outport_rvalid_i |-> run_w && pending_q != '0 && outport_rsp_i.write == drain_w);

assert property (@(posedge clk_i) disable iff (rst_i)
    state_q == DONE |-> ram_left_q == '0);
`endif

endmodule
