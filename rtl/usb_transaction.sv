//-----------------------------------------------------------------
// One USB transaction at a time: token, data and handshake, with the
// times between packets. Knows nothing of transfers or retries.
//
// A start is taken when ready_o is high. The transaction ends with done_o,
// with its result in the same cycle. The next packet then waits for the
// rest of the gap that USB wants.
//-----------------------------------------------------------------
module usb_transaction
    import usb_host_pkg::*;
//-----------------------------------------------------------------
// Params
//-----------------------------------------------------------------
#(
     parameter int TX_GAP     = 16  // Clocks from our packet's end to our next one (88 bit times and up)
    ,parameter int RX_TIMEOUT = 100 // Clocks to wait for a response (736 to 816 bit times)
)
//-----------------------------------------------------------------
// Ports
//-----------------------------------------------------------------
(
     input               clk_i
    ,input               rst_i

    // Transaction
    ,input               start_i
    ,input  xact_req_t   req_i
    ,output              ready_o
    ,output              done_o
    ,output result_t     result_o
    ,output [10:0]       length_o       // Received
    ,input               overrun_i      // Microframe is over: give up on a packet

    // Packet RAM
    ,output [7:0]        tx_ram_addr_o  // {buffer, word}
    ,input  [63:0]       tx_ram_data_i
    ,output              rx_ram_write_o
    ,output [10:0]       rx_ram_addr_o  // {buffer, byte}
    ,output [7:0]        rx_ram_data_o

    // PHY
    ,output              tx_valid_o
    ,output [7:0]        tx_data_o
    ,input               tx_ready_i
    ,input               rx_active_i
    ,input               rx_valid_i
    ,input  [7:0]        rx_data_i
    ,input               rx_error_i
);

typedef enum logic [2:0]
{
    IDLE,
    TOKEN,
    DATA,
    WAIT_RX,
    RECEIVE,
    ACK,
    DRAIN       // Wait for the end of a packet that should not be
} state_t;

state_t      state_q;
state_t      state_d;
xact_req_t   req_q;
result_t     result_q;
logic [10:0] length_q;
logic [6:0]  timer_q;
logic [4:0]  gap_q;

//-----------------------------------------------------------------
// Transmitter
//-----------------------------------------------------------------
wire        tx_busy_w;
wire        tx_done_w;
logic [3:0] tx_pid_w;
wire        tx_state_w = (state_q == TOKEN) || (state_q == DATA) || (state_q == ACK);

always_comb
begin
    case (req_q.kind)
    XACT_OUT:   tx_pid_w = PID_OUT;
    XACT_IN:    tx_pid_w = PID_IN;
    XACT_SETUP: tx_pid_w = PID_SETUP;
    XACT_PING:  tx_pid_w = PID_PING;
    default:    tx_pid_w = PID_SOF;
    endcase

    if (state_q == DATA)
        tx_pid_w = req_q.toggle ? PID_DATA1 : PID_DATA0;
    else if (state_q == ACK)
        tx_pid_w = PID_ACK;
end

usb_tx
u_tx
(
     .clk_i(clk_i)
    ,.rst_i(rst_i)
    ,.start_i(tx_state_w && (gap_q == '0))
    ,.pid_i(tx_pid_w)
    ,.is_token_i(state_q == TOKEN)
    ,.is_data_i(state_q == DATA)
    ,.token_i(req_q.token)
    ,.length_i(req_q.length)
    ,.offset_i(req_q.offset)
    ,.busy_o(tx_busy_w)
    ,.done_o(tx_done_w)
    ,.ram_addr_o(tx_ram_addr_o[6:0])
    ,.ram_data_i(tx_ram_data_i)
    ,.tx_valid_o(tx_valid_o)
    ,.tx_data_o(tx_data_o)
    ,.tx_ready_i(tx_ready_i)
);

assign tx_ram_addr_o[7] = req_q.buffer;

always_ff @ (posedge clk_i)
if (rst_i)
    gap_q <= '0;
else if (tx_done_w)
    gap_q <= 5'(TX_GAP);
else if (gap_q != '0 && !tx_busy_w)
    gap_q <= gap_q - 5'd1;

//-----------------------------------------------------------------
// Receiver
//-----------------------------------------------------------------
wire        rx_done_w;
wire [3:0]  rx_pid_w;
wire        rx_pid_ok_w;
wire        rx_bare_w;
wire        rx_crc_ok_w;
wire [10:0] rx_length_w;
wire        rx_phy_error_w;
wire        rx_write_w;
wire [9:0]  rx_index_w;

usb_rx
u_rx
(
     .clk_i(clk_i)
    ,.rst_i(rst_i)
    ,.rx_active_i(rx_active_i)
    ,.rx_valid_i(rx_valid_i)
    ,.rx_data_i(rx_data_i)
    ,.rx_error_i(rx_error_i)
    ,.done_o(rx_done_w)
    ,.pid_o(rx_pid_w)
    ,.pid_ok_o(rx_pid_ok_w)
    ,.bare_o(rx_bare_w)
    ,.crc_ok_o(rx_crc_ok_w)
    ,.length_o(rx_length_w)
    ,.error_o(rx_phy_error_w)
    ,.write_o(rx_write_w)
    ,.index_o(rx_index_w)
    ,.data_o(rx_ram_data_o)
);

assign rx_ram_write_o = rx_write_w && (state_q == RECEIVE) && (req_q.kind == XACT_IN);
assign rx_ram_addr_o  = {req_q.buffer, rx_index_w + {7'd0, req_q.offset}};

//-----------------------------------------------------------------
// What a received packet means for this transaction
//-----------------------------------------------------------------
wire      is_in_w = (req_q.kind == XACT_IN);
result_t  rx_result_w;

always_comb
begin
    rx_result_w = RES_PID;

    if (rx_phy_error_w)
        rx_result_w = RES_PHY;
    else if (!rx_pid_ok_w)
        rx_result_w = RES_PID;
    else if (is_in_w && (rx_pid_w == PID_DATA0 || rx_pid_w == PID_DATA1))
    begin
        if (!rx_crc_ok_w)
            rx_result_w = RES_CRC;
        else if (rx_length_w > req_q.length)
            rx_result_w = RES_BABBLE;
        else
            rx_result_w = ((rx_pid_w == PID_DATA1) == req_q.toggle) ? RES_OK : RES_DUPLICATE;
    end
    else if (rx_bare_w)
    begin
        case (rx_pid_w)
        PID_ACK:
            if (!is_in_w)
                rx_result_w = RES_OK;
        PID_NAK:
            if (req_q.kind != XACT_SETUP)
                rx_result_w = RES_NAK;
        PID_STALL:
            if (req_q.kind != XACT_SETUP)
                rx_result_w = RES_STALL;
        PID_NYET:
            if (req_q.kind == XACT_OUT)
                rx_result_w = RES_NYET;
        default:
            ;
        endcase
    end
end

wire rx_ack_w = is_in_w && (rx_result_w == RES_OK || rx_result_w == RES_DUPLICATE);

//-----------------------------------------------------------------
// State
//-----------------------------------------------------------------
logic    done_w;
result_t result_d;

always_comb
begin
    state_d  = state_q;
    result_d = result_q;
    done_w   = 1'b0;

    case (state_q)
    IDLE:
        if (start_i)
            state_d = TOKEN;
    TOKEN:
        if (tx_done_w)
        begin
            if (req_q.kind == XACT_SOF)
                state_d = IDLE;
            else
                state_d = (req_q.kind == XACT_OUT || req_q.kind == XACT_SETUP) ? DATA : WAIT_RX;
        end
    DATA:
        if (tx_done_w)
            state_d = WAIT_RX;
    WAIT_RX:
        if (rx_active_i)
            state_d = RECEIVE;
        else if (timer_q == '0)
        begin
            result_d = RES_TIMEOUT;
            done_w   = 1'b1;
            state_d  = IDLE;
        end
    RECEIVE:
        if (rx_done_w)
        begin
            result_d = rx_result_w;
            done_w   = !rx_ack_w;
            state_d  = rx_ack_w ? ACK : IDLE;
        end
        else if (overrun_i)
            state_d = DRAIN;
    ACK:
        if (tx_done_w)
        begin
            done_w  = 1'b1;
            state_d = IDLE;
        end
    DRAIN:
        if (!rx_active_i)
        begin
            result_d = RES_BABBLE;
            done_w   = 1'b1;
            state_d  = IDLE;
        end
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
begin
    result_q <= result_d;

    if (state_q == IDLE)
        req_q <= req_i;

    if (rx_done_w)
        length_q <= rx_length_w;

    if (state_q == WAIT_RX)
        timer_q <= timer_q - 7'd1;
    else
        timer_q <= 7'(RX_TIMEOUT);
end

assign ready_o  = (state_q == IDLE);
assign done_o   = done_w;
assign result_o = result_d;
assign length_o = (state_q == RECEIVE) ? rx_length_w : length_q;

//-----------------------------------------------------------------
// Assertions
//-----------------------------------------------------------------
`ifdef VERILATOR
assert property (@(posedge clk_i) disable iff (rst_i)
    tx_valid_o |-> tx_state_w);

assert property (@(posedge clk_i) disable iff (rst_i)
    state_q == ACK |-> is_in_w && (result_q == RES_OK || result_q == RES_DUPLICATE));
`endif

endmodule
