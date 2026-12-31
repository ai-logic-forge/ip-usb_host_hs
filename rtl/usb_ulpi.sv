//-----------------------------------------------------------------
// ULPI bus. Turns the PHY's bus into a received byte stream, a
// transmit byte stream and register accesses.
//
// The internal interface is like UTMI's, with the PID in both directions:
//
// Transmit: the first byte is the PID, of which the PHY makes the upper half.
// A first byte of 0 is not sent, and is for chirps and resume. The packet
// ends when tx_valid_i is low as the PHY takes the byte before.
// Receive: rx_active_o frames a packet, of which rx_valid_o is every byte.
//
// Registers: reg_req_i is held until reg_ack_o. An access that the PHY
// interrupts is repeated.
//-----------------------------------------------------------------
module usb_ulpi
(
     input         clk_i
    ,input         rst_i

    // PHY
    ,input  [7:0]  ulpi_data_i
    ,output [7:0]  ulpi_data_o
    ,output        ulpi_data_oe_o
    ,input         ulpi_dir_i
    ,input         ulpi_nxt_i
    ,output        ulpi_stp_o

    // Receive
    ,output        rx_active_o
    ,output        rx_valid_o
    ,output [7:0]  rx_data_o
    ,output        rx_error_o
    ,output [1:0]  linestate_o
    ,output        disconnect_o     // High speed device is gone, seen by the PHY in a SOF

    // Transmit
    ,input         tx_valid_i
    ,input  [7:0]  tx_data_i
    ,output        tx_accept_o

    // PHY registers
    ,input         reg_req_i
    ,input         reg_write_i
    ,input  [5:0]  reg_addr_i
    ,input  [7:0]  reg_wdata_i
    ,output        reg_ack_o
    ,output [7:0]  reg_rdata_o      // Valid with reg_ack_o
);

typedef enum logic [2:0]
{
    IDLE,
    TX_CMD,
    TX_DATA,
    REG_CMD,
    REG_WRITE,
    REG_TURN,
    REG_READ
} state_t;

state_t     state_q;
logic [7:0] data_q;
logic       stp_q;

//-----------------------------------------------------------------
// Bus inputs. The first cycle after a change of dir is a turnaround
//-----------------------------------------------------------------
logic [7:0] din_q;
logic       nxt_q;
logic       dir_q;
logic       dir_last_q;
logic       reg_read_q;

always_ff @ (posedge clk_i)
if (rst_i)
begin
    dir_q      <= 1'b0;
    dir_last_q <= 1'b0;
    nxt_q      <= 1'b0;
    reg_read_q <= 1'b0;
end
else
begin
    dir_q      <= ulpi_dir_i;
    dir_last_q <= dir_q;
    nxt_q      <= ulpi_nxt_i;
    reg_read_q <= (state_q == REG_READ);
end

always_ff @ (posedge clk_i)
    din_q <= ulpi_data_i;

//-----------------------------------------------------------------
// Receive
//-----------------------------------------------------------------
wire  phy_w     = dir_q && dir_last_q;
wire  rx_cmd_w  = phy_w && !nxt_q && !reg_read_q;

logic       active_q;
logic       error_q;
logic       disconnect_q;
logic [1:0] linestate_q;

always_ff @ (posedge clk_i)
if (rst_i || !dir_q)
    active_q <= 1'b0;
else if (!dir_last_q)
    active_q <= nxt_q;
else if (rx_cmd_w)
    active_q <= din_q[4];

always_ff @ (posedge clk_i)
if (rst_i)
begin
    error_q      <= 1'b0;
    disconnect_q <= 1'b0;
    linestate_q  <= 2'b00;
end
else
begin
    error_q      <= rx_cmd_w && (din_q[5:4] == 2'b11);
    disconnect_q <= rx_cmd_w && (din_q[5:4] == 2'b10);

    if (rx_cmd_w)
        linestate_q <= din_q[1:0];
end

assign rx_active_o  = active_q;
assign rx_valid_o   = phy_w && nxt_q;
assign rx_data_o    = din_q;
assign rx_error_o   = error_q;
assign linestate_o  = linestate_q;
assign disconnect_o = disconnect_q;

//-----------------------------------------------------------------
// Bus outputs
//-----------------------------------------------------------------
wire        own_w = !ulpi_dir_i && !dir_q;

state_t     state_d;
logic [7:0] data_d;
logic       stp_d;
logic       tx_step_w;
logic       tx_cmd_w;
logic       reg_ack_w;

always_comb
begin
    state_d   = state_q;
    data_d    = data_q;
    stp_d     = 1'b0;
    tx_step_w = 1'b0;
    tx_cmd_w  = 1'b0;
    reg_ack_w = 1'b0;

    case (state_q)
    IDLE:
        if (own_w && !stp_q)
        begin
            if (reg_req_i)
            begin
                data_d  = {1'b1, !reg_write_i, reg_addr_i};
                state_d = REG_CMD;
            end
            else if (tx_valid_i)
            begin
                tx_step_w = 1'b1;
                tx_cmd_w  = 1'b1;
                state_d   = TX_CMD;
            end
        end
    TX_CMD:
        // Held if the PHY has something to say first
        if (own_w && ulpi_nxt_i)
        begin
            tx_step_w = 1'b1;
            state_d   = TX_DATA;
        end
    TX_DATA:
        // Drained if the PHY takes the bus
        tx_step_w = ulpi_nxt_i || ulpi_dir_i;
    REG_CMD:
        if (!own_w)
        begin
            data_d  = 8'h00;
            state_d = IDLE;
        end
        else if (ulpi_nxt_i)
        begin
            data_d  = reg_write_i ? reg_wdata_i : 8'h00;
            state_d = reg_write_i ? REG_WRITE : REG_TURN;
        end
    REG_WRITE:
        if (ulpi_dir_i || ulpi_nxt_i)
        begin
            data_d    = 8'h00;
            stp_d     = !ulpi_dir_i;
            reg_ack_w = !ulpi_dir_i;
            state_d   = IDLE;
        end
    REG_TURN:
        if (ulpi_dir_i)
            state_d = ulpi_nxt_i ? IDLE : REG_READ;
    REG_READ:
        begin
            reg_ack_w = ulpi_dir_i && !ulpi_nxt_i;
            state_d   = IDLE;
        end
    default:
        state_d = IDLE;
    endcase

    if (tx_step_w)
        data_d = tx_cmd_w ? {4'b0100, tx_data_i[3:0]} : tx_data_i;

    if (tx_step_w && !tx_valid_i)
    begin
        data_d  = 8'h00;
        stp_d   = !ulpi_dir_i;
        state_d = IDLE;
    end
end

always_ff @ (posedge clk_i)
if (rst_i)
begin
    state_q <= IDLE;
    data_q  <= 8'h00;
    stp_q   <= 1'b1;     // Ends whatever the PHY was doing
end
else
begin
    state_q <= state_d;
    data_q  <= data_d;
    stp_q   <= stp_d;
end

assign ulpi_data_o    = data_q;
assign ulpi_data_oe_o = own_w;
assign ulpi_stp_o     = stp_q;
assign tx_accept_o    = tx_step_w;
assign reg_ack_o      = reg_ack_w;
assign reg_rdata_o    = ulpi_data_i;

//-----------------------------------------------------------------
// Assertions
//-----------------------------------------------------------------
`ifdef VERILATOR
assert property (@(posedge clk_i) disable iff (rst_i)
    stp_q |-> data_q == 8'h00);

assert property (@(posedge clk_i) disable iff (rst_i)
    reg_req_i && !reg_ack_o |=> reg_req_i && $stable(reg_addr_i) && $stable(reg_write_i));
`endif

endmodule
