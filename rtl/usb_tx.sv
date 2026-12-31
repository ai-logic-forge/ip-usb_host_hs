//-----------------------------------------------------------------
// Packet transmitter. Four kinds, by what follows the PID: a token's 11
// bits and CRC5, data and CRC16, or nothing.
//-----------------------------------------------------------------
module usb_tx
(
     input         clk_i
    ,input         rst_i

    // Packet. Held until done_o
    ,input         start_i
    ,input  [3:0]  pid_i
    ,input         is_token_i
    ,input         is_data_i
    ,input  [10:0] token_i
    ,input  [10:0] length_i
    ,input  [2:0]  offset_i     // Of the first byte in the buffer
    ,output        busy_o
    ,output        done_o       // The PHY has all of it

    // Packet RAM: data of the address is there in the next cycle
    ,output [6:0]  ram_addr_o
    ,input  [63:0] ram_data_i

    // PHY
    ,output        tx_valid_o
    ,output [7:0]  tx_data_o
    ,input         tx_ready_i
);

typedef enum logic [2:0]
{
    IDLE,
    PID,
    TOKEN0,
    TOKEN1,
    DATA,
    CRC0,
    CRC1,
    FINISH      // Wait for the PHY to take the last byte
} state_t;

state_t      state_q;
state_t      state_d;
logic [9:0]  index_q;           // Position in the buffer, wraps around
logic [10:0] left_q;
logic [15:0] crc_q;

wire         data_step_w = (state_q == DATA) && tx_ready_i;
wire  [9:0]  index_w     = index_q + 10'(data_step_w);

//-----------------------------------------------------------------
// State
//-----------------------------------------------------------------
always_comb
begin
    state_d = state_q;

    case (state_q)
    IDLE:
        if (start_i)
            state_d = PID;
    PID:
        if (tx_ready_i)
            state_d = is_token_i         ? TOKEN0 :
                      !is_data_i         ? FINISH :
                      (length_i != '0)   ? DATA   : CRC0;
    TOKEN0:
        if (tx_ready_i)
            state_d = TOKEN1;
    TOKEN1:
        if (tx_ready_i)
            state_d = FINISH;
    DATA:
        if (tx_ready_i && left_q == 11'd1)
            state_d = CRC0;
    CRC0:
        if (tx_ready_i)
            state_d = CRC1;
    CRC1:
        if (tx_ready_i)
            state_d = FINISH;
    FINISH:
        if (tx_ready_i)
            state_d = IDLE;
    endcase
end

always_ff @ (posedge clk_i)
if (rst_i)
    state_q <= IDLE;
else
    state_q <= state_d;

always_ff @ (posedge clk_i)
if (state_q == IDLE)
begin
    index_q <= {7'd0, offset_i};
    left_q  <= length_i;
end
else
begin
    index_q <= index_w;

    if (data_step_w)
        left_q <= left_q - 11'd1;
end

//-----------------------------------------------------------------
// Data
//-----------------------------------------------------------------
wire [7:0]  byte_w = ram_data_i[index_q[2:0] * 8 +: 8];
wire [4:0]  crc5_w;
wire [15:0] crc16_w;

usb_crc5  u_crc5  (.data_i(token_i), .crc_o(crc5_w));
usb_crc16 u_crc16 (.crc_i(crc_q), .data_i(byte_w), .crc_o(crc16_w));

always_ff @ (posedge clk_i)
if (state_q == IDLE)
    crc_q <= 16'hffff;
else if (data_step_w)
    crc_q <= crc16_w;

logic [7:0] data_w;

always_comb
begin
    case (state_q)
    PID:     data_w = {~pid_i, pid_i};
    TOKEN0:  data_w = token_i[7:0];
    TOKEN1:  data_w = {crc5_w, token_i[10:8]};
    CRC0:    data_w = ~crc_q[7:0];
    CRC1:    data_w = ~crc_q[15:8];
    default: data_w = byte_w;
    endcase
end

assign ram_addr_o = index_w[9:3];
assign tx_valid_o = (state_q != IDLE) && (state_q != FINISH);
assign tx_data_o  = data_w;
assign busy_o     = (state_q != IDLE);
assign done_o     = (state_q == FINISH) && tx_ready_i;

endmodule
