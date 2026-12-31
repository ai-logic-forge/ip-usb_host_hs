//-----------------------------------------------------------------
// Packet receiver. Every byte after the PID is written to the packet RAM,
// up to its size: the CRC comes after the data and does no harm there.
//-----------------------------------------------------------------
module usb_rx
(
     input         clk_i
    ,input         rst_i

    // PHY
    ,input         rx_active_i
    ,input         rx_valid_i
    ,input  [7:0]  rx_data_i
    ,input         rx_error_i

    // Packet. All of this is valid with done_o
    ,output        done_o
    ,output [3:0]  pid_o
    ,output        pid_ok_o     // There was a PID and its check is right
    ,output        bare_o       // Nothing after the PID
    ,output        crc_ok_o     // Two bytes or more after the PID with a good CRC16
    ,output [10:0] length_o     // Of the data. Stops at 2045
    ,output        error_o      // The PHY saw an error

    // Packet RAM
    ,output        write_o
    ,output [9:0]  index_o
    ,output [7:0]  data_o
);

logic        active_q;
logic        pid_seen_q;
logic        pid_ok_q;
logic [3:0]  pid_q;
logic [10:0] count_q;           // Bytes after the PID
logic [15:0] crc_q;
logic        error_q;
wire  [15:0] crc_w;

wire body_w  = rx_valid_i && pid_seen_q;

always_ff @ (posedge clk_i)
if (rst_i)
    active_q <= 1'b0;
else
    active_q <= rx_active_i;

usb_crc16 u_crc16 (.crc_i(crc_q), .data_i(rx_data_i), .crc_o(crc_w));

// The PHY's first byte can come together with the start of rx_active_i
always_ff @ (posedge clk_i)
if (!rx_active_i && !active_q)
begin
    pid_seen_q <= 1'b0;
    pid_ok_q   <= 1'b0;
    count_q    <= '0;
    crc_q      <= 16'hffff;
    error_q    <= 1'b0;
end
else
begin
    error_q <= error_q || rx_error_i;

    if (rx_valid_i && !pid_seen_q)
    begin
        pid_seen_q <= 1'b1;
        pid_ok_q   <= (rx_data_i[7:4] == ~rx_data_i[3:0]);
        pid_q      <= rx_data_i[3:0];
    end

    if (body_w)
        crc_q <= crc_w;

    if (body_w && count_q != '1)
        count_q <= count_q + 11'd1;
end

assign done_o   = !rx_active_i && active_q;
assign pid_o    = pid_q;
assign pid_ok_o = pid_ok_q;
assign bare_o   = (count_q == '0);
assign crc_ok_o = (crc_q == 16'hb001) && (count_q[10:1] != '0);
assign length_o = count_q - 11'd2;
assign error_o  = error_q;

assign write_o  = body_w && !count_q[10];
assign index_o  = count_q[9:0];
assign data_o   = rx_data_i;

endmodule
