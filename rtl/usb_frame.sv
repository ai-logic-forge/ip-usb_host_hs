//-----------------------------------------------------------------
// Microframe timer. Runs all the time: it is also the clock for the
// longer times of the port.
//-----------------------------------------------------------------
module usb_frame
//-----------------------------------------------------------------
// Params
//-----------------------------------------------------------------
#(
     parameter int MICROFRAME = 7500 // Clocks
)
//-----------------------------------------------------------------
// Ports
//-----------------------------------------------------------------
(
     input         clk_i
    ,input         rst_i

    ,input         active_i     // Send SOFs
    ,input         sof_sent_i

    ,output        tick_o       // Start of a microframe
    ,output        sof_due_o
    ,output [12:0] left_o       // Clocks to the next tick
    ,output [15:0] count_o      // {.., frame number[10:0], microframe[2:0]}
);

logic [12:0] left_q;
logic [15:0] count_q;
logic        due_q;

wire tick_w = (left_q == '0);

always_ff @ (posedge clk_i)
if (rst_i || tick_w)
    left_q <= 13'(MICROFRAME - 1);
else
    left_q <= left_q - 13'd1;

always_ff @ (posedge clk_i)
if (rst_i)
    count_q <= '0;
else if (tick_w)
    count_q <= count_q + 16'd1;

always_ff @ (posedge clk_i)
if (rst_i || !active_i || sof_sent_i)
    due_q <= 1'b0;
else if (tick_w)
    due_q <= 1'b1;

assign tick_o    = tick_w;
assign sof_due_o = due_q;
assign left_o    = left_q;
assign count_o   = count_q;

endmodule
