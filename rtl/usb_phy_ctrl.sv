//-----------------------------------------------------------------
// Root port: power, attach, reset with high speed detection, suspend,
// resume and removal. Owns the PHY's registers.
//
// Long times are counted in microframes (125 us), short ones in clocks.
//-----------------------------------------------------------------
module usb_phy_ctrl
    import usb_host_pkg::*;
//-----------------------------------------------------------------
// Params
//-----------------------------------------------------------------
#(
     parameter int T_FILTER   = 256     // Clocks a level has to last: 4.3 us (2.5 us and up)
    ,parameter int T_CHIRP    = 3000    // Clocks of each host chirp: 50 us (40 to 60 us)
    ,parameter int T_DEBOUNCE = 800     // 100 ms
    ,parameter int T_RESET    = 408     // 51 ms (50 ms and up)
    ,parameter int T_CHIRPEND = 3       // End of chirps to end of reset (100 to 500 us)
    ,parameter int T_SETTLE   = 32      // 4 ms after suspend for the device to see it (3.1 ms and up)
    ,parameter int T_RESUME   = 168     // 21 ms (20 ms and up)
)
//-----------------------------------------------------------------
// Ports
//-----------------------------------------------------------------
(
     input                 clk_i
    ,input                 rst_i

    // Control
    ,input                 enable_i     // Controller is on
    ,input                 command_valid_i
    ,input  port_command_t command_i
    ,output port_status_t  status_o
    ,output port_event_t   event_o      // Without SOF
    ,output                enabled_o    // Transactions are possible
    ,input                 quiet_i      // None is in progress
    ,input                 tick_i       // Start of a microframe
    ,input                 user_slot_i  // Time for a register access between packets

    // VBUS switch
    ,output                vbus_enable_o
    ,input                 vbus_fault_i

    // Software access to the PHY's registers
    ,input                 user_start_i
    ,input                 user_write_i
    ,input  [5:0]          user_addr_i
    ,input  [7:0]          user_wdata_i
    ,output                user_busy_o
    ,output [7:0]          user_rdata_o

    // PHY
    ,input  [1:0]          linestate_i
    ,input                 disconnect_i
    ,output                tx_valid_o
    ,output [7:0]          tx_data_o
    ,input                 tx_ready_i
    ,output                reg_req_o
    ,output                reg_write_o
    ,output [5:0]          reg_addr_o
    ,output [7:0]          reg_wdata_o
    ,input                 reg_ack_i
    ,input  [7:0]          reg_rdata_i
);

localparam int CLOCK_W = $clog2(T_CHIRP + 1);
localparam int TICK_W  = 12;
localparam int FILT_W  = $clog2(T_FILTER + 1);

port_state_t state_q;
port_state_t state_d;

//-----------------------------------------------------------------
// Commands. Kept until the port is in a state for them
//-----------------------------------------------------------------
logic power_q;
logic reset_q;
logic suspend_q;
logic resume_q;
logic disable_q;
logic overcurrent_q;
wire  fault_w = vbus_fault_i && power_q;

wire  live_w = (state_q == PORT_HS_ACTIVE) || (state_q == PORT_SUSPENDED);

always_ff @ (posedge clk_i)
if (rst_i || !enable_i)
begin
    power_q       <= 1'b0;
    reset_q       <= 1'b0;
    suspend_q     <= 1'b0;
    resume_q      <= 1'b0;
    disable_q     <= 1'b0;
    overcurrent_q <= 1'b0;
end
else
begin
    if (command_valid_i)
    begin
        power_q   <= command_i.power;
        reset_q   <= command_i.reset        && (live_w || state_q == PORT_CONNECTED);
        suspend_q <= command_i.suspend      && (state_q == PORT_HS_ACTIVE);
        resume_q  <= command_i.resume       && (state_q == PORT_SUSPENDED);
        disable_q <= command_i.disable_port && live_w;
    end
    else if (state_d != state_q)
    begin
        reset_q   <= 1'b0;
        suspend_q <= 1'b0;
        resume_q  <= 1'b0;
        disable_q <= 1'b0;
    end

    // Too much current turns the power off, until software turns it on again
    if (fault_w)
        power_q <= 1'b0;

    if (fault_w)
        overcurrent_q <= 1'b1;
    else if (command_valid_i && command_i.power)
        overcurrent_q <= 1'b0;
end

//-----------------------------------------------------------------
// Line state filter
//-----------------------------------------------------------------
logic [1:0]        line_q;
logic [FILT_W-1:0] filter_q;

wire enter_w       = (state_d != state_q);
wire line_change_w = (linestate_i != line_q);
wire stable_w      = (filter_q == FILT_W'(T_FILTER)) && !line_change_w;
wire is_se0_w      = stable_w && (line_q == LS_SE0);
wire is_j_w        = stable_w && (line_q == LS_J);
wire is_k_w        = stable_w && (line_q == LS_K);

always_ff @ (posedge clk_i)
if (rst_i)
    line_q <= LS_SE0;
else
    line_q <= linestate_i;

always_ff @ (posedge clk_i)
if (rst_i || enter_w || line_change_w)
    filter_q <= '0;
else if (!stable_w)
    filter_q <= filter_q + 1'b1;

//-----------------------------------------------------------------
// Timers. The one in microframes covers all of the reset
//-----------------------------------------------------------------
logic [TICK_W-1:0]  ticks_q;
logic [CLOCK_W-1:0] clocks_q;
logic               level_q;        // Of the host's chirps: J
wire                phy_set_w;

wire in_reset_w  = (state_q == PORT_WAIT_CHIRP_END) || (state_q == PORT_HOST_CHIRP);
wire chirp_end_w = (clocks_q == CLOCK_W'(T_CHIRP - 1));

always_ff @ (posedge clk_i)
if (rst_i || (enter_w && state_d != PORT_WAIT_CHIRP_END && state_d != PORT_HOST_CHIRP))
    ticks_q <= '0;
else if (tick_i)
    ticks_q <= ticks_q + 1'b1;

always_ff @ (posedge clk_i)
if (state_q != PORT_HOST_CHIRP)
begin
    clocks_q <= '0;
    level_q  <= 1'b0;
end
else
begin
    clocks_q <= chirp_end_w ? '0 : (clocks_q + 1'b1);
    level_q  <= level_q ^ chirp_end_w;
end

function automatic logic after(input logic [TICK_W-1:0] ticks, input int limit);
    after = (ticks >= TICK_W'(limit));
endfunction

//-----------------------------------------------------------------
// State
//-----------------------------------------------------------------
logic [1:0]  speed_q;
logic [1:0]  speed_d;
port_event_t event_d;
logic        enabled_q;
logic        gone_q;    // The PHY tells of a removal once, during a SOF

always_comb
begin
    state_d = state_q;
    speed_d = speed_q;
    event_d = '0;

    case (state_q)
    PORT_DISABLED:
        if (power_q)
            state_d = PORT_WAIT_CONNECT;
    PORT_WAIT_CONNECT:
        begin
            speed_d = SPEED_NONE;

            if (is_j_w || is_k_w)
                state_d = PORT_DEBOUNCE;
        end
    PORT_DEBOUNCE:
        if (line_change_w)
            state_d = PORT_WAIT_CONNECT;
        else if (after(ticks_q, T_DEBOUNCE))
        begin
            state_d         = PORT_CONNECTED;
            speed_d         = (line_q == LS_K) ? SPEED_LOW : SPEED_FULL;
            event_d.connect = 1'b1;
        end
    PORT_CONNECTED:
        if (is_se0_w)
        begin
            state_d            = PORT_WAIT_CONNECT;
            event_d.disconnect = 1'b1;
        end
        else if (reset_q)
            state_d = PORT_RESET;
    PORT_RESET:
        // Bus is held at SE0. A high speed device answers with a K
        if (is_k_w && phy_set_w)
            state_d = PORT_WAIT_CHIRP_END;
        else if (after(ticks_q, T_RESET))
            state_d = PORT_RESET_END;
    PORT_WAIT_CHIRP_END:
        // The device's pull-up is still on. Against the host's termination that is 0.1 V, which
        // the PHY can take for a J
        if (is_se0_w || is_j_w)
            state_d = PORT_HOST_CHIRP;
        else if (after(ticks_q, T_RESET))
            state_d = PORT_RESET_END;
    PORT_HOST_CHIRP:
        begin
            speed_d = SPEED_HIGH;

            // End with a whole pair of chirps
            if (after(ticks_q, T_RESET) && chirp_end_w && level_q)
                state_d = PORT_RESET_END;
        end
    PORT_RESET_END:
        if (after(ticks_q, T_CHIRPEND))
        begin
            event_d.reset_done = 1'b1;

            if (speed_q == SPEED_HIGH)
            begin
                state_d         = PORT_HS_ACTIVE;
                event_d.enabled = 1'b1;
            end
            else
            begin
                // Full or low speed: stays connected, but not enabled
                state_d       = PORT_CONNECTED;
                event_d.error = 1'b1;
            end
        end
    PORT_HS_ACTIVE:
        if (quiet_i && !enabled_q)
        begin
            if (gone_q)
            begin
                state_d            = PORT_WAIT_CONNECT;
                event_d.disconnect = 1'b1;
            end
            else if (disable_q)
                state_d = PORT_CONNECTED;
            else if (reset_q)
                state_d = PORT_RESET;
            else if (suspend_q)
                state_d = PORT_SUSPENDED;
        end
    PORT_SUSPENDED:
        // The device goes back to full speed idle, a J
        if (reset_q)
            state_d = PORT_RESET;
        else if (disable_q)
            state_d = PORT_CONNECTED;
        else if (after(ticks_q, T_SETTLE))
        begin
            if (is_se0_w)
            begin
                state_d            = PORT_WAIT_CONNECT;
                event_d.disconnect = 1'b1;
            end
            else if (resume_q || is_k_w)
                state_d = PORT_RESUME;
        end
    PORT_RESUME:
        if (after(ticks_q, T_RESUME))
            state_d = PORT_RESUME_END;
    PORT_RESUME_END:
        // Straight to high speed idle, and SOFs from the next microframe on
        if (phy_set_w)
        begin
            state_d         = PORT_HS_ACTIVE;
            event_d.resumed = 1'b1;
        end
    default:
        state_d = PORT_DISABLED;
    endcase

    if (fault_w)
        event_d.overcurrent = 1'b1;

    if (!power_q && quiet_i && !enabled_q)
    begin
        if (state_q != PORT_DISABLED && state_q != PORT_WAIT_CONNECT && state_q != PORT_DEBOUNCE)
            event_d.disconnect = 1'b1;

        state_d = PORT_DISABLED;
        speed_d = SPEED_NONE;
    end
end

wire  port_on_w = (state_q == PORT_HS_ACTIVE) && phy_set_w;

always_ff @ (posedge clk_i)
if (rst_i)
begin
    state_q <= PORT_DISABLED;
    speed_q <= SPEED_NONE;
    gone_q  <= 1'b0;
end
else
begin
    state_q <= state_d;
    speed_q <= speed_d;
    gone_q  <= (state_q == PORT_HS_ACTIVE) && (gone_q || disconnect_i);
end

// A cycle late, so quiet_i is looked at only after that
always_ff @ (posedge clk_i)
if (rst_i)
    enabled_q <= 1'b0;
else
    enabled_q <= port_on_w && power_q && !gone_q && !(disable_q || reset_q || suspend_q);

assign event_o   = event_d;
assign enabled_o = enabled_q;

//-----------------------------------------------------------------
// Status
//-----------------------------------------------------------------
port_status_t status_w;

always_comb
begin
    status_w             = '0;
    status_w.state       = state_q;
    status_w.linestate   = linestate_i;
    status_w.speed       = speed_q;
    status_w.overcurrent = overcurrent_q;
    status_w.powered     = power_q;
    status_w.resetting   = reset_q || (state_q == PORT_RESET) || in_reset_w || (state_q == PORT_RESET_END);
    status_w.suspended   = suspend_q || (state_q == PORT_SUSPENDED) || (state_q == PORT_RESUME) || (state_q == PORT_RESUME_END);
    status_w.enabled     = (state_q == PORT_HS_ACTIVE) || (state_q == PORT_SUSPENDED) || (state_q == PORT_RESUME) || (state_q == PORT_RESUME_END);
    status_w.connected   = (state_q >= PORT_CONNECTED);
end

assign status_o      = status_w;
assign vbus_enable_o = power_q;

//-----------------------------------------------------------------
// Steady levels on the bus: the host's chirps and resume
//-----------------------------------------------------------------
wire  drive_w = (state_q == PORT_HOST_CHIRP) || (state_q == PORT_RESUME);
logic driving_q;

always_ff @ (posedge clk_i)
if (rst_i || !drive_w)
    driving_q <= 1'b0;
else if (tx_ready_i)
    driving_q <= 1'b1;

assign tx_valid_o = drive_w && (driving_q || phy_set_w);
assign tx_data_o  = (driving_q && level_q) ? 8'hff : 8'h00;

//-----------------------------------------------------------------
// Function control wanted: OpMode[1:0], TermSelect, XcvrSelect[0]
// (0 is high speed). OpMode 2 is without bit stuffing, for steady levels
//-----------------------------------------------------------------
logic [3:0] func_w;
wire  [7:0] otg_w = power_q ? 8'h66 : 8'h06;   // VBUS, and both pull-downs

always_comb
begin
    case (state_q)
    PORT_RESET, PORT_WAIT_CHIRP_END,
    PORT_HOST_CHIRP, PORT_RESET_END: func_w = 4'b10_0_0;
    PORT_RESUME:                     func_w = 4'b10_1_1;
    PORT_RESUME_END, PORT_HS_ACTIVE: func_w = 4'b00_0_0;
    default:                         func_w = 4'b00_1_1;
    endcase
end

//-----------------------------------------------------------------
// PHY register accesses: function control, OTG control, software
//-----------------------------------------------------------------
typedef enum logic [1:0] {REG_FUNC, REG_OTG, REG_USER} reg_sel_t;

reg_sel_t   sel_q;
logic       req_q;
logic [3:0] func_q;
logic       func_done_q;
logic [7:0] otg_q;
logic       user_q;
logic       user_write_q;
logic [5:0] user_addr_q;
logic [7:0] user_data_q;

wire func_change_w = (func_q != func_w) || !func_done_q;
wire otg_change_w  = (otg_q != otg_w);

assign phy_set_w = !func_change_w && !(req_q && sel_q == REG_FUNC);

always_ff @ (posedge clk_i)
if (rst_i)
begin
    req_q       <= 1'b0;
    sel_q       <= REG_FUNC;
    func_q      <= '0;
    func_done_q <= 1'b0;
    otg_q       <= '0;
    user_q      <= 1'b0;
end
else
begin
    if (user_start_i)
        user_q <= 1'b1;

    if (req_q)
    begin
        if (reg_ack_i)
        begin
            req_q <= 1'b0;

            if (sel_q == REG_USER)
                user_q <= 1'b0;
        end
    end
    // Not where it would delay a packet
    else if ((quiet_i && !enabled_q) || user_slot_i)
    begin
        req_q <= func_change_w || otg_change_w || user_q;
        sel_q <= func_change_w ? REG_FUNC : otg_change_w ? REG_OTG : REG_USER;

        if (func_change_w)
        begin
            func_q      <= func_w;
            func_done_q <= 1'b1;
        end
        else if (otg_change_w)
            otg_q <= otg_w;
    end
end

always_ff @ (posedge clk_i)
if (user_start_i && !user_q)
begin
    user_write_q <= user_write_i;
    user_addr_q  <= user_addr_i;
    user_data_q  <= user_wdata_i;
end
else if (reg_ack_i && sel_q == REG_USER && !user_write_q)
    user_data_q <= reg_rdata_i;

assign reg_req_o    = req_q;
assign reg_write_o  = (sel_q != REG_USER) || user_write_q;
assign reg_addr_o   = (sel_q == REG_FUNC) ? ULPI_REG_FUNC : (sel_q == REG_OTG) ? ULPI_REG_OTG : user_addr_q;
assign reg_wdata_o  = (sel_q == REG_FUNC) ? {3'b010, func_q[3:1], 1'b0, func_q[0]} :
                      (sel_q == REG_OTG)  ? otg_q : user_data_q;
assign user_busy_o  = user_q;
assign user_rdata_o = user_data_q;

endmodule
