//-----------------------------------------------------------------
// APB registers. Those of the system clock take one wait state. The rest
// are read and written in the USB domain, and take the time of a crossing.
//-----------------------------------------------------------------
module usb_regs
    import usb_host_pkg::*;
//-----------------------------------------------------------------
// Params
//-----------------------------------------------------------------
#(
     parameter int CHANNELS = 8
    ,parameter int CHAN_W   = 3
    ,parameter int PERF     = 1
)
//-----------------------------------------------------------------
// Ports
//-----------------------------------------------------------------
(
     input                             clk_i
    ,input                             rst_i
    ,input                             usb_up_i         // The USB domain is out of reset

    // APB
    ,input  [11:0]                     apb_paddr_i
    ,input                             apb_psel_i
    ,input                             apb_penable_i
    ,input                             apb_pwrite_i
    ,input  [31:0]                     apb_pwdata_i
    ,output                            apb_pready_o
    ,output [31:0]                     apb_prdata_o

    // Control, system clock
    ,output                            enable_o
    ,output retry_cfg_t                retry_o
    ,input                             dma_busy_i
    ,input  port_event_t               port_event_i
    ,input                             dma_error_i
    ,output                            irq_o

    // Channels, system clock
    ,output [CHANNELS-1:0]             start_toggle_o
    ,output [CHANNELS-1:0]             cancel_o
    ,input  [CHANNELS-1:0]             done_toggle_i
    ,input  channel_result_t [CHANNELS-1:0] result_i    // Still once done

    // USB domain
    ,input                             usb_clk_i
    ,input                             usb_rst_i
    ,input  [CHAN_W-1:0]               cfg_chan_i
    ,output channel_cfg_t              cfg_o
    ,output [CHAN_W-1:0]               view_chan_o
    ,input  [23:0]                     view_actual_i
    ,input  [15:0]                     view_naks_i
    ,input  [15:0]                     view_packets_i
    ,input  [7:0]                      view_errors_i
    ,input  [15:0]                     debug_i
    ,output                            port_write_o
    ,output port_command_t             port_command_o
    ,input  port_status_t              port_status_i
    ,input  [15:0]                     count_i
    ,output                            phy_start_o
    ,output                            phy_write_o
    ,output [5:0]                      phy_addr_o
    ,output [7:0]                      phy_wdata_o
    ,input                             phy_busy_i
    ,input  [7:0]                      phy_rdata_i
    ,output [3:0]                      perf_addr_o
    ,input  [31:0]                     perf_data_i
);

//-----------------------------------------------------------------
// Decode. Channels are at 0x100, counters at 0x080
//-----------------------------------------------------------------
wire [9:0]         addr_w      = apb_paddr_i[11:2];
wire               is_global_w = (addr_w[9:4] == 6'd0);
wire               is_perf_w   = (addr_w[9:4] == 6'd2) && (PERF != 0);
wire [5:0]         chan_num_w  = addr_w[9:4] - 6'd4;
wire               is_chan_w   = (addr_w[9:4] >= 6'd4) && (chan_num_w < 6'(CHANNELS));
wire [CHAN_W-1:0]  chan_w      = chan_num_w[CHAN_W-1:0];
wire [5:0]         reg_w       = {2'd0, addr_w[3:0]};
wire [3:0]         chan_reg_w  = addr_w[3:0];

logic is_usb_w;

always_comb
begin
    is_usb_w = is_perf_w;

    if (is_global_w)
        is_usb_w = (reg_w == REG_PORT_CONTROL) || (reg_w == REG_PORT_STATUS) || (reg_w == REG_FRAME_NUMBER) ||
                   (reg_w == REG_PHY_CONTROL)  || (reg_w == REG_PHY_DATA)    || (reg_w == REG_DEBUG_STATUS);
    else if (is_chan_w)
        is_usb_w = (chan_reg_w == CH_ACTUAL) || (chan_reg_w == CH_RETRY_COUNT) || (chan_reg_w == CH_NAK_COUNT) ||
                   (chan_reg_w == CH_PACKET_COUNT);
end

//-----------------------------------------------------------------
// APB
//-----------------------------------------------------------------
logic        ready_q;
logic [31:0] rdata_q;
logic [31:0] rdata_w;
wire         usb_ack_w;
wire [31:0]  usb_rdata_w;

wire access_w = apb_psel_i && apb_penable_i && !ready_q;
wire usb_req_w = access_w && is_usb_w && usb_up_i;
wire write_w  = access_w && apb_pwrite_i && !is_usb_w;

always_ff @ (posedge clk_i)
if (rst_i)
    ready_q <= 1'b0;
else
    ready_q <= access_w && (!usb_req_w || usb_ack_w);

always_ff @ (posedge clk_i)
if (access_w)
    rdata_q <= usb_req_w ? usb_rdata_w : is_usb_w ? 32'd0 : rdata_w;

assign apb_pready_o = ready_q;
assign apb_prdata_o = rdata_q;

//-----------------------------------------------------------------
// Control. A soft reset is a stop of the port, which ends all transfers
// and their DMA, and then a reset of the registers.
//-----------------------------------------------------------------
logic       enable_q;
logic       soft_q;
logic [5:0] soft_count_q;
retry_cfg_t retry_q;

wire [CHANNELS-1:0] busy_w;
wire        global_write_w = write_w && is_global_w;
wire        soft_done_w    = soft_q && (soft_count_q == '1) && (busy_w == '0) && !dma_busy_i;

always_ff @ (posedge clk_i)
if (rst_i)
begin
    enable_q     <= 1'b0;
    soft_q       <= 1'b0;
    soft_count_q <= '0;
end
else
begin
    if (global_write_w && reg_w == REG_CONTROL && apb_pwdata_i[1])
        soft_q <= 1'b1;
    else if (soft_done_w)
        soft_q <= 1'b0;

    if (global_write_w && reg_w == REG_CONTROL)
        enable_q <= apb_pwdata_i[0] && !apb_pwdata_i[1] && !soft_q;

    soft_count_q <= !soft_q ? '0 : (soft_count_q == '1) ? '1 : (soft_count_q + 6'd1);
end

always_ff @ (posedge clk_i)
if (rst_i || soft_done_w)
begin
    retry_q.limit   <= 4'd3;
    retry_q.backoff <= 3'd1;
end
else if (global_write_w && reg_w == REG_RETRY_CONFIG)
begin
    retry_q.limit   <= apb_pwdata_i[3:0];
    retry_q.backoff <= apb_pwdata_i[10:8];
end

assign enable_o = enable_q;
assign retry_o  = retry_q;

//-----------------------------------------------------------------
// Channel configuration. Not written while the channel is active, and so
// still while the USB domain looks at it
//-----------------------------------------------------------------
logic [CHANNELS-1:0] start_q;
logic [CHANNELS-1:0] cancel_q;
logic [CHANNELS-1:0] done_last_q;

wire chan_write_w = write_w && is_chan_w;
wire cfg_write_w  = chan_write_w && !busy_w[chan_w];
wire control_w    = chan_write_w && (chan_reg_w == CH_CONTROL);
wire start_w      = control_w && !busy_w[chan_w] && apb_pwdata_i[0] && usb_up_i && !soft_q;

logic [14:0] config_ram_q   [CHANNELS];
logic [12:0] mps_ram_q      [CHANNELS];
logic [31:0] addr_ram_q     [CHANNELS];
logic [23:0] length_ram_q   [CHANNELS];
logic [3:0]  interval_ram_q [CHANNELS];
logic [2:0]  flags_ram_q    [CHANNELS];

always_ff @ (posedge clk_i)
if (cfg_write_w && chan_reg_w == CH_CONFIG)
    config_ram_q[chan_w] <= {apb_pwdata_i[15:8], apb_pwdata_i[6:0]};

always_ff @ (posedge clk_i)
if (cfg_write_w && chan_reg_w == CH_MAX_PACKET)
    mps_ram_q[chan_w] <= apb_pwdata_i[12:0];

always_ff @ (posedge clk_i)
if (cfg_write_w && chan_reg_w == CH_DMA_ADDR)
    addr_ram_q[chan_w] <= apb_pwdata_i;

always_ff @ (posedge clk_i)
if (cfg_write_w && chan_reg_w == CH_LENGTH)
    length_ram_q[chan_w] <= apb_pwdata_i[23:0];

always_ff @ (posedge clk_i)
if (cfg_write_w && chan_reg_w == CH_INTERVAL)
    interval_ram_q[chan_w] <= apb_pwdata_i[3:0];

always_ff @ (posedge clk_i)
if (start_w)
    flags_ram_q[chan_w] <= apb_pwdata_i[4:2];

wire [14:0] config_w = config_ram_q[cfg_chan_i];

assign cfg_o.dev      = config_w[6:0];
assign cfg_o.ep       = config_w[10:7];
assign cfg_o.ep_type  = ep_type_t'(config_w[12:11]);
assign cfg_o.token    = token_t'(config_w[14:13]);
assign cfg_o.mps      = mps_ram_q[cfg_chan_i];
assign cfg_o.addr     = addr_ram_q[cfg_chan_i];
assign cfg_o.length   = length_ram_q[cfg_chan_i];
assign cfg_o.interval = interval_ram_q[cfg_chan_i];
assign {cfg_o.zlp, cfg_o.ping, cfg_o.toggle} = flags_ram_q[cfg_chan_i];

//-----------------------------------------------------------------
// Channel commands
//-----------------------------------------------------------------
wire [CHANNELS-1:0] chan_mask_w = {{(CHANNELS-1){1'b0}}, 1'b1} << chan_w;
wire [CHANNELS-1:0] start_mask_w = start_w ? chan_mask_w : '0;

assign busy_w = start_q ^ done_last_q;

always_ff @ (posedge clk_i)
if (rst_i || !usb_up_i)
begin
    start_q     <= '0;
    cancel_q    <= '0;
    done_last_q <= '0;
end
else
begin
    start_q     <= start_q ^ start_mask_w;
    done_last_q <= done_toggle_i;
    cancel_q    <= busy_w & (cancel_q | ((control_w && apb_pwdata_i[1]) ? chan_mask_w : '0));
end

assign start_toggle_o = start_q;
assign cancel_o       = cancel_q;

//-----------------------------------------------------------------
// Interrupts
//-----------------------------------------------------------------
wire [8:0]          irq_status_w;
wire [8:0]          irq_enable_w;
wire [4:0]          change_w;
wire [7:0]          chan_status_w;
wire [7:0]          chan_enable_w;
wire [CHANNELS-1:0] chan_irq_w;

usb_irq
#(
     .CHANNELS(CHANNELS)
    ,.CHAN_W(CHAN_W)
)
u_irq
(
     .clk_i(clk_i)
    ,.rst_i(rst_i || soft_done_w)
    ,.port_event_i(port_event_i)
    ,.dma_error_i(dma_error_i)
    ,.chan_done_i(done_last_q ^ done_toggle_i)
    ,.chan_result_i(result_i)
    ,.chan_start_i(start_mask_w)
    ,.wdata_i(apb_pwdata_i)
    ,.status_write_i(global_write_w && (reg_w == REG_IRQ_STATUS))
    ,.enable_write_i(global_write_w && (reg_w == REG_IRQ_ENABLE))
    ,.change_write_i(global_write_w && (reg_w == REG_PORT_CHANGE))
    ,.chan_status_write_i(chan_write_w && (chan_reg_w == CH_IRQ_STATUS))
    ,.chan_enable_write_i(chan_write_w && (chan_reg_w == CH_IRQ_ENABLE))
    ,.chan_i(chan_w)
    ,.status_o(irq_status_w)
    ,.enable_o(irq_enable_w)
    ,.change_o(change_w)
    ,.chan_status_o(chan_status_w)
    ,.chan_enable_o(chan_enable_w)
    ,.chan_irq_o(chan_irq_w)
    ,.irq_o(irq_o)
);

//-----------------------------------------------------------------
// Read, system clock
//-----------------------------------------------------------------
channel_result_t result_w;
assign           result_w = result_i[chan_w];

always_comb
begin
    rdata_w = '0;

    if (is_global_w)
    begin
        case (reg_w)
        REG_ID:           rdata_w = HOST_ID;
        REG_VERSION:      rdata_w = HOST_VERSION;
        REG_CAPABILITIES: rdata_w = {15'd0, 1'(PERF != 0), 8'h22, 8'(CHANNELS)};
        REG_CONTROL:      rdata_w = {30'd0, soft_q, enable_q};
        REG_STATUS:       rdata_w = {16'(busy_w), 13'd0, dma_busy_i, soft_q, usb_up_i};
        REG_IRQ_STATUS:   rdata_w = 32'(irq_status_w);
        REG_IRQ_ENABLE:   rdata_w = 32'(irq_enable_w);
        REG_CHANNEL_IRQ:  rdata_w = 32'(chan_irq_w);
        REG_PORT_CHANGE:  rdata_w = 32'(change_w);
        REG_RETRY_CONFIG: rdata_w = {21'd0, retry_q.backoff, 4'd0, retry_q.limit};
        default:          ;
        endcase
    end
    else if (is_chan_w)
    begin
        case (chan_reg_w)
        CH_CONFIG:     rdata_w = {16'd0, config_ram_q[chan_w][14:7], 1'b0, config_ram_q[chan_w][6:0]};
        CH_MAX_PACKET: rdata_w = 32'(mps_ram_q[chan_w]);
        CH_DMA_ADDR:   rdata_w = addr_ram_q[chan_w];
        CH_LENGTH:     rdata_w = 32'(length_ram_q[chan_w]);
        CH_CONTROL:    rdata_w = {27'd0, flags_ram_q[chan_w], 2'b00};
        CH_STATUS:     rdata_w = busy_w[chan_w] ? {30'd0, cancel_q[chan_w], 1'b1} :
                                 {23'd0, result_w.short_packet, result_w.code, 4'd0};
        CH_INTERVAL:   rdata_w = 32'(interval_ram_q[chan_w]);
        CH_IRQ_STATUS: rdata_w = 32'(chan_status_w);
        CH_IRQ_ENABLE: rdata_w = 32'(chan_enable_w);
        CH_RESULT:     rdata_w = busy_w[chan_w] ? 32'd0 :
                                 {22'd0, result_w.ping, result_w.toggle, 3'd0, result_w.short_packet, result_w.code};
        default:       ;
        endcase
    end
end

//-----------------------------------------------------------------
// USB domain
//-----------------------------------------------------------------
wire         u_access_w;
wire         u_write_w;
wire [9:0]   u_addr_w;
wire [31:0]  u_wdata_w;
logic [31:0] u_rdata_w;

usb_cdc_access
#(
    .ADDR_W(10)
)
u_access
(
     .clk_i(clk_i)
    ,.rst_i(rst_i || !usb_up_i)
    ,.req_i(usb_req_w)
    ,.write_i(apb_pwrite_i)
    ,.addr_i(addr_w)
    ,.wdata_i(apb_pwdata_i)
    ,.ack_o(usb_ack_w)
    ,.rdata_o(usb_rdata_w)
    ,.dst_clk_i(usb_clk_i)
    ,.dst_rst_i(usb_rst_i)
    ,.access_o(u_access_w)
    ,.write_o(u_write_w)
    ,.addr_o(u_addr_w)
    ,.wdata_o(u_wdata_w)
    ,.rdata_i(u_rdata_w)
);

wire         u_global_w     = u_access_w && u_write_w && (u_addr_w[9:4] == 6'd0);
wire  [5:0]  u_chan_w       = u_addr_w[9:4] - 6'd4;
logic [5:0]  phy_addr_q;

always_ff @ (posedge usb_clk_i)
if (phy_start_o)
    phy_addr_q <= u_wdata_w[5:0];

// The data to write is held here until PHY_CONTROL sends it
logic [7:0]  phy_wdata_q;

always_ff @ (posedge usb_clk_i)
if (u_global_w && u_addr_w[3:0] == REG_PHY_DATA[3:0])
    phy_wdata_q <= u_wdata_w[7:0];

assign port_write_o   = u_global_w && (u_addr_w[3:0] == REG_PORT_CONTROL[3:0]);
assign port_command_o = u_wdata_w[4:0];
assign phy_start_o    = u_global_w && (u_addr_w[3:0] == REG_PHY_CONTROL[3:0]) && u_wdata_w[31] && !phy_busy_i;
assign phy_write_o    = u_wdata_w[8];
assign phy_addr_o     = u_wdata_w[5:0];
assign phy_wdata_o    = phy_wdata_q;
assign view_chan_o    = u_chan_w[CHAN_W-1:0];
assign perf_addr_o    = u_addr_w[3:0];

always_comb
begin
    u_rdata_w = '0;

    if (u_addr_w[9:4] == 6'd0)
    begin
        case (u_addr_w[3:0])
        REG_PORT_CONTROL[3:0]: u_rdata_w = {31'd0, port_status_i.powered};
        REG_PORT_STATUS[3:0]:  u_rdata_w = 32'(port_status_i);
        REG_FRAME_NUMBER[3:0]: u_rdata_w = 32'(count_i);
        REG_PHY_CONTROL[3:0]:  u_rdata_w = {phy_busy_i, 25'd0, phy_addr_q};
        REG_PHY_DATA[3:0]:     u_rdata_w = 32'(phy_rdata_i);
        default:               u_rdata_w = 32'(debug_i);
        endcase
    end
    else if (u_addr_w[9:4] == 6'd2)
        u_rdata_w = perf_data_i;
    else
    begin
        case (u_addr_w[3:0])
        CH_ACTUAL:      u_rdata_w = 32'(view_actual_i);
        CH_RETRY_COUNT: u_rdata_w = 32'(view_errors_i);
        CH_NAK_COUNT:   u_rdata_w = 32'(view_naks_i);
        default:        u_rdata_w = 32'(view_packets_i);
        endcase
    end
end

endmodule
