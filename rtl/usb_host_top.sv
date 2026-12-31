//-----------------------------------------------------------------
// USB 2.0 high speed host controller, for a ULPI PHY.
//
// clk_i is the system's clock, for APB, SBM64 and the interrupt.
// usb_clk_i is the 60 MHz of the PHY. usb_rst_i is synchronous to it, and
// has to be active for as long as that clock may not run.
//-----------------------------------------------------------------
module usb_host_top
    import sbm_pkg::*;
    import usb_host_pkg::*;
//-----------------------------------------------------------------
// Params
//-----------------------------------------------------------------
#(
     parameter int CHANNELS     = 8         // 1 to 16
    ,parameter int PERF         = 1         // Performance counters
    ,parameter int DMA_BURSTS   = 4         // Outstanding on the bus, 1 to 7
    ,parameter int PHY_RESET    = 200       // Clocks of clk_i for the PHY's reset
    ,parameter int MICROFRAME   = 7500      // The rest are shorter in simulation
    ,parameter int T_CHIRP      = 3000
    ,parameter int T_DEBOUNCE   = 800
    ,parameter int T_RESET      = 408
    ,parameter int T_SETTLE     = 32
    ,parameter int T_RESUME     = 168
)
//-----------------------------------------------------------------
// Ports
//-----------------------------------------------------------------
(
     input            clk_i
    ,input            rst_i
    ,input            usb_clk_i
    ,input            usb_rst_i

    // ULPI. Drive the data pins while ulpi_data_oe_o is high
    ,input  [7:0]     ulpi_data_i
    ,output [7:0]     ulpi_data_o
    ,output           ulpi_data_oe_o
    ,input            ulpi_dir_i
    ,input            ulpi_nxt_i
    ,output           ulpi_stp_o
    ,output           ulpi_reset_o      // clk_i

    // Power switch of the port
    ,output           vbus_enable_o
    ,input            vbus_fault_i      // Asynchronous

    // Registers
    ,input  [11:0]    apb_paddr_i
    ,input            apb_psel_i
    ,input            apb_penable_i
    ,input            apb_pwrite_i
    ,input  [31:0]    apb_pwdata_i
    ,output           apb_pready_o
    ,output [31:0]    apb_prdata_o
    ,output           apb_pslverr_o
    ,output           irq_o

    // DMA
    ,output           outport_cvalid_o
    ,input            outport_cready_i
    ,output sbm_cmd_t outport_cmd_o
    ,input            outport_rvalid_i
    ,output           outport_rready_o
    ,input  sbm_rsp_t outport_rsp_i
);

localparam int CHAN_W  = (CHANNELS > 1) ? $clog2(CHANNELS) : 1;
localparam int PRST_W  = $clog2(PHY_RESET + 1);

assign apb_pslverr_o = 1'b0;

//-----------------------------------------------------------------
// Resets
//-----------------------------------------------------------------
logic [PRST_W-1:0] phy_count_q;
logic              phy_rst_q;

always_ff @ (posedge clk_i)
if (rst_i)
begin
    phy_count_q <= '0;
    phy_rst_q   <= 1'b1;
end
else if (phy_rst_q)
begin
    phy_count_q <= phy_count_q + 1'b1;
    phy_rst_q   <= (phy_count_q != PRST_W'(PHY_RESET));
end

assign ulpi_reset_o = phy_rst_q;

logic usb_up_q;
wire  usb_up_w;

always_ff @ (posedge usb_clk_i)
    usb_up_q <= !usb_rst_i;

usb_cdc_sync u_sync_up (.clk_i(clk_i), .rst_i(rst_i), .async_i(usb_up_q), .sync_o(usb_up_w));

//-----------------------------------------------------------------
// Registers
//-----------------------------------------------------------------
wire                            enable_w;
retry_cfg_t                     retry_w;
wire                            dma_busy_w;
port_event_t                    sys_event_w;
wire                            dma_error_w;
wire [CHANNELS-1:0]             start_toggle_w;
wire [CHANNELS-1:0]             cancel_w;
wire [CHANNELS-1:0]             sys_done_toggle_w;
channel_result_t [CHANNELS-1:0] result_w;
wire [CHAN_W-1:0]               cfg_chan_w;
channel_cfg_t                   cfg_w;
wire [CHAN_W-1:0]               view_chan_w;
wire [23:0]                     view_actual_w;
wire [15:0]                     view_naks_w;
wire [15:0]                     view_packets_w;
wire [7:0]                      view_errors_w;
wire [15:0]                     debug_w;
wire                            port_write_w;
port_command_t                  port_command_w;
port_status_t                   port_status_w;
wire [15:0]                     count_w;
wire                            phy_start_w;
wire                            phy_write_w;
wire [5:0]                      phy_addr_w;
wire [7:0]                      phy_wdata_w;
wire                            phy_busy_w;
wire [7:0]                      phy_rdata_w;
wire [3:0]                      perf_addr_w;
wire [31:0]                     perf_data_w;

usb_regs
#(
     .CHANNELS(CHANNELS)
    ,.CHAN_W(CHAN_W)
    ,.PERF(PERF)
)
u_regs
(
     .clk_i(clk_i)
    ,.rst_i(rst_i)
    ,.usb_up_i(usb_up_w)
    ,.apb_paddr_i(apb_paddr_i)
    ,.apb_psel_i(apb_psel_i)
    ,.apb_penable_i(apb_penable_i)
    ,.apb_pwrite_i(apb_pwrite_i)
    ,.apb_pwdata_i(apb_pwdata_i)
    ,.apb_pready_o(apb_pready_o)
    ,.apb_prdata_o(apb_prdata_o)
    ,.enable_o(enable_w)
    ,.retry_o(retry_w)
    ,.dma_busy_i(dma_busy_w)
    ,.port_event_i(sys_event_w)
    ,.dma_error_i(dma_error_w)
    ,.irq_o(irq_o)
    ,.start_toggle_o(start_toggle_w)
    ,.cancel_o(cancel_w)
    ,.done_toggle_i(sys_done_toggle_w)
    ,.result_i(result_w)
    ,.usb_clk_i(usb_clk_i)
    ,.usb_rst_i(usb_rst_i)
    ,.cfg_chan_i(cfg_chan_w)
    ,.cfg_o(cfg_w)
    ,.view_chan_o(view_chan_w)
    ,.view_actual_i(view_actual_w)
    ,.view_naks_i(view_naks_w)
    ,.view_packets_i(view_packets_w)
    ,.view_errors_i(view_errors_w)
    ,.debug_i(debug_w)
    ,.port_write_o(port_write_w)
    ,.port_command_o(port_command_w)
    ,.port_status_i(port_status_w)
    ,.count_i(count_w)
    ,.phy_start_o(phy_start_w)
    ,.phy_write_o(phy_write_w)
    ,.phy_addr_o(phy_addr_w)
    ,.phy_wdata_o(phy_wdata_w)
    ,.phy_busy_i(phy_busy_w)
    ,.phy_rdata_i(phy_rdata_w)
    ,.perf_addr_o(perf_addr_w)
    ,.perf_data_i(perf_data_w)
);

//-----------------------------------------------------------------
// Clock crossings
//-----------------------------------------------------------------
wire                enable_sync_w;
wire                fault_sync_w;
wire [CHANNELS-1:0] cancel_sync_w;
wire [CHANNELS-1:0] start_sync_w;
logic [CHANNELS-1:0] start_sync_q;
wire [CHANNELS-1:0] done_toggle_w;
wire [3:0]          dma_req_w;
wire [3:0]          dma_req_sync_w;
wire [3:0]          dma_ack_w;
wire [3:0]          dma_ack_sync_w;
wire [3:0]          dma_error_flag_w;
wire                dma_stall_w;
logic               dma_stall_q;
wire                dma_stall_sync_w;
port_event_t        event_w;
port_event_t        port_event_w;
wire                sof_sent_w;

usb_cdc_sync #(.WIDTH(3)) u_sync_usb
    (.clk_i(usb_clk_i), .rst_i(usb_rst_i), .async_i({dma_stall_q, vbus_fault_i, enable_w}), .sync_o({dma_stall_sync_w, fault_sync_w, enable_sync_w}));

usb_cdc_sync #(.WIDTH(CHANNELS)) u_sync_cancel
    (.clk_i(usb_clk_i), .rst_i(usb_rst_i), .async_i(cancel_w), .sync_o(cancel_sync_w));

usb_cdc_sync #(.WIDTH(CHANNELS)) u_sync_start
    (.clk_i(usb_clk_i), .rst_i(usb_rst_i), .async_i(start_toggle_w), .sync_o(start_sync_w));

usb_cdc_sync #(.WIDTH(CHANNELS)) u_sync_done
    (.clk_i(clk_i), .rst_i(rst_i || !usb_up_w), .async_i(done_toggle_w), .sync_o(sys_done_toggle_w));

usb_cdc_sync #(.WIDTH(4)) u_sync_dma_req
    (.clk_i(clk_i), .rst_i(rst_i || !usb_up_w), .async_i(dma_req_w), .sync_o(dma_req_sync_w));

usb_cdc_sync #(.WIDTH(4)) u_sync_dma_ack
    (.clk_i(usb_clk_i), .rst_i(usb_rst_i), .async_i(dma_ack_w), .sync_o(dma_ack_sync_w));

usb_cdc_pulse #(.WIDTH($bits(port_event_t))) u_events
    (.src_clk_i(usb_clk_i), .src_rst_i(usb_rst_i), .pulse_i(port_event_w), .dst_clk_i(clk_i), .dst_rst_i(rst_i || !usb_up_w), .pulse_o(sys_event_w));

// A start arrives after the end of an old cancel, as that has one flop less
always_ff @ (posedge usb_clk_i)
if (usb_rst_i)
    start_sync_q <= '0;
else
    start_sync_q <= start_sync_w;

always_ff @ (posedge clk_i)
if (rst_i)
    dma_stall_q <= 1'b0;
else
    dma_stall_q <= dma_stall_w;

always_comb
begin
    port_event_w     = event_w;
    port_event_w.sof = sof_sent_w;
end

//-----------------------------------------------------------------
// PHY and port
//-----------------------------------------------------------------
wire       rx_active_w;
wire       rx_valid_w;
wire [7:0] rx_data_w;
wire       rx_error_w;
wire [1:0] linestate_w;
wire       disconnect_w;
wire       tx_valid_w;
wire [7:0] tx_data_w;
wire       tx_ready_w;
wire       reg_req_w;
wire       reg_write_w;
wire [5:0] reg_addr_w;
wire [7:0] reg_wdata_w;
wire       reg_ack_w;
wire [7:0] reg_rdata_w;

usb_ulpi
u_ulpi
(
     .clk_i(usb_clk_i)
    ,.rst_i(usb_rst_i)
    ,.ulpi_data_i(ulpi_data_i)
    ,.ulpi_data_o(ulpi_data_o)
    ,.ulpi_data_oe_o(ulpi_data_oe_o)
    ,.ulpi_dir_i(ulpi_dir_i)
    ,.ulpi_nxt_i(ulpi_nxt_i)
    ,.ulpi_stp_o(ulpi_stp_o)
    ,.rx_active_o(rx_active_w)
    ,.rx_valid_o(rx_valid_w)
    ,.rx_data_o(rx_data_w)
    ,.rx_error_o(rx_error_w)
    ,.linestate_o(linestate_w)
    ,.disconnect_o(disconnect_w)
    ,.tx_valid_i(tx_valid_w)
    ,.tx_data_i(tx_data_w)
    ,.tx_accept_o(tx_ready_w)
    ,.reg_req_i(reg_req_w)
    ,.reg_write_i(reg_write_w)
    ,.reg_addr_i(reg_addr_w)
    ,.reg_wdata_i(reg_wdata_w)
    ,.reg_ack_o(reg_ack_w)
    ,.reg_rdata_o(reg_rdata_w)
);

wire         tick_w;
wire         sof_due_w;
wire  [12:0] left_w;
wire         enabled_w;
wire         quiet_w;
wire         port_tx_valid_w;
wire  [7:0]  port_tx_data_w;
wire         pkt_tx_valid_w;
wire  [7:0]  pkt_tx_data_w;

usb_phy_ctrl
#(
     .T_CHIRP(T_CHIRP)
    ,.T_DEBOUNCE(T_DEBOUNCE)
    ,.T_RESET(T_RESET)
    ,.T_SETTLE(T_SETTLE)
    ,.T_RESUME(T_RESUME)
)
u_port
(
     .clk_i(usb_clk_i)
    ,.rst_i(usb_rst_i)
    ,.enable_i(enable_sync_w)
    ,.command_valid_i(port_write_w)
    ,.command_i(port_command_w)
    ,.status_o(port_status_w)
    ,.event_o(event_w)
    ,.enabled_o(enabled_w)
    ,.quiet_i(quiet_w)
    ,.tick_i(tick_w)
    ,.user_slot_i(quiet_w && (left_w[12:5] != '0))
    ,.vbus_enable_o(vbus_enable_o)
    ,.vbus_fault_i(fault_sync_w)
    ,.user_start_i(phy_start_w)
    ,.user_write_i(phy_write_w)
    ,.user_addr_i(phy_addr_w)
    ,.user_wdata_i(phy_wdata_w)
    ,.user_busy_o(phy_busy_w)
    ,.user_rdata_o(phy_rdata_w)
    ,.linestate_i(linestate_w)
    ,.disconnect_i(disconnect_w)
    ,.tx_valid_o(port_tx_valid_w)
    ,.tx_data_o(port_tx_data_w)
    ,.tx_ready_i(tx_ready_w)
    ,.reg_req_o(reg_req_w)
    ,.reg_write_o(reg_write_w)
    ,.reg_addr_o(reg_addr_w)
    ,.reg_wdata_o(reg_wdata_w)
    ,.reg_ack_i(reg_ack_w)
    ,.reg_rdata_i(reg_rdata_w)
);

usb_frame
#(
    .MICROFRAME(MICROFRAME)
)
u_frame
(
     .clk_i(usb_clk_i)
    ,.rst_i(usb_rst_i)
    ,.active_i(enabled_w)
    ,.sof_sent_i(sof_sent_w)
    ,.tick_o(tick_w)
    ,.sof_due_o(sof_due_w)
    ,.left_o(left_w)
    ,.count_o(count_w)
);

assign tx_valid_w = port_tx_valid_w || pkt_tx_valid_w;
assign tx_data_w  = pkt_tx_valid_w ? pkt_tx_data_w : port_tx_data_w;

//-----------------------------------------------------------------
// Transfers and transactions
//-----------------------------------------------------------------
wire         xact_start_w;
xact_req_t   xact_req_w;
wire         xact_ready_w;
wire         xact_done_w;
result_t     xact_result_w;
wire  [10:0] xact_length_w;
wire  [1:0]  dma_buffer_w;
dma_desc_t   dma_desc_w;
perf_event_t perf_w;
wire  [7:0]  tx_ram_addr_w;
wire  [63:0] tx_ram_data_w;
wire         rx_ram_write_w;
wire  [10:0] rx_ram_addr_w;
wire  [7:0]  rx_ram_data_w;

usb_channels
#(
     .CHANNELS(CHANNELS)
    ,.CHAN_W(CHAN_W)
)
u_channels
(
     .clk_i(usb_clk_i)
    ,.rst_i(usb_rst_i)
    ,.start_toggle_i(start_sync_q)
    ,.cancel_i(cancel_sync_w)
    ,.done_toggle_o(done_toggle_w)
    ,.result_o(result_w)
    ,.cfg_chan_o(cfg_chan_w)
    ,.cfg_i(cfg_w)
    ,.retry_i(retry_w)
    ,.view_chan_i(view_chan_w)
    ,.view_actual_o(view_actual_w)
    ,.view_naks_o(view_naks_w)
    ,.view_packets_o(view_packets_w)
    ,.view_errors_o(view_errors_w)
    ,.debug_o(debug_w)
    ,.port_enabled_i(enabled_w)
    ,.quiet_o(quiet_w)
    ,.tick_i(tick_w)
    ,.sof_due_i(sof_due_w)
    ,.sof_sent_o(sof_sent_w)
    ,.left_i(left_w)
    ,.count_i(count_w)
    ,.xact_start_o(xact_start_w)
    ,.xact_req_o(xact_req_w)
    ,.xact_ready_i(xact_ready_w)
    ,.xact_done_i(xact_done_w)
    ,.xact_result_i(xact_result_w)
    ,.xact_length_i(xact_length_w)
    ,.dma_req_toggle_o(dma_req_w)
    ,.dma_ack_toggle_i(dma_ack_sync_w)
    ,.dma_error_i(dma_error_flag_w)
    ,.dma_buffer_i(dma_buffer_w)
    ,.dma_desc_o(dma_desc_w)
    ,.perf_o(perf_w)
);

usb_transaction
u_transaction
(
     .clk_i(usb_clk_i)
    ,.rst_i(usb_rst_i)
    ,.start_i(xact_start_w)
    ,.req_i(xact_req_w)
    ,.ready_o(xact_ready_w)
    ,.done_o(xact_done_w)
    ,.result_o(xact_result_w)
    ,.length_o(xact_length_w)
    ,.overrun_i(tick_w)
    ,.tx_ram_addr_o(tx_ram_addr_w)
    ,.tx_ram_data_i(tx_ram_data_w)
    ,.rx_ram_write_o(rx_ram_write_w)
    ,.rx_ram_addr_o(rx_ram_addr_w)
    ,.rx_ram_data_o(rx_ram_data_w)
    ,.tx_valid_o(pkt_tx_valid_w)
    ,.tx_data_o(pkt_tx_data_w)
    ,.tx_ready_i(tx_ready_w)
    ,.rx_active_i(rx_active_w)
    ,.rx_valid_i(rx_valid_w)
    ,.rx_data_i(rx_data_w)
    ,.rx_error_i(rx_error_w)
);

//-----------------------------------------------------------------
// Packet buffers and DMA
//-----------------------------------------------------------------
wire [7:0]  fill_addr_w;
wire [7:0]  fill_strb_w;
wire [63:0] fill_data_w;
wire        drain_read_w;
wire [7:0]  drain_addr_w;
wire [63:0] drain_data_w;

usb_packet_ram
u_ram
(
     .sys_clk_i(clk_i)
    ,.fill_addr_i(fill_addr_w)
    ,.fill_strb_i(fill_strb_w)
    ,.fill_data_i(fill_data_w)
    ,.drain_read_i(drain_read_w)
    ,.drain_addr_i(drain_addr_w)
    ,.drain_data_o(drain_data_w)
    ,.usb_clk_i(usb_clk_i)
    ,.tx_addr_i(tx_ram_addr_w)
    ,.tx_data_o(tx_ram_data_w)
    ,.rx_write_i(rx_ram_write_w)
    ,.rx_addr_i(rx_ram_addr_w)
    ,.rx_data_i(rx_ram_data_w)
);

usb_dma
#(
    .BURSTS(DMA_BURSTS)
)
u_dma
(
     .clk_i(clk_i)
    ,.rst_i(rst_i)
    ,.enable_i(usb_up_w)
    ,.req_toggle_i(dma_req_sync_w)
    ,.ack_toggle_o(dma_ack_w)
    ,.error_o(dma_error_flag_w)
    ,.buffer_o(dma_buffer_w)
    ,.desc_i(dma_desc_w)
    ,.busy_o(dma_busy_w)
    ,.error_event_o(dma_error_w)
    ,.stall_o(dma_stall_w)
    ,.fill_addr_o(fill_addr_w)
    ,.fill_strb_o(fill_strb_w)
    ,.fill_data_o(fill_data_w)
    ,.drain_read_o(drain_read_w)
    ,.drain_addr_o(drain_addr_w)
    ,.drain_data_i(drain_data_w)
    ,.outport_cvalid_o(outport_cvalid_o)
    ,.outport_cready_i(outport_cready_i)
    ,.outport_cmd_o(outport_cmd_o)
    ,.outport_rvalid_i(outport_rvalid_i)
    ,.outport_rready_o(outport_rready_o)
    ,.outport_rsp_i(outport_rsp_i)
);

//-----------------------------------------------------------------
// Performance counters
//-----------------------------------------------------------------
if (PERF != 0)
begin : g_perf
    usb_perf
    u_perf
    (
         .clk_i(usb_clk_i)
        ,.rst_i(usb_rst_i)
        ,.event_i(perf_w)
        ,.sof_i(sof_sent_w)
        ,.dma_stall_i(dma_stall_sync_w)
        ,.addr_i(perf_addr_w)
        ,.data_o(perf_data_w)
    );
end
else
begin : g_no_perf
    assign perf_data_w = '0;
end

endmodule
