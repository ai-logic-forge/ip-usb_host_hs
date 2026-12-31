//-----------------------------------------------------------------
// USB 2.0 high speed host controller with a ULPI PHY, APB registers
// and an AXI4 master for the DMA.
//
// clk_i is the system's clock, for APB, AXI and the interrupt.
// usb_clk_i is the 60 MHz of the PHY. usb_rst_i is synchronous to it, and
// has to be active for as long as that clock may not run.
//-----------------------------------------------------------------
module usb_host_top_axi
    import sbm_pkg::*;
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
    ,parameter int AXI_ID_W     = 4         // 1 to 16. The ID is always 0
    ,parameter logic [3:0] AXI_CACHE    = 4'b0011   // AxCACHE of the DMA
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

    // AXI4 write address
    ,output            outport_awvalid_o
    ,input             outport_awready_i
    ,output [AXI_ID_W-1:0] outport_awid_o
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
    ,input  [AXI_ID_W-1:0] outport_bid_i
    ,input  [1:0]      outport_bresp_i

    // AXI4 read address
    ,output            outport_arvalid_o
    ,input             outport_arready_i
    ,output [AXI_ID_W-1:0] outport_arid_o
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
    ,input  [AXI_ID_W-1:0] outport_rid_i
    ,input  [63:0]     outport_rdata_i
    ,input  [1:0]      outport_rresp_i
    ,input             outport_rlast_i
);

//-----------------------------------------------------------------
// Controller
//-----------------------------------------------------------------
wire           cmd_valid_w;
wire           cmd_ready_w;
wire sbm_cmd_t cmd_w;
wire           rsp_valid_w;
wire           rsp_ready_w;
wire sbm_rsp_t rsp_w;

usb_host_top
#(
     .CHANNELS(CHANNELS)
    ,.PERF(PERF)
    ,.DMA_BURSTS(DMA_BURSTS)
    ,.PHY_RESET(PHY_RESET)
    ,.MICROFRAME(MICROFRAME)
    ,.T_CHIRP(T_CHIRP)
    ,.T_DEBOUNCE(T_DEBOUNCE)
    ,.T_RESET(T_RESET)
    ,.T_SETTLE(T_SETTLE)
    ,.T_RESUME(T_RESUME)
)
u_host
(
     .clk_i(clk_i)
    ,.rst_i(rst_i)
    ,.usb_clk_i(usb_clk_i)
    ,.usb_rst_i(usb_rst_i)
    ,.ulpi_data_i(ulpi_data_i)
    ,.ulpi_data_o(ulpi_data_o)
    ,.ulpi_data_oe_o(ulpi_data_oe_o)
    ,.ulpi_dir_i(ulpi_dir_i)
    ,.ulpi_nxt_i(ulpi_nxt_i)
    ,.ulpi_stp_o(ulpi_stp_o)
    ,.ulpi_reset_o(ulpi_reset_o)
    ,.vbus_enable_o(vbus_enable_o)
    ,.vbus_fault_i(vbus_fault_i)
    ,.apb_paddr_i(apb_paddr_i)
    ,.apb_psel_i(apb_psel_i)
    ,.apb_penable_i(apb_penable_i)
    ,.apb_pwrite_i(apb_pwrite_i)
    ,.apb_pwdata_i(apb_pwdata_i)
    ,.apb_pready_o(apb_pready_o)
    ,.apb_prdata_o(apb_prdata_o)
    ,.apb_pslverr_o(apb_pslverr_o)
    ,.irq_o(irq_o)
    ,.outport_cvalid_o(cmd_valid_w)
    ,.outport_cready_i(cmd_ready_w)
    ,.outport_cmd_o(cmd_w)
    ,.outport_rvalid_i(rsp_valid_w)
    ,.outport_rready_o(rsp_ready_w)
    ,.outport_rsp_i(rsp_w)
);

//-----------------------------------------------------------------
// DMA bus to AXI4
//-----------------------------------------------------------------
sbm_axi4
#(
     .ID_W(AXI_ID_W)
    ,.AXI_CACHE(AXI_CACHE)
)
u_axi
(
     .clk_i(clk_i)
    ,.rst_i(rst_i)
    ,.inport_cvalid_i(cmd_valid_w)
    ,.inport_cready_o(cmd_ready_w)
    ,.inport_cmd_i(cmd_w)
    ,.inport_rvalid_o(rsp_valid_w)
    ,.inport_rready_i(rsp_ready_w)
    ,.inport_rsp_o(rsp_w)
    ,.outport_awvalid_o(outport_awvalid_o)
    ,.outport_awready_i(outport_awready_i)
    ,.outport_awid_o(outport_awid_o)
    ,.outport_awaddr_o(outport_awaddr_o)
    ,.outport_awlen_o(outport_awlen_o)
    ,.outport_awsize_o(outport_awsize_o)
    ,.outport_awburst_o(outport_awburst_o)
    ,.outport_awlock_o(outport_awlock_o)
    ,.outport_awcache_o(outport_awcache_o)
    ,.outport_awprot_o(outport_awprot_o)
    ,.outport_awqos_o(outport_awqos_o)
    ,.outport_wvalid_o(outport_wvalid_o)
    ,.outport_wready_i(outport_wready_i)
    ,.outport_wdata_o(outport_wdata_o)
    ,.outport_wstrb_o(outport_wstrb_o)
    ,.outport_wlast_o(outport_wlast_o)
    ,.outport_bvalid_i(outport_bvalid_i)
    ,.outport_bready_o(outport_bready_o)
    ,.outport_bid_i(outport_bid_i)
    ,.outport_bresp_i(outport_bresp_i)
    ,.outport_arvalid_o(outport_arvalid_o)
    ,.outport_arready_i(outport_arready_i)
    ,.outport_arid_o(outport_arid_o)
    ,.outport_araddr_o(outport_araddr_o)
    ,.outport_arlen_o(outport_arlen_o)
    ,.outport_arsize_o(outport_arsize_o)
    ,.outport_arburst_o(outport_arburst_o)
    ,.outport_arlock_o(outport_arlock_o)
    ,.outport_arcache_o(outport_arcache_o)
    ,.outport_arprot_o(outport_arprot_o)
    ,.outport_arqos_o(outport_arqos_o)
    ,.outport_rvalid_i(outport_rvalid_i)
    ,.outport_rready_o(outport_rready_o)
    ,.outport_rid_i(outport_rid_i)
    ,.outport_rdata_i(outport_rdata_i)
    ,.outport_rresp_i(outport_rresp_i)
    ,.outport_rlast_i(outport_rlast_i)
);

endmodule
