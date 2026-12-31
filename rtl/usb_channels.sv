//-----------------------------------------------------------------
// Execution of transfers.
//
// One sequencer serves all channels and the packet buffers. It does one
// operation at a time, each in four clocks: pick, base address, sums, act.
// Transactions run next to it in usb_transaction, and DMA in usb_dma.
//
// A channel runs from its start until a result is known, and is then
// finishing until it has no packet buffers. Only then is it done: there is
// never a buffer, and so no DMA, for a channel that software can reuse.
//-----------------------------------------------------------------
module usb_channels
    import usb_host_pkg::*;
//-----------------------------------------------------------------
// Params
//-----------------------------------------------------------------
#(
     parameter int CHANNELS = 8
    ,parameter int CHAN_W   = 3
    ,parameter int OVERHEAD = 180   // Clocks of a transaction besides its data
)
//-----------------------------------------------------------------
// Ports
//-----------------------------------------------------------------
(
     input                             clk_i
    ,input                             rst_i

    // Software: a channel is busy while its start and done differ
    ,input  [CHANNELS-1:0]             start_toggle_i
    ,input  [CHANNELS-1:0]             cancel_i
    ,output [CHANNELS-1:0]             done_toggle_o
    ,output channel_result_t [CHANNELS-1:0] result_o
    ,output [CHAN_W-1:0]               cfg_chan_o
    ,input  channel_cfg_t              cfg_i        // In the same cycle, still while busy
    ,input  retry_cfg_t                retry_i

    // Progress of a channel
    ,input  [CHAN_W-1:0]               view_chan_i
    ,output [23:0]                     view_actual_o
    ,output [15:0]                     view_naks_o
    ,output [15:0]                     view_packets_o
    ,output [7:0]                      view_errors_o
    ,output [15:0]                     debug_o

    // Port and time
    ,input                             port_enabled_i
    ,output                            quiet_o      // No transaction
    ,input                             tick_i
    ,input                             sof_due_i
    ,output                            sof_sent_o
    ,input  [12:0]                     left_i
    ,input  [15:0]                     count_i

    // Transactions
    ,output                            xact_start_o
    ,output xact_req_t                 xact_req_o
    ,input                             xact_ready_i
    ,input                             xact_done_i
    ,input  result_t                   xact_result_i
    ,input  [10:0]                     xact_length_i

    // DMA: a buffer is busy while its request and acknowledge differ
    ,output [3:0]                      dma_req_toggle_o
    ,input  [3:0]                      dma_ack_toggle_i
    ,input  [3:0]                      dma_error_i  // Still from the acknowledge on
    ,input  [1:0]                      dma_buffer_i
    ,output dma_desc_t                 dma_desc_o

    ,output perf_event_t               perf_o
);

localparam int BUFFERS = 4;

typedef enum logic [1:0] {PICK, BASE, SUM, ACT} state_t;

typedef enum logic [2:0]
{
    OP_COMMIT,      // Result of a transaction
    OP_KILL,        // Cancelled, disconnected, or a DMA error
    OP_XACT,        // Start a transaction
    OP_DUE,         // Has a polling interval passed?
    OP_FETCH,       // DMA of a packet to send
    OP_INIT,        // Start of a transfer
    OP_FINISH       // End of a transfer
} op_t;

state_t            state_q;
op_t               op_q;
logic [CHAN_W-1:0] chan_q;

wire act_w        = (state_q == ACT);
wire act_commit_w = act_w && (op_q == OP_COMMIT);
wire act_kill_w   = act_w && (op_q == OP_KILL);
wire act_xact_w   = act_w && (op_q == OP_XACT);
wire act_due_w    = act_w && (op_q == OP_DUE);
wire act_fetch_w  = act_w && (op_q == OP_FETCH);
wire act_init_w   = act_w && (op_q == OP_INIT);
wire act_finish_w = act_w && (op_q == OP_FINISH);

//-----------------------------------------------------------------
// Channel state that is looked at for all channels at once
//-----------------------------------------------------------------
logic [CHANNELS-1:0] run_q;
logic [CHANNELS-1:0] fin_q;         // Result is known
logic [CHANNELS-1:0] in_q;
logic [CHANNELS-1:0] periodic_q;
logic [CHANNELS-1:0] ping_q;
logic [CHANNELS-1:0] toggle_q;
logic [CHANNELS-1:0] wait_q;        // For its interval, or after a NAK or error
logic [CHANNELS-1:0] defer_q;       // Does not fit in this microframe
logic [CHANNELS-1:0] due_check_q;
logic [CHANNELS-1:0] fetched_q;     // Last packet is in a buffer
logic [CHANNELS-1:0] dma_error_q;
logic [CHANNELS-1:0] short_q;
logic [CHANNELS-1:0] done_toggle_q;
result_t             code_q [CHANNELS];

//-----------------------------------------------------------------
// Packet buffers
//-----------------------------------------------------------------
buf_state_t          buf_state_q [BUFFERS];
logic [CHAN_W-1:0]   buf_chan_q  [BUFFERS];
logic [10:0]         tx_len_q    [2];
logic [1:0]          tx_final_q;
logic                tx_young_q;    // Transmit buffer that was filled last
logic [3:0]          dma_req_q;

wire  [3:0]          dma_idle_w = ~(dma_req_q ^ dma_ack_toggle_i);

logic [3:0]          buf_free_w;
logic [3:0]          buf_ready_w;
logic [CHANNELS-1:0] own_w [BUFFERS];

always_comb
begin
    for (int b = 0; b < BUFFERS; b++)
    begin
        buf_free_w[b]  = (buf_state_q[b] == BUF_FREE);
        buf_ready_w[b] = (buf_state_q[b] == BUF_USB_READY);

        for (int c = 0; c < CHANNELS; c++)
            own_w[b][c] = !buf_free_w[b] && (buf_chan_q[b] == CHAN_W'(c));
    end
end

// First of a channel's transmit buffers
wire [CHANNELS-1:0] head1_w      = own_w[1] & ~(own_w[0] & {CHANNELS{tx_young_q}});
wire [CHANNELS-1:0] head_ready_w = (own_w[1] & head1_w  & {CHANNELS{buf_ready_w[1]}}) |
                                   (own_w[0] & ~head1_w & {CHANNELS{buf_ready_w[0]}});
wire                tx_free_w    = buf_free_w[0] || buf_free_w[1];
wire                rx_free_w    = buf_free_w[2] || buf_free_w[3];

//-----------------------------------------------------------------
// Transaction in progress
//-----------------------------------------------------------------
logic              t_busy_q;        // Until its result is committed
logic              t_result_q;      // Result is there
xact_t             t_kind_q;
logic [CHAN_W-1:0] t_chan_q;
logic [1:0]        t_buf_q;
result_t           t_code_q;
logic [10:0]       t_length_q;      // Sent or received

wire [CHANNELS-1:0] t_chan_mask_w = {{(CHANNELS-1){1'b0}}, t_busy_q} << t_chan_q;

//-----------------------------------------------------------------
// What could be done for each channel
//-----------------------------------------------------------------
wire [CHANNELS-1:0] live_w      = run_q & ~fin_q;
wire [CHANNELS-1:0] kill_w      = live_w & ~t_chan_mask_w & (cancel_i | dma_error_q | {CHANNELS{!port_enabled_i}});
wire [CHANNELS-1:0] can_xact_w  = live_w & ~kill_w & ~wait_q & ~defer_q &
                                  ((in_q & {CHANNELS{rx_free_w}}) | (~in_q & (ping_q | head_ready_w)));
wire [CHANNELS-1:0] owns_tx_w   = own_w[0] | own_w[1];
wire [CHANNELS-1:0] to_fetch_w  = live_w & ~in_q & ~fetched_q & ~(own_w[0] & own_w[1]);
wire [CHANNELS-1:0] starved_w   = to_fetch_w & ~owns_tx_w & ~ping_q & ~wait_q;
wire [CHANNELS-1:0] init_w      = (start_toggle_i ^ done_toggle_q) & ~run_q;
wire [CHANNELS-1:0] finish_w    = fin_q & ~(owns_tx_w | own_w[2] | own_w[3]);

// A channel that is not getting rid of its packets gives them up for one that has none.
// It fetches them again later.
logic [CHAN_W-1:0]  reclaim_chan_w;
logic [1:0]         reclaim_ok_w;

always_comb
begin
    for (int b = 0; b < 2; b++)
        reclaim_ok_w[b] = buf_ready_w[b] && (ping_q[buf_chan_q[b]] || wait_q[buf_chan_q[b]]) &&
                          !(t_busy_q && t_chan_q == buf_chan_q[b]);

    // If one channel has both, then neither can be in use by the DMA
    if (buf_chan_q[0] == buf_chan_q[1] && buf_ready_w != 4'b0011 && !tx_free_w)
        reclaim_ok_w = 2'b00;

    reclaim_chan_w = reclaim_ok_w[0] ? buf_chan_q[0] : buf_chan_q[1];
end

wire reclaim_w = (state_q == PICK) && (starved_w != '0) && !tx_free_w && (reclaim_ok_w != '0);

//-----------------------------------------------------------------
// Pick
//-----------------------------------------------------------------
wire                xact_valid_w;
wire [CHAN_W-1:0]   xact_chan_w;
wire                fetch_valid_w;
wire [CHAN_W-1:0]   fetch_chan_w;
logic [CHAN_W-1:0]  fetch_last_q;

usb_scheduler
#(
     .CHANNELS(CHANNELS)
    ,.CHAN_W(CHAN_W)
)
u_scheduler
(
     .xact_i(can_xact_w)
    ,.periodic_i(periodic_q)
    ,.xact_last_i(t_chan_q)
    ,.xact_valid_o(xact_valid_w)
    ,.xact_chan_o(xact_chan_w)
    ,.fetch_first_i(starved_w)
    ,.fetch_i(to_fetch_w)
    ,.fetch_last_i(fetch_last_q)
    ,.fetch_valid_o(fetch_valid_w)
    ,.fetch_chan_o(fetch_chan_w)
);

function automatic logic [CHAN_W-1:0] first(input logic [CHANNELS-1:0] mask);
    first = '0;

    for (int i = CHANNELS - 1; i >= 0; i--)
        if (mask[i])
            first = CHAN_W'(i);
endfunction

// Stay out of the way of the SOF, which has to be on time to the clock
wire  hold_w = sof_due_i || (left_i[12:3] == '0);
logic pick_w;
op_t  op_d;
logic [CHAN_W-1:0] chan_d;

always_comb
begin
    pick_w = 1'b1;
    op_d   = OP_COMMIT;
    chan_d = t_chan_q;

    if (t_result_q)
        op_d = OP_COMMIT;
    else if (hold_w || reclaim_w)
        pick_w = 1'b0;
    else if (kill_w != '0)
    begin
        op_d   = OP_KILL;
        chan_d = first(kill_w);
    end
    else if (due_check_q != '0)
    begin
        op_d   = OP_DUE;
        chan_d = first(due_check_q);
    end
    else if (xact_valid_w && !t_busy_q && xact_ready_i)
    begin
        op_d   = OP_XACT;
        chan_d = xact_chan_w;
    end
    else if (fetch_valid_w && tx_free_w)
    begin
        op_d   = OP_FETCH;
        chan_d = fetch_chan_w;
    end
    else if (init_w != '0)
    begin
        op_d   = OP_INIT;
        chan_d = first(init_w);
    end
    else if (finish_w != '0)
    begin
        op_d   = OP_FINISH;
        chan_d = first(finish_w);
    end
    else
        pick_w = 1'b0;
end

always_ff @ (posedge clk_i)
if (rst_i)
    state_q <= PICK;
else
begin
    case (state_q)
    PICK:
        if (pick_w)
            state_q <= BASE;
    BASE:
        state_q <= SUM;
    SUM:
        state_q <= ACT;
    default:
        state_q <= PICK;
    endcase
end

always_ff @ (posedge clk_i)
if (rst_i)
    fetch_last_q <= '0;
else if (act_fetch_w)
    fetch_last_q <= chan_q;

always_ff @ (posedge clk_i)
if (state_q == PICK)
begin
    op_q   <= op_d;
    chan_q <= chan_d;
end

//-----------------------------------------------------------------
// Records: configuration and progress of the channel
//-----------------------------------------------------------------
typedef struct packed
{
    logic [23:0] actual;
    logic [15:0] naks;
    logic [15:0] packets;
    logic [7:0]  errors;
    logic [3:0]  streak;            // Errors since the last good answer
} progress_t;

progress_t  progress_ram_q [CHANNELS];
progress_t  progress_d;
wire        progress_write_w = act_init_w || act_commit_w;
progress_t  progress_w;
progress_t  view_w;

always_ff @ (posedge clk_i)
if (progress_write_w)
    progress_ram_q[chan_q] <= progress_d;

assign progress_w     = progress_ram_q[chan_q];
assign view_w         = progress_ram_q[view_chan_i];
assign view_actual_o  = view_w.actual;
assign view_naks_o    = view_w.naks;
assign view_packets_o = view_w.packets;
assign view_errors_o  = view_w.errors;
assign cfg_chan_o     = chan_q;

//-----------------------------------------------------------------
// Sums. A fetch is one packet ahead if there is one in a buffer already
//-----------------------------------------------------------------
logic [23:0] base_q;                // Position in the transfer
logic [31:0] addr_q;
logic [23:0] rest_q;                // Left from there on
logic [12:0] need_q;                // Clocks for a transaction
logic        head_q;
logic        fetch_buf_q;
logic        rx_buf_q;

wire         head_w   = head1_w[chan_q];
wire [10:0]  mps_w    = cfg_i.mps[10:0];
wire [10:0]  worst_w  = in_q[chan_q] ? mps_w : ping_q[chan_q] ? 11'd0 : tx_len_q[head_w];

always_ff @ (posedge clk_i)
begin
    if (state_q == BASE)
        base_q <= progress_w.actual + ((op_q == OP_FETCH && owns_tx_w[chan_q]) ? 24'(mps_w) : 24'd0);

    if (state_q == SUM)
    begin
        addr_q      <= cfg_i.addr + 32'(base_q);
        rest_q      <= cfg_i.length - base_q;
        // Bit stuffing adds up to a sixth
        need_q      <= 13'(worst_w) + 13'(worst_w[10:3]) + 13'(worst_w[10:4]) + 13'(OVERHEAD);
        head_q      <= head_w;
        fetch_buf_q <= !buf_free_w[0];
        rx_buf_q    <= !buf_free_w[2];
    end
end

wire         rest_big_w     = (rest_q > 24'(mps_w));
wire         rest_mps_w     = (rest_q == 24'(mps_w));
wire [10:0]  fetch_len_w    = (rest_big_w || rest_mps_w) ? mps_w : rest_q[10:0];
wire         fetch_final_w  = !rest_big_w && !(rest_mps_w && cfg_i.zlp);
wire         fits_w         = (left_i >= need_q);
wire         config_bad_w   = (cfg_i.mps[12:11] != '0) || (cfg_i.mps[10:0] > 11'd1024) || (cfg_i.mps[10:0] == '0) ||
                              (cfg_i.ep_type == EP_ISO) || (cfg_i.token == TOKEN_BAD);
wire [15:0]  phase_w        = count_i + 16'(chan_q);
wire         due_w          = ((phase_w & ~(16'hffff << cfg_i.interval)) == '0);

//-----------------------------------------------------------------
// Start of a transaction
//-----------------------------------------------------------------
wire       sof_w        = sof_due_i && xact_ready_i && !t_busy_q && (state_q == PICK);
wire       xact_w       = act_xact_w && fits_w && !hold_w && port_enabled_i;
xact_req_t xact_req_w;

always_comb
begin
    xact_req_w.token  = {cfg_i.ep, cfg_i.dev};
    xact_req_w.toggle = (cfg_i.token != TOKEN_SETUP) && toggle_q[chan_q];
    xact_req_w.length = in_q[chan_q] ? mps_w : tx_len_q[head_q];
    xact_req_w.buffer = in_q[chan_q] ? rx_buf_q : head_q;
    xact_req_w.offset = addr_q[2:0];

    if (sof_w)
    begin
        xact_req_w.kind  = XACT_SOF;
        xact_req_w.token = count_i[13:3];
    end
    else if (in_q[chan_q])
        xact_req_w.kind = XACT_IN;
    else if (ping_q[chan_q])
        xact_req_w.kind = XACT_PING;
    else
        xact_req_w.kind = (cfg_i.token == TOKEN_SETUP) ? XACT_SETUP : XACT_OUT;
end

assign xact_start_o = sof_w || xact_w;
assign xact_req_o   = xact_req_w;
assign sof_sent_o   = sof_w;

always_ff @ (posedge clk_i)
if (rst_i)
begin
    t_busy_q   <= 1'b0;
    t_result_q <= 1'b0;
end
else
begin
    t_busy_q   <= xact_w || (t_busy_q && !act_commit_w);
    t_result_q <= (t_busy_q && xact_done_i) || (t_result_q && !act_commit_w);
end

always_ff @ (posedge clk_i)
if (rst_i)
    t_chan_q <= '0;
else if (xact_w)
    t_chan_q <= chan_q;

always_ff @ (posedge clk_i)
if (xact_w)
begin
    t_kind_q   <= xact_req_w.kind;
    t_buf_q    <= {in_q[chan_q], xact_req_w.buffer};
    t_length_q <= xact_req_w.length;
end
else if (xact_done_i)
begin
    t_code_q <= xact_result_i;

    if (t_kind_q == XACT_IN)
        t_length_q <= xact_length_i;
end

assign quiet_o = !t_busy_q && xact_ready_i && !xact_w;

//-----------------------------------------------------------------
// Result of a transaction
//-----------------------------------------------------------------
wire         t_in_w       = (t_kind_q == XACT_IN);
wire         t_out_w      = (t_kind_q == XACT_OUT) || (t_kind_q == XACT_SETUP);
wire         t_flow_w     = !t_in_w && (t_kind_q != XACT_SETUP) && !periodic_q[chan_q]; // PING applies
wire         ok_w         = (t_code_q == RES_OK) || (t_code_q == RES_NYET);
wire         good_w       = ok_w && (t_in_w || t_out_w);        // A packet has moved
wire         nak_w        = (t_code_q == RES_NAK);
wire         stall_w      = (t_code_q == RES_STALL);
wire         duplicate_w  = (t_code_q == RES_DUPLICATE);
wire         error_w      = !ok_w && !nak_w && !stall_w && !duplicate_w;
wire [3:0]   streak_w     = progress_w.streak + 4'd1;
wire         give_up_w    = error_w && (streak_w == retry_i.limit) && (retry_i.limit != '0);
wire         over_w       = t_in_w && (24'(t_length_q) > rest_q);
wire [10:0]  moved_w      = over_w ? rest_q[10:0] : t_length_q;
wire         all_w        = (24'(t_length_q) >= rest_q);
wire         end_w        = t_in_w ? (all_w || t_length_q < mps_w) : tx_final_q[t_buf_q[0]];
wire         drain_w      = act_commit_w && good_w && t_in_w && (moved_w != '0);

logic        fin_set_w;
result_t     fin_code_w;

always_comb
begin
    fin_set_w  = 1'b0;
    fin_code_w = RES_OK;

    case (op_q)
    OP_COMMIT:
        begin
            fin_set_w  = (good_w && (end_w || over_w)) || stall_w || give_up_w;
            fin_code_w = !good_w ? t_code_q : over_w ? RES_OVERFLOW : RES_OK;
        end
    OP_KILL:
        begin
            fin_set_w  = 1'b1;
            fin_code_w = dma_error_q[chan_q] ? RES_DMA :
                         !port_enabled_i     ? RES_DISCONNECTED : RES_CANCELLED;
        end
    OP_INIT:
        begin
            fin_set_w  = config_bad_w;
            fin_code_w = RES_CONFIG;
        end
    OP_FINISH:
        begin
            // Errors of the last writes to memory
            fin_set_w  = dma_error_q[chan_q];
            fin_code_w = RES_DMA;
        end
    default:
        ;
    endcase
end

always_comb
begin
    progress_d = progress_w;

    if (op_q == OP_INIT)
        progress_d = '0;
    else
    begin
        if (good_w)
        begin
            progress_d.actual  = base_q + 24'(moved_w);
            progress_d.packets = progress_w.packets + 16'd1;
        end

        if (nak_w)
            progress_d.naks = progress_w.naks + 16'd1;

        if (error_w && progress_w.errors != '1)
            progress_d.errors = progress_w.errors + 8'd1;

        progress_d.streak = error_w ? streak_w : 4'd0;
    end
end

//-----------------------------------------------------------------
// Channel state
//-----------------------------------------------------------------
logic [12:0] backoff_q;
wire         backoff_tick_w = (retry_i.backoff == '0) ||
                              ((backoff_q & ~(13'h1fff << (4'd5 + 4'(retry_i.backoff)))) == '0);

always_ff @ (posedge clk_i)
if (rst_i)
    backoff_q <= '0;
else
    backoff_q <= backoff_q + 13'd1;

always_ff @ (posedge clk_i)
if (rst_i)
begin
    run_q         <= '0;
    fin_q         <= '0;
    wait_q        <= '0;
    defer_q       <= '0;
    due_check_q   <= '0;
    done_toggle_q <= '0;
end
else
begin
    if (backoff_tick_w)
        wait_q <= wait_q & periodic_q;

    if (tick_i)
        due_check_q <= live_w & periodic_q & wait_q;

    if (sof_w || !port_enabled_i)
        defer_q <= '0;

    if (act_init_w)
    begin
        run_q[chan_q]  <= 1'b1;
        wait_q[chan_q] <= (cfg_i.ep_type == EP_INTERRUPT);
    end

    if (act_due_w)
    begin
        due_check_q[chan_q] <= 1'b0;

        if (due_w)
            wait_q[chan_q] <= 1'b0;
    end

    if (act_xact_w && !xact_w)
        defer_q[chan_q] <= 1'b1;

    // One transaction in an interval, whatever comes of it
    if (act_commit_w)
        wait_q[chan_q] <= periodic_q[chan_q] || nak_w || error_w;

    if (act_w && fin_set_w)
        fin_q[chan_q] <= 1'b1;

    if (act_finish_w)
    begin
        run_q[chan_q]         <= 1'b0;
        fin_q[chan_q]         <= 1'b0;
        done_toggle_q[chan_q] <= !done_toggle_q[chan_q];
    end
end

always_ff @ (posedge clk_i)
if (rst_i)
begin
    ping_q   <= '0;
    toggle_q <= '0;
    short_q  <= '0;

    for (int c = 0; c < CHANNELS; c++)
        code_q[c] <= RES_OK;
end
else
begin
    if (reclaim_w)
        fetched_q[reclaim_chan_w] <= 1'b0;

    for (int b = 0; b < BUFFERS; b++)
        if ((buf_state_q[b] == BUF_DMA_FILL || buf_state_q[b] == BUF_DMA_DRAIN) && dma_idle_w[b] && dma_error_i[b])
            dma_error_q[buf_chan_q[b]] <= 1'b1;

    if (act_init_w)
    begin
        in_q[chan_q]        <= (cfg_i.token == TOKEN_IN);
        periodic_q[chan_q]  <= (cfg_i.ep_type == EP_INTERRUPT);
        ping_q[chan_q]      <= cfg_i.ping && (cfg_i.token == TOKEN_OUT) && (cfg_i.ep_type != EP_INTERRUPT);
        toggle_q[chan_q]    <= cfg_i.toggle;
        fetched_q[chan_q]   <= 1'b0;
        dma_error_q[chan_q] <= 1'b0;
        short_q[chan_q]     <= 1'b0;
        code_q[chan_q]      <= RES_OK;
    end

    if (act_fetch_w)
        fetched_q[chan_q] <= fetch_final_w;

    if (act_commit_w)
    begin
        if (good_w)
            toggle_q[chan_q] <= (t_kind_q == XACT_SETUP) || !toggle_q[chan_q];

        // After an error a PING tells if the data was taken
        if (t_flow_w)
            ping_q[chan_q] <= (t_code_q == RES_NYET) || nak_w || error_w;

        short_q[chan_q] <= good_w && t_in_w && !all_w;
    end

    if (act_w && fin_set_w)
        code_q[chan_q] <= fin_code_w;
end

for (genvar i = 0; i < CHANNELS; i++)
begin : g_result
    assign result_o[i].ping         = ping_q[i];
    assign result_o[i].toggle       = toggle_q[i];
    assign result_o[i].short_packet = short_q[i];
    assign result_o[i].code         = code_q[i];
end

assign done_toggle_o = done_toggle_q;

//-----------------------------------------------------------------
// Buffer state
//-----------------------------------------------------------------
wire  [1:0]  fetch_index_w = {1'b0, fetch_buf_q};
wire         fetch_dma_w   = act_fetch_w && (fetch_len_w != '0);

always_ff @ (posedge clk_i)
if (rst_i)
begin
    for (int b = 0; b < BUFFERS; b++)
        buf_state_q[b] <= BUF_FREE;

    dma_req_q <= '0;
end
else
begin
    for (int b = 0; b < BUFFERS; b++)
    begin
        if (buf_state_q[b] == BUF_DMA_FILL && dma_idle_w[b])
            buf_state_q[b] <= BUF_USB_READY;

        if (buf_state_q[b] == BUF_DMA_DRAIN && dma_idle_w[b])
            buf_state_q[b] <= BUF_FREE;

        if (buf_state_q[b] == BUF_USB_READY && (fin_q[buf_chan_q[b]] || (reclaim_w && buf_chan_q[b] == reclaim_chan_w)))
            buf_state_q[b] <= BUF_FREE;
    end

    if (act_fetch_w)
    begin
        buf_state_q[fetch_index_w] <= fetch_dma_w ? BUF_DMA_FILL : BUF_USB_READY;
        dma_req_q[fetch_index_w]   <= dma_req_q[fetch_index_w] ^ fetch_dma_w;
    end

    if (xact_w && xact_req_w.kind != XACT_PING)
        buf_state_q[{in_q[chan_q], xact_req_w.buffer}] <= BUF_USB_ACTIVE;

    if (act_commit_w && t_kind_q != XACT_PING)
    begin
        // A packet that was not taken stays for another try
        buf_state_q[t_buf_q] <= drain_w            ? BUF_DMA_DRAIN :
                                (t_in_w || good_w) ? BUF_FREE : BUF_USB_READY;
        dma_req_q[t_buf_q]   <= dma_req_q[t_buf_q] ^ drain_w;
    end
end

always_ff @ (posedge clk_i)
begin
    if (act_fetch_w)
    begin
        buf_chan_q[fetch_index_w] <= chan_q;
        tx_len_q[fetch_buf_q]     <= fetch_len_w;
        tx_final_q[fetch_buf_q]   <= fetch_final_w;
        tx_young_q                <= fetch_buf_q;
    end

    if (xact_w && in_q[chan_q])
        buf_chan_q[{1'b1, rx_buf_q}] <= chan_q;
end

//-----------------------------------------------------------------
// Descriptors. Written with the request, read once that has crossed
//-----------------------------------------------------------------
dma_desc_t desc_ram_q [BUFFERS];
wire [1:0] desc_index_w = act_commit_w ? t_buf_q : fetch_index_w;
dma_desc_t desc_w;

assign desc_w.addr   = addr_q;
assign desc_w.length = act_commit_w ? moved_w : fetch_len_w;

always_ff @ (posedge clk_i)
if (fetch_dma_w || drain_w)
    desc_ram_q[desc_index_w] <= desc_w;

assign dma_desc_o       = desc_ram_q[dma_buffer_i];
assign dma_req_toggle_o = dma_req_q;

//-----------------------------------------------------------------
// Diagnostics
//-----------------------------------------------------------------
assign debug_o = {t_busy_q, 1'b0, state_q, buf_state_q[3], buf_state_q[2], buf_state_q[1], buf_state_q[0]};

always_comb
begin
    perf_o           = '0;
    perf_o.tx_bytes  = moved_w;
    perf_o.rx_bytes  = moved_w;
    perf_o.tx_packet = act_commit_w && good_w && t_out_w;
    perf_o.rx_packet = act_commit_w && good_w && t_in_w;
    perf_o.nak       = act_commit_w && nak_w;
    perf_o.nyet      = act_commit_w && (t_code_q == RES_NYET);
    perf_o.ping      = act_commit_w && (t_kind_q == XACT_PING);
    perf_o.retry     = act_commit_w && error_w && !give_up_w;
    perf_o.crc_error = act_commit_w && (t_code_q == RES_CRC);
    perf_o.timeout   = act_commit_w && (t_code_q == RES_TIMEOUT);
    perf_o.idle      = port_enabled_i && !t_busy_q;
    perf_o.rx_stall  = perf_o.idle && !rx_free_w && ((live_w & in_q & ~wait_q) != '0);
    perf_o.tx_stall  = perf_o.idle && ((live_w & ~in_q & ~wait_q & ~ping_q & ~head_ready_w) != '0);
end

//-----------------------------------------------------------------
// Assertions
//-----------------------------------------------------------------
`ifdef VERILATOR
for (genvar b = 0; b < BUFFERS; b++)
begin : g_check
    // The DMA only has buffers that were given to it
    assert property (@(posedge clk_i) disable iff (rst_i)
        !dma_idle_w[b] |-> buf_state_q[b] == BUF_DMA_FILL || buf_state_q[b] == BUF_DMA_DRAIN);

    assert property (@(posedge clk_i) disable iff (rst_i)
        !buf_free_w[b] |-> run_q[buf_chan_q[b]]);
end

assert property (@(posedge clk_i) disable iff (rst_i)
    act_fetch_w |-> buf_free_w[fetch_index_w] && live_w[chan_q]);

assert property (@(posedge clk_i) disable iff (rst_i)
    xact_w && xact_req_w.kind == XACT_IN |-> buf_free_w[{1'b1, rx_buf_q}]);

assert property (@(posedge clk_i) disable iff (rst_i)
    xact_w && (xact_req_w.kind == XACT_OUT || xact_req_w.kind == XACT_SETUP) |->
    buf_ready_w[{1'b0, head_q}] && buf_chan_q[{1'b0, head_q}] == chan_q);

assert property (@(posedge clk_i) disable iff (rst_i)
    xact_w |-> live_w[chan_q] && port_enabled_i);

assert property (@(posedge clk_i) disable iff (rst_i)
    act_commit_w && good_w |-> base_q + 24'(moved_w) <= cfg_i.length);

assert property (@(posedge clk_i) disable iff (rst_i)
    act_commit_w && !good_w |=> $stable(toggle_q));

assert property (@(posedge clk_i) disable iff (rst_i)
    tick_i && port_enabled_i |-> quiet_o && !act_commit_w);
`endif

endmodule
