//-----------------------------------------------------------------
// USB 2.0 high speed host: constants and types
//-----------------------------------------------------------------
package usb_host_pkg;

localparam logic [31:0] HOST_ID      = 32'h5553_4248; // "USBH"
localparam logic [31:0] HOST_VERSION = 32'h0001_0000;

//-----------------------------------------------------------------
// USB packet identifiers. On the bus the upper half is the complement
//-----------------------------------------------------------------
localparam logic [3:0] PID_OUT   = 4'h1;
localparam logic [3:0] PID_IN    = 4'h9;
localparam logic [3:0] PID_SOF   = 4'h5;
localparam logic [3:0] PID_SETUP = 4'hd;
localparam logic [3:0] PID_PING  = 4'h4;
localparam logic [3:0] PID_DATA0 = 4'h3;
localparam logic [3:0] PID_DATA1 = 4'hb;
localparam logic [3:0] PID_ACK   = 4'h2;
localparam logic [3:0] PID_NAK   = 4'ha;
localparam logic [3:0] PID_STALL = 4'he;
localparam logic [3:0] PID_NYET  = 4'h6;

//-----------------------------------------------------------------
// ULPI
//-----------------------------------------------------------------
localparam logic [5:0] ULPI_REG_FUNC = 6'h04;
localparam logic [5:0] ULPI_REG_OTG  = 6'h0a;

localparam logic [1:0] LS_SE0 = 2'b00;
localparam logic [1:0] LS_J   = 2'b01;
localparam logic [1:0] LS_K   = 2'b10;

//-----------------------------------------------------------------
// Channel configuration
//-----------------------------------------------------------------
typedef enum logic [1:0] {EP_CONTROL, EP_ISO, EP_BULK, EP_INTERRUPT} ep_type_t;
typedef enum logic [1:0] {TOKEN_OUT, TOKEN_IN, TOKEN_SETUP, TOKEN_BAD} token_t;

typedef struct packed
{
    logic        zlp;           // OUT: end an exact multiple with an empty packet
    logic        ping;
    logic        toggle;
    logic [3:0]  interval;      // log2 of microframes
    logic [23:0] length;
    logic [31:0] addr;
    logic [12:0] mps;           // [12:11] has to be 0
    token_t      token;
    ep_type_t    ep_type;
    logic [3:0]  ep;
    logic [6:0]  dev;
} channel_cfg_t;

//-----------------------------------------------------------------
// Results. The first are those of a single transaction only
//-----------------------------------------------------------------
typedef enum logic [3:0]
{
    RES_OK           = 4'd0,
    RES_STALL        = 4'd1,
    RES_TIMEOUT      = 4'd2,
    RES_CRC          = 4'd3,
    RES_PID          = 4'd4,
    RES_PHY          = 4'd5,
    RES_BABBLE       = 4'd6,
    RES_OVERFLOW     = 4'd7,
    RES_DMA          = 4'd8,
    RES_CANCELLED    = 4'd9,
    RES_DISCONNECTED = 4'd10,
    RES_CONFIG       = 4'd11,
    RES_NAK          = 4'd12,   // Transaction only
    RES_NYET         = 4'd13,   // Transaction only: accepted
    RES_DUPLICATE    = 4'd14    // Transaction only
} result_t;

typedef struct packed
{
    logic    ping;
    logic    toggle;
    logic    short_packet;
    result_t code;
} channel_result_t;

//-----------------------------------------------------------------
// Transaction request
//-----------------------------------------------------------------
typedef enum logic [2:0] {XACT_OUT, XACT_IN, XACT_SETUP, XACT_PING, XACT_SOF} xact_t;

typedef struct packed
{
    xact_t       kind;
    logic [10:0] token;         // {endpoint, address} or the frame number
    logic        toggle;
    logic [10:0] length;        // OUT and SETUP: payload. IN: largest payload allowed
    logic        buffer;
    logic [2:0]  offset;        // Of the first byte in the buffer
} xact_req_t;

//-----------------------------------------------------------------
// Packet buffers. 0 and 1 transmit, 2 and 3 receive
//-----------------------------------------------------------------
typedef enum logic [2:0]
{
    BUF_FREE,
    BUF_DMA_FILL,
    BUF_USB_READY,
    BUF_USB_ACTIVE,
    BUF_DMA_DRAIN
} buf_state_t;

typedef struct packed
{
    logic [10:0] length;
    logic [31:0] addr;
} dma_desc_t;

//-----------------------------------------------------------------
// Port
//-----------------------------------------------------------------
typedef enum logic [3:0]
{
    PORT_DISABLED,
    PORT_WAIT_CONNECT,
    PORT_DEBOUNCE,
    PORT_CONNECTED,             // Wait for software to reset the port
    PORT_RESET,
    PORT_WAIT_CHIRP_END,
    PORT_HOST_CHIRP,
    PORT_RESET_END,
    PORT_HS_ACTIVE,
    PORT_SUSPENDED,
    PORT_RESUME,
    PORT_RESUME_END
} port_state_t;

localparam logic [1:0] SPEED_NONE = 2'd0;
localparam logic [1:0] SPEED_LOW  = 2'd1;
localparam logic [1:0] SPEED_FULL = 2'd2;
localparam logic [1:0] SPEED_HIGH = 2'd3;

typedef struct packed
{
    port_state_t state;         // [15:12]
    logic [1:0]  reserved;
    logic [1:0]  linestate;     // [9:8]
    logic [1:0]  speed;         // [7:6]
    logic        overcurrent;
    logic        powered;
    logic        resetting;
    logic        suspended;
    logic        enabled;
    logic        connected;
} port_status_t;

typedef struct packed
{
    logic disable_port;         // [4]
    logic resume;
    logic suspend;
    logic reset;
    logic power;                // [0] is a level, the others are commands
} port_command_t;

// Events, each one cycle in the USB domain
typedef struct packed
{
    logic resumed;
    logic sof;
    logic overcurrent;
    logic error;                // Not a high speed device, or enable was lost
    logic enabled;
    logic reset_done;
    logic disconnect;
    logic connect;
} port_event_t;

typedef struct packed
{
    logic [2:0] backoff;        // Bulk retry delay up to 2^(5+n) clocks, 0 is none
    logic [3:0] limit;          // Consecutive errors, 0 is no limit
} retry_cfg_t;

typedef struct packed
{
    logic [10:0] tx_bytes;      // With tx_packet
    logic [10:0] rx_bytes;      // With rx_packet
    logic        tx_packet;
    logic        rx_packet;
    logic        nak;
    logic        nyet;
    logic        ping;
    logic        retry;
    logic        crc_error;
    logic        timeout;
    logic        rx_stall;      // The rest are levels, counted in clocks
    logic        tx_stall;
    logic        idle;
} perf_event_t;

//-----------------------------------------------------------------
// Register offsets
//-----------------------------------------------------------------
localparam logic [5:0] REG_ID           = 6'h00;
localparam logic [5:0] REG_VERSION      = 6'h01;
localparam logic [5:0] REG_CAPABILITIES = 6'h02;
localparam logic [5:0] REG_CONTROL      = 6'h03;
localparam logic [5:0] REG_STATUS       = 6'h04;
localparam logic [5:0] REG_IRQ_STATUS   = 6'h05;
localparam logic [5:0] REG_IRQ_ENABLE   = 6'h06;
localparam logic [5:0] REG_CHANNEL_IRQ  = 6'h07;
localparam logic [5:0] REG_PORT_CONTROL = 6'h08; // USB domain
localparam logic [5:0] REG_PORT_STATUS  = 6'h09; // USB domain
localparam logic [5:0] REG_PORT_CHANGE  = 6'h0a;
localparam logic [5:0] REG_FRAME_NUMBER = 6'h0b; // USB domain
localparam logic [5:0] REG_PHY_CONTROL  = 6'h0c; // USB domain
localparam logic [5:0] REG_PHY_DATA     = 6'h0d; // USB domain
localparam logic [5:0] REG_RETRY_CONFIG = 6'h0e;
localparam logic [5:0] REG_DEBUG_STATUS = 6'h0f; // USB domain

localparam logic [3:0] CH_CONFIG       = 4'h0;
localparam logic [3:0] CH_MAX_PACKET   = 4'h1;
localparam logic [3:0] CH_DMA_ADDR     = 4'h2;
localparam logic [3:0] CH_LENGTH       = 4'h3;
localparam logic [3:0] CH_CONTROL      = 4'h4;
localparam logic [3:0] CH_STATUS       = 4'h5;
localparam logic [3:0] CH_ACTUAL       = 4'h6; // USB domain
localparam logic [3:0] CH_INTERVAL     = 4'h7;
localparam logic [3:0] CH_IRQ_STATUS   = 4'h8;
localparam logic [3:0] CH_IRQ_ENABLE   = 4'h9;
localparam logic [3:0] CH_RESULT       = 4'ha;
localparam logic [3:0] CH_RETRY_COUNT  = 4'hb; // USB domain
localparam logic [3:0] CH_NAK_COUNT    = 4'hc; // USB domain
localparam logic [3:0] CH_PACKET_COUNT = 4'hd; // USB domain

endpackage
