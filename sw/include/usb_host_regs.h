/* Registers of the USB 2.0 high speed host. See docs/registers.md */
#ifndef USB_HOST_REGS_H
#define USB_HOST_REGS_H

#define UH_ID                   0x000
#define UH_ID_VALUE             0x55534248
#define UH_VERSION              0x004
#define UH_CAPABILITIES         0x008
#define UH_CAP_CHANNELS(v)      ((v) & 0xff)
#define UH_CAP_PERF             (1u << 16)
#define UH_CONTROL              0x00c
#define UH_CONTROL_ENABLE       (1u << 0)
#define UH_CONTROL_RESET        (1u << 1)
#define UH_STATUS               0x010
#define UH_STATUS_READY         (1u << 0)
#define UH_STATUS_RESET         (1u << 1)
#define UH_STATUS_DMA           (1u << 2)
#define UH_STATUS_BUSY(v)       ((v) >> 16)
#define UH_IRQ_STATUS           0x014
#define UH_IRQ_ENABLE           0x018
#define UH_IRQ_CONNECT          (1u << 0)
#define UH_IRQ_DISCONNECT       (1u << 1)
#define UH_IRQ_RESET_DONE       (1u << 2)
#define UH_IRQ_ENABLED          (1u << 3)
#define UH_IRQ_PORT_ERROR       (1u << 4)
#define UH_IRQ_OVERCURRENT      (1u << 5)
#define UH_IRQ_DMA_ERROR        (1u << 6)
#define UH_IRQ_SOF              (1u << 7)
#define UH_IRQ_RESUMED          (1u << 8)
#define UH_IRQ_PORT             (0x3f | UH_IRQ_RESUMED)
#define UH_CHANNEL_IRQ          0x01c
#define UH_PORT_CONTROL         0x020
#define UH_PORT_POWER           (1u << 0)
#define UH_PORT_RESET           (1u << 1)
#define UH_PORT_SUSPEND         (1u << 2)
#define UH_PORT_RESUME          (1u << 3)
#define UH_PORT_DISABLE         (1u << 4)
#define UH_PORT_STATUS          0x024
#define UH_PORT_CONNECTED       (1u << 0)
#define UH_PORT_ENABLED         (1u << 1)
#define UH_PORT_SUSPENDED       (1u << 2)
#define UH_PORT_RESETTING       (1u << 3)
#define UH_PORT_POWERED         (1u << 4)
#define UH_PORT_OVERCURRENT     (1u << 5)
#define UH_PORT_SPEED(v)        (((v) >> 6) & 3)
#define UH_SPEED_NONE           0
#define UH_SPEED_LOW            1
#define UH_SPEED_FULL           2
#define UH_SPEED_HIGH           3
#define UH_PORT_LINE(v)         (((v) >> 8) & 3)
#define UH_PORT_STATE(v)        (((v) >> 12) & 15)
#define UH_PORT_CHANGE          0x028
#define UH_CHANGE_CONNECT       (1u << 0)
#define UH_CHANGE_ENABLE        (1u << 1)
#define UH_CHANGE_SUSPEND       (1u << 2)
#define UH_CHANGE_OVERCURRENT   (1u << 3)
#define UH_CHANGE_RESET         (1u << 4)
#define UH_FRAME_NUMBER         0x02c
#define UH_PHY_CONTROL          0x030
#define UH_PHY_START            (1u << 31)
#define UH_PHY_WRITE            (1u << 8)
#define UH_PHY_DATA             0x034
#define UH_RETRY_CONFIG         0x038
#define UH_RETRY(limit, backoff) ((limit) | (backoff) << 8)
#define UH_DEBUG_STATUS         0x03c

#define UH_PERF(n)              (0x080 + 4 * (n))
enum uh_perf
{
    UH_PERF_SOF, UH_PERF_TX_BYTES, UH_PERF_RX_BYTES, UH_PERF_TX_PACKETS, UH_PERF_RX_PACKETS, UH_PERF_NAK,
    UH_PERF_NYET, UH_PERF_PING, UH_PERF_RETRY, UH_PERF_CRC_ERROR, UH_PERF_TIMEOUT, UH_PERF_RESERVED,
    UH_PERF_DMA_STALL, UH_PERF_RX_STALL, UH_PERF_TX_STALL, UH_PERF_IDLE
};

#define UH_CH(n, reg)           (0x100 + 0x40 * (n) + (reg))
#define UH_CH_CONFIG            0x00
#define UH_CFG(dev, ep, type, token) ((dev) | (ep) << 8 | (type) << 12 | (token) << 14)
#define UH_TYPE_CONTROL         0
#define UH_TYPE_BULK            2
#define UH_TYPE_INTERRUPT       3
#define UH_TOKEN_OUT            0
#define UH_TOKEN_IN             1
#define UH_TOKEN_SETUP          2
#define UH_CH_MAX_PACKET        0x04
#define UH_CH_DMA_ADDR          0x08
#define UH_CH_LENGTH            0x0c
#define UH_MAX_LENGTH           0xffffff
#define UH_CH_CONTROL           0x10
#define UH_CH_START             (1u << 0)
#define UH_CH_CANCEL            (1u << 1)
#define UH_CH_TOGGLE            (1u << 2)
#define UH_CH_PING              (1u << 3)
#define UH_CH_ZLP               (1u << 4)
#define UH_CH_STATUS            0x14
#define UH_CH_ACTIVE            (1u << 0)
#define UH_CH_CANCELLING        (1u << 1)
#define UH_CH_ACTUAL            0x18
#define UH_CH_INTERVAL          0x1c    /* log2 of microframes: bInterval - 1 */
#define UH_CH_IRQ_STATUS        0x20
#define UH_CH_IRQ_ENABLE        0x24
#define UH_CH_IRQ_COMPLETE      (1u << 0)
#define UH_CH_IRQ_SHORT         (1u << 1)
#define UH_CH_IRQ_CANCELLED     (1u << 2)
#define UH_CH_IRQ_STALL         (1u << 3)
#define UH_CH_IRQ_ERROR         (1u << 4)
#define UH_CH_IRQ_BABBLE        (1u << 5)
#define UH_CH_IRQ_OVERFLOW      (1u << 6)
#define UH_CH_IRQ_DMA           (1u << 7)
#define UH_CH_RESULT            0x28
#define UH_RESULT_CODE(v)       ((v) & 15)
#define UH_RESULT_SHORT         (1u << 4)
#define UH_RESULT_TOGGLE        (1u << 8)
#define UH_RESULT_PING          (1u << 9)
#define UH_CH_RETRY_COUNT       0x2c
#define UH_CH_NAK_COUNT         0x30
#define UH_CH_PACKET_COUNT      0x34

enum uh_result
{
    UH_OK, UH_STALL, UH_TIMEOUT, UH_CRC, UH_PID, UH_PHY, UH_BABBLE, UH_OVERFLOW, UH_DMA,
    UH_CANCELLED, UH_DISCONNECTED, UH_BAD_CONFIG
};

#endif
