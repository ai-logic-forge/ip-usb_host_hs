# Registers

32-bit registers in a 4 KiB window. `sw/include/usb_host_regs.h` has the names. All accesses have to be 32 bits
wide. RO: read only, W1C: writing 1 clears, W1S: writing 1 starts something and reads as 0 or as its progress.

Registers marked U are in the clock domain of the PHY. An access to them takes about 0.2 us, with wait states.
They read as 0 while `STATUS.READY` is 0.

## Global

| Offset | Name | Access | |
| --- | --- | --- | --- |
| 0x000 | ID | RO | 0x55534248, "USBH" |
| 0x004 | VERSION | RO | 0x00010000 |
| 0x008 | CAPABILITIES | RO | [7:0] channels, [16] performance counters |
| 0x00c | CONTROL | RW | [0] ENABLE: transfers may run. [1] RESET (W1S): port off, all channels ended, registers as after reset. Reads 1 until done |
| 0x010 | STATUS | RO | [0] READY: the PHY's clock runs. [1] in reset. [2] DMA busy. [31:16] active channels |
| 0x014 | IRQ_STATUS | W1C | See below |
| 0x018 | IRQ_ENABLE | RW | Same bits |
| 0x01c | CHANNEL_IRQ | RO | One bit for each channel with an enabled event |
| 0x020 | PORT_CONTROL | U | [0] POWER, a level. [1] RESET, [2] SUSPEND, [3] RESUME, [4] DISABLE, W1S. Write POWER with each of them |
| 0x024 | PORT_STATUS | RO, U | See below |
| 0x028 | PORT_CHANGE | W1C | [0] connect, [1] enable, [2] suspend, [3] overcurrent, [4] reset. The bits of `wPortChange` |
| 0x02c | FRAME_NUMBER | RO, U | [2:0] microframe, [13:3] frame |
| 0x030 | PHY_CONTROL | U | [5:0] PHY register, [8] write, [31] START, reads 1 until done |
| 0x034 | PHY_DATA | U | Data to write, or what was read |
| 0x038 | RETRY_CONFIG | RW | [3:0] bus errors in a row that end a transfer, 0: never. [10:8] backoff. After reset 0x103 |
| 0x03c | DEBUG_STATUS | RO, U | Packet buffers and sequencer, may change |

IRQ_STATUS: 0 connect, 1 disconnect, 2 reset done, 3 port enabled, 4 port error, 5 overcurrent, 6 DMA error,
7 SOF, 8 resumed. The interrupt output is a level: any of these with its enable, or any bit of CHANNEL_IRQ.

PORT_STATUS: 0 connected, 1 enabled, 2 suspended, 3 in reset, 4 powered, 5 overcurrent, [7:6] speed (0 none, 1 low,
2 full, 3 high), [9:8] line state, [15:12] state of the port.

A device is taken for low or full speed when it is attached. Only a reset shows that it is a high speed device. If it is
not, the port does not get enabled, and the speed says what it is.

Backoff: after a NAK a channel waits for a common tick of 2^(5+n) clocks of 60 MHz, n = 1 to 7. With 0 it tries again
at once. Without other traffic a shorter time finds a slow device's data sooner, with other traffic a longer one leaves
more of the bus to it.

## Performance counters, 0x080 to 0x0bc

They wrap around, and are cleared by reset. Only with `PERF=1`.

| | | | |
| --- | --- | --- | --- |
| 0 SOFs | 1 bytes sent | 2 bytes received | 3 data packets sent |
| 4 data packets received | 5 NAK | 6 NYET | 7 PING |
| 8 retries | 9 CRC errors | 10 timeouts | 11 reserved |
| 12 clocks DMA waited | 13 clocks without an RX buffer | 14 clocks without TX data | 15 clocks idle |

## Channels, 0x100 + 0x40 n

| Offset | Name | Access | |
| --- | --- | --- | --- |
| 0x00 | CONFIG | RW | [6:0] device, [11:8] endpoint, [13:12] type (0 control, 2 bulk, 3 interrupt), [15:14] token (0 OUT, 1 IN, 2 SETUP) |
| 0x04 | MAX_PACKET | RW | 1 to 1024 |
| 0x08 | DMA_ADDR | RW | Any byte alignment |
| 0x0c | LENGTH | RW | 0 to 0xffffff bytes. SETUP: 8 |
| 0x10 | CONTROL | W1S | [0] START, [1] CANCEL, with START: [2] TOGGLE of the first packet, [3] PING first, [4] ZLP |
| 0x14 | STATUS | RO | [0] ACTIVE, [1] CANCELLING |
| 0x18 | ACTUAL | RO, U | Bytes that arrived, or were accepted by the device |
| 0x1c | INTERVAL | RW | Interrupt endpoints: one transaction each 2^n microframes, so `bInterval - 1` |
| 0x20 | IRQ_STATUS | W1C | One bit by the result, see below |
| 0x24 | IRQ_ENABLE | RW | Same bits |
| 0x28 | RESULT | RO | [3:0] code, [4] short packet, [8] toggle and [9] ping for the next transfer |
| 0x2c | RETRY_COUNT | RO, U | Bus errors, up to 255 |
| 0x30 | NAK_COUNT | RO, U | |
| 0x34 | PACKET_COUNT | RO, U | |

CONFIG to LENGTH and INTERVAL cannot be written while the channel is active. A START of an active channel is ignored,
and so is a CANCEL of one that is not.

| Code | | IRQ_STATUS | |
| --- | --- | --- | --- |
| 0 | OK | 0 complete, 1 if it was short | |
| 1 | STALL | 3 | |
| 2 | TIMEOUT | 4 | No answer |
| 3 | CRC | 4 | |
| 4 | PID | 4 | An answer that makes no sense |
| 5 | PHY | 4 | The PHY signalled an error in the packet |
| 6 | BABBLE | 5 | Packet larger than MAX_PACKET |
| 7 | OVERFLOW | 6 | Packet larger than what is left of LENGTH. The buffer is full, nothing was written after it |
| 8 | DMA | 7 | Error response of the bus |
| 9 | CANCELLED | 2 | |
| 10 | DISCONNECTED | 2 | The port is not enabled |
| 11 | BAD_CONFIG | 4 | |

2 to 5 are the last of the RETRY_CONFIG errors in a row.

A channel is active until its last DMA is done. After that nothing is read or written for it any more, whatever the
result was.
