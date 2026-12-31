# Architecture

```
  APB ──► usb_regs ──► usb_cdc ──► usb_channels ──► usb_transaction ──► usb_tx ──► usb_ulpi ──► PHY
             │                      │  usb_scheduler        ▲  usb_rx ◄─────┘          ▲
  IRQ ◄── usb_irq                   │  usb_frame ── SOF ───┘                  usb_phy_ctrl
                                    ▼
  AXI4 ◄─ sbm_axi4 ◄─ usb_dma ◄──► usb_packet_ram (2 × 1 KB RX, 2 × 1 KB TX)
```

| Module | Clock | |
| --- | --- | --- |
| `usb_regs`, `usb_irq` | system | Registers, events |
| `usb_dma` | system | Packet buffers to and from memory |
| `sbm_axi4` | system | DMA bus to AXI4 |
| `usb_channels`, `usb_scheduler` | USB | State of the transfers, what to do next |
| `usb_transaction`, `usb_tx`, `usb_rx` | USB | One transaction on the bus: token, data, handshake, timeout |
| `usb_frame` | USB | 125 us, frame number, time left |
| `usb_phy_ctrl` | USB | Port: attach, reset with chirps, suspend, resume, PHY registers |
| `usb_ulpi` | USB | Registered ULPI link |
| `usb_perf` | USB | Counters |

## Transfers

One sequencer serves all channels and buffers. An operation takes four clocks: pick, base address, sums, act. The
operations are, by priority, to commit a finished transaction, end a channel, mark interrupt channels that are
due, start a transaction, fetch a packet for OUT, take over a new channel, and finish one. The state of a channel is in
distributed RAM, so more channels cost little.

A packet that is received goes to one buffer while the last one is written to memory, and a packet to send is fetched
while the one before is on the bus. A packet has the same byte offset in its buffer as in memory. The DMA then copies
whole words, and needs no shifter for unaligned buffers.

A channel ends in two steps. When its result is known it takes no more part in the schedule, and it is done when it
owns no buffers. An old response can therefore not reach a transfer that was started later.

## Schedule

- The SOF is always on time. A transaction only starts when its longest form fits before the next one: length × (1 +
  1/8 + 1/16) for stuffing, plus 180 clocks.
- Interrupt channels that are due go first. Control and bulk channels take turns.
- A NAK puts a channel off until the backoff tick, so others get the bus.
- After NAK or NYET, an OUT endpoint is asked with PING. A TX buffer that waits for a slow endpoint is taken back
  when another channel needs it.

## Errors

- No answer, a bad CRC, a bad PID, or an error from the PHY: the packet is repeated, up to the limit in a row.
- An IN packet with the wrong toggle is acknowledged and dropped.
- When the port is disabled or the device is gone, all channels end with DISCONNECTED.
- A DMA error ends the channel it belongs to.

## Clock domains

There is no relation between the two clocks. The system clock was simulated from 50 to 100 MHz.

- Start and done of a channel are toggles. Its configuration does not change while they differ.
- Each packet buffer has a request and an acknowledge toggle. Its descriptor and data are stable in between.
- Registers of the USB domain are accessed with a handshake.
- `usb_rst_i` has to be active while the PHY has no clock. `STATUS.READY` is 0 then, and nothing hangs. Reset both
  domains together.
