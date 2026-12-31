# Performance

For resources see the [README](../README.md#resources).

## Timing

In a RISC-V SoC on an Artix-7 xc7a35t, placed and routed, the USB clock reached 80 MHz (60 needed) and the system
clock 53 MHz (50 needed), with the slowest path of the system anywhere in it. This was with `usb_host_top` and 8
channels. With 16 channels only the estimate before placement was looked at: 72 MHz for the USB clock.

## Throughput

**Simulated**, 256 KB transfers of 512 byte packets to a device that is always ready, system clock 50 MHz:

| Memory latency, clocks | IN | OUT | Both at once |
| --- | --- | --- | --- |
| 10 | 49.2 MB/s | 49.1 MB/s | 49.1 MB/s |
| 30 | 49.1 | 49.1 | 49.1 |
| 60 | 49.1 | 49.1 | 49.2 |
| 100 | 49.1 | 49.0 | 49.2 |

This is 12 packets in each microframe, of the 13 that the USB allows. Next to six endpoints that answer NAK all the
time, one endpoint has 40.9 MB/s.

**Measured** on a LambdaConcept USB2Sniffer, 50 MHz system clock, reading a USB 2.0 flash drive:

| Bare metal, bytes for each READ(10) | |
| --- | --- |
| 512 | 2.1 MB/s |
| 4 KB | 11.5 MB/s |
| 16 KB | 22.0 MB/s |
| 64 KB | 26.6 MB/s |
| 128 KB | 27.4 MB/s |
| 1 MB and more | 26.0 MB/s |

With 1 MB the bus is idle for 30% of the time, and the drive answers NAK about 10 times for each 1 KB. No transfer
waited for a buffer. So the limit here is likely the drive. A faster device is needed to measure the controller's own.

| Linux 6.10.1, `dd iflag=direct` | |
| --- | --- |
| 4 KB | 1.8 MB/s |
| 64 KB | 13 to 14 MB/s |
| 1 MB | 17 to 18 MB/s |

Linux gives the controller one URB for each piece of a buffer, often a 4 KB page, and each has an interrupt.

Writing to the same drive: 5 to 6 MB/s with 64 KB and more, 0.2 MB/s with 4 KB. The drive answers most PINGs with NAK,
so this too is its own speed. The controller's own for OUT was only simulated.
