# USB 2.0 high speed host

A USB host controller for a ULPI PHY, in SystemVerilog, with an AXI4 master for DMA and drivers for bare metal,
Linux and CherryUSB.

- One root port, high speed (480 Mb/s) only. Full and low speed devices are reported, not used
- 8 hardware channels (1 to 16), each a whole transfer of up to 16 MiB - 1: control, bulk, interrupt
- Retries, data toggles, PING, NAK backoff and the microframe schedule in hardware
- DMA to any byte address, on a 64-bit AXI4 master. APB for the registers
- Attach, reset with chirps, suspend, resume, remote wakeup, overcurrent
- Any system clock from 50 to 100 MHz, next to the 60 MHz of the PHY

Not supported: isochronous transfers, split transactions (so no full or low speed devices behind hubs), OTG,
scatter-gather in hardware.

The top level is `usb_host_top_axi`.

## Resources

Artix-7 (xc7a35t), synthesis results for `usb_host_top_axi`:

| Configuration | LUTs | of these memory | Registers | RAMB18 | DSP |
| --- | --- | --- | --- | --- | --- |
| 8 channels (default) | 2755 | 292 | 1106 | 4 | 0 |
| 8 channels, `PERF=0` | 2565 | 252 | 1051 | 4 | 0 |
| 4 channels | 2304 | 292 | 943 | 4 | 0 |
| 16 channels | 3596 | 292 | 1425 | 4 | 0 |
| 1 channel, `PERF=0` | 1591 | 48 | 922 | 4 | 0 |

## Verification status

The design has been tested under Linux on an FPGA with mass storage devices: reads, creating a FAT file system,
writing files and reading them back, and removing the driver during reads. This was on a LambdaConcept USB2Sniffer
(Artix-7), with Linux 6.10.1 on a RISC-V SoC and a USB flash drive. The bare-metal driver was run on the same board.

- On that board the controller's DMA bus was connected to the SoC directly. The `usb_host_top_axi` wrapper and its
  AXI4 port have been tested in simulation only.
- Only tested in simulation: interrupt transfers, several channels busy at once, suspend, remote wakeup,
  unplugging, and the CherryUSB driver.

The test in `test-sim/` is a basic sanity test: enumeration and mass storage reads and writes with the bare-metal
driver, polled and with interrupts, and an AXI error response. It needs Verilator (tested with 5.020), and C and C++17
compilers:

```sh
make -C test-sim            # build and run
make -C test-sim SEED=3 TRACE=1
make -C test-sim lint
```

## Repository contents

| Path | |
| --- | --- |
| `rtl/` | RTL. `filelist.f` gives the compile order |
| `sw/` | Register header, bare-metal driver, Linux driver and CherryUSB host controller driver |
| `test-sim/` | Sanity test with models of the PHY, a disk and an AXI4 memory |
| `docs/` | Documentation |

## Documentation

- [docs/integration.md](docs/integration.md): clocks, reset, PHY, buses and parameters
- [docs/registers.md](docs/registers.md): register reference
- [docs/programming-guide.md](docs/programming-guide.md): the drivers, and how to write one
- [docs/architecture.md](docs/architecture.md): how it works
- [docs/performance.md](docs/performance.md): timing and throughput

## Development

This project was developed with extensive assistance from
generative AI tools, including Anthropic Claude and OpenAI Codex.

The project includes AI-generated RTL, documentation and supporting software.

## Verification

Users should independently verify functional correctness,
protocol compliance, synthesis results and timing closure
before deployment.

This IP is provided without warranty and has not been certified
for safety-critical applications.

## Licence

Unless otherwise specified, source files are licensed
under the [Apache-2.0](LICENSE).

The Linux driver in `sw/linux/` is licensed under [GPL-2.0](sw/linux/COPYING).

Third-party components retain their respective licences.
