# Integration

The top level is `usb_host_top_axi`. `rtl/filelist.f` gives the compile order. `usb_host_top` is the same controller
with the DMA on a 64-bit SBM bus (`sbm_pkg.sv`), which `sbm_axi4.sv` turns into AXI4.

## Ports

| Ports | Clock | |
| --- | --- | --- |
| `clk_i`, `rst_i` | | System clock, 50 to 100 MHz in simulation. Reset, synchronous and active high |
| `usb_clk_i`, `usb_rst_i` | | The PHY's 60 MHz ULPI clock, and a reset that is synchronous to it |
| `ulpi_data_*`, `ulpi_dir_i`, `ulpi_nxt_i`, `ulpi_stp_o` | USB | ULPI PHY |
| `ulpi_reset_o` | system | Reset of the PHY, active high, for `PHY_RESET` clocks after `rst_i` |
| `vbus_enable_o` | USB | Power switch of the port |
| `vbus_fault_i` | any | Overcurrent from the power switch, active high. Tie to 0 without one |
| `apb_*` | system | APB target for the registers, 4 KiB. All accesses are 32 bits |
| `irq_o` | system | Interrupt, level, active high |
| `outport_*` | system | AXI4 master, 32-bit address, 64-bit data |

## Parameters

| Parameter | Default | |
| --- | --- | --- |
| `CHANNELS` | 8 | Hardware channels, 1 to 16 |
| `PERF` | 1 | 0: no performance counters |
| `DMA_BURSTS` | 4 | Bursts outstanding on the bus, 1 to 7 |
| `PHY_RESET` | 200 | Length of `ulpi_reset_o` in clocks of `clk_i` |
| `AXI_ID_W` | 4 | Width of the AXI IDs, 1 to 16. The ID is always 0 |
| `AXI_CACHE` | `4'b0011` | `ARCACHE` and `AWCACHE` of the DMA |

`MICROFRAME` and `T_*` are times of the USB specification. Change them only to shorten simulations.

## Clocks and reset

- The two clocks are asynchronous to each other.
- `usb_rst_i` has to be active until `usb_clk_i` is stable, and while the PHY gives no clock. `STATUS.READY` reads 0
  then. Reset both domains together.
- On an FPGA, take the delay of the clock buffer out of `usb_clk_i` with an MMCM or PLL, to meet the timing of the
  ULPI pins. As the PHY's clock stops while it is in reset, the MMCM may need to be reset until it locks.

## PHY

Connect the data pins with a tri-state buffer at the top level:

```systemverilog
assign ulpi_data_io = ulpi_data_oe_o ? ulpi_data_o : 8'hzz;
assign ulpi_data_i  = ulpi_data_io;
```

Check the polarity of the PHY's reset pin, which is often active low. The controller was used with a USB3300.

The port needs 5 V from outside the controller.

## Constraints

No paths need to be timed between the two clocks. For a USB3300, whose outputs change 2 to 5 ns after its clock and
whose inputs need 5 ns of setup and no hold, in XDC:

```tcl
create_clock -period 16.667 -name ulpi_clk [get_ports {ulpi_clk60_i}]
set_clock_groups -asynchronous -group [get_clocks -include_generated_clocks sys_clk] \
                               -group [get_clocks -include_generated_clocks ulpi_clk]

set_input_delay  -clock ulpi_clk -max 5.000 [get_ports {ulpi_dir_i ulpi_nxt_i ulpi_data_io[*]}]
set_input_delay  -clock ulpi_clk -min 2.000 [get_ports {ulpi_dir_i ulpi_nxt_i ulpi_data_io[*]}]
set_output_delay -clock ulpi_clk -max 5.000 [get_ports {ulpi_stp_o ulpi_data_io[*]}]
set_output_delay -clock ulpi_clk -min 0.000 [get_ports {ulpi_stp_o ulpi_data_io[*]}]

# dir releases the bus directly, before the end of the turnaround cycle
set_max_delay 11.667 -from [get_ports {ulpi_dir_i}] -to [get_ports {ulpi_data_io[*]}]
```

The port and clock names are those of your design.

## AXI4

- Incrementing bursts of 1 to 8 beats of 8 bytes. A burst stays within 64 bytes.
- Up to `DMA_BURSTS` bursts outstanding, all with ID 0. Reads and writes are not outstanding at the same time.
- Write strobes select the bytes of buffers that do not begin or end on a word. Reads are of whole words.
- A transfer is done only after the last response. An error response ends it with the result DMA.
- The DMA has to be coherent with the CPU, or the software has to maintain the caches. The drivers can do the latter.

## Software

See the [programming guide](programming-guide.md). For Linux the device tree node is there too.
