# Programming guide

## Start

1. Wait for `STATUS.READY`, then write `CONTROL.RESET` and wait until it reads 0.
2. Enable the channel interrupts (0xff each) and those of the port, set `CONTROL.ENABLE` and `PORT_CONTROL.POWER`.
3. At `PORT_STATUS` connected (after 100 ms of debounce by the hardware) write POWER | RESET.
4. At the reset event, look at enabled. If it is not set, the device is not a high speed device. Wait 10 ms.

## A transfer

1. Write the data cache back for OUT, and also for IN, as lines written back later would go over the received data.
2. Write CONFIG, MAX_PACKET, DMA_ADDR, LENGTH, for interrupt endpoints INTERVAL.
3. Write START with TOGGLE and PING as in RESULT of the last transfer of this endpoint.
4. At its bit in `CHANNEL_IRQ` read RESULT and ACTUAL, and clear IRQ_STATUS.
5. Invalidate the data cache for IN.

The toggle starts at 0 after SET_CONFIGURATION, SET_INTERFACE and CLEAR_FEATURE(ENDPOINT_HALT).

Control transfers are three: SETUP, data with TOGGLE, status in the other direction with TOGGLE and length 0. They can
use one channel after another, or the same. The status stage is IN if there is no data.

A transfer for IN ends with a short packet, or when LENGTH is reached. Make LENGTH a multiple of MAX_PACKET, or the
size that the device is known to send: a larger packet ends in OVERFLOW.

## Cancel

Write CANCEL and wait for the end as for any other. The result can still be another one, if the transfer ended just
then. After CANCELLED, ACTUAL, toggle and ping are right, and the transfer can go on later from there.

## Bare metal

`sw/include/usb_host.h` is the interface and `usb_host_port.h` what the system provides: register access, cache
maintenance, a millisecond counter, and a lock against the interrupt. `test-sim/tests.cpp` has an example of them, for
simulation.

    usb_host_init();
    while (!usb_host_connected()) ;
    usb_host_reset_port();
    usb_enumerate(&device, 1);
    usb_bulk_transfer(&device.ep[0], buffer, length, 1000);

`usb_host_submit` starts a transfer and returns. It ends in `usb_host_poll`, or in `usb_host_irq` after
`usb_host_use_irq(1)`. The waiting functions work in both cases. Do not call them from a `done` function.

`usb_msc.h` has a mass storage driver.

## Linux

`sw/linux` builds out of the kernel's tree, tested with 6.10.1:

    make -C sw/linux KDIR=<kernel> ARCH=riscv CROSS_COMPILE=...

Device tree, with the address and interrupt of your system:

    usb@11000000 {
            compatible = "ai-logic-forge,sbm-usb2-host";
            reg = <0x11000000 0x1000>;
            interrupts = <2>;
            dma-noncoherent;
    };

If the CPU cannot turn its cache off for single pages (RISC-V without Svpbmt), the driver needs memory that is never
cached: a `shared-dma-pool` with `no-map`, and `memory-region` in the node above:

    reserved-memory {
            usb_dma: dma@9f800000 {
                    compatible = "shared-dma-pool";
                    reg = <0x9f800000 0x800000>;
                    no-map;
            };
    };
    /* In the usb node */
    memory-region = <&usb_dma>;

The system has to leave this range uncached.
Without it, buffers of `usb_alloc_coherent` are read from the cache, and usb-storage resets the device all the time.

- Each URB is a transfer. URBs larger than 16 MiB are split.
- An endpoint keeps its channel while it has URBs. If endpoints wait for a channel, the one that had its for longest
  makes way after 8 ms.
- Eight bus errors in a row end a transfer, not three.
- Isochronous URBs are refused, and so are devices that are not high speed, also behind a hub.
- `/sys/kernel/debug/usb/<device>` shows the counters.

| Result | URB status |
| --- | --- |
| STALL | -EPIPE |
| TIMEOUT | -ETIMEDOUT |
| CRC | -EILSEQ |
| PID, PHY, DMA, BAD_CONFIG | -EPROTO |
| BABBLE, OVERFLOW | -EOVERFLOW |
| DISCONNECTED | -ENODEV |
| short with URB_SHORT_NOT_OK | -EREMOTEIO |

## CherryUSB

Add `sw/cherryusb/usb_hc_sbm.c` and `sw/include` to the project in place of another `usb_hc_*.c`. It was tested with
version 1.7.0 (f50dee1).

- `usbh_initialize(0, 0x11000000, NULL)`, and `USBH_IRQHandler(0)` from the interrupt.
- `usb_hc_low_level_init` can be defined for clocks and the interrupt controller.
- `usb_config.h`: `CONFIG_USB_DCACHE_ENABLE` with `CONFIG_USB_ALIGN_SIZE` of a cache line on a system like this one.
  Optional: `CONFIG_USB_SBM_CHANNELS`, `CONFIG_USB_SBM_RETRIES`, `USB_SBM_DMA_ADDR(p)`.
- With `CONFIG_USBHOST_MULT_HC` register `usbh_sbm_hc_driver`.
- A submit fails with `-USB_ERR_NOMEM` when all channels are in use.
