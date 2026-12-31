/* What the driver needs of the system. To be provided by it */
#ifndef USB_HOST_PORT_H
#define USB_HOST_PORT_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

uint32_t usb_port_read(uint32_t offset);
void     usb_port_write(uint32_t offset, uint32_t value);   /* After all writes to memory before it */
uint32_t usb_port_address(const void *data);                /* As the DMA sees it */
void     usb_port_clean(const void *data, uint32_t length); /* Cache to memory */
void     usb_port_inval(void *data, uint32_t length);
uint32_t usb_port_ms(void);                                 /* Wraps around */
void     usb_port_idle(void);                               /* Called when waiting */
unsigned long usb_port_lock(void);                          /* Keeps usb_host_irq out. Returns what unlock needs */
void     usb_port_unlock(unsigned long state);

#ifdef __cplusplus
}
#endif
#endif
