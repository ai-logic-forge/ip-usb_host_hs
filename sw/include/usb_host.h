/* Bare-metal driver for the USB 2.0 high speed host */
#ifndef USB_HOST_H
#define USB_HOST_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Errors, all negative */
enum
{
    USB_ERR_STALL = -1, USB_ERR_TIMEOUT = -2, USB_ERR_IO = -3, USB_ERR_OVERFLOW = -4, USB_ERR_DMA = -5,
    USB_ERR_CANCELLED = -6, USB_ERR_DISCONNECTED = -7, USB_ERR_BUSY = -8, USB_ERR_PARAM = -9, USB_ERR_SPEED = -10
};

enum {USB_SPEED_NONE, USB_SPEED_LOW, USB_SPEED_FULL, USB_SPEED_HIGH};
enum {USB_EP_CONTROL = 0, USB_EP_BULK = 2, USB_EP_INTERRUPT = 3};
enum {USB_TOKEN_OUT, USB_TOKEN_IN, USB_TOKEN_SETUP};

/* State of an endpoint, kept from transfer to transfer */
struct usb_endpoint
{
    uint8_t  device;        /* Address */
    uint8_t  number;
    uint8_t  in;
    uint8_t  type;
    uint16_t max_packet;
    uint8_t  interval;      /* bInterval, interrupt endpoints only */
    uint8_t  toggle;
    uint8_t  ping;
};

struct usb_transfer
{
    struct usb_endpoint *ep;
    uint8_t  token;
    uint8_t  zlp;           /* End an exact multiple of the packet size with an empty packet */
    void    *data;
    uint32_t length;        /* Up to 16 MiB - 1 */
    void   (*done)(struct usb_transfer *transfer);  /* From usb_host_poll or usb_host_irq. May be 0 */
    void    *context;

    volatile int      busy;
    volatile int      status;       /* 0 or an error */
    volatile uint32_t actual;
    int               channel;
};

/* A buffer for IN has to have cache lines of its own, if there are caches */

int  usb_host_init(void);
int  usb_host_reset_port(void);
int  usb_host_connected(void);
int  usb_host_get_speed(void);

int  usb_host_submit(struct usb_transfer *transfer);        /* The channel, or an error */
int  usb_host_cancel(unsigned channel);                     /* The transfer then ends with USB_ERR_CANCELLED */
int  usb_host_poll(void);                                   /* Transfers that have ended */
void usb_host_irq(void);                                    /* From the interrupt handler */
/* 0, as after init: transfers end in usb_host_poll, and the interrupt has to be masked in the CPU or its
   controller. 1: they end in usb_host_irq, and usb_host_poll does nothing. Not to be changed with transfers active */
void usb_host_use_irq(int on);

struct usb_setup
{
    uint8_t  bmRequestType;
    uint8_t  bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
};

/* These wait for the end, and return the number of bytes or an error */
int usb_control_transfer(uint8_t device, uint16_t max_packet, uint8_t request_type, uint8_t request, uint16_t value,
                         uint16_t index, void *data, uint16_t length, unsigned timeout_ms);
int usb_bulk_transfer(struct usb_endpoint *ep, void *data, uint32_t length, unsigned timeout_ms);
int usb_interrupt_transfer(struct usb_endpoint *ep, void *data, uint32_t length, unsigned timeout_ms);
int usb_clear_halt(struct usb_endpoint *ep);

/* Address 1, configuration 1, and what is needed of the descriptors */
struct usb_device
{
    uint8_t  address;
    uint8_t  configuration;
    uint16_t max_packet0;
    uint16_t vendor, product;
    uint8_t  dev_class;
    uint8_t  interface, if_class, if_subclass, if_protocol;
    unsigned endpoints;
    struct usb_endpoint ep[8];
};
int usb_enumerate(struct usb_device *dev, uint8_t address);

#ifdef __cplusplus
}
#endif
#endif
