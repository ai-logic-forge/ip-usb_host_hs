/* Bare-metal driver for the USB 2.0 high speed host. See usb_host.h */
#include "usb_host.h"
#include "usb_host_port.h"
#include "usb_host_regs.h"

#define RD(r)       usb_port_read(r)
#define WR(r, v)    usb_port_write(r, v)
#define MAX_CHANNELS 16

static struct usb_transfer *active[MAX_CHANNELS];
static unsigned channels;
static volatile int use_irq;

static int wait_for(uint32_t reg, uint32_t mask, uint32_t value, unsigned ms)
{
    const uint32_t start = usb_port_ms();
    while ((RD(reg) & mask) != value)
    {
        if (usb_port_ms() - start > ms)
            return USB_ERR_TIMEOUT;
        usb_port_idle();
    }
    return 0;
}

static void delay(unsigned ms)
{
    const uint32_t start = usb_port_ms();
    while (usb_port_ms() - start <= ms)
        usb_port_idle();
}

/* The port is powered on return */
int usb_host_init(void)
{
    int r = wait_for(UH_STATUS, UH_STATUS_READY, UH_STATUS_READY, 100);
    if (r)
        return r;               /* No clock from the PHY */
    if (RD(UH_ID) != UH_ID_VALUE)
        return USB_ERR_IO;
    WR(UH_CONTROL, UH_CONTROL_RESET);
    if ((r = wait_for(UH_CONTROL, UH_CONTROL_RESET, 0, 100)))
        return r;
    use_irq = 0;
    channels = UH_CAP_CHANNELS(RD(UH_CAPABILITIES));
    if (channels > MAX_CHANNELS)
        channels = MAX_CHANNELS;
    for (unsigned i = 0; i < channels; i++)
    {
        active[i] = 0;
        WR(UH_CH(i, UH_CH_IRQ_ENABLE), 0xff);
    }
    WR(UH_CONTROL, UH_CONTROL_ENABLE);
    WR(UH_PORT_CONTROL, UH_PORT_POWER);
    return 0;
}

int usb_host_connected(void) {return RD(UH_PORT_STATUS) & UH_PORT_CONNECTED;}
int usb_host_get_speed(void) {return UH_PORT_SPEED(RD(UH_PORT_STATUS));}

int usb_host_reset_port(void)
{
    if (!usb_host_connected())
        return USB_ERR_DISCONNECTED;
    WR(UH_PORT_CHANGE, UH_CHANGE_RESET);
    WR(UH_PORT_CONTROL, UH_PORT_POWER | UH_PORT_RESET);
    if (wait_for(UH_PORT_CHANGE, UH_CHANGE_RESET, UH_CHANGE_RESET, 200))
        return USB_ERR_TIMEOUT;
    delay(10);                  /* Recovery */
    return (RD(UH_PORT_STATUS) & UH_PORT_ENABLED) ? 0 : usb_host_connected() ? USB_ERR_SPEED : USB_ERR_DISCONNECTED;
}

int usb_host_submit(struct usb_transfer *t)
{
    struct usb_endpoint *ep = t->ep;
    unsigned c;
    if (t->length > UH_MAX_LENGTH || !ep->max_packet)
        return USB_ERR_PARAM;
    /* Lines written back later would go over what the DMA has written */
    if (t->length)
        usb_port_clean(t->data, t->length);
    const unsigned long lock = usb_port_lock();
    for (c = 0; c < channels && active[c]; c++)
        ;
    if (c == channels)
    {
        usb_port_unlock(lock);
        return USB_ERR_BUSY;
    }
    t->busy = 1;
    t->status = 0;
    t->actual = 0;
    t->channel = c;
    active[c] = t;
    WR(UH_CH(c, UH_CH_CONFIG), UH_CFG(ep->device, ep->number, ep->type, t->token));
    WR(UH_CH(c, UH_CH_MAX_PACKET), ep->max_packet);
    WR(UH_CH(c, UH_CH_DMA_ADDR), t->length ? usb_port_address(t->data) : 0);
    WR(UH_CH(c, UH_CH_LENGTH), t->length);
    if (ep->type == USB_EP_INTERRUPT)
        WR(UH_CH(c, UH_CH_INTERVAL), ep->interval > 1 ? ep->interval - 1 : 0);
    WR(UH_CH(c, UH_CH_CONTROL), UH_CH_START | (ep->toggle ? UH_CH_TOGGLE : 0) | (ep->ping ? UH_CH_PING : 0) |
                                (t->zlp ? UH_CH_ZLP : 0));
    usb_port_unlock(lock);
    return c;
}

int usb_host_cancel(unsigned c)
{
    if (c >= channels || !active[c])
        return USB_ERR_PARAM;
    WR(UH_CH(c, UH_CH_CONTROL), UH_CH_CANCEL);
    return 0;
}

static void finish(unsigned c)
{
    static const int8_t errors[16] = {
        [UH_OK] = 0, [UH_STALL] = USB_ERR_STALL, [UH_TIMEOUT] = USB_ERR_TIMEOUT, [UH_CRC] = USB_ERR_IO,
        [UH_PID] = USB_ERR_IO, [UH_PHY] = USB_ERR_IO, [UH_BABBLE] = USB_ERR_OVERFLOW,
        [UH_OVERFLOW] = USB_ERR_OVERFLOW, [UH_DMA] = USB_ERR_DMA, [UH_CANCELLED] = USB_ERR_CANCELLED,
        [UH_DISCONNECTED] = USB_ERR_DISCONNECTED, [UH_BAD_CONFIG] = USB_ERR_PARAM
    };
    struct usb_transfer *t = active[c];
    const uint32_t result = RD(UH_CH(c, UH_CH_RESULT));
    WR(UH_CH(c, UH_CH_IRQ_STATUS), 0xff);
    active[c] = 0;
    if (!t)
        return;
    t->actual = RD(UH_CH(c, UH_CH_ACTUAL));
    t->ep->toggle = !!(result & UH_RESULT_TOGGLE);
    t->ep->ping = !!(result & UH_RESULT_PING);
    t->status = errors[UH_RESULT_CODE(result)];
    if (t->token == USB_TOKEN_IN && t->length)
        usb_port_inval(t->data, t->length);
    t->busy = 0;
    if (t->done)
        t->done(t);
}

static int finish_all(void)
{
    const uint32_t done = RD(UH_CHANNEL_IRQ);
    int n = 0;
    for (unsigned c = 0; c < channels; c++)
        if (done & (1u << c))
        {
            finish(c);
            n++;
        }
    return n;
}

int usb_host_poll(void) {return use_irq ? 0 : finish_all();}

void usb_host_irq(void)
{
    if (use_irq)
        finish_all();
}

void usb_host_use_irq(int on) {use_irq = on;}

static int run(struct usb_transfer *t, unsigned timeout_ms)
{
    const uint32_t start = usb_port_ms();
    int late = 0;
    const int c = usb_host_submit(t);
    if (c < 0)
        return c;
    while (t->busy)
    {
        usb_host_poll();
        if (t->busy && !late && timeout_ms && usb_port_ms() - start > timeout_ms)
        {
            /* With interrupts it may end here, and its channel go to another */
            const unsigned long lock = usb_port_lock();
            late = 1;
            if (t->busy)
                usb_host_cancel(c);
            usb_port_unlock(lock);
        }
        usb_port_idle();
    }
    if (late && t->status == USB_ERR_CANCELLED)
        return USB_ERR_TIMEOUT;
    return t->status ? t->status : (int)t->actual;
}

int usb_control_transfer(uint8_t device, uint16_t max_packet, uint8_t request_type, uint8_t request, uint16_t value,
                         uint16_t index, void *data, uint16_t length, unsigned timeout_ms)
{
    static struct usb_setup setup __attribute__((aligned(64)));
    const int in = (request_type & 0x80) && length;
    struct usb_endpoint ep = {.device = device, .type = USB_EP_CONTROL, .max_packet = max_packet};
    struct usb_transfer t = {.ep = &ep, .token = USB_TOKEN_SETUP, .data = &setup, .length = sizeof(setup)};
    int r, n = 0;
    setup.bmRequestType = request_type;
    setup.bRequest = request;
    setup.wValue = value;
    setup.wIndex = index;
    setup.wLength = length;
    if ((r = run(&t, timeout_ms)) < 0)
        return r;
    if (length)
    {
        ep.toggle = 1;
        ep.ping = 0;
        t.token = in ? USB_TOKEN_IN : USB_TOKEN_OUT;
        t.data = data;
        t.length = length;
        if ((n = run(&t, timeout_ms)) < 0)
            return n;
    }
    /* Status stage, the other way. The PING state is only of use after OUT data, which IN follows */
    ep.toggle = 1;
    ep.ping = 0;
    t.token = in ? USB_TOKEN_OUT : USB_TOKEN_IN;
    t.length = 0;
    r = run(&t, timeout_ms);
    return r < 0 ? r : n;
}

int usb_bulk_transfer(struct usb_endpoint *ep, void *data, uint32_t length, unsigned timeout_ms)
{
    struct usb_transfer t = {.ep = ep, .token = ep->in ? USB_TOKEN_IN : USB_TOKEN_OUT, .data = data, .length = length};
    return run(&t, timeout_ms);
}

int usb_interrupt_transfer(struct usb_endpoint *ep, void *data, uint32_t length, unsigned timeout_ms)
{
    return usb_bulk_transfer(ep, data, length, timeout_ms);
}

int usb_clear_halt(struct usb_endpoint *ep)
{
    const int r = usb_control_transfer(ep->device, 64, 0x02, 1, 0, ep->number | (ep->in ? 0x80 : 0), 0, 0, 1000);
    ep->toggle = 0;
    ep->ping = 0;
    return r;
}

int usb_enumerate(struct usb_device *dev, uint8_t address)
{
    static uint8_t buffer[512] __attribute__((aligned(64)));
    int r, total;
    *dev = (struct usb_device){.max_packet0 = 64};
    if ((r = usb_control_transfer(0, 64, 0x80, 6, 0x0100, 0, buffer, 18, 1000)) < 0)
        return r;
    if (r < 18 || buffer[1] != 1)
        return USB_ERR_IO;
    dev->max_packet0 = buffer[7];
    dev->dev_class = buffer[4];
    dev->vendor = buffer[8] | buffer[9] << 8;
    dev->product = buffer[10] | buffer[11] << 8;
    if ((r = usb_control_transfer(0, dev->max_packet0, 0x00, 5, address, 0, 0, 0, 1000)) < 0)
        return r;
    delay(3);
    dev->address = address;
    if ((r = usb_control_transfer(address, dev->max_packet0, 0x80, 6, 0x0200, 0, buffer, 9, 1000)) < 0)
        return r;
    total = buffer[2] | buffer[3] << 8;
    if (total > (int)sizeof(buffer))
        total = sizeof(buffer);
    if ((r = usb_control_transfer(address, dev->max_packet0, 0x80, 6, 0x0200, 0, buffer, total, 1000)) < 0)
        return r;
    dev->configuration = buffer[5];
    /* First interface, in its first setting */
    unsigned interfaces = 0;
    for (int i = 0; i + 2 <= r && buffer[i] >= 2 && i + buffer[i] <= r; i += buffer[i])
    {
        const uint8_t *d = &buffer[i];
        if (d[1] == 4 && ++interfaces == 1)
        {
            dev->interface = d[2];
            dev->if_class = d[5];
            dev->if_subclass = d[6];
            dev->if_protocol = d[7];
        }
        else if (d[1] == 5 && interfaces == 1 && dev->endpoints < 8)
        {
            struct usb_endpoint *ep = &dev->ep[dev->endpoints++];
            ep->device = address;
            ep->number = d[2] & 15;
            ep->in = d[2] >> 7;
            ep->type = d[3] & 3;
            ep->max_packet = (d[4] | d[5] << 8) & 0x7ff;
            ep->interval = d[6];
        }
    }
    return usb_control_transfer(address, dev->max_packet0, 0x00, 9, dev->configuration, 0, 0, 0, 1000);
}
