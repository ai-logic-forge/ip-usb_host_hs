/*
 * CherryUSB host controller driver for the SBM USB 2.0 high speed host
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * An URB takes a channel, and a control URB keeps it for its three stages. With all channels in use
 * a submit fails with -USB_ERR_NOMEM. High speed devices only.
 */
#include "usbh_core.h"
#include "usbh_hub.h"
#include "usb_host_regs.h"

/* Can be defined in usb_config.h */
#ifndef CONFIG_USB_SBM_CHANNELS
#define CONFIG_USB_SBM_CHANNELS 8
#endif
#ifndef CONFIG_USB_SBM_RETRIES
#define CONFIG_USB_SBM_RETRIES 8        /* Bus errors in a row, 1 to 15 */
#endif
#ifndef USB_SBM_DMA_ADDR
#define USB_SBM_DMA_ADDR(p) ((uint32_t)(uintptr_t)(p))
#endif
#ifndef USB_SBM_READ
#define USB_SBM_READ(base, reg)         (*(volatile uint32_t *)((base) + (reg)))
#define USB_SBM_WRITE(base, reg, value) (*(volatile uint32_t *)((base) + (reg)) = (value))
#endif
#define RD(reg)        USB_SBM_READ(bus->hcd.reg_base, reg)
#define WR(reg, value) USB_SBM_WRITE(bus->hcd.reg_base, reg, value)

enum sbm_stage { STAGE_SETUP, STAGE_DATA, STAGE_STATUS };

struct sbm_channel {
    struct usbh_urb *urb;
    usb_osal_sem_t   waitsem;
    uint8_t          stage;
    uint8_t          toggle;
    bool             waiting;           /* A thread sleeps on the semaphore */
};

struct sbm_hcd {
    struct sbm_channel channel[CONFIG_USB_SBM_CHANNELS];
    uint8_t            channels;
    /* PING state of OUT endpoints, by device address and endpoint */
    uint16_t           ping[128];
};
static struct sbm_hcd g_sbm_hcd[CONFIG_USBHOST_MAX_BUS];

__WEAK void usb_hc_low_level_init(struct usbh_bus *bus)
{
    (void)bus;
}

__WEAK void usb_hc_low_level_deinit(struct usbh_bus *bus)
{
    (void)bus;
}

static int sbm_wait(struct usbh_bus *bus, uint32_t reg, uint32_t mask, uint32_t value, uint32_t ms)
{
    while ((RD(reg) & mask) != value) {
        if (ms-- == 0) {
            return -USB_ERR_TIMEOUT;
        }
        usb_osal_msleep(1);
    }
    return 0;
}

static bool sbm_urb_in(const struct usbh_urb *urb)
{
    return urb->setup ? (urb->setup->bmRequestType & 0x80) != 0 : (urb->ep->ep_desc.bEndpointAddress & 0x80) != 0;
}

/*-----------------------------------------------------------------
 * Transfers. All with interrupts off
 *-----------------------------------------------------------------*/
static void sbm_start(struct usbh_bus *bus, unsigned c)
{
    struct sbm_hcd *hcd = &g_sbm_hcd[bus->hcd.hcd_id];
    struct sbm_channel *ch = &hcd->channel[c];
    struct usbh_urb *urb = ch->urb;
    const uint8_t type = USB_GET_ENDPOINT_TYPE(urb->ep->ep_desc.bmAttributes);
    const uint8_t number = urb->ep->ep_desc.bEndpointAddress & 0x0f;
    const uint16_t mps = usbh_endpoint_max_packet(urb->ep);
    const bool in = sbm_urb_in(urb);
    uint32_t token, length = 0, addr = 0, control = UH_CH_START;

    if (ch->stage == STAGE_SETUP) {
        token = UH_TOKEN_SETUP;
        addr = USB_SBM_DMA_ADDR(urb->setup);
        length = sizeof(struct usb_setup_packet);
    } else if (ch->stage == STAGE_STATUS) {
        /* The other way than the data, or IN without any */
        token = (in && urb->transfer_buffer_length) ? UH_TOKEN_OUT : UH_TOKEN_IN;
        control |= UH_CH_TOGGLE;
    } else {
        token = in ? UH_TOKEN_IN : UH_TOKEN_OUT;
        length = urb->transfer_buffer_length;
        addr = length ? USB_SBM_DMA_ADDR(urb->transfer_buffer) : 0;
        if (ch->toggle) {
            control |= UH_CH_TOGGLE;
        }
        if (!in && type == USB_ENDPOINT_TYPE_BULK && (hcd->ping[urb->hport->dev_addr & 127] & (1 << number))) {
            control |= UH_CH_PING;
        }
    }

    WR(UH_CH(c, UH_CH_CONFIG), UH_CFG(urb->hport->dev_addr & 127, number, type, token));
    WR(UH_CH(c, UH_CH_MAX_PACKET), mps);
    WR(UH_CH(c, UH_CH_DMA_ADDR), addr);
    WR(UH_CH(c, UH_CH_LENGTH), length);
    if (type == USB_ENDPOINT_TYPE_INTERRUPT) {
        const uint32_t microframes = urb->interval / 125;   /* The core counts in microseconds */
        uint32_t interval = 0;

        while (interval < 15 && (2u << interval) <= microframes) {
            interval++;
        }
        WR(UH_CH(c, UH_CH_INTERVAL), interval);
    }
    WR(UH_CH(c, UH_CH_CONTROL), control);
}

static int sbm_error(uint32_t code)
{
    switch (code) {
        case UH_OK:
            return 0;
        case UH_STALL:
            return -USB_ERR_STALL;
        case UH_BABBLE:
        case UH_OVERFLOW:
            return -USB_ERR_BABBLE;
        case UH_DISCONNECTED:
            return -USB_ERR_NOTCONN;
        case UH_CANCELLED:
            return -USB_ERR_SHUTDOWN;
        case UH_BAD_CONFIG:
            return -USB_ERR_INVAL;
        default:
            return -USB_ERR_IO;
    }
}

/* The end of a transfer on a channel. True when it was the last of its URB */
static bool sbm_finish(struct usbh_bus *bus, unsigned c)
{
    struct sbm_hcd *hcd = &g_sbm_hcd[bus->hcd.hcd_id];
    struct sbm_channel *ch = &hcd->channel[c];
    struct usbh_urb *urb = ch->urb;
    const uint32_t result = RD(UH_CH(c, UH_CH_RESULT));
    const uint32_t actual = RD(UH_CH(c, UH_CH_ACTUAL));
    const int error = sbm_error(UH_RESULT_CODE(result));
    const bool in = sbm_urb_in(urb);
    bool done = true;

    WR(UH_CH(c, UH_CH_IRQ_STATUS), 0xff);
    if (ch->stage != STAGE_STATUS) {
        urb->actual_length += actual;   /* With the SETUP packet, as the core expects */
    }
    if (!urb->setup) {
        const uint16_t mask = 1 << (urb->ep->ep_desc.bEndpointAddress & 0x0f);
        uint16_t *ping = &hcd->ping[urb->hport->dev_addr & 127];

        urb->ep->data_toggle = (result & UH_RESULT_TOGGLE) ? 1 : 0;
        if (!in) {
            *ping = (result & UH_RESULT_PING) ? *ping | mask : *ping & ~mask;
        }
    }

    if (!error && urb->setup) {
        if (ch->stage == STAGE_SETUP) {
            ch->stage = urb->transfer_buffer_length ? STAGE_DATA : STAGE_STATUS;
            ch->toggle = 1;
            done = false;
        } else if (ch->stage == STAGE_DATA) {
            ch->stage = STAGE_STATUS;
            done = false;
        }
    }
    if (!done) {
        sbm_start(bus, c);
        return false;
    }

    if (in && urb->transfer_buffer_length) {
        usb_dcache_invalidate((uintptr_t)urb->transfer_buffer, USB_ALIGN_UP(urb->transfer_buffer_length, CONFIG_USB_ALIGN_SIZE));
    }
    ch->urb = NULL;
    urb->hcpriv = NULL;
    urb->errorcode = error;
    return true;
}

static void sbm_notify(struct sbm_channel *ch, struct usbh_urb *urb)
{
    if (ch->waiting) {
        ch->waiting = false;
        usb_osal_sem_give(ch->waitsem);
    }
    if (urb->complete) {
        urb->complete(urb->arg, urb->errorcode < 0 ? urb->errorcode : (int)urb->actual_length);
    }
}

static int sbm_submit_urb(struct usbh_urb *urb)
{
    struct usbh_bus *bus;
    struct sbm_hcd *hcd;
    struct sbm_channel *ch = NULL;
    uint32_t timeout;
    size_t flags;
    uint8_t type;
    unsigned c;
    int ret;

    if (!urb || !urb->hport || !urb->ep || !urb->hport->bus || urb->transfer_buffer_length > UH_MAX_LENGTH) {
        return -USB_ERR_INVAL;
    }
    bus = urb->hport->bus;
    hcd = &g_sbm_hcd[bus->hcd.hcd_id];
    type = USB_GET_ENDPOINT_TYPE(urb->ep->ep_desc.bmAttributes);
    if (type == USB_ENDPOINT_TYPE_ISOCHRONOUS || urb->hport->speed != USB_SPEED_HIGH) {
        return -USB_ERR_NOTSUPP;
    }

#ifdef CONFIG_USB_DCACHE_ENABLE
    USB_ASSERT_MSG(!((uintptr_t)urb->setup % CONFIG_USB_ALIGN_SIZE) &&
                       !((uintptr_t)urb->transfer_buffer % CONFIG_USB_ALIGN_SIZE),
                   "urb->setup or urb->transfer_buffer is not aligned %d", CONFIG_USB_ALIGN_SIZE);
#endif

    flags = usb_osal_enter_critical_section();
    if (!urb->hport->connected || !(RD(UH_PORT_STATUS) & UH_PORT_ENABLED)) {
        usb_osal_leave_critical_section(flags);
        return -USB_ERR_NOTCONN;
    }
    if (urb->errorcode == -USB_ERR_BUSY) {
        usb_osal_leave_critical_section(flags);
        return -USB_ERR_BUSY;
    }
    for (c = 0; c < hcd->channels; c++) {
        if (!hcd->channel[c].urb && !hcd->channel[c].waiting) {
            ch = &hcd->channel[c];
            break;
        }
    }
    if (!ch) {
        urb->errorcode = -USB_ERR_NOMEM;
        usb_osal_leave_critical_section(flags);
        return -USB_ERR_NOMEM;
    }
    timeout = urb->timeout;
    ch->urb = urb;
    ch->stage = urb->setup ? STAGE_SETUP : STAGE_DATA;
    ch->toggle = urb->setup ? 0 : urb->ep->data_toggle;
    ch->waiting = timeout > 0;
    if (ch->waiting) {
        usb_osal_sem_reset(ch->waitsem);
    }
    urb->hcpriv = ch;
    urb->errorcode = -USB_ERR_BUSY;
    urb->actual_length = 0;

    if (urb->setup) {
        usb_dcache_clean((uintptr_t)urb->setup, USB_ALIGN_UP(sizeof(struct usb_setup_packet), CONFIG_USB_ALIGN_SIZE));
    }
    if (urb->transfer_buffer_length) {
        if (sbm_urb_in(urb)) {
            usb_dcache_invalidate((uintptr_t)urb->transfer_buffer, USB_ALIGN_UP(urb->transfer_buffer_length, CONFIG_USB_ALIGN_SIZE));
        } else {
            usb_dcache_clean((uintptr_t)urb->transfer_buffer, USB_ALIGN_UP(urb->transfer_buffer_length, CONFIG_USB_ALIGN_SIZE));
        }
    }
    sbm_start(bus, c);
    usb_osal_leave_critical_section(flags);

    if (timeout == 0) {
        return 0;
    }
    ret = usb_osal_sem_take(ch->waitsem, timeout);
    if (ret < 0) {
        flags = usb_osal_enter_critical_section();
        ch->waiting = false;
        usb_osal_leave_critical_section(flags);
        usbh_kill_urb(urb);
        /* It can have ended just now, but then the caller was told nothing else */
        urb->errorcode = -USB_ERR_TIMEOUT;
        return -USB_ERR_TIMEOUT;
    }
    return urb->errorcode;
}

/* A channel ends within microseconds of the cancel, so this waits for it */
static int sbm_kill_urb(struct usbh_urb *urb)
{
    struct usbh_bus *bus;
    struct sbm_channel *ch;
    size_t flags;
    unsigned c;

    if (!urb || !urb->hport || !urb->ep || !urb->hport->bus) {
        return -USB_ERR_INVAL;
    }
    bus = urb->hport->bus;

    flags = usb_osal_enter_critical_section();
    ch = (struct sbm_channel *)urb->hcpriv;
    if (!ch || ch->urb != urb) {
        usb_osal_leave_critical_section(flags);
        return -USB_ERR_INVAL;
    }
    c = ch - g_sbm_hcd[bus->hcd.hcd_id].channel;
    do {
        WR(UH_CH(c, UH_CH_CONTROL), UH_CH_CANCEL);
        while (RD(UH_CH(c, UH_CH_STATUS)) & UH_CH_ACTIVE) {
        }
    } while (!sbm_finish(bus, c));      /* A control URB may have gone on to its next stage */
    urb->errorcode = -USB_ERR_SHUTDOWN;
    sbm_notify(ch, urb);
    usb_osal_leave_critical_section(flags);
    return 0;
}

static void sbm_irq_handler(uint8_t busid)
{
    struct usbh_bus *bus = &g_usbhost_bus[busid];
    struct sbm_hcd *hcd = &g_sbm_hcd[bus->hcd.hcd_id];
    const uint32_t events = RD(UH_IRQ_STATUS) & RD(UH_IRQ_ENABLE);
    const uint32_t done = RD(UH_CHANNEL_IRQ);

    if (events) {
        WR(UH_IRQ_STATUS, events);
    }
    for (unsigned c = 0; c < hcd->channels; c++) {
        struct usbh_urb *urb = hcd->channel[c].urb;

        if ((done & (1u << c)) && urb && sbm_finish(bus, c)) {
            sbm_notify(&hcd->channel[c], urb);
        }
    }
    if (events & (UH_IRQ_CONNECT | UH_IRQ_DISCONNECT | UH_IRQ_PORT_ERROR)) {
        bus->hcd.roothub.int_buffer[0] |= 1 << 1;
        usbh_hub_thread_wakeup(&bus->hcd.roothub);
    }
}

/*-----------------------------------------------------------------
 * Controller and root hub
 *-----------------------------------------------------------------*/
static int sbm_init(struct usbh_bus *bus)
{
    struct sbm_hcd *hcd = &g_sbm_hcd[bus->hcd.hcd_id];
    unsigned c;

    memset(hcd, 0, sizeof(*hcd));
    bus->hcd.roothub.speed = USB_SPEED_HIGH;
    for (c = 0; c < CONFIG_USB_SBM_CHANNELS; c++) {
        hcd->channel[c].waitsem = usb_osal_sem_create(0);
        USB_ASSERT(hcd->channel[c].waitsem != NULL);
    }
    usb_hc_low_level_init(bus);

    if (sbm_wait(bus, UH_STATUS, UH_STATUS_READY, UH_STATUS_READY, 100) < 0 || RD(UH_ID) != UH_ID_VALUE) {
        USB_LOG_ERR("no controller, or no clock from its PHY\r\n");
        return -USB_ERR_NODEV;
    }
    WR(UH_CONTROL, UH_CONTROL_RESET);
    if (sbm_wait(bus, UH_CONTROL, UH_CONTROL_RESET, 0, 100) < 0) {
        return -USB_ERR_TIMEOUT;
    }
    hcd->channels = MIN(UH_CAP_CHANNELS(RD(UH_CAPABILITIES)), CONFIG_USB_SBM_CHANNELS);
    for (c = 0; c < hcd->channels; c++) {
        WR(UH_CH(c, UH_CH_IRQ_ENABLE), 0xff);
    }
    WR(UH_RETRY_CONFIG, UH_RETRY(CONFIG_USB_SBM_RETRIES, 1));
    WR(UH_IRQ_STATUS, ~0u);
    WR(UH_IRQ_ENABLE, UH_IRQ_CONNECT | UH_IRQ_DISCONNECT | UH_IRQ_PORT_ERROR);
    WR(UH_CONTROL, UH_CONTROL_ENABLE);
    WR(UH_PORT_CONTROL, UH_PORT_POWER); /* The core leaves this to the driver */
    return 0;
}

static int sbm_deinit(struct usbh_bus *bus)
{
    struct sbm_hcd *hcd = &g_sbm_hcd[bus->hcd.hcd_id];
    unsigned c;

    WR(UH_IRQ_ENABLE, 0);
    for (c = 0; c < hcd->channels; c++) {
        WR(UH_CH(c, UH_CH_IRQ_ENABLE), 0);
    }
    WR(UH_CONTROL, UH_CONTROL_RESET);   /* The port and its power go off */
    sbm_wait(bus, UH_CONTROL, UH_CONTROL_RESET, 0, 100);
    for (c = 0; c < CONFIG_USB_SBM_CHANNELS; c++) {
        usb_osal_sem_delete(hcd->channel[c].waitsem);
    }
    usb_hc_low_level_deinit(bus);
    return 0;
}

static uint16_t sbm_get_frame_number(struct usbh_bus *bus)
{
    return (RD(UH_FRAME_NUMBER) >> 3) & 0x7ff;
}

static int sbm_port_reset(struct usbh_bus *bus)
{
    WR(UH_PORT_CHANGE, UH_CHANGE_RESET);
    WR(UH_PORT_CONTROL, UH_PORT_POWER | UH_PORT_RESET);
    if (sbm_wait(bus, UH_PORT_CHANGE, UH_CHANGE_RESET, UH_CHANGE_RESET, 200) < 0) {
        return -USB_ERR_TIMEOUT;
    }
    if (!(RD(UH_PORT_STATUS) & UH_PORT_ENABLED)) {
        USB_LOG_ERR("not a high speed device\r\n");
        return -USB_ERR_NOTSUPP;
    }
    return 0;
}

static int sbm_port_resume(struct usbh_bus *bus)
{
    WR(UH_PORT_CHANGE, UH_CHANGE_SUSPEND);
    WR(UH_PORT_CONTROL, UH_PORT_POWER | UH_PORT_RESUME);
    return sbm_wait(bus, UH_PORT_CHANGE, UH_CHANGE_SUSPEND, UH_CHANGE_SUSPEND, 100);
}

static uint32_t sbm_port_status(struct usbh_bus *bus)
{
    const uint32_t port = RD(UH_PORT_STATUS);
    uint32_t status = (RD(UH_PORT_CHANGE) & 0x1f) << HUB_PORT_FEATURE_C_CONNECTION;

    status |= (port & UH_PORT_CONNECTED) ? 1 << HUB_PORT_FEATURE_CONNECTION : 0;
    status |= (port & UH_PORT_ENABLED) ? 1 << HUB_PORT_FEATURE_ENABLE : 0;
    status |= (port & UH_PORT_SUSPENDED) ? 1 << HUB_PORT_FEATURE_SUSPEND : 0;
    status |= (port & UH_PORT_OVERCURRENT) ? 1 << HUB_PORT_FEATURE_OVERCURRENT : 0;
    status |= (port & UH_PORT_RESETTING) ? 1 << HUB_PORT_FEATURE_RESET : 0;
    status |= (port & UH_PORT_POWERED) ? 1 << HUB_PORT_FEATURE_POWER : 0;
    status |= (UH_PORT_SPEED(port) == UH_SPEED_LOW) ? 1 << HUB_PORT_FEATURE_LOWSPEED : 0;
    status |= (UH_PORT_SPEED(port) == UH_SPEED_HIGH) ? 1 << HUB_PORT_FEATURE_HIGHSPEED : 0;
    return status;
}

static int sbm_roothub_control(struct usbh_bus *bus, struct usb_setup_packet *setup, uint8_t *buf)
{
    uint32_t status;

    if ((setup->bmRequestType & USB_REQUEST_RECIPIENT_MASK) == USB_REQUEST_RECIPIENT_DEVICE) {
        if (setup->bRequest == HUB_REQUEST_GET_STATUS) {
            memset(buf, 0, 4);
        } else if ((setup->bRequest == HUB_REQUEST_CLEAR_FEATURE || setup->bRequest == HUB_REQUEST_SET_FEATURE) &&
                   setup->wValue != HUB_FEATURE_HUB_C_LOCALPOWER && setup->wValue != HUB_FEATURE_HUB_C_OVERCURRENT) {
            return -USB_ERR_NOTSUPP;
        }
        return 0;
    }
    if ((setup->bmRequestType & USB_REQUEST_RECIPIENT_MASK) != USB_REQUEST_RECIPIENT_OTHER) {
        return 0;
    }
    if (setup->wIndex != 1) {
        return -USB_ERR_INVAL;
    }

    switch (setup->bRequest) {
        case HUB_REQUEST_CLEAR_FEATURE:
            switch (setup->wValue) {
                case HUB_PORT_FEATURE_ENABLE:
                    WR(UH_PORT_CONTROL, UH_PORT_POWER | UH_PORT_DISABLE);
                    break;
                case HUB_PORT_FEATURE_SUSPEND:
                    return sbm_port_resume(bus);
                case HUB_PORT_FEATURE_POWER:
                    WR(UH_PORT_CONTROL, 0);
                    break;
                case HUB_PORT_FEATURE_C_CONNECTION:
                case HUB_PORT_FEATURE_C_ENABLE:
                case HUB_PORT_FEATURE_C_SUSPEND:
                case HUB_PORT_FEATURE_C_OVER_CURREN:
                case HUB_PORT_FEATURE_C_RESET:
                    WR(UH_PORT_CHANGE, 1u << (setup->wValue - HUB_PORT_FEATURE_C_CONNECTION));
                    break;
                default:
                    return -USB_ERR_NOTSUPP;
            }
            break;
        case HUB_REQUEST_SET_FEATURE:
            switch (setup->wValue) {
                case HUB_PORT_FEATURE_SUSPEND:
                    WR(UH_PORT_CONTROL, UH_PORT_POWER | UH_PORT_SUSPEND);
                    break;
                case HUB_PORT_FEATURE_POWER:
                    WR(UH_PORT_CONTROL, UH_PORT_POWER);
                    break;
                case HUB_PORT_FEATURE_RESET:
                    return sbm_port_reset(bus);
                default:
                    return -USB_ERR_NOTSUPP;
            }
            break;
        case HUB_REQUEST_GET_STATUS:
            status = sbm_port_status(bus);
            memcpy(buf, &status, 4);
            break;
        default:
            break;
    }
    return 0;
}

/*-----------------------------------------------------------------
 * As the only controller, or one of several kinds
 *-----------------------------------------------------------------*/
#ifdef CONFIG_USBHOST_MULT_HC
const struct usbh_hc_driver usbh_sbm_hc_driver = {
    .driver_name = "sbm",
    .driver_desc = "SBM USB 2.0 high speed host",
    .init = sbm_init,
    .deinit = sbm_deinit,
    .get_frame_number = sbm_get_frame_number,
    .roothub_control = sbm_roothub_control,
    .submit_urb = sbm_submit_urb,
    .kill_urb = sbm_kill_urb,
    .irq_handler = sbm_irq_handler,
};
#else
int usb_hc_init(struct usbh_bus *bus)
{
    return sbm_init(bus);
}

int usb_hc_deinit(struct usbh_bus *bus)
{
    return sbm_deinit(bus);
}

uint16_t usbh_get_frame_number(struct usbh_bus *bus)
{
    return sbm_get_frame_number(bus);
}

int usbh_roothub_control(struct usbh_bus *bus, struct usb_setup_packet *setup, uint8_t *buf)
{
    return sbm_roothub_control(bus, setup, buf);
}

int usbh_submit_urb(struct usbh_urb *urb)
{
    return sbm_submit_urb(urb);
}

int usbh_kill_urb(struct usbh_urb *urb)
{
    return sbm_kill_urb(urb);
}

void USBH_IRQHandler(uint8_t busid)
{
    sbm_irq_handler(busid);
}
#endif
