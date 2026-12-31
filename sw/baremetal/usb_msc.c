/* USB mass storage, bulk-only transport. See usb_msc.h */
#include "usb_msc.h"
#include <string.h>

#define TIMEOUT 5000

static void put32(uint8_t *p, uint32_t v) {p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v;}
static uint32_t get32(const uint8_t *p) {return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3];}

static int reset_recovery(struct usb_msc *m)
{
    int r = usb_control_transfer(m->dev->address, m->dev->max_packet0, 0x21, 0xff, 0, m->dev->interface, 0, 0, 1000);
    if (r >= 0)
        r = usb_clear_halt(m->in);
    if (r >= 0)
        r = usb_clear_halt(m->out);
    return r;
}

/* One command with data from or to the device, or without. Bytes, or an error. 1 << 30 if the command failed */
#define FAILED (1 << 30)
static int command(struct usb_msc *m, const uint8_t *cdb, unsigned cdb_length, void *data, uint32_t length, int write)
{
    static uint8_t block[64] __attribute__((aligned(64)));
    struct usb_endpoint *const ep = write ? m->out : m->in;
    int r, n = 0;
    memset(block, 0, 31);
    memcpy(block, "USBC", 4);
    memcpy(block + 4, &m->tag, 4);
    memcpy(block + 8, &length, 4);
    block[12] = write ? 0 : 0x80;
    block[14] = cdb_length;
    memcpy(block + 15, cdb, cdb_length);
    if ((r = usb_bulk_transfer(m->out, block, 31, TIMEOUT)) < 0)
        return r;
    if (length)
    {
        n = usb_bulk_transfer(ep, data, length, TIMEOUT);
        if (n == USB_ERR_STALL)
            n = usb_clear_halt(ep);
        if (n < 0)
            return n;
    }
    r = usb_bulk_transfer(m->in, block, 13, TIMEOUT);
    if (r == USB_ERR_STALL && (r = usb_clear_halt(m->in)) >= 0)
        r = usb_bulk_transfer(m->in, block, 13, TIMEOUT);
    if (r < 0)
        return r;
    if (r != 13 || memcmp(block, "USBS", 4) || memcmp(block + 4, &m->tag, 4) || block[12] > 1)
    {
        reset_recovery(m);
        return USB_ERR_IO;
    }
    m->tag++;
    return block[12] ? FAILED : n;
}

static uint8_t reply[64] __attribute__((aligned(64)));

static int request_sense(struct usb_msc *m)
{
    const uint8_t cdb[6] = {0x03, 0, 0, 0, 18, 0};
    const int r = command(m, cdb, 6, reply, 18, 0);
    if (r < 0 || r == FAILED)
        return r < 0 ? r : USB_ERR_IO;
    m->sense_key = reply[2] & 15;
    m->asc = reply[12];
    m->ascq = reply[13];
    return 0;
}

int usb_msc_init(struct usb_msc *m, struct usb_device *dev)
{
    const uint8_t inquiry[6] = {0x12, 0, 0, 0, 36, 0}, ready[6] = {0}, capacity[10] = {0x25};
    int r;
    memset(m, 0, sizeof(*m));
    m->dev = dev;
    m->tag = 1;
    if (dev->if_class != 8 || dev->if_subclass != 6 || dev->if_protocol != 0x50)
        return USB_ERR_PARAM;
    for (unsigned i = 0; i < dev->endpoints; i++)
        if (dev->ep[i].type == USB_EP_BULK)
        {
            if (dev->ep[i].in)
                m->in = &dev->ep[i];
            else
                m->out = &dev->ep[i];
        }
    if (!m->in || !m->out)
        return USB_ERR_PARAM;
    r = command(m, inquiry, 6, reply, 36, 0);
    if (r < 0 || r == FAILED)
        return r < 0 ? r : USB_ERR_IO;
    memcpy(m->vendor, reply + 8, 8);
    memcpy(m->product, reply + 16, 16);
    memcpy(m->revision, reply + 32, 4);
    /* The first few tell of the reset, or that the medium is not ready yet */
    for (int i = 0; (r = command(m, ready, 6, 0, 0, 0)) != 0; i++)
    {
        if (r < 0)
            return r;
        if ((r = request_sense(m)) < 0)
            return r;
        if (i == 200)
            return USB_ERR_IO;
    }
    r = command(m, capacity, 10, reply, 8, 0);
    if (r < 0 || r == FAILED)
        return r < 0 ? r : USB_ERR_IO;
    m->blocks = get32(reply) + 1;
    m->block_size = get32(reply + 4);
    return 0;
}

static int transfer(struct usb_msc *m, int write, uint32_t block, uint32_t count, void *data)
{
    uint8_t cdb[10] = {write ? 0x2a : 0x28};
    put32(cdb + 2, block);
    cdb[7] = count >> 8;
    cdb[8] = count;
    if (!count || count > 65535)
        return USB_ERR_PARAM;
    const int r = command(m, cdb, 10, data, count * m->block_size, write);
    if (r == FAILED)
    {
        request_sense(m);
        return USB_ERR_IO;
    }
    return r;
}

int usb_msc_read(struct usb_msc *m, uint32_t block, uint32_t count, void *data)
{
    return transfer(m, 0, block, count, data);
}

int usb_msc_write(struct usb_msc *m, uint32_t block, uint32_t count, const void *data)
{
    return transfer(m, 1, block, count, (void *)data);
}

int usb_msc_sync(struct usb_msc *m)
{
    const uint8_t cdb[10] = {0x35};
    const int r = command(m, cdb, 10, 0, 0, 0);
    if (r == FAILED)
    {
        request_sense(m);
        return USB_ERR_IO;
    }
    return r;
}
