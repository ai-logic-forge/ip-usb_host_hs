/* USB mass storage, bulk-only transport */
#ifndef USB_MSC_H
#define USB_MSC_H
#include "usb_host.h"
#ifdef __cplusplus
extern "C" {
#endif

struct usb_msc
{
    struct usb_device   *dev;
    struct usb_endpoint *in, *out;
    uint32_t tag;
    uint32_t blocks, block_size;
    char     vendor[9], product[17], revision[5];
    uint8_t  sense_key, asc, ascq;
};

int usb_msc_init(struct usb_msc *msc, struct usb_device *dev);     /* INQUIRY, TEST UNIT READY, READ CAPACITY */
int usb_msc_read(struct usb_msc *msc, uint32_t block, uint32_t count, void *data);
int usb_msc_write(struct usb_msc *msc, uint32_t block, uint32_t count, const void *data);
int usb_msc_sync(struct usb_msc *msc);     /* Until the disk has written its cache. Disks without one can refuse it */

#ifdef __cplusplus
}
#endif
#endif
