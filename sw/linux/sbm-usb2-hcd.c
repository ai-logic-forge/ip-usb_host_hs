// SPDX-License-Identifier: GPL-2.0
/*
 * SBM USB 2.0 high speed host controller
 *
 * The hardware carries out whole transfers: retries, data toggles, PING and
 * the microframe schedule are its own. An URB is one transfer on a channel, a
 * control URB one for each stage, and one of more than 16 MiB several.
 *
 * An endpoint keeps its channel while it has URBs. When all are taken, the
 * one that has been on for longest makes way after a few milliseconds, so
 * endpoints that only NAK do not shut out others. The transfer goes on later
 * where it was.
 */
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/version.h>
#include "sbm-usb2-hcd.h"

#define SBM_TURN	msecs_to_jiffies(8)
#define SBM_RETRIES	8	/* Bus errors in a row. Three are too few for bad cables, as EHCI found */

static void sbm_start(struct sbm_hcd *sbm, struct sbm_ep *ep)
{
	struct sbm_chan *chan = &sbm->chan[ep->chan];
	const u32 base = UH_CH(ep->chan, 0);
	struct urb *urb = ep->urb;
	const int number = usb_endpoint_num(&ep->hep->desc);
	const u32 mps = usb_endpoint_maxp(&ep->hep->desc);
	const int type = usb_endpoint_type(&ep->hep->desc);
	bool in = usb_urb_dir_in(urb), toggle;
	u32 token, control = UH_CH_START;
	dma_addr_t addr = 0;
	u32 left = 0;

	if (type == USB_ENDPOINT_XFER_CONTROL && ep->stage != SBM_DATA) {
		if (ep->stage == SBM_SETUP) {
			token = UH_TOKEN_SETUP;
			addr = urb->setup_dma;
			left = sizeof(struct usb_ctrlrequest);
			toggle = false;
		} else {
			/* The other way than the data, or IN without any */
			token = (in && urb->transfer_buffer_length) ? UH_TOKEN_OUT : UH_TOKEN_IN;
			toggle = true;
		}
		chan->length = left;
	} else {
		token = in ? UH_TOKEN_IN : UH_TOKEN_OUT;
		left = urb->transfer_buffer_length - urb->actual_length;
		if (left)
			addr = urb->transfer_dma + urb->actual_length;
		chan->length = min(left, rounddown(UH_MAX_LENGTH, mps));
		toggle = type == USB_ENDPOINT_XFER_CONTROL ? ep->toggle : usb_gettoggle(urb->dev, number, !in);
		if (!in && (urb->transfer_flags & URB_ZERO_PACKET) && chan->length == left)
			control |= UH_CH_ZLP;
	}
	if (toggle)
		control |= UH_CH_TOGGLE;
	if (ep->ping && token == UH_TOKEN_OUT)
		control |= UH_CH_PING;

	chan->cancelled = false;
	sbm_write(sbm, base + UH_CH_CONFIG, UH_CFG(usb_pipedevice(urb->pipe), number, type, token));
	sbm_write(sbm, base + UH_CH_MAX_PACKET, mps);
	sbm_write(sbm, base + UH_CH_DMA_ADDR, lower_32_bits(addr));
	sbm_write(sbm, base + UH_CH_LENGTH, chan->length);
	if (type == USB_ENDPOINT_XFER_INT)
		sbm_write(sbm, base + UH_CH_INTERVAL, ilog2(max(urb->interval, 1)));
	sbm_write(sbm, base + UH_CH_CONTROL, control);
}

static void sbm_cancel(struct sbm_hcd *sbm, struct sbm_ep *ep)
{
	struct sbm_chan *chan = &sbm->chan[ep->chan];

	if (!chan->cancelled) {
		chan->cancelled = true;
		sbm_write(sbm, UH_CH(ep->chan, UH_CH_CONTROL), UH_CH_CANCEL);
	}
}

/* Channels for the endpoints that wait */
static void sbm_schedule(struct sbm_hcd *sbm)
{
	unsigned int c;

	for (c = 0; c < sbm->channels && !list_empty(&sbm->wait); c++) {
		struct sbm_ep *ep;

		if (sbm->chan[c].ep)
			continue;
		ep = list_first_entry(&sbm->wait, struct sbm_ep, wait);
		list_del_init(&ep->wait);
		ep->chan = c;
		if (!ep->urb) {
			ep->urb = list_first_entry(&ep->hep->urb_list, struct urb, urb_list);
			ep->stage = usb_endpoint_xfer_control(&ep->hep->desc) ? SBM_SETUP : SBM_DATA;
		}
		sbm->chan[c].ep = ep;
		sbm->chan[c].since = jiffies;
		sbm_start(sbm, ep);
	}
	if (!list_empty(&sbm->wait) && !timer_pending(&sbm->turn))
		mod_timer(&sbm->turn, jiffies + SBM_TURN);
}

static void sbm_turn(struct timer_list *t)
{
	struct sbm_hcd *sbm = container_of(t, struct sbm_hcd, turn);
	struct sbm_ep *oldest = NULL;
	unsigned long flags;
	unsigned int c;

	spin_lock_irqsave(&sbm->lock, flags);
	if (!list_empty(&sbm->wait)) {
		for (c = 0; c < sbm->channels; c++) {
			struct sbm_chan *chan = &sbm->chan[c];

			if (!chan->ep || chan->cancelled || time_before(jiffies, chan->since + SBM_TURN))
				continue;
			if (!oldest || time_before(chan->since, sbm->chan[oldest->chan].since))
				oldest = chan->ep;
		}
		if (oldest)
			sbm_cancel(sbm, oldest);
		mod_timer(&sbm->turn, jiffies + SBM_TURN);
	}
	spin_unlock_irqrestore(&sbm->lock, flags);
}

static void sbm_release(struct sbm_hcd *sbm, struct sbm_ep *ep)
{
	sbm->chan[ep->chan].ep = NULL;
	ep->chan = -1;
}

static void sbm_wait(struct sbm_hcd *sbm, struct sbm_ep *ep)
{
	if (ep->chan < 0 && !ep->hold && list_empty(&ep->wait) && !list_empty(&ep->hep->urb_list))
		list_add_tail(&ep->wait, &sbm->wait);
}

static void sbm_giveback(struct usb_hcd *hcd, struct urb *urb, int status)
__releases(&sbm->lock) __acquires(&sbm->lock)
{
	struct sbm_hcd *sbm = hcd_to_sbm(hcd);

	usb_hcd_unlink_urb_from_ep(hcd, urb);
	spin_unlock(&sbm->lock);
	usb_hcd_giveback_urb(hcd, urb, status);
	spin_lock(&sbm->lock);
}

static int sbm_error(u32 code)
{
	switch (code) {
	case UH_OK:		return 0;
	case UH_STALL:		return -EPIPE;
	case UH_TIMEOUT:	return -ETIMEDOUT;
	case UH_CRC:		return -EILSEQ;
	case UH_BABBLE:
	case UH_OVERFLOW:	return -EOVERFLOW;
	case UH_DISCONNECTED:	return -ENODEV;
	case UH_CANCELLED:	return -ECONNRESET;
	default:		return -EPROTO;
	}
}

/* The end of a transfer: the next one of the URB, the next URB, or the next endpoint */
static void sbm_channel_done(struct usb_hcd *hcd, unsigned int c)
{
	struct sbm_hcd *sbm = hcd_to_sbm(hcd);
	struct sbm_chan *chan = &sbm->chan[c];
	struct sbm_ep *ep = chan->ep;
	const u32 result = sbm_read(sbm, UH_CH(c, UH_CH_RESULT));
	const u32 actual = sbm_read(sbm, UH_CH(c, UH_CH_ACTUAL));
	const u32 code = UH_RESULT_CODE(result);
	const bool toggle = result & UH_RESULT_TOGGLE;
	struct urb *urb;
	bool done = false, make_way;
	int status;

	sbm_write(sbm, UH_CH(c, UH_CH_IRQ_STATUS), ~0);
	if (WARN_ON_ONCE(!ep))
		return;
	urb = ep->urb;
	status = sbm_error(code);
	make_way = code == UH_CANCELLED && !urb->unlinked;

	/* PING after SETUP or IN is of no use, the state is that of OUT data */
	ep->ping = (result & UH_RESULT_PING) && code != UH_STALL;
	if (!usb_endpoint_xfer_control(&ep->hep->desc))
		usb_settoggle(urb->dev, usb_endpoint_num(&ep->hep->desc), usb_urb_dir_out(urb), toggle);

	if (ep->stage == SBM_DATA) {
		urb->actual_length += actual;
		ep->toggle = toggle;
	}
	if (urb->unlinked || (status && !make_way)) {
		done = true;
	} else if (!make_way) {
		switch (ep->stage) {
		case SBM_SETUP:
			ep->stage = urb->transfer_buffer_length ? SBM_DATA : SBM_STATUS;
			ep->toggle = true;
			ep->ping = false;
			break;
		case SBM_DATA:
			if (actual == chan->length && urb->actual_length < urb->transfer_buffer_length)
				break;			/* More than one transfer can carry */
			if (usb_endpoint_xfer_control(&ep->hep->desc)) {
				ep->stage = SBM_STATUS;
				ep->ping = false;
			} else {
				done = true;
			}
			break;
		case SBM_STATUS:
			done = true;
			break;
		}
		if (done && (urb->transfer_flags & URB_SHORT_NOT_OK) && usb_urb_dir_in(urb) &&
		    urb->actual_length < urb->transfer_buffer_length)
			status = -EREMOTEIO;
	}

	if (!done && !make_way) {
		sbm_start(sbm, ep);
		return;
	}
	if (make_way) {
		sbm_release(sbm, ep);
		sbm_wait(sbm, ep);
		sbm_schedule(sbm);
		return;
	}

	usb_hcd_unlink_urb_from_ep(hcd, urb);
	ep->urb = NULL;
	if (!status && !urb->unlinked && !list_empty(&ep->hep->urb_list) && list_empty(&sbm->wait)) {
		/* The next URB is on its way before the end of this one is looked at */
		ep->urb = list_first_entry(&ep->hep->urb_list, struct urb, urb_list);
		ep->stage = usb_endpoint_xfer_control(&ep->hep->desc) ? SBM_SETUP : SBM_DATA;
		chan->since = jiffies;
		sbm_start(sbm, ep);
		ep = NULL;
	} else {
		/* After an error the queue stands still until the completion handler has had its say */
		sbm_release(sbm, ep);
		ep->hold = true;
		sbm_schedule(sbm);
	}
	spin_unlock(&sbm->lock);
	usb_hcd_giveback_urb(hcd, urb, status);
	spin_lock(&sbm->lock);
	if (ep) {
		ep->hold = false;
		sbm_wait(sbm, ep);
		sbm_schedule(sbm);
	}
}

static irqreturn_t sbm_irq(struct usb_hcd *hcd)
{
	struct sbm_hcd *sbm = hcd_to_sbm(hcd);
	u32 events, done;
	unsigned int c;

	spin_lock(&sbm->lock);
	events = sbm_read(sbm, UH_IRQ_STATUS) & (UH_IRQ_PORT | UH_IRQ_DMA_ERROR);
	if (events)
		sbm_write(sbm, UH_IRQ_STATUS, events);
	done = sbm_read(sbm, UH_CHANNEL_IRQ);
	for (c = 0; c < sbm->channels; c++)
		if (done & BIT(c))
			sbm_channel_done(hcd, c);
	spin_unlock(&sbm->lock);

	if (events & UH_IRQ_DMA_ERROR)
		dev_err_ratelimited(hcd->self.controller, "DMA error\n");
	if (events & UH_IRQ_PORT) {
		if (hcd->state == HC_STATE_SUSPENDED)
			usb_hcd_resume_root_hub(hcd);
		usb_hcd_poll_rh_status(hcd);
	}
	return (events || done) ? IRQ_HANDLED : IRQ_NONE;
}

static int sbm_urb_enqueue(struct usb_hcd *hcd, struct urb *urb, gfp_t mem_flags)
{
	struct sbm_hcd *sbm = hcd_to_sbm(hcd);
	struct sbm_ep *ep, *spare = NULL;
	unsigned long flags;
	int ret;

	if (usb_pipeisoc(urb->pipe))
		return -EINVAL;
	/* Would need split transactions */
	if (urb->dev->speed != USB_SPEED_HIGH)
		return -EOPNOTSUPP;

	if (!urb->ep->hcpriv) {
		spare = kzalloc(sizeof(*spare), mem_flags);
		if (!spare)
			return -ENOMEM;
		INIT_LIST_HEAD(&spare->wait);
		spare->hep = urb->ep;
		spare->chan = -1;
	}

	spin_lock_irqsave(&sbm->lock, flags);
	ret = usb_hcd_link_urb_to_ep(hcd, urb);
	if (ret)
		goto out;
	if (!urb->ep->hcpriv) {
		urb->ep->hcpriv = spare;
		spare = NULL;
	}
	ep = urb->ep->hcpriv;
	urb->actual_length = 0;
	sbm_wait(sbm, ep);
	sbm_schedule(sbm);
out:
	spin_unlock_irqrestore(&sbm->lock, flags);
	kfree(spare);
	return ret;
}

static int sbm_urb_dequeue(struct usb_hcd *hcd, struct urb *urb, int status)
{
	struct sbm_hcd *sbm = hcd_to_sbm(hcd);
	struct sbm_ep *ep;
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&sbm->lock, flags);
	ret = usb_hcd_check_unlink_urb(hcd, urb, status);
	if (ret)
		goto out;
	ep = urb->ep->hcpriv;
	if (ep->urb == urb && ep->chan >= 0) {
		sbm_cancel(sbm, ep);		/* Given back when the channel has ended */
		goto out;
	}
	if (ep->urb == urb)
		ep->urb = NULL;
	if (list_is_singular(&ep->hep->urb_list))
		list_del_init(&ep->wait);
	sbm_giveback(hcd, urb, status);
out:
	spin_unlock_irqrestore(&sbm->lock, flags);
	return ret;
}

/* The URBs have all been unlinked */
static void sbm_endpoint_disable(struct usb_hcd *hcd, struct usb_host_endpoint *hep)
{
	struct sbm_hcd *sbm = hcd_to_sbm(hcd);
	struct sbm_ep *ep;
	unsigned long flags;

	spin_lock_irqsave(&sbm->lock, flags);
	ep = hep->hcpriv;
	while (ep && (ep->chan >= 0 || ep->hold || !list_empty(&hep->urb_list))) {
		spin_unlock_irqrestore(&sbm->lock, flags);
		schedule_timeout_uninterruptible(1);
		spin_lock_irqsave(&sbm->lock, flags);
	}
	if (ep) {
		list_del_init(&ep->wait);
		hep->hcpriv = NULL;
	}
	spin_unlock_irqrestore(&sbm->lock, flags);
	kfree(ep);
}

static int sbm_get_frame_number(struct usb_hcd *hcd)
{
	/* Frame and microframe */
	return (sbm_read(hcd_to_sbm(hcd), UH_FRAME_NUMBER) >> 3) & 0x7ff;
}

static int sbm_reset(struct sbm_hcd *sbm)
{
	u32 v;

	sbm_write(sbm, UH_CONTROL, UH_CONTROL_RESET);
	return readl_poll_timeout(sbm->regs + UH_CONTROL, v, !(v & UH_CONTROL_RESET), 10, 100000);
}

static int sbm_hcd_start(struct usb_hcd *hcd)
{
	struct sbm_hcd *sbm = hcd_to_sbm(hcd);
	unsigned int c;
	int ret;

	ret = sbm_reset(sbm);
	if (ret)
		return ret;
	for (c = 0; c < sbm->channels; c++)
		sbm_write(sbm, UH_CH(c, UH_CH_IRQ_ENABLE), 0xff);
	sbm_write(sbm, UH_IRQ_STATUS, ~0);
	sbm_write(sbm, UH_IRQ_ENABLE, UH_IRQ_PORT | UH_IRQ_DMA_ERROR);
	sbm_write(sbm, UH_RETRY_CONFIG, UH_RETRY(SBM_RETRIES, 1));
	sbm_write(sbm, UH_CONTROL, UH_CONTROL_ENABLE);
	hcd->uses_new_polling = 1;
	hcd->state = HC_STATE_RUNNING;
	return 0;
}

static void sbm_hcd_stop(struct usb_hcd *hcd)
{
	struct sbm_hcd *sbm = hcd_to_sbm(hcd);
	unsigned int c;

	timer_delete_sync(&sbm->turn);
	sbm_write(sbm, UH_IRQ_ENABLE, 0);
	for (c = 0; c < sbm->channels; c++)
		sbm_write(sbm, UH_CH(c, UH_CH_IRQ_ENABLE), 0);
	/* Ends channels and DMA, and turns the port off */
	if (sbm_reset(sbm))
		dev_err(hcd->self.controller, "reset does not end\n");
}

static const struct hc_driver sbm_hc_driver = {
	.description		= "sbm-usb2-hcd",
	.product_desc		= "SBM USB 2.0 host controller",
	.hcd_priv_size		= sizeof(struct sbm_hcd),
	.flags			= HCD_MEMORY | HCD_DMA | HCD_USB2,
	.irq			= sbm_irq,
	.start			= sbm_hcd_start,
	.stop			= sbm_hcd_stop,
	.shutdown		= sbm_hcd_stop,
	.get_frame_number	= sbm_get_frame_number,
	.urb_enqueue		= sbm_urb_enqueue,
	.urb_dequeue		= sbm_urb_dequeue,
	.endpoint_disable	= sbm_endpoint_disable,
	.hub_status_data	= sbm_hub_status_data,
	.hub_control		= sbm_hub_control,
	.bus_suspend		= sbm_bus_suspend,
	.bus_resume		= sbm_bus_resume,
};

static int sbm_counters_show(struct seq_file *s, void *unused)
{
	static const char * const names[] = {
		"sofs", "tx_bytes", "rx_bytes", "tx_packets", "rx_packets", "naks", "nyets", "pings",
		"retries", "crc_errors", "timeouts", NULL, "dma_stall", "rx_stall", "tx_stall", "idle"
	};
	struct sbm_hcd *sbm = s->private;
	unsigned int i;

	seq_printf(s, "port %08x channels %08x\n", sbm_read(sbm, UH_PORT_STATUS), sbm_read(sbm, UH_STATUS));
	for (i = 0; i < ARRAY_SIZE(names); i++)
		if (names[i])
			seq_printf(s, "%s %u\n", names[i], sbm_read(sbm, UH_PERF(i)));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sbm_counters);

static int sbm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct usb_hcd *hcd;
	struct sbm_hcd *sbm;
	struct resource *res;
	int irq, ret;
	u32 v;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	/* Optional: coherent memory of its own, for systems that cannot turn the cache off by page */
	ret = of_reserved_mem_device_init(dev);
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "no reserved memory\n");
	hcd = usb_create_hcd(&sbm_hc_driver, dev, dev_name(dev));
	if (!hcd) {
		of_reserved_mem_device_release(dev);
		return -ENOMEM;
	}
	sbm = hcd_to_sbm(hcd);
	spin_lock_init(&sbm->lock);
	INIT_LIST_HEAD(&sbm->wait);
	timer_setup(&sbm->turn, sbm_turn, 0);

	hcd->regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(hcd->regs)) {
		ret = PTR_ERR(hcd->regs);
		goto fail;
	}
	hcd->rsrc_start = res->start;
	hcd->rsrc_len = resource_size(res);
	sbm->regs = hcd->regs;

	if (sbm_read(sbm, UH_ID) != UH_ID_VALUE) {
		ret = dev_err_probe(dev, -ENODEV, "no controller, ID %08x\n", sbm_read(sbm, UH_ID));
		goto fail;
	}
	ret = readl_poll_timeout(sbm->regs + UH_STATUS, v, v & UH_STATUS_READY, 100, 100000);
	if (ret) {
		dev_err_probe(dev, ret, "no clock from the PHY\n");
		goto fail;
	}
	v = sbm_read(sbm, UH_CAPABILITIES);
	sbm->channels = min_t(u32, UH_CAP_CHANNELS(v), SBM_MAX_CHANNELS);

	/* Buffers in one piece only: the core splits or copies others */
	hcd->self.sg_tablesize = 0;
	ret = usb_add_hcd(hcd, irq, IRQF_SHARED);
	if (ret)
		goto fail;
	device_wakeup_enable(hcd->self.controller);
	platform_set_drvdata(pdev, hcd);
	if (v & UH_CAP_PERF)
		sbm->debugfs = debugfs_create_file(dev_name(dev), 0444, usb_debug_root, sbm, &sbm_counters_fops);
	dev_info(dev, "version %08x, %u channels\n", sbm_read(sbm, UH_VERSION), sbm->channels);
	return 0;
fail:
	usb_put_hcd(hcd);
	of_reserved_mem_device_release(dev);
	return ret;
}

static void sbm_remove(struct platform_device *pdev)
{
	struct usb_hcd *hcd = platform_get_drvdata(pdev);

	debugfs_remove(hcd_to_sbm(hcd)->debugfs);
	usb_remove_hcd(hcd);
	usb_put_hcd(hcd);
	of_reserved_mem_device_release(&pdev->dev);
}

static const struct of_device_id sbm_of_match[] = {
	{ .compatible = "ai-logic-forge,sbm-usb2-host" },
	{ }
};
MODULE_DEVICE_TABLE(of, sbm_of_match);

static struct platform_driver sbm_driver = {
	.probe		= sbm_probe,
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 11, 0)
	.remove_new	= sbm_remove,
#else
	.remove		= sbm_remove,
#endif
	.shutdown	= usb_hcd_platform_shutdown,
	.driver		= {
		.name		= "sbm-usb2-hcd",
		.of_match_table	= sbm_of_match,
	},
};
module_platform_driver(sbm_driver);

MODULE_DESCRIPTION("SBM USB 2.0 high speed host controller driver");
MODULE_LICENSE("GPL");
