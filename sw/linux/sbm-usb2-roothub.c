// SPDX-License-Identifier: GPL-2.0
/*
 * Root hub of the SBM USB 2.0 high speed host: one port
 */
#include <linux/version.h>
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 12, 0)
#include <asm/unaligned.h>
#else
#include <linux/unaligned.h>
#endif
#include "sbm-usb2-hcd.h"

/* The change register has the bits of wPortChange */
#define SBM_CHANGES	(UH_CHANGE_CONNECT | UH_CHANGE_ENABLE | UH_CHANGE_SUSPEND | \
			 UH_CHANGE_OVERCURRENT | UH_CHANGE_RESET)

static void sbm_port_command(struct sbm_hcd *sbm, u32 command)
{
	/* POWER is a level, the others are pulses */
	sbm_write(sbm, UH_PORT_CONTROL, (sbm_read(sbm, UH_PORT_CONTROL) & UH_PORT_POWER) | command);
}

int sbm_hub_status_data(struct usb_hcd *hcd, char *buf)
{
	struct sbm_hcd *sbm = hcd_to_sbm(hcd);

	if (!HCD_HW_ACCESSIBLE(hcd) || !(sbm_read(sbm, UH_PORT_CHANGE) & SBM_CHANGES))
		return 0;
	buf[0] = 1 << 1;
	return 1;
}

static u32 sbm_port_status(struct sbm_hcd *sbm)
{
	const u32 port = sbm_read(sbm, UH_PORT_STATUS);
	u32 status = 0;

	if (port & UH_PORT_CONNECTED)
		status |= USB_PORT_STAT_CONNECTION;
	if (port & UH_PORT_ENABLED)
		status |= USB_PORT_STAT_ENABLE;
	if (port & UH_PORT_SUSPENDED)
		status |= USB_PORT_STAT_SUSPEND;
	if (port & UH_PORT_OVERCURRENT)
		status |= USB_PORT_STAT_OVERCURRENT;
	if (port & UH_PORT_RESETTING)
		status |= USB_PORT_STAT_RESET;
	if (port & UH_PORT_POWERED)
		status |= USB_PORT_STAT_POWER;
	if (UH_PORT_SPEED(port) == UH_SPEED_LOW)
		status |= USB_PORT_STAT_LOW_SPEED;
	if (UH_PORT_SPEED(port) == UH_SPEED_HIGH)
		status |= USB_PORT_STAT_HIGH_SPEED;
	return status | (sbm_read(sbm, UH_PORT_CHANGE) & SBM_CHANGES) << 16;
}

static int sbm_hub_descriptor(struct usb_hub_descriptor *desc, u16 length)
{
	if (length < USB_DT_HUB_NONVAR_SIZE + 2)
		return -EPIPE;
	desc->bDescLength = USB_DT_HUB_NONVAR_SIZE + 2;
	desc->bDescriptorType = USB_DT_HUB;
	desc->bNbrPorts = 1;
	desc->wHubCharacteristics = cpu_to_le16(HUB_CHAR_INDV_PORT_LPSM | HUB_CHAR_INDV_PORT_OCPM);
	desc->bPwrOn2PwrGood = 50;		/* 100 ms */
	desc->bHubContrCurrent = 0;
	desc->u.hs.DeviceRemovable[0] = 0;
	desc->u.hs.DeviceRemovable[1] = 0xff;
	return 0;
}

int sbm_hub_control(struct usb_hcd *hcd, u16 type, u16 value, u16 index, char *buf, u16 length)
{
	struct sbm_hcd *sbm = hcd_to_sbm(hcd);
	unsigned long flags;
	int ret = 0;

	if (!HCD_HW_ACCESSIBLE(hcd))
		return -ESHUTDOWN;

	spin_lock_irqsave(&sbm->lock, flags);
	switch (type) {
	case ClearHubFeature:
	case SetHubFeature:
		if (value != C_HUB_LOCAL_POWER && value != C_HUB_OVER_CURRENT)
			ret = -EPIPE;
		break;
	case GetHubStatus:
		put_unaligned_le32(0, buf);
		break;
	case GetHubDescriptor:
		ret = sbm_hub_descriptor((struct usb_hub_descriptor *)buf, length);
		break;
	case GetPortStatus:
		if (index != 1) {
			ret = -EPIPE;
			break;
		}
		put_unaligned_le32(sbm_port_status(sbm), buf);
		break;
	case SetPortFeature:
		if (index != 1) {
			ret = -EPIPE;
			break;
		}
		switch (value) {
		case USB_PORT_FEAT_POWER:
			sbm_port_command(sbm, UH_PORT_POWER);
			break;
		case USB_PORT_FEAT_RESET:
			sbm_port_command(sbm, UH_PORT_RESET);
			break;
		case USB_PORT_FEAT_SUSPEND:
			sbm_port_command(sbm, UH_PORT_SUSPEND);
			break;
		default:
			ret = -EPIPE;
		}
		break;
	case ClearPortFeature:
		if (index != 1) {
			ret = -EPIPE;
			break;
		}
		switch (value) {
		case USB_PORT_FEAT_POWER:
			sbm_write(sbm, UH_PORT_CONTROL, 0);
			break;
		case USB_PORT_FEAT_ENABLE:
			sbm_port_command(sbm, UH_PORT_DISABLE);
			break;
		case USB_PORT_FEAT_SUSPEND:
			sbm_port_command(sbm, UH_PORT_RESUME);
			break;
		case USB_PORT_FEAT_C_CONNECTION:
		case USB_PORT_FEAT_C_ENABLE:
		case USB_PORT_FEAT_C_SUSPEND:
		case USB_PORT_FEAT_C_OVER_CURRENT:
		case USB_PORT_FEAT_C_RESET:
			sbm_write(sbm, UH_PORT_CHANGE, 1 << (value - USB_PORT_FEAT_C_CONNECTION));
			break;
		default:
			ret = -EPIPE;
		}
		break;
	default:
		ret = -EPIPE;
	}
	spin_unlock_irqrestore(&sbm->lock, flags);
	return ret;
}

/*
 * The device on the port has been suspended before its root hub, or there is
 * none. The controller goes on to watch the port, and its interrupt wakes
 * the root hub.
 */
int sbm_bus_suspend(struct usb_hcd *hcd)
{
	return 0;
}

int sbm_bus_resume(struct usb_hcd *hcd)
{
	return 0;
}
