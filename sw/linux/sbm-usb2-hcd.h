/* SPDX-License-Identifier: GPL-2.0 */
#ifndef SBM_USB2_HCD_H
#define SBM_USB2_HCD_H

#include <linux/io.h>
#include <linux/list.h>
#include <linux/spinlock.h>
#include <linux/timer.h>
#include <linux/usb.h>
#include <linux/usb/hcd.h>
#include "usb_host_regs.h"

#define SBM_MAX_CHANNELS	16

enum sbm_stage { SBM_SETUP, SBM_DATA, SBM_STATUS };

/* An endpoint with URBs is on a channel, or waits for one */
struct sbm_ep {
	struct list_head	wait;
	struct usb_host_endpoint *hep;
	struct urb		*urb;		/* First of the endpoint, once started */
	enum sbm_stage		stage;
	int			chan;		/* -1: none */
	bool			hold;		/* A completion handler runs */
	bool			ping;
	bool			toggle;		/* Control endpoints only */
};

struct sbm_chan {
	struct sbm_ep		*ep;
	u32			length;		/* Of the transfer on the channel */
	unsigned long		since;		/* jiffies when the endpoint got it */
	bool			cancelled;
};

struct sbm_hcd {
	void __iomem		*regs;
	spinlock_t		lock;
	unsigned int		channels;
	struct sbm_chan		chan[SBM_MAX_CHANNELS];
	struct list_head	wait;
	struct timer_list	turn;
	struct dentry		*debugfs;
};

static inline struct sbm_hcd *hcd_to_sbm(struct usb_hcd *hcd)
{
	return (struct sbm_hcd *)hcd->hcd_priv;
}

static inline u32 sbm_read(struct sbm_hcd *sbm, u32 reg)
{
	return readl(sbm->regs + reg);
}

static inline void sbm_write(struct sbm_hcd *sbm, u32 reg, u32 value)
{
	writel(value, sbm->regs + reg);
}

int sbm_hub_status_data(struct usb_hcd *hcd, char *buf);
int sbm_hub_control(struct usb_hcd *hcd, u16 type, u16 value, u16 index, char *buf, u16 length);
int sbm_bus_suspend(struct usb_hcd *hcd);
int sbm_bus_resume(struct usb_hcd *hcd);

#endif
