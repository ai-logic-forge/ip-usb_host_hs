# SPDX-License-Identifier: GPL-2.0
ccflags-y += -I$(src)/../include
# Out of tree: make KDIR=<kernel> ARCH=riscv CROSS_COMPILE=...
CONFIG_USB_SBM_HCD ?= m
obj-$(CONFIG_USB_SBM_HCD) += sbm-usb2.o
sbm-usb2-y := sbm-usb2-hcd.o sbm-usb2-roothub.o

ifeq ($(KERNELRELEASE),)
KDIR ?= /lib/modules/$(shell uname -r)/build
all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules
clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
endif
