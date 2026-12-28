// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2010 Google, Inc.
 * Copyright (C) 2010 Samsung Electronics.
 * Copyright (C) 2011 Samsung Electronics Co.Ltd
 * Copyright (C) 2012 Google, Inc.
 * Copyright (C) 2012 Samsung Electronics.
 * Copyright (C) 2026 eightscrow
 *
 * Power and HSIC signalling: board-xmm6360-modems.c,
 * modem_modemctl_device_xmm6262.c, link_pm_hsic_xmm626x.c and ehci-s5p.c.
 * USB and SIPC5: modem_link_device_hsic.c, sipc5_io_device.c and modem_prj.h.
 */

#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/kfifo.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/poll.h>
#include <linux/rfkill.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/usb.h>
#include <linux/usb/cdc.h>
#include <linux/usb/ehci-exynos.h>
#include <linux/usb/hcd.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#define SIPC_PORT		2
#define SIPC_ACM_COUNT		3
#define SIPC_RX_SIZE		SZ_16K
#define SIPC_RX_LIMIT		SZ_512K
#define SIPC_TX_CHUNK		SZ_16K
#define SIPC_TX_LIMIT		SZ_2M
#define SIPC_IDLE_MS		500
#define SIPC_RESEND_MS		5000	/* as long as the radio service waits */
#define SIPC_L3_GUARD_MS	50	/* as the 3.4 driver */
#define SIPC_LOADER_MS		5000	/* the wakeup comes after 2.5 s */

#define SIPC_START		0xf8
#define SIPC_PAD		BIT(2)
#define SIPC_EXT_MASK		GENMASK(1, 0)
#define SIPC_EXT		2
#define SIPC_CONTROL		3

enum sipc_gpio {
	PHONE_ON,
	CP_PMU_RST,
	RESET_REQ,
	HOST_WAKEUP,
	SLAVE_WAKEUP,
	ACTIVE_STATE,
	SUSPEND_REQUEST,
	PHONE_ACTIVE,
	PDA_ACTIVE,
	AP_DUMP_INT,
	CP_DUMP_INT,
	SIPC_GPIO_COUNT,
};

static const char * const sipc_gpio_names[] = {
	[PHONE_ON] = "phone-on",
	[CP_PMU_RST] = "cp-pmu-reset",
	[RESET_REQ] = "reset-request",
	[HOST_WAKEUP] = "host-wakeup",
	[SLAVE_WAKEUP] = "slave-wakeup",
	[ACTIVE_STATE] = "active-state",
	[SUSPEND_REQUEST] = "suspend-request",
	[PHONE_ACTIVE] = "cp-active",
	[PDA_ACTIVE] = "ap-active",
	[AP_DUMP_INT] = "ap-dump",
	[CP_DUMP_INT] = "cp-dump",
};

struct sipc_modem;

struct sipc_reader {
	struct sipc_modem *modem;
	struct kfifo fifo;
	void *buffer;
	struct mutex read_lock; /* serializes userspace reads */
	wait_queue_head_t wait;
	bool dead;
};

struct sipc_pipe {
	struct sipc_modem *modem;
	struct usb_interface *control;
	struct usb_interface *data;
	struct urb *rx;
	struct urb *notify;
	struct work_struct rx_work;
	struct usb_anchor writes;
	unsigned int tx_endpoint;
	u8 *frame;
	u32 frame_size;
	u32 received;
	unsigned int rx_epoch;
	unsigned int frame_epoch;
	bool suspended;
};

struct sipc_modem {
	struct device *dev;
	struct device *host;
	struct clk *clock;
	struct phy *phy;
	struct gpio_desc *gpio[SIPC_GPIO_COUNT];
	struct rfkill *rfkill;
	struct miscdevice misc;
	struct kref ref;
	struct mutex power_lock; /* serializes power transitions and stage work */
	struct mutex lock; /* protects modem state, pipes and reader */
	struct mutex tx_lock; /* serializes userspace writes and open */
	struct work_struct stage_work;
	struct workqueue_struct *rx_queue;
	struct notifier_block usb_notifier;
	struct dev_pm_domain domain;
	struct usb_device *root;
	struct usb_device *loader;
	struct usb_device *main;
	struct sipc_pipe *pipes[SIPC_ACM_COUNT];
	struct sipc_reader *reader;
	unsigned int rx_epoch;
	unsigned int rests; /* times that a pipe was suspended */
	int wake_irq;
	bool irq_requested;
	bool irq_wake;
	bool clock_on;
	bool phy_on;
	bool powered;
	bool stopping;
	bool boot_seen;
	bool stage_pending;
	bool ready;
	bool root_pinned;
	bool main_pinned;
	bool started;
	bool l3;
};

/* The platform instance owns registration of the USB interface driver. */
static struct sipc_modem *sipc_modem;
static struct usb_driver sipc_usb_driver;

static bool sipc_port_device(struct sipc_modem *modem, struct usb_device *udev)
{
	return udev->bus->controller == modem->host &&
	       udev->parent == udev->bus->root_hub && udev->portnum == SIPC_PORT;
}

static unsigned int sipc_acm_count(struct usb_device *udev)
{
	u16 vendor = le16_to_cpu(udev->descriptor.idVendor);
	u16 product = le16_to_cpu(udev->descriptor.idProduct);

	if (vendor == 0x1519 && product == 0x0443)
		return 3;
	if (vendor == 0x8087 && product == 0x0940)
		return 2;
	return 0;
}

static bool sipc_loader(struct usb_device *udev)
{
	u16 vendor = le16_to_cpu(udev->descriptor.idVendor);
	u16 product = le16_to_cpu(udev->descriptor.idProduct);

	return vendor == 0x8087 || (vendor == 0x058b && product == 0x0041);
}

static void sipc_drop_reader(struct sipc_modem *modem)
{
	struct sipc_reader *reader = modem->reader;

	if (!reader)
		return;

	modem->reader = NULL;
	WRITE_ONCE(modem->rx_epoch, modem->rx_epoch + 1);
	WRITE_ONCE(reader->dead, true);
	wake_up_interruptible(&reader->wait);
}

static void sipc_pin_usb(struct usb_device *udev, bool *pinned, bool pin)
{
	if (!udev || *pinned == pin)
		return;

	if (pin) {
		pm_runtime_get_noresume(&udev->dev);
	} else {
		usb_mark_last_busy(udev);
		pm_runtime_put_autosuspend(&udev->dev);
	}
	*pinned = pin;
}

static void sipc_update_ready(struct sipc_modem *modem)
{
	unsigned int count = 0;
	unsigned int i;
	bool ready;

	if (modem->main && modem->powered)
		count = sipc_acm_count(modem->main);

	for (i = 0; i < count; i++)
		if (!modem->pipes[i] ||
		    interface_to_usbdev(modem->pipes[i]->control) != modem->main)
			break;

	ready = count && i == count;
	sipc_pin_usb(modem->main, &modem->main_pinned, !ready);
	sipc_pin_usb(modem->root, &modem->root_pinned, modem->powered && !ready);

	if (ready && !modem->ready)
		usb_enable_autosuspend(modem->main);
	if (!ready)
		sipc_drop_reader(modem);
	modem->ready = ready;
}

static int sipc_root_add(struct usb_device *udev, void *data)
{
	struct sipc_modem *modem = data;

	if (udev->parent || udev->bus->controller != modem->host ||
	    udev->state == USB_STATE_NOTATTACHED)
		return 0;

	guard(mutex)(&modem->lock);
	if (!modem->root) {
		modem->root = usb_get_dev(udev);
		sipc_pin_usb(udev, &modem->root_pinned,
			    modem->powered && !modem->ready);
	}
	return 0;
}

static void sipc_set(struct sipc_modem *modem, enum sipc_gpio gpio, int value)
{
	gpiod_set_value_cansleep(modem->gpio[gpio], value);
}

static int sipc_host_wake(struct sipc_modem *modem)
{
	return gpiod_get_value_cansleep(modem->gpio[HOST_WAKEUP]);
}

static bool sipc_port_connected(struct usb_device *udev)
{
	struct usb_hcd *hcd = bus_to_hcd(udev->bus);
	__le32 status;
	int ret;

	if (!HCD_HW_ACCESSIBLE(hcd))
		return false;

	ret = hcd->driver->hub_control(hcd, GetPortStatus, 0, SIPC_PORT,
				       (char *)&status, sizeof(status));
	return !ret && (le32_to_cpu(status) & USB_PORT_STAT_CONNECTION);
}

static int sipc_wake_l2(struct sipc_modem *modem)
{
	int wake, ret;
	int i;

	wake = sipc_host_wake(modem);
	if (wake)
		return wake < 0 ? wake : 0;

	for (i = 0; i < 11; i++) {
		sipc_set(modem, SLAVE_WAKEUP, 1);
		ret = read_poll_timeout(sipc_host_wake, wake, wake, 5000,
					100000, false, modem);
		if (!ret && wake > 0)
			return 0;

		sipc_set(modem, SLAVE_WAKEUP, 0);
		if (wake < 0)
			return wake;
		if (i < 10)
			msleep(20);
	}
	return -ETIMEDOUT;
}

static int sipc_before_resume(struct device *dev, bool system)
{
	struct sipc_modem *modem = container_of(dev->pm_domain, struct sipc_modem, domain);
	struct usb_device *udev = to_usb_device(dev);
	bool connected;
	int ret;

	guard(mutex)(&modem->lock);
	if (!modem->powered || modem->main != udev ||
	    udev->state == USB_STATE_NOTATTACHED)
		return -ENODEV;

	/* reset_resume: the host controller lost its state, and so did the link. */
	if (modem->l3 || (system && (udev->reset_resume || !sipc_port_connected(udev)))) {
		if (!modem->l3) {
			sipc_set(modem, ACTIVE_STATE, 0);
			read_poll_timeout(sipc_port_connected, connected, !connected,
					  5000, 100000, false, udev);
			msleep(20);
		}
		if (sipc_host_wake(modem) == 0) {
			sipc_set(modem, SLAVE_WAKEUP, 1);
			msleep(20);
		}
		sipc_set(modem, ACTIVE_STATE, 1);
		modem->l3 = false;

		ret = read_poll_timeout(sipc_port_connected, connected, connected,
					20000, 600000, false, udev);
		if (ret)
			dev_warn(dev, "HSIC port did not reconnect\n");

		/* Let the hub handle a port that lost its connection. */
		return 0;
	}

	if (udev->state == USB_STATE_SUSPENDED)
		return sipc_wake_l2(modem);
	return 0;
}

static int sipc_usb_resume_device(struct device *dev)
{
	int ret = sipc_before_resume(dev, true);

	if (ret == -ENODEV)
		return 0;
	if (ret)
		return ret;
	return dev->type->pm->resume(dev);
}

static int sipc_usb_runtime_resume(struct device *dev)
{
	int ret = sipc_before_resume(dev, false);

	if (ret)
		return -EAGAIN;
	/*
	 * A wakeup that is still queued at the end of a system resume gets here
	 * with the interfaces already resumed. usbnet counts these calls.
	 */
	if (to_usb_device(dev)->state != USB_STATE_SUSPENDED)
		return 0;
	ret = dev->type->pm->runtime_resume(dev);
	if (!ret)
		pm_stay_awake(container_of(dev->pm_domain, struct sipc_modem, domain)->dev);
	return ret;
}

/*
 * The modem has no USB remote wakeup, it uses HOST_WAKEUP instead. cdc_ncm
 * asks for remote wakeup while a data interface is up, and the USB core would
 * then never suspend the link.
 */
static void sipc_clear_remote_wakeup(struct device *dev)
{
	struct usb_host_config *config = to_usb_device(dev)->actconfig;
	unsigned int i;

	for (i = 0; config && i < config->desc.bNumInterfaces; i++)
		config->interface[i]->needs_remote_wakeup = 0;
}

static int sipc_usb_runtime_idle(struct device *dev)
{
	sipc_clear_remote_wakeup(dev);
	return dev->type->pm->runtime_idle(dev);
}

static int sipc_usb_runtime_suspend(struct device *dev)
{
	struct sipc_modem *modem = container_of(dev->pm_domain, struct sipc_modem, domain);
	int ret;

	sipc_clear_remote_wakeup(dev);
	ret = dev->type->pm->runtime_suspend(dev);
	if (!ret)
		pm_wakeup_event(modem->dev, SIPC_L3_GUARD_MS);
	return ret;
}

/* The modem does not answer a wakeup if the host stops with the link in L0. */
static int sipc_usb_suspend_device(struct device *dev)
{
	if (!pm_runtime_suspended(dev))
		return -EBUSY;
	return dev->type->pm->suspend(dev);
}

static int sipc_usb_event(struct notifier_block *nb, unsigned long event,
			 void *data)
{
	struct sipc_modem *modem = container_of(nb, struct sipc_modem, usb_notifier);
	struct usb_device *udev;
	bool clear_domain = false;

	if (event != USB_DEVICE_ADD && event != USB_DEVICE_REMOVE)
		return NOTIFY_DONE;

	udev = data;
	if (event == USB_DEVICE_ADD && !udev->parent) {
		sipc_root_add(udev, modem);
		return NOTIFY_OK;
	}

	scoped_guard(mutex, &modem->lock) {
		if (event == USB_DEVICE_REMOVE) {
			if (udev == modem->root) {
				if (modem->root_pinned)
					pm_runtime_put_noidle(&udev->dev);
				modem->root_pinned = false;
				modem->root = NULL;
				usb_put_dev(udev);
			}
			if (udev == modem->loader) {
				pm_runtime_put_noidle(&udev->dev);
				modem->loader = NULL;
				usb_put_dev(udev);
			}
			if (udev == modem->main) {
				if (modem->main_pinned)
					pm_runtime_put_noidle(&udev->dev);
				modem->main_pinned = false;
				modem->main = NULL;
				modem->l3 = false;
				sipc_update_ready(modem);
				pm_relax(modem->dev);
				clear_domain = true;
			}
		} else if (modem->powered && sipc_port_device(modem, udev)) {
			if (sipc_acm_count(udev) && !modem->main &&
			    !udev->dev.pm_domain) {
				modem->main = usb_get_dev(udev);
				modem->boot_seen = false;
				modem->started = false;
				pm_runtime_get_noresume(&udev->dev);
				modem->main_pinned = true;
				modem->domain.ops = *udev->dev.type->pm;
				modem->domain.ops.suspend = sipc_usb_suspend_device;
				modem->domain.ops.resume = sipc_usb_resume_device;
				modem->domain.ops.runtime_resume = sipc_usb_runtime_resume;
				modem->domain.ops.runtime_idle = sipc_usb_runtime_idle;
				modem->domain.ops.runtime_suspend = sipc_usb_runtime_suspend;
				dev_pm_domain_set(&udev->dev, &modem->domain);
				pm_runtime_set_autosuspend_delay(&udev->dev, SIPC_IDLE_MS);
				sipc_update_ready(modem);
			} else if (sipc_loader(udev) && !sipc_acm_count(udev) &&
				   !modem->loader) {
				pm_runtime_get_noresume(&udev->dev);
				modem->loader = usb_get_dev(udev);
				modem->boot_seen = true;
			}
		}
	}

	if (clear_domain) {
		dev_pm_domain_set(&udev->dev, NULL);
		usb_put_dev(udev);
	}
	return NOTIFY_OK;
}

static irqreturn_t sipc_wakeup_irq(int irq, void *data)
{
	struct sipc_modem *modem = data;
	int wake;

	if (sipc_host_wake(modem) > 0)
		pm_wakeup_event(modem->dev, SIPC_IDLE_MS);
	guard(mutex)(&modem->lock);
	if (!modem->powered)
		return IRQ_HANDLED;

	wake = sipc_host_wake(modem);
	if (wake == 0) {
		sipc_set(modem, SLAVE_WAKEUP, 0);
		if (modem->boot_seen && !modem->main) {
			modem->stage_pending = true;
			queue_work(system_freezable_wq, &modem->stage_work);
		}
	} else if (wake > 0 && modem->main) {
		pm_request_resume(&modem->main->dev);
	}

	return IRQ_HANDLED;
}

static void sipc_stage_work(struct work_struct *work)
{
	struct sipc_modem *modem = container_of(work, struct sipc_modem, stage_work);
	int wake, ret;

	guard(mutex)(&modem->power_lock);
	scoped_guard(mutex, &modem->lock) {
		if (!modem->stage_pending)
			return;

		modem->stage_pending = false;
		if (!modem->powered || !modem->boot_seen || modem->main)
			return;

		modem->boot_seen = false;
		sipc_set(modem, ACTIVE_STATE, 0);
	}

	ret = exynos_ehci_power(modem->host, false);
	if (ret) {
		dev_err(modem->dev, "cannot stop EHCI: %d\n", ret);
		return;
	}

	ret = read_poll_timeout(sipc_host_wake, wake,
				wake || READ_ONCE(modem->stopping),
				10 * USEC_PER_MSEC,
				SIPC_LOADER_MS * USEC_PER_MSEC, false, modem);
	if (READ_ONCE(modem->stopping))
		return;
	if (ret || wake < 0)
		dev_warn(modem->dev, "loader wakeup failed: %d\n", ret ?: wake);

	ret = exynos_ehci_power(modem->host, true);
	if (ret) {
		dev_err(modem->dev, "cannot restart EHCI: %d\n", ret);
		return;
	}

	guard(mutex)(&modem->lock);
	if (sipc_host_wake(modem) == 0)
		sipc_set(modem, SLAVE_WAKEUP, 1);
	sipc_set(modem, ACTIVE_STATE, 1);
}

static int sipc_phy_off(struct sipc_modem *modem)
{
	int ret;

	if (!modem->phy_on)
		return 0;

	ret = phy_power_off(modem->phy);
	if (!ret)
		modem->phy_on = false;
	return ret;
}

static void sipc_modem_off(struct sipc_modem *modem)
{
	int i, ret;

	scoped_guard(mutex, &modem->lock) {
		modem->powered = false;
		modem->stage_pending = false;
		modem->boot_seen = false;
		modem->l3 = false;
		sipc_update_ready(modem);
	}

	if (modem->irq_wake) {
		disable_irq_wake(modem->wake_irq);
		modem->irq_wake = false;
	}
	if (modem->irq_requested) {
		free_irq(modem->wake_irq, modem);
		modem->irq_requested = false;
	}

	sipc_set(modem, PHONE_ON, 0);
	sipc_set(modem, CP_PMU_RST, 1);
	for (i = RESET_REQ; i < SIPC_GPIO_COUNT; i++) {
		ret = gpiod_direction_output_raw(modem->gpio[i], 0);
		if (ret)
			dev_warn(modem->dev, "cannot drive %s low: %d\n",
				 sipc_gpio_names[i], ret);
	}

	if (modem->clock_on) {
		clk_disable_unprepare(modem->clock);
		modem->clock_on = false;
	}

	ret = sipc_phy_off(modem);
	if (ret)
		dev_err(modem->dev, "cannot power off HSIC PHY: %d\n", ret);

	ret = exynos_ehci_power(modem->host, false);
	if (ret)
		dev_err(modem->dev, "cannot stop EHCI: %d\n", ret);
}

static int sipc_modem_on(struct sipc_modem *modem)
{
	struct usb_device *root;
	int ret;

	if (!modem->phy_on) {
		ret = phy_power_on(modem->phy);
		if (ret)
			return ret;
		modem->phy_on = true;
	}

	ret = exynos_ehci_power(modem->host, true);
	if (ret)
		goto err_off;

	ret = clk_prepare_enable(modem->clock);
	if (ret)
		goto err_off;
	modem->clock_on = true;

	scoped_guard(mutex, &modem->lock) {
		modem->powered = true;
		sipc_update_ready(modem);
		root = usb_get_dev(modem->root);
	}
	if (root) {
		ret = pm_runtime_resume(&root->dev);
		usb_put_dev(root);
		if (ret < 0)
			goto err_off;
	}

	msleep(120);
	sipc_set(modem, CP_PMU_RST, 0);
	msleep(50);
	sipc_set(modem, RESET_REQ, 0);
	sipc_set(modem, PHONE_ON, 1);
	udelay(60);
	sipc_set(modem, PHONE_ON, 0);
	msleep(20);

	ret = gpiod_direction_input(modem->gpio[PHONE_ACTIVE]);
	if (ret)
		goto err_off;
	ret = gpiod_direction_input(modem->gpio[CP_DUMP_INT]);
	if (ret)
		goto err_off;
	ret = gpiod_direction_input(modem->gpio[HOST_WAKEUP]);
	if (ret)
		goto err_off;

	ret = request_threaded_irq(modem->wake_irq, NULL, sipc_wakeup_irq,
				   IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING |
				   IRQF_ONESHOT | IRQF_NO_AUTOEN, "sipc5",
				   modem);
	if (ret)
		goto err_off;
	modem->irq_requested = true;

	if (device_may_wakeup(modem->dev)) {
		ret = enable_irq_wake(modem->wake_irq);
		if (ret)
			goto err_off;
		modem->irq_wake = true;
	}

	sipc_set(modem, PDA_ACTIVE, 1);
	if (sipc_host_wake(modem) == 0)
		sipc_set(modem, SLAVE_WAKEUP, 1);
	sipc_set(modem, ACTIVE_STATE, 1);
	enable_irq(modem->wake_irq);

	return 0;

err_off:
	sipc_modem_off(modem);
	return ret;
}

static int sipc_rfkill_set(void *data, bool blocked)
{
	struct sipc_modem *modem = data;

	guard(mutex)(&modem->power_lock);
	if (modem->stopping)
		return -ENODEV;
	if (blocked == !modem->powered)
		return 0;
	if (!blocked)
		return sipc_modem_on(modem);

	sipc_modem_off(modem);
	return 0;
}

static const struct rfkill_ops sipc_rfkill_ops = {
	.set_block = sipc_rfkill_set,
};

static int sipc_suspend_late(struct device *dev)
{
	struct sipc_modem *modem = dev_get_drvdata(dev);
	int wake, ret;

	guard(mutex)(&modem->power_lock);
	guard(mutex)(&modem->lock);
	if (!modem->powered)
		return 0;
	if (!modem->main)
		return -EBUSY;

	sipc_set(modem, SLAVE_WAKEUP, 0);
	ret = read_poll_timeout(sipc_host_wake, wake, wake <= 0, 5000,
				200000, false, modem);
	if (ret || wake < 0)
		return -EBUSY;

	sipc_set(modem, ACTIVE_STATE, 0);
	sipc_set(modem, PDA_ACTIVE, 0);
	ret = sipc_phy_off(modem);
	if (ret) {
		sipc_set(modem, PDA_ACTIVE, 1);
		sipc_set(modem, ACTIVE_STATE, 1);
		return ret;
	}

	modem->l3 = true;
	return 0;
}

static int sipc_resume_early(struct device *dev)
{
	struct sipc_modem *modem = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&modem->power_lock);
	guard(mutex)(&modem->lock);
	if (!modem->l3)
		return 0;

	ret = phy_power_on(modem->phy);
	if (ret)
		return ret;

	modem->phy_on = true;
	sipc_set(modem, PDA_ACTIVE, 1);
	return 0;
}

static const struct dev_pm_ops sipc_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(sipc_suspend_late, sipc_resume_early)
};

static unsigned int sipc_header_size(u8 config)
{
	if ((config & SIPC_START) != SIPC_START)
		return 0;

	switch (config & SIPC_EXT_MASK) {
	case 0:
		return 4;
	case SIPC_CONTROL:
		return 5;
	case SIPC_EXT:
		return 6;
	default:
		return 0;
	}
}

static u32 sipc_frame_size(const u8 *header)
{
	if ((header[0] & SIPC_EXT_MASK) == SIPC_EXT)
		return get_unaligned_le32(header + 2);

	return get_unaligned_le16(header + 2);
}

static void sipc_queue_frame(struct sipc_pipe *pipe)
{
	struct sipc_modem *modem = pipe->modem;
	struct sipc_reader *reader;

	guard(mutex)(&modem->lock);
	reader = modem->reader;
	if (!reader || pipe->frame_epoch != modem->rx_epoch ||
	    interface_to_usbdev(pipe->control) != modem->main)
		return;

	if (pipe->frame_size > kfifo_avail(&reader->fifo)) {
		dev_warn_once(modem->dev, "SIPC receive queue full, dropping frames\n");
		return;
	}

	kfifo_in(&reader->fifo, pipe->frame, pipe->frame_size);
	wake_up_interruptible(&reader->wait);
}

static void sipc_parse_rx(struct sipc_pipe *pipe, const u8 *data, unsigned int len)
{
	unsigned int header, chunk;

	while (len) {
		if (!pipe->frame_size) {
			if (!pipe->received) {
				if (!sipc_header_size(*data)) {
					dev_warn_ratelimited(&pipe->control->dev,
							     "invalid SIPC header\n");
					return;
				}
				pipe->frame_epoch = pipe->rx_epoch;
				pipe->frame[0] = *data++;
				pipe->received = 1;
				len--;
			}
			header = sipc_header_size(pipe->frame[0]);
			chunk = min(len, header - pipe->received);
			memcpy(pipe->frame + pipe->received, data, chunk);
			pipe->received += chunk;
			data += chunk;
			len -= chunk;
			if (pipe->received != header)
				return;

			pipe->frame_size = sipc_frame_size(pipe->frame);
			if (pipe->frame_size < header) {
				dev_warn_ratelimited(&pipe->control->dev,
						     "invalid SIPC length\n");
				pipe->frame_size = 0;
				pipe->received = 0;
				return;
			}
			if (pipe->frame[0] & SIPC_PAD)
				pipe->frame_size = ALIGN(pipe->frame_size, 4);
		}

		chunk = min(len, pipe->frame_size - pipe->received);
		if (pipe->frame_size <= SIPC_RX_LIMIT)
			memcpy(pipe->frame + pipe->received, data, chunk);
		pipe->received += chunk;
		data += chunk;
		len -= chunk;

		if (pipe->received == pipe->frame_size) {
			if (pipe->frame_size <= SIPC_RX_LIMIT)
				sipc_queue_frame(pipe);
			else
				dev_warn_once(&pipe->control->dev,
					      "oversized SIPC frame dropped\n");
			pipe->frame_size = 0;
			pipe->received = 0;
		}
	}
}

static bool sipc_urb_stopped(struct urb *urb)
{
	return urb->status == -ENOENT || urb->status == -ECONNRESET ||
	       urb->status == -ESHUTDOWN;
}

static void sipc_rx_work(struct work_struct *work)
{
	struct sipc_pipe *pipe = container_of(work, struct sipc_pipe, rx_work);
	struct urb *urb = pipe->rx;
	int ret;

	if (!urb->status) {
		sipc_parse_rx(pipe, urb->transfer_buffer, urb->actual_length);
		if (urb->actual_length)
			usb_mark_last_busy(urb->dev);
	} else {
		pipe->frame_size = 0;
		pipe->received = 0;
		if (urb->status == -EPIPE)
			usb_clear_halt(urb->dev, urb->pipe);
	}

	ret = usb_submit_urb(urb, GFP_KERNEL);
	if (ret && ret != -EPERM && ret != -ENODEV && ret != -ESHUTDOWN)
		dev_err_ratelimited(&pipe->control->dev, "cannot submit RX: %d\n", ret);
}

static void sipc_rx_done(struct urb *urb)
{
	struct sipc_pipe *pipe = urb->context;

	if (sipc_urb_stopped(urb))
		return;

	pipe->rx_epoch = READ_ONCE(pipe->modem->rx_epoch);
	queue_work(pipe->modem->rx_queue, &pipe->rx_work);
}

static void sipc_notify_done(struct urb *urb)
{
	if (sipc_urb_stopped(urb))
		return;

	usb_submit_urb(urb, GFP_ATOMIC);
}

static int sipc_control_lines(struct sipc_pipe *pipe, u16 lines)
{
	struct usb_device *udev = interface_to_usbdev(pipe->control);
	u8 number = pipe->control->cur_altsetting->desc.bInterfaceNumber;

	return usb_control_msg(udev, usb_sndctrlpipe(udev, 0),
			       USB_CDC_REQ_SET_CONTROL_LINE_STATE,
			       USB_TYPE_CLASS | USB_RECIP_INTERFACE,
			       lines, number, NULL, 0, USB_CTRL_SET_TIMEOUT);
}

static void sipc_free_pipe(struct sipc_pipe *pipe)
{
	usb_free_urb(pipe->notify);
	usb_free_urb(pipe->rx);
	kvfree(pipe->frame);
	kfree(pipe);
}

static int sipc_submit_rx(struct sipc_pipe *pipe)
{
	int ret;

	if (pipe->notify) {
		ret = usb_submit_urb(pipe->notify, GFP_NOIO);
		if (ret)
			return ret;
	}

	ret = usb_submit_urb(pipe->rx, GFP_NOIO);
	if (ret)
		usb_kill_urb(pipe->notify);
	return ret;
}

static int sipc_acm_probe(struct usb_interface *intf,
			 const struct usb_device_id *id)
{
	struct usb_host_interface *alt = intf->cur_altsetting;
	struct usb_device *udev = interface_to_usbdev(intf);
	struct usb_endpoint_descriptor *in, *out, *notify;
	struct sipc_modem *modem = READ_ONCE(sipc_modem);
	struct usb_cdc_parsed_header header;
	struct usb_cdc_union_desc *desc;
	struct usb_interface *data;
	struct sipc_pipe *pipe;
	unsigned int index, size;
	u8 number = alt->desc.bInterfaceNumber;
	u8 *buffer;
	int ret;

	if (!modem || !sipc_port_device(modem, udev))
		return -ENODEV;

	index = number / 2;
	if (number % 2 || index >= sipc_acm_count(udev))
		return -ENODEV;

	if (alt->extralen)
		ret = cdc_parse_cdc_header(&header, intf, alt->extra, alt->extralen);
	else if (alt->desc.bNumEndpoints)
		ret = cdc_parse_cdc_header(&header, intf, alt->endpoint[0].extra,
					   alt->endpoint[0].extralen);
	else
		return -ENODEV;
	if (ret < 0)
		return ret;

	desc = header.usb_cdc_union_desc;
	if (!desc || desc->bMasterInterface0 != number)
		return -ENODEV;

	data = usb_ifnum_to_if(udev, desc->bSlaveInterface0);
	if (!data || data->cur_altsetting->desc.bInterfaceClass != USB_CLASS_CDC_DATA)
		return -ENODEV;

	ret = usb_find_common_endpoints(data->cur_altsetting, &in, &out, NULL,
					NULL);
	if (ret)
		return ret;

	pipe = kzalloc(sizeof(*pipe), GFP_KERNEL);
	if (!pipe)
		return -ENOMEM;

	pipe->modem = modem;
	pipe->control = intf;
	pipe->data = data;
	pipe->tx_endpoint = usb_sndbulkpipe(udev, out->bEndpointAddress);
	init_usb_anchor(&pipe->writes);
	INIT_WORK(&pipe->rx_work, sipc_rx_work);

	ret = -ENOMEM;
	pipe->frame = kvmalloc(SIPC_RX_LIMIT, GFP_KERNEL);
	pipe->rx = usb_alloc_urb(0, GFP_KERNEL);
	if (!pipe->frame || !pipe->rx)
		goto err_free;

	buffer = kmalloc(SIPC_RX_SIZE, GFP_KERNEL);
	if (!buffer)
		goto err_free;

	usb_fill_bulk_urb(pipe->rx, udev, usb_rcvbulkpipe(udev, in->bEndpointAddress),
			  buffer, SIPC_RX_SIZE, sipc_rx_done, pipe);
	pipe->rx->transfer_flags = URB_FREE_BUFFER;

	if (!usb_find_int_in_endpoint(alt, &notify)) {
		pipe->notify = usb_alloc_urb(0, GFP_KERNEL);
		if (!pipe->notify)
			goto err_free;

		size = usb_endpoint_maxp(notify);
		buffer = kmalloc(size, GFP_KERNEL);
		if (!buffer)
			goto err_free;

		usb_fill_int_urb(pipe->notify, udev,
				 usb_rcvintpipe(udev, notify->bEndpointAddress),
				 buffer, size, sipc_notify_done, pipe, notify->bInterval);
		pipe->notify->transfer_flags = URB_FREE_BUFFER;
	}

	ret = usb_driver_claim_interface(&sipc_usb_driver, data, pipe);
	if (ret)
		goto err_free;

	ret = sipc_control_lines(pipe, USB_CDC_CTRL_DTR | USB_CDC_CTRL_RTS);
	if (ret)
		goto err_release;

	ret = sipc_submit_rx(pipe);
	if (ret)
		goto err_release;

	scoped_guard(mutex, &modem->lock) {
		if (modem->powered && !modem->pipes[index]) {
			usb_set_intfdata(intf, pipe);
			modem->pipes[index] = pipe;
			sipc_update_ready(modem);
			return 0;
		}
	}

	ret = -ENODEV;
	usb_poison_urb(pipe->rx);
	usb_poison_urb(pipe->notify);
	flush_work(&pipe->rx_work);
err_release:
	usb_set_intfdata(data, NULL);
	usb_driver_release_interface(&sipc_usb_driver, data);
err_free:
	sipc_free_pipe(pipe);
	return ret;
}

static void sipc_acm_stop(struct sipc_pipe *pipe)
{
	struct sipc_modem *modem = pipe->modem;

	scoped_guard(mutex, &modem->lock) {
		if (pipe->suspended)
			return;
		pipe->suspended = true;
		WRITE_ONCE(modem->rests, modem->rests + 1);
		if (modem->reader)
			wake_up_interruptible(&modem->reader->wait);
	}

	usb_kill_anchored_urbs(&pipe->writes);
	usb_poison_urb(pipe->rx);
	usb_poison_urb(pipe->notify);
	flush_work(&pipe->rx_work);
}

static void sipc_acm_disconnect(struct usb_interface *intf)
{
	struct sipc_pipe *pipe = usb_get_intfdata(intf);
	struct usb_interface *other;
	struct sipc_modem *modem;
	unsigned int index;

	if (!pipe)
		return;

	modem = pipe->modem;
	index = pipe->control->cur_altsetting->desc.bInterfaceNumber / 2;
	other = intf == pipe->control ? pipe->data : pipe->control;
	usb_set_intfdata(intf, NULL);
	usb_set_intfdata(other, NULL);

	scoped_guard(mutex, &modem->lock) {
		modem->pipes[index] = NULL;
		sipc_update_ready(modem);
	}

	sipc_acm_stop(pipe);
	usb_driver_release_interface(&sipc_usb_driver, other);
	sipc_free_pipe(pipe);
}

static int sipc_acm_suspend(struct usb_interface *intf, pm_message_t message)
{
	struct sipc_pipe *pipe = usb_get_intfdata(intf);

	if (pipe && intf == pipe->control)
		sipc_acm_stop(pipe);
	return 0;
}

static int sipc_acm_resume(struct usb_interface *intf)
{
	struct sipc_pipe *pipe = usb_get_intfdata(intf);
	int ret;

	if (!pipe || intf != pipe->control || !pipe->suspended)
		return 0;

	usb_unpoison_urb(pipe->rx);
	usb_unpoison_urb(pipe->notify);

	ret = sipc_submit_rx(pipe);
	if (ret) {
		usb_poison_urb(pipe->rx);
		usb_poison_urb(pipe->notify);
		return ret;
	}

	guard(mutex)(&pipe->modem->lock);
	pipe->suspended = false;
	return 0;
}

static int sipc_acm_reset_resume(struct usb_interface *intf)
{
	struct sipc_pipe *pipe = usb_get_intfdata(intf);
	int ret;

	if (!pipe || intf != pipe->control)
		return 0;

	pipe->received = 0;
	pipe->frame_size = 0;
	ret = sipc_control_lines(pipe, USB_CDC_CTRL_DTR | USB_CDC_CTRL_RTS);
	if (ret)
		return ret;

	return sipc_acm_resume(intf);
}

static int sipc_acm_pre_reset(struct usb_interface *intf)
{
	return sipc_acm_suspend(intf, PMSG_SUSPEND);
}

#define SIPC_ACM_ID(vendor, product) {					\
	.match_flags = USB_DEVICE_ID_MATCH_DEVICE |			\
		       USB_DEVICE_ID_MATCH_INT_CLASS |			\
		       USB_DEVICE_ID_MATCH_INT_SUBCLASS,		\
	.idVendor = (vendor), .idProduct = (product),			\
	.bInterfaceClass = USB_CLASS_COMM,				\
	.bInterfaceSubClass = USB_CDC_SUBCLASS_ACM,			\
}

static const struct usb_device_id sipc_usb_ids[] = {
	SIPC_ACM_ID(0x1519, 0x0443),
	SIPC_ACM_ID(0x8087, 0x0940),
	{ }
};
MODULE_DEVICE_TABLE(usb, sipc_usb_ids);

static struct usb_driver sipc_usb_driver = {
	.name = "sipc5-hsic",
	.id_table = sipc_usb_ids,
	.probe = sipc_acm_probe,
	.disconnect = sipc_acm_disconnect,
	.suspend = sipc_acm_suspend,
	.resume = sipc_acm_resume,
	.reset_resume = sipc_acm_reset_resume,
	.pre_reset = sipc_acm_pre_reset,
	.post_reset = sipc_acm_reset_resume,
	.supports_autosuspend = 1,
};

static void sipc_tx_done(struct urb *urb)
{
	complete(urb->context);
}

static int sipc_send_urb(struct sipc_reader *reader, struct usb_interface *intf,
			struct urb *urb, void *data, size_t size, bool zlp)
{
	struct sipc_modem *modem = reader->modem;
	struct sipc_pipe *pipe;
	DECLARE_COMPLETION_ONSTACK(done);
	long timeout;
	int ret;

	scoped_guard(mutex, &modem->lock) {
		pipe = modem->pipes[0];
		if (modem->reader != reader || !pipe || pipe->control != intf)
			return -ENODEV;
		if (pipe->suspended)
			return -EHOSTUNREACH;

		usb_fill_bulk_urb(urb, interface_to_usbdev(intf), pipe->tx_endpoint,
				  data, size, sipc_tx_done, &done);
		urb->transfer_flags = zlp ? URB_ZERO_PACKET : 0;
		usb_anchor_urb(urb, &pipe->writes);
		ret = usb_submit_urb(urb, GFP_KERNEL);
		if (ret) {
			usb_unanchor_urb(urb);
			return ret;
		}
	}

	timeout = wait_for_completion_killable_timeout(&done, msecs_to_jiffies(3000));
	if (timeout <= 0) {
		usb_kill_urb(urb);
		return timeout ? timeout : -ETIMEDOUT;
	}
	if (urb->status)
		return urb->status;

	return urb->actual_length == size ? 0 : -EIO;
}

static int sipc_send(struct sipc_reader *reader, const u8 *data, size_t size)
{
	struct sipc_modem *modem = reader->modem;
	struct usb_interface *intf;
	struct usb_device *udev;
	struct urb *urb;
	u8 *buf;
	unsigned long end = jiffies + msecs_to_jiffies(SIPC_RESEND_MS);
	unsigned int rests;
	int ret;

	scoped_guard(mutex, &modem->lock) {
		if (modem->reader != reader)
			return -ENODEV;

		intf = usb_get_intf(modem->pipes[0]->control);
		udev = usb_get_dev(interface_to_usbdev(intf));
	}

	urb = usb_alloc_urb(0, GFP_KERNEL);
	buf = kmalloc(min_t(size_t, size, SIPC_TX_CHUNK), GFP_KERNEL);
	if (!urb || !buf) {
		ret = -ENOMEM;
		goto out_free;
	}

	do {
		size_t sent = 0;

		if (READ_ONCE(reader->dead)) {
			ret = -ENODEV;
			break;
		}

		rests = READ_ONCE(modem->rests);
		ret = usb_autopm_get_interface(intf);
		if (ret)
			break;

		while (sent < size) {
			size_t chunk = min_t(size_t, size - sent, SIPC_TX_CHUNK);
			bool zlp = sent + chunk == size;

			memcpy(buf, data + sent, chunk);
			urb->actual_length = 0;
			ret = sipc_send_urb(reader, intf, urb, buf, chunk, zlp);
			if (ret)
				break;
			sent += chunk;
		}
		usb_autopm_put_interface(intf);

		/*
		 * The hsic_ncm link of the vendor kernel keeps a frame that came
		 * back from suspend or with a bus error, and sends it after the
		 * next resume. No part of a frame may go out twice.
		 */
		if ((ret != -EPROTO && ret != -ECONNRESET && ret != -ENOENT) ||
		    sent || urb->actual_length)
			break;

		if (wait_event_interruptible_timeout(reader->wait,
						     READ_ONCE(reader->dead) ||
						     READ_ONCE(modem->rests) != rests,
						     msecs_to_jiffies(2 * SIPC_IDLE_MS)) < 0) {
			ret = -ERESTARTSYS;
			break;
		}
	} while (time_before(jiffies, end));

out_free:
	kfree(buf);
	usb_free_urb(urb);
	usb_put_intf(intf);
	usb_put_dev(udev);
	return ret;
}

static void sipc_free(struct kref *ref)
{
	struct sipc_modem *modem = container_of(ref, struct sipc_modem, ref);

	kfree(modem);
}

static int sipc_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct sipc_modem *modem = container_of(misc, struct sipc_modem, misc);
	struct sipc_reader *reader;
	bool start;
	int ret;

	guard(mutex)(&modem->tx_lock);
	scoped_guard(mutex, &modem->lock) {
		if (!modem->ready)
			return -ENODEV;
		if (modem->reader)
			return -EBUSY;
	}

	reader = kzalloc(sizeof(*reader), GFP_KERNEL);
	if (!reader)
		return -ENOMEM;

	reader->modem = modem;
	mutex_init(&reader->read_lock);
	init_waitqueue_head(&reader->wait);

	reader->buffer = vmalloc(SIPC_RX_LIMIT);
	if (!reader->buffer) {
		ret = -ENOMEM;
		goto err_free;
	}

	kfifo_init(&reader->fifo, reader->buffer, SIPC_RX_LIMIT);
	scoped_guard(mutex, &modem->lock) {
		if (!modem->ready) {
			ret = -ENODEV;
			goto err_free;
		}

		WRITE_ONCE(modem->rx_epoch, modem->rx_epoch + 1);
		modem->reader = reader;
		start = !modem->started;
	}

	if (start) {
		static const u8 start_byte = 'a';

		ret = sipc_send(reader, &start_byte, 1);
		if (ret)
			goto err_reader;
	}

	scoped_guard(mutex, &modem->lock) {
		if (modem->reader != reader) {
			ret = -ENODEV;
			goto err_free;
		}
		modem->started = true;
		kref_get(&modem->ref);
	}

	file->private_data = reader;
	return stream_open(inode, file);

err_reader:
	scoped_guard(mutex, &modem->lock) {
		if (modem->reader == reader)
			sipc_drop_reader(modem);
	}
err_free:
	vfree(reader->buffer);
	kfree(reader);
	return ret;
}

static int sipc_release(struct inode *inode, struct file *file)
{
	struct sipc_reader *reader = file->private_data;
	struct sipc_modem *modem = reader->modem;

	scoped_guard(mutex, &modem->lock) {
		if (modem->reader == reader)
			sipc_drop_reader(modem);
	}

	vfree(reader->buffer);
	kfree(reader);
	kref_put(&modem->ref, sipc_free);
	return 0;
}

static ssize_t sipc_read(struct file *file, char __user *data, size_t count,
			loff_t *offset)
{
	struct sipc_reader *reader = file->private_data;
	unsigned int copied;
	int ret;

	if (!count)
		return 0;

	ret = mutex_lock_interruptible(&reader->read_lock);
	if (ret)
		return ret;

	while (kfifo_is_empty(&reader->fifo)) {
		if (READ_ONCE(reader->dead)) {
			ret = -ENODEV;
			goto out;
		}
		if (file->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			goto out;
		}
		ret = wait_event_interruptible(reader->wait, READ_ONCE(reader->dead) ||
					       !kfifo_is_empty(&reader->fifo));
		if (ret)
			goto out;
	}

	ret = kfifo_to_user(&reader->fifo, data, min_t(size_t, count, SIPC_RX_LIMIT),
			    &copied);
	if (copied)
		ret = copied;
out:
	mutex_unlock(&reader->read_lock);
	return ret;
}

static ssize_t sipc_write(struct file *file, const char __user *data, size_t count,
			 loff_t *offset)
{
	struct sipc_reader *reader = file->private_data;
	struct sipc_modem *modem = reader->modem;
	unsigned int header, length;
	u8 *frame __free(kvfree) = NULL;
	int ret;

	if (!count)
		return 0;
	if (count < 4)
		return -EINVAL;
	if (count > SIPC_TX_LIMIT)
		return -EMSGSIZE;
	if (READ_ONCE(reader->dead))
		return -ENODEV;

	frame = vmemdup_user(data, count);
	if (IS_ERR(frame)) {
		ret = PTR_ERR(frame);
		frame = NULL;
		return ret;
	}

	header = sipc_header_size(frame[0]);
	if (!header || count < header)
		return -EINVAL;

	length = sipc_frame_size(frame);
	if (length < header)
		return -EINVAL;

	/* one frame for each write; only links with shared memory pad theirs */
	if (count != length || (frame[0] & SIPC_PAD))
		return -EINVAL;

	ret = mutex_lock_interruptible(&modem->tx_lock);
	if (ret)
		return ret;

	ret = sipc_send(reader, frame, count);
	mutex_unlock(&modem->tx_lock);
	return ret ? ret : count;
}

static __poll_t sipc_poll(struct file *file, poll_table *wait)
{
	struct sipc_reader *reader = file->private_data;
	__poll_t mask = 0;

	poll_wait(file, &reader->wait, wait);
	if (!kfifo_is_empty(&reader->fifo))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (READ_ONCE(reader->dead))
		mask |= EPOLLHUP;
	else
		mask |= EPOLLOUT | EPOLLWRNORM;
	return mask;
}

static const struct file_operations sipc_fops = {
	.owner = THIS_MODULE,
	.open = sipc_open,
	.release = sipc_release,
	.read = sipc_read,
	.write = sipc_write,
	.poll = sipc_poll,
};

static int sipc_scan_root(struct usb_device *udev, void *data)
{
	struct sipc_modem *modem = data;
	int ret;

	if (udev->parent || udev->bus->controller != modem->host)
		return 0;

	usb_lock_device(udev);
	ret = sipc_root_add(udev, modem);
	usb_unlock_device(udev);
	return ret;
}

static void sipc_unregister_usb(struct sipc_modem *modem)
{
	struct usb_device *main_dev = NULL, *loader = NULL, *root = NULL;

	usb_deregister(&sipc_usb_driver);
	usb_unregister_notify(&modem->usb_notifier);

	scoped_guard(mutex, &modem->lock) {
		if (modem->main) {
			if (modem->main_pinned)
				pm_runtime_put_noidle(&modem->main->dev);
			modem->main_pinned = false;
			main_dev = modem->main;
			modem->main = NULL;
		}
		if (modem->loader) {
			pm_runtime_put_noidle(&modem->loader->dev);
			loader = modem->loader;
			modem->loader = NULL;
		}
		if (modem->root) {
			if (modem->root_pinned)
				pm_runtime_put_noidle(&modem->root->dev);
			modem->root_pinned = false;
			root = modem->root;
			modem->root = NULL;
		}
		modem->l3 = false;
		sipc_update_ready(modem);
	}

	if (main_dev) {
		dev_pm_domain_set(&main_dev->dev, NULL);
		usb_put_dev(main_dev);
	}
	usb_put_dev(loader);
	usb_put_dev(root);
	WRITE_ONCE(sipc_modem, NULL);
}

static int sipc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct platform_device *host;
	struct device_node *node;
	struct sipc_modem *modem;
	int i, ret;

	modem = kzalloc(sizeof(*modem), GFP_KERNEL);
	if (!modem)
		return -ENOMEM;

	kref_init(&modem->ref);
	modem->dev = dev;
	platform_set_drvdata(pdev, modem);
	mutex_init(&modem->power_lock);
	mutex_init(&modem->lock);
	mutex_init(&modem->tx_lock);
	INIT_WORK(&modem->stage_work, sipc_stage_work);

	node = of_parse_phandle(dev->of_node, "samsung,ehci", 0);
	if (!node) {
		ret = dev_err_probe(dev, -EINVAL, "missing EHCI controller\n");
		goto err_free;
	}

	host = of_find_device_by_node(node);
	of_node_put(node);
	if (!host) {
		ret = dev_err_probe(dev, -EPROBE_DEFER, "EHCI controller unavailable\n");
		goto err_free;
	}
	modem->host = &host->dev;

	modem->clock = devm_clk_get(dev, NULL);
	if (IS_ERR(modem->clock)) {
		ret = dev_err_probe(dev, PTR_ERR(modem->clock), "missing CP clock\n");
		goto err_host;
	}

	modem->phy = devm_phy_get(dev, NULL);
	if (IS_ERR(modem->phy)) {
		ret = dev_err_probe(dev, PTR_ERR(modem->phy), "missing HSIC PHY\n");
		goto err_host;
	}

	for (i = 0; i < SIPC_GPIO_COUNT; i++) {
		enum gpiod_flags flags = GPIOD_OUT_LOW;

		if (i == CP_PMU_RST || i == RESET_REQ || i == HOST_WAKEUP)
			flags = GPIOD_OUT_HIGH;
		modem->gpio[i] = devm_gpiod_get(dev, sipc_gpio_names[i], flags);
		if (IS_ERR(modem->gpio[i])) {
			ret = dev_err_probe(dev, PTR_ERR(modem->gpio[i]),
					    "cannot get %s GPIO\n", sipc_gpio_names[i]);
			goto err_host;
		}
	}

	modem->wake_irq = gpiod_to_irq(modem->gpio[HOST_WAKEUP]);
	if (modem->wake_irq < 0) {
		ret = dev_err_probe(dev, modem->wake_irq, "cannot get HOST_WAKEUP IRQ\n");
		goto err_host;
	}

	ret = phy_init(modem->phy);
	if (ret)
		goto err_host;

	ret = device_init_wakeup(dev, device_property_read_bool(dev, "wakeup-source"));
	if (ret)
		goto err_phy;

	modem->rx_queue = alloc_ordered_workqueue("sipc5-rx", 0);
	if (!modem->rx_queue) {
		ret = -ENOMEM;
		goto err_wakeup;
	}

	if (cmpxchg(&sipc_modem, NULL, modem)) {
		ret = -EBUSY;
		goto err_queue;
	}

	modem->usb_notifier.notifier_call = sipc_usb_event;
	ret = usb_register(&sipc_usb_driver);
	if (ret) {
		WRITE_ONCE(sipc_modem, NULL);
		goto err_queue;
	}
	usb_register_notify(&modem->usb_notifier);
	usb_for_each_dev(modem, sipc_scan_root);

	modem->misc.minor = MISC_DYNAMIC_MINOR;
	modem->misc.name = "sipc5";
	modem->misc.fops = &sipc_fops;
	modem->misc.parent = dev;
	modem->misc.mode = 0660;
	ret = misc_register(&modem->misc);
	if (ret)
		goto err_usb;

	modem->rfkill = rfkill_alloc("sipc5", dev, RFKILL_TYPE_WWAN,
				     &sipc_rfkill_ops, modem);
	if (!modem->rfkill) {
		ret = -ENOMEM;
		goto err_misc;
	}

	rfkill_init_sw_state(modem->rfkill, true);
	ret = rfkill_register(modem->rfkill);
	if (ret)
		goto err_rfkill;
	return 0;

err_rfkill:
	rfkill_destroy(modem->rfkill);
err_misc:
	misc_deregister(&modem->misc);
err_usb:
	sipc_unregister_usb(modem);
err_queue:
	destroy_workqueue(modem->rx_queue);
err_wakeup:
	device_init_wakeup(dev, false);
err_phy:
	phy_exit(modem->phy);
err_host:
	put_device(modem->host);
err_free:
	kref_put(&modem->ref, sipc_free);
	return ret;
}

static void sipc_stop(struct sipc_modem *modem)
{
	WRITE_ONCE(modem->stopping, true);
	scoped_guard(mutex, &modem->power_lock)
		sipc_modem_off(modem);
	cancel_work_sync(&modem->stage_work);
}

static void sipc_remove(struct platform_device *pdev)
{
	struct sipc_modem *modem = platform_get_drvdata(pdev);

	rfkill_unregister(modem->rfkill);
	rfkill_destroy(modem->rfkill);
	sipc_stop(modem);
	misc_deregister(&modem->misc);
	sipc_unregister_usb(modem);
	destroy_workqueue(modem->rx_queue);
	device_init_wakeup(modem->dev, false);
	phy_exit(modem->phy);
	put_device(modem->host);
	kref_put(&modem->ref, sipc_free);
}

static void sipc_shutdown(struct platform_device *pdev)
{
	sipc_stop(platform_get_drvdata(pdev));
}

static const struct of_device_id sipc_of_match[] = {
	{ .compatible = "intel,xmm7160" },
	{ }
};
MODULE_DEVICE_TABLE(of, sipc_of_match);

static struct platform_driver sipc_platform_driver = {
	.probe = sipc_probe,
	.remove = sipc_remove,
	.shutdown = sipc_shutdown,
	.driver = {
		.name = "sipc5",
		.of_match_table = sipc_of_match,
		.pm = pm_ptr(&sipc_pm_ops),
	},
};
module_platform_driver(sipc_platform_driver);

MODULE_DESCRIPTION("Intel XMM7160 HSIC modem");
MODULE_LICENSE("GPL");
