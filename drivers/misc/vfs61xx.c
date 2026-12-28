// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Validity VFS61xx fingerprint sensor on a bus of the secure world
 *
 * The secure world moves the data. This driver supplies what it cannot
 * reach: the power and reset of the sensor, the clocks, pins and DMA
 * controller of the bus, the data-ready interrupt and a buffer.
 *
 * Copyright (C) 2011 Validity Sensors, Inc.
 * Copyright (C) 2026 eightscrow
 *
 * Based on drivers/fingerprint/vfs61xx.c of the Samsung 3.4 kernel.
 */

#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dmaengine.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_reserved_mem.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

/* The numbers of the 3.4 driver */
#define VFSSPI_IOCTL_DEVICE_RESET		_IO('k', 2)
#define VFSSPI_IOCTL_SET_CLK			_IOW('k', 3, unsigned int)
#define VFSSPI_IOCTL_SET_DRDY_INT		_IOW('k', 8, unsigned int)
#define VFSSPI_IOCTL_DEVICE_SUSPEND		_IO('k', 9)
#define VFSSPI_IOCTL_POWER_ON			_IO('k', 13)
#define VFSSPI_IOCTL_POWER_OFF			_IO('k', 14)
#define VFSSPI_IOCTL_DISABLE_SPI_CLOCK		_IO('k', 15)
#define VFSSPI_IOCTL_SET_SPI_CONFIGURATION	_IO('k', 16)
#define VFSSPI_IOCTL_RESET_SPI_CONFIGURATION	_IO('k', 17)

#define VFS_SLOW_BAUD_KHZ	4800
#define VFS_MAX_BAUD_KHZ	9600
/* Clock values with a meaning of their own */
#define VFS_CLK_RUNNING		0
#define VFS_CLK_SLOW		0xffff

struct vfs61xx {
	struct device *dev;
	struct miscdevice misc;
	unsigned long in_use;

	/* power, bus and rate */
	struct mutex lock;
	bool powered;
	bool bus_on;
	unsigned int khz;

	struct gpio_desc *vdd1v8;
	struct gpio_desc *vdd3v3;
	struct gpio_desc *sleep;
	struct gpio_desc *cs;
	struct pinctrl *pinctrl;
	struct pinctrl_state *state_on;
	struct pinctrl_state *state_off;
	struct clk *pclk;
	struct clk *sclk;
	struct dma_chan *dma[2];
	struct reserved_mem *buffer;

	/* An event belongs to the arming before it */
	spinlock_t drdy_lock;
	wait_queue_head_t drdy_wait;
	struct gpio_desc *drdy;
	int drdy_irq;
	bool drdy_armed;
	bool drdy_event;
};

static irqreturn_t vfs61xx_drdy(int irq, void *data)
{
	struct vfs61xx *vfs = data;

	/* as in the vendor driver, an edge that came before does not count */
	if (gpiod_get_value(vfs->drdy) <= 0)
		return IRQ_HANDLED;

	scoped_guard(spinlock_irqsave, &vfs->drdy_lock) {
		if (!vfs->drdy_armed)
			return IRQ_HANDLED;

		disable_irq_nosync(irq);
		vfs->drdy_armed = false;
		vfs->drdy_event = true;
	}
	wake_up_interruptible(&vfs->drdy_wait);

	return IRQ_HANDLED;
}

static void vfs61xx_arm_drdy(struct vfs61xx *vfs, bool arm)
{
	guard(spinlock_irqsave)(&vfs->drdy_lock);

	if (vfs->drdy_armed == arm)
		return;

	vfs->drdy_armed = arm;
	if (arm) {
		vfs->drdy_event = false;
		enable_irq(vfs->drdy_irq);
	} else {
		disable_irq_nosync(vfs->drdy_irq);
	}
}

/* The controller divides its clock by two */
static int vfs61xx_set_rate(struct vfs61xx *vfs)
{
	return clk_set_rate(vfs->sclk, vfs->khz * 2000UL);
}

static void vfs61xx_put_dma(struct vfs61xx *vfs, int count)
{
	while (count--)
		pm_runtime_put(vfs->dma[count]->device->dev);
}

static int vfs61xx_bus_on(struct vfs61xx *vfs)
{
	int err, i;

	if (vfs->bus_on)
		return 0;

	for (i = 0; i < ARRAY_SIZE(vfs->dma); i++) {
		err = pm_runtime_resume_and_get(vfs->dma[i]->device->dev);
		if (err)
			goto err_dma;
	}

	err = clk_prepare_enable(vfs->pclk);
	if (err)
		goto err_dma;

	err = clk_prepare_enable(vfs->sclk);
	if (err)
		goto err_pclk;

	err = vfs61xx_set_rate(vfs);
	if (!err)
		err = pinctrl_select_state(vfs->pinctrl, vfs->state_on);
	if (err)
		goto err_sclk;

	gpiod_set_value_cansleep(vfs->cs, 1);
	/* Sleep stops the clocks, which the secure world does not know */
	pm_stay_awake(vfs->dev);
	vfs->bus_on = true;

	return 0;

err_sclk:
	clk_disable_unprepare(vfs->sclk);
err_pclk:
	clk_disable_unprepare(vfs->pclk);
err_dma:
	vfs61xx_put_dma(vfs, i);

	return err;
}

static void vfs61xx_bus_off(struct vfs61xx *vfs)
{
	if (!vfs->bus_on)
		return;

	gpiod_set_value_cansleep(vfs->cs, 0);
	pinctrl_select_state(vfs->pinctrl, vfs->state_off);
	clk_disable_unprepare(vfs->sclk);
	clk_disable_unprepare(vfs->pclk);
	vfs61xx_put_dma(vfs, ARRAY_SIZE(vfs->dma));
	vfs->bus_on = false;
	pm_relax(vfs->dev);
}

static void vfs61xx_power_on(struct vfs61xx *vfs)
{
	if (vfs->powered)
		return;

	gpiod_set_value_cansleep(vfs->vdd1v8, 1);
	fsleep(1000);
	gpiod_set_value_cansleep(vfs->vdd3v3, 1);
	vfs->powered = true;
}

/* The bus goes first: its lines would feed a sensor without power */
static void vfs61xx_power_off(struct vfs61xx *vfs)
{
	vfs61xx_arm_drdy(vfs, false);
	vfs61xx_bus_off(vfs);

	if (!vfs->powered)
		return;

	gpiod_set_value_cansleep(vfs->vdd3v3, 0);
	fsleep(1000);
	gpiod_set_value_cansleep(vfs->vdd1v8, 0);
	gpiod_set_value_cansleep(vfs->sleep, 0);
	vfs->powered = false;
}

static void vfs61xx_reset(struct vfs61xx *vfs)
{
	if (gpiod_get_value_cansleep(vfs->sleep)) {
		gpiod_set_value_cansleep(vfs->sleep, 0);
		fsleep(3000);
	}

	gpiod_set_value_cansleep(vfs->sleep, 1);
	fsleep(1000);
	gpiod_set_value_cansleep(vfs->sleep, 0);
	fsleep(5000);
}

static int vfs61xx_set_clk(struct vfs61xx *vfs, unsigned int khz)
{
	switch (khz) {
	case VFS_CLK_RUNNING:
		vfs->khz = VFS_MAX_BAUD_KHZ;
		break;
	case VFS_CLK_SLOW:
		vfs->khz = VFS_SLOW_BAUD_KHZ;
		break;
	default:
		vfs->khz = min(khz, VFS_MAX_BAUD_KHZ);
	}

	return vfs->bus_on ? vfs61xx_set_rate(vfs) : 0;
}

static long vfs61xx_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg)
{
	struct vfs61xx *vfs = file->private_data;
	u32 __user *uarg = (u32 __user *)arg;
	unsigned int value = 0;

	if (_IOC_DIR(cmd) == _IOC_WRITE && get_user(value, uarg))
		return -EFAULT;

	guard(mutex)(&vfs->lock);

	switch (cmd) {
	case VFSSPI_IOCTL_POWER_ON:
		vfs61xx_power_on(vfs);
		return 0;
	case VFSSPI_IOCTL_POWER_OFF:
		vfs61xx_power_off(vfs);
		return 0;
	case VFSSPI_IOCTL_DEVICE_RESET:
		vfs61xx_reset(vfs);
		return 0;
	case VFSSPI_IOCTL_DEVICE_SUSPEND:
		gpiod_set_value_cansleep(vfs->sleep, 1);
		return 0;
	case VFSSPI_IOCTL_SET_CLK:
		return vfs61xx_set_clk(vfs, value);
	case VFSSPI_IOCTL_SET_DRDY_INT:
		vfs61xx_arm_drdy(vfs, value);
		return 0;
	case VFSSPI_IOCTL_SET_SPI_CONFIGURATION:
		return vfs61xx_bus_on(vfs);
	case VFSSPI_IOCTL_RESET_SPI_CONFIGURATION:
	case VFSSPI_IOCTL_DISABLE_SPI_CLOCK:
		vfs61xx_bus_off(vfs);
		return 0;
	default:
		return -ENOTTY;
	}
}

/* Returns one word for each data-ready event */
static ssize_t vfs61xx_read(struct file *file, char __user *to, size_t size,
			    loff_t *ppos)
{
	struct vfs61xx *vfs = file->private_data;
	u32 event = 1;
	int err;

	if (size < sizeof(event))
		return -EINVAL;

	spin_lock_irq(&vfs->drdy_lock);
	if (file->f_flags & O_NONBLOCK)
		err = vfs->drdy_event ? 0 : -EAGAIN;
	else
		err = wait_event_interruptible_lock_irq(vfs->drdy_wait,
							vfs->drdy_event,
							vfs->drdy_lock);
	if (!err)
		vfs->drdy_event = false;
	spin_unlock_irq(&vfs->drdy_lock);

	if (err)
		return err;

	return put_user(event, (u32 __user *)to) ?: sizeof(event);
}

static __poll_t vfs61xx_poll(struct file *file, poll_table *table)
{
	struct vfs61xx *vfs = file->private_data;

	poll_wait(file, &vfs->drdy_wait, table);
	guard(spinlock_irqsave)(&vfs->drdy_lock);

	return vfs->drdy_event ? EPOLLIN | EPOLLRDNORM : 0;
}

static int vfs61xx_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct vfs61xx *vfs = file->private_data;

	vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);

	return vm_iomap_memory(vma, vfs->buffer->base, vfs->buffer->size);
}

static int vfs61xx_open(struct inode *inode, struct file *file)
{
	struct vfs61xx *vfs = container_of(file->private_data, struct vfs61xx,
					   misc);

	if (test_and_set_bit(0, &vfs->in_use))
		return -EBUSY;

	file->private_data = vfs;

	return 0;
}

static int vfs61xx_release(struct inode *inode, struct file *file)
{
	struct vfs61xx *vfs = file->private_data;

	scoped_guard(mutex, &vfs->lock)
		vfs61xx_power_off(vfs);
	clear_bit(0, &vfs->in_use);

	return 0;
}

static const struct file_operations vfs61xx_fops = {
	.owner = THIS_MODULE,
	.open = vfs61xx_open,
	.release = vfs61xx_release,
	.read = vfs61xx_read,
	.poll = vfs61xx_poll,
	.mmap = vfs61xx_mmap,
	.unlocked_ioctl = vfs61xx_ioctl,
};

static int vfs61xx_get_gpios(struct vfs61xx *vfs)
{
	const struct {
		struct gpio_desc **desc;
		const char *name;
	} outputs[] = {
		{ &vfs->vdd1v8, "vdd1v8" },
		{ &vfs->vdd3v3, "vdd3v3" },
		{ &vfs->sleep, "sleep" },
		{ &vfs->cs, "cs" },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(outputs); i++) {
		*outputs[i].desc = devm_gpiod_get(vfs->dev, outputs[i].name,
						  GPIOD_OUT_LOW);
		if (IS_ERR(*outputs[i].desc))
			return dev_err_probe(vfs->dev,
					     PTR_ERR(*outputs[i].desc),
					     "no %s GPIO\n", outputs[i].name);
	}

	vfs->drdy = devm_gpiod_get(vfs->dev, "data-ready", GPIOD_IN);
	if (IS_ERR(vfs->drdy))
		return dev_err_probe(vfs->dev, PTR_ERR(vfs->drdy), "no drdy GPIO\n");

	vfs->drdy_irq = gpiod_to_irq(vfs->drdy);

	return min(vfs->drdy_irq, 0);
}

static int vfs61xx_get_bus(struct vfs61xx *vfs)
{
	static const char * const dma_names[] = { "tx", "rx" };
	int i;

	vfs->pclk = devm_clk_get(vfs->dev, "spi");
	if (IS_ERR(vfs->pclk))
		return PTR_ERR(vfs->pclk);

	vfs->sclk = devm_clk_get(vfs->dev, "spi_busclk0");
	if (IS_ERR(vfs->sclk))
		return PTR_ERR(vfs->sclk);

	for (i = 0; i < ARRAY_SIZE(vfs->dma); i++) {
		vfs->dma[i] = devm_dma_request_chan(vfs->dev, dma_names[i]);
		if (IS_ERR(vfs->dma[i]))
			return PTR_ERR(vfs->dma[i]);
	}

	vfs->pinctrl = devm_pinctrl_get(vfs->dev);
	if (IS_ERR(vfs->pinctrl))
		return PTR_ERR(vfs->pinctrl);

	vfs->state_on = pinctrl_lookup_state(vfs->pinctrl, "active");
	if (IS_ERR(vfs->state_on))
		return PTR_ERR(vfs->state_on);

	vfs->state_off = pinctrl_lookup_state(vfs->pinctrl, "idle");
	if (IS_ERR(vfs->state_off))
		return PTR_ERR(vfs->state_off);

	return pinctrl_select_state(vfs->pinctrl, vfs->state_off);
}

/* Where the secure world finds the buffer that mmap() maps */
static ssize_t dma_address_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct miscdevice *misc = dev_get_drvdata(dev);
	struct vfs61xx *vfs = container_of(misc, struct vfs61xx, misc);

	return sysfs_emit(buf, "%pa\n", &vfs->buffer->base);
}
static DEVICE_ATTR_ADMIN_RO(dma_address);

static struct attribute *vfs61xx_attrs[] = {
	&dev_attr_dma_address.attr,
	NULL
};
ATTRIBUTE_GROUPS(vfs61xx);

static int vfs61xx_get_buffer(struct vfs61xx *vfs)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(vfs->dev->of_node, "memory-region", 0);

	vfs->buffer = np ? of_reserved_mem_lookup(np) : NULL;

	return vfs->buffer ? 0 : -EINVAL;
}

static int vfs61xx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vfs61xx *vfs;
	int err;

	vfs = devm_kzalloc(dev, sizeof(*vfs), GFP_KERNEL);
	if (!vfs)
		return -ENOMEM;

	vfs->dev = dev;
	vfs->khz = VFS_SLOW_BAUD_KHZ;
	mutex_init(&vfs->lock);
	spin_lock_init(&vfs->drdy_lock);
	init_waitqueue_head(&vfs->drdy_wait);
	platform_set_drvdata(pdev, vfs);

	err = vfs61xx_get_buffer(vfs);
	if (err)
		return dev_err_probe(dev, err, "no secure buffer\n");

	err = vfs61xx_get_gpios(vfs);
	if (err)
		return err;

	err = vfs61xx_get_bus(vfs);
	if (err)
		return dev_err_probe(dev, err, "failed to get the bus\n");

	err = devm_request_irq(dev, vfs->drdy_irq, vfs61xx_drdy,
			       IRQF_TRIGGER_FALLING | IRQF_NO_AUTOEN,
			       "vfs61xx-drdy", vfs);
	if (err)
		return err;

	err = devm_device_init_wakeup(dev);
	if (err)
		return err;

	vfs->misc.minor = MISC_DYNAMIC_MINOR;
	vfs->misc.name = "vfsspi";
	vfs->misc.fops = &vfs61xx_fops;
	vfs->misc.parent = dev;
	vfs->misc.groups = vfs61xx_groups;

	return misc_register(&vfs->misc);
}

static void vfs61xx_remove(struct platform_device *pdev)
{
	struct vfs61xx *vfs = platform_get_drvdata(pdev);

	misc_deregister(&vfs->misc);
	vfs61xx_arm_drdy(vfs, false);
	synchronize_irq(vfs->drdy_irq);
	guard(mutex)(&vfs->lock);
	vfs61xx_power_off(vfs);
}

static int vfs61xx_suspend(struct device *dev)
{
	struct vfs61xx *vfs = dev_get_drvdata(dev);

	guard(mutex)(&vfs->lock);
	return vfs->bus_on ? -EBUSY : 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vfs61xx_pm_ops, vfs61xx_suspend, NULL);

static const struct of_device_id vfs61xx_of_match[] = {
	{ .compatible = "validity,vfs61xx" },
	{ }
};
MODULE_DEVICE_TABLE(of, vfs61xx_of_match);

static struct platform_driver vfs61xx_driver = {
	.probe = vfs61xx_probe,
	.remove = vfs61xx_remove,
	.driver = {
		.name = "vfs61xx",
		.of_match_table = vfs61xx_of_match,
		.pm = pm_sleep_ptr(&vfs61xx_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(vfs61xx_driver);

MODULE_DESCRIPTION("Validity VFS61xx fingerprint sensor on a secure bus");
MODULE_LICENSE("GPL");
