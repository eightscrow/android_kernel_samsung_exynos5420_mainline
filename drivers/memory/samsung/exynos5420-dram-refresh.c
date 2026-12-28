// SPDX-License-Identifier: GPL-2.0
/*
 * Memory refresh rate of the Exynos5420 against the chip temperature
 *
 * The memory sits on top of the SoC and needs twice the refresh rate when it
 * is hot. The controllers do not follow the temperature by themselves.
 */

#include <linux/err.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/thermal.h>

#define DREX_COUNT	2

/* TIMINGAREF: average time between two refresh commands, in 12 MHz cycles */
#define AREF_NORMAL	0x2e
#define AREF_HOT	0x17

struct dram_refresh {
	void __iomem *aref[DREX_COUNT];
	unsigned long state;
};

static void dram_refresh_set(struct dram_refresh *refresh, unsigned long state)
{
	int i;

	for (i = 0; i < DREX_COUNT; i++)
		writel(state ? AREF_HOT : AREF_NORMAL, refresh->aref[i]);
	refresh->state = state;
}

static int dram_refresh_get_max_state(struct thermal_cooling_device *cdev,
				      unsigned long *state)
{
	*state = 1;
	return 0;
}

static int dram_refresh_get_cur_state(struct thermal_cooling_device *cdev,
				      unsigned long *state)
{
	struct dram_refresh *refresh = cdev->devdata;

	*state = refresh->state;
	return 0;
}

static int dram_refresh_set_cur_state(struct thermal_cooling_device *cdev,
				      unsigned long state)
{
	struct dram_refresh *refresh = cdev->devdata;

	if (state > 1)
		return -EINVAL;

	if (state != refresh->state)
		dram_refresh_set(refresh, state);

	return 0;
}

static const struct thermal_cooling_device_ops dram_refresh_ops = {
	.get_max_state = dram_refresh_get_max_state,
	.get_cur_state = dram_refresh_get_cur_state,
	.set_cur_state = dram_refresh_set_cur_state,
};

static int dram_refresh_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_cooling_device *cdev;
	struct dram_refresh *refresh;
	struct resource *res;
	int i;

	refresh = devm_kzalloc(dev, sizeof(*refresh), GFP_KERNEL);
	if (!refresh)
		return -ENOMEM;

	for (i = 0; i < DREX_COUNT; i++) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, i);
		if (!res)
			return -EINVAL;

		/* No request: the display driver owns the controller's page */
		refresh->aref[i] = devm_ioremap(dev, res->start,
						resource_size(res));
		if (!refresh->aref[i])
			return -ENOMEM;
	}

	dev_dbg(dev, "initial DREX TIMINGAREF registers: %#x %#x\n",
		readl(refresh->aref[0]), readl(refresh->aref[1]));

	/* Hot until the thermal zones have been read */
	dram_refresh_set(refresh, 1);
	platform_set_drvdata(pdev, refresh);

	cdev = devm_thermal_of_cooling_device_register(dev, dev->of_node,
						       "dram-refresh", refresh,
						       &dram_refresh_ops);
	return PTR_ERR_OR_ZERO(cdev);
}

/* The boot loader sets its own value when it wakes the memory */
static int dram_refresh_resume(struct device *dev)
{
	struct dram_refresh *refresh = dev_get_drvdata(dev);

	dram_refresh_set(refresh, refresh->state);
	return 0;
}

static DEFINE_NOIRQ_DEV_PM_OPS(dram_refresh_pm_ops, NULL, dram_refresh_resume);

static const struct of_device_id dram_refresh_of_match[] = {
	{ .compatible = "samsung,exynos5420-dram-refresh" },
	{ }
};

static struct platform_driver dram_refresh_driver = {
	.probe = dram_refresh_probe,
	.driver = {
		.name = "exynos5420-dram-refresh",
		.of_match_table = dram_refresh_of_match,
		.pm = pm_sleep_ptr(&dram_refresh_pm_ops),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(dram_refresh_driver);
