/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_USB_EHCI_EXYNOS_H
#define __LINUX_USB_EHCI_EXYNOS_H

#include <linux/types.h>

struct device;

int exynos_ehci_power(struct device *dev, bool on);

#endif /* __LINUX_USB_EHCI_EXYNOS_H */
