/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Interface between the Exynos System MMU driver and its master devices
 */

#ifndef __LINUX_SOC_SAMSUNG_EXYNOS_SYSMMU_H
#define __LINUX_SOC_SAMSUNG_EXYNOS_SYSMMU_H

#include <linux/types.h>

struct device;

struct exynos_sysmmu_stream {
	dma_addr_t start;
	size_t size;
};

#ifdef CONFIG_EXYNOS_IOMMU
int exynos_sysmmu_set_streams(struct device *master, unsigned int index,
			      const struct exynos_sysmmu_stream *streams,
			      unsigned int num);
#else
static inline int
exynos_sysmmu_set_streams(struct device *master, unsigned int index,
			  const struct exynos_sysmmu_stream *streams,
			  unsigned int num)
{
	return 0;
}
#endif

#endif /* __LINUX_SOC_SAMSUNG_EXYNOS_SYSMMU_H */
