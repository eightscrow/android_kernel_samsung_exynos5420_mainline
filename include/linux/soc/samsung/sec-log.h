/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_SOC_SAMSUNG_SEC_LOG_H
#define __LINUX_SOC_SAMSUNG_SEC_LOG_H

#include <linux/ioport.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/sizes.h>

/*
 * Physical address of the bytes nobody uses in front of the sec_log header.
 * The reserved area starts a page before the log and the header is in the last
 * 8 bytes of that page. The bytes survive a watchdog reset. Returns 0 on a
 * board without the area.
 */
static inline phys_addr_t sec_log_scratch(size_t *len)
{
	struct device_node *rmem = of_find_node_by_path("/reserved-memory");
	struct device_node *np = of_get_child_by_name(rmem, "sec-log");
	struct resource res;
	int ret = np ? of_address_to_resource(np, 0, &res) : -ENODEV;

	of_node_put(np);
	of_node_put(rmem);
	if (ret)
		return 0;
	*len = SZ_4K - 8;
	return res.start;
}

#endif
