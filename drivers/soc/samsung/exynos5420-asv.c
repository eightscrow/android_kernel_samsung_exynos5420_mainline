// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos 5420 SoC Adaptive Supply Voltage support
 *
 * Copyright (c) 2012 Samsung Electronics Co., Ltd.
 *	      http://www.samsung.com/
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/err.h>
#include <linux/mfd/syscon.h>
#include <linux/printk.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/exynos-chipid.h>
#include <linux/syscore_ops.h>

#include "exynos-asv.h"
#include "exynos5422-asv.h"

#define ASV_GROUPS_NUM		15
#define ASV_BASE_VOLT		1000000
#define ASV_COLD_OFFSET		37500
#define ASV_COLD_LIMIT		1250000

/* Read margin of the memories in the chip, for low voltages */
#define SYSREG_EMA_CON0		0x400
#define SYSREG_EMA_CON1		0x404
#define EMA_CON0_MASK		GENMASK(23, 21)
#define EMA_CON1_MASK		GENMASK(20, 9)
#define EMA_CON1_FIELD(v, s)	((v) << (s))
#define EMA_LOW_VOLT		5

/* PKG_ID */
#define EXYNOS5420_USESG	BIT(3)
#define EXYNOS5420_SG_A		GENMASK(20, 17)
#define EXYNOS5420_SG_B		GENMASK(22, 21)
#define EXYNOS5420_SG_BSIGN	BIT(23)

/* AUX_INFO: extra voltage in steps of 25 mV, above and below ASV_BASE_VOLT */
#define EXYNOS5420_ARM_UP	GENMASK(9, 8)
#define EXYNOS5420_ARM_DN	GENMASK(11, 10)
#define EXYNOS5420_KFC_UP	GENMASK(13, 12)
#define EXYNOS5420_KFC_DN	GENMASK(15, 14)

/* Frequency in MHz, then the voltage in uV for each speed group */
static const u32 asv_arm_table[][ASV_GROUPS_NUM + 1] = {
	{ 2100,
	  1362500, 1362500, 1362500, 1337500, 1325000, 1312500, 1300000,
	  1287500, 1275000, 1262500, 1250000, 1237500, 1225000, 1212500,
	  1212500 },
	{ 2000,
	  1350000, 1337500, 1312500, 1287500, 1275000, 1262500, 1250000,
	  1237500, 1225000, 1212500, 1200000, 1187500, 1175000, 1162500,
	  1162500 },
	{ 1900,
	  1300000, 1287500, 1262500, 1237500, 1225000, 1212500, 1200000,
	  1187500, 1175000, 1162500, 1150000, 1137500, 1125000, 1112500,
	  1112500 },
	{ 1800,
	  1225000, 1212500, 1200000, 1187500, 1175000, 1162500, 1150000,
	  1137500, 1125000, 1112500, 1100000, 1087500, 1075000, 1062500,
	  1062500 },
	{ 1700,
	  1187500, 1175000, 1162500, 1150000, 1137500, 1125000, 1112500,
	  1100000, 1087500, 1075000, 1062500, 1050000, 1037500, 1025000,
	  1025000 },
	{ 1600,
	  1150000, 1137500, 1125000, 1112500, 1100000, 1087500, 1075000,
	  1062500, 1050000, 1037500, 1025000, 1012500, 1000000, 987500,
	  987500 },
	{ 1500,
	  1112500, 1100000, 1087500, 1075000, 1062500, 1050000, 1037500,
	  1025000, 1012500, 1000000, 987500, 975000, 962500, 950000,
	  950000 },
	{ 1400,
	  1087500, 1075000, 1062500, 1050000, 1037500, 1025000, 1012500,
	  1000000, 987500, 975000, 962500, 950000, 937500, 925000,
	  925000 },
	{ 1300,
	  1062500, 1050000, 1037500, 1025000, 1012500, 1000000, 987500,
	  975000, 962500, 950000, 937500, 925000, 912500, 900000,
	  900000 },
	{ 1200,
	  1037500, 1025000, 1012500, 1000000, 987500, 975000, 962500,
	  950000, 937500, 925000, 912500, 900000, 900000, 900000,
	  900000 },
	{ 1100,
	  1012500, 1000000, 987500, 975000, 962500, 950000, 937500,
	  925000, 912500, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 1000,
	  987500, 975000, 962500, 950000, 937500, 925000, 912500,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 900,
	  962500, 950000, 937500, 925000, 912500, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 800,
	  937500, 925000, 912500, 900000, 900000, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 700,
	  912500, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 600,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 500,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 400,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 300,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 200,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
};

static const u32 asv_kfc_table[][ASV_GROUPS_NUM + 1] = {
	{ 1300,
	  1250000, 1237500, 1225000, 1212500, 1212500, 1200000, 1187500,
	  1175000, 1162500, 1150000, 1137500, 1125000, 1112500, 1100000,
	  1100000 },
	{ 1200,
	  1187500, 1175000, 1162500, 1150000, 1150000, 1137500, 1125000,
	  1112500, 1100000, 1087500, 1075000, 1062500, 1050000, 1050000,
	  1050000 },
	{ 1100,
	  1137500, 1125000, 1112500, 1100000, 1100000, 1087500, 1075000,
	  1062500, 1050000, 1037500, 1025000, 1012500, 1000000, 1000000,
	  1000000 },
	{ 1000,
	  1087500, 1075000, 1062500, 1050000, 1050000, 1037500, 1025000,
	  1012500, 1000000, 987500, 975000, 962500, 950000, 950000,
	  950000 },
	{ 900,
	  1050000, 1037500, 1025000, 1012500, 1012500, 1000000, 987500,
	  975000, 962500, 950000, 937500, 925000, 912500, 912500,
	  912500 },
	{ 800,
	  1012500, 1000000, 987500, 975000, 975000, 962500, 950000,
	  937500, 925000, 912500, 900000, 900000, 900000, 900000,
	  900000 },
	{ 700,
	  975000, 962500, 950000, 937500, 937500, 925000, 912500,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 600,
	  937500, 925000, 912500, 900000, 900000, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 500,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 400,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 300,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
	{ 200,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000, 900000, 900000, 900000, 900000, 900000, 900000,
	  900000 },
};

static int exynos5420_asv_opp_get_voltage(const struct exynos_asv_subsys *subsys,
					  int level, unsigned int volt)
{
	unsigned int asv_volt;

	asv_volt = exynos_asv_opp_get_voltage(subsys, level,
					      subsys->asv->group);
	if (asv_volt > subsys->base_volt)
		return asv_volt + subsys->offset_volt_h;

	return asv_volt + subsys->offset_volt_l;
}

/* The boot loader leaves 3 in every field */
static int exynos5420_set_sram_timing(struct regmap *sysreg)
{
	int ret;

	ret = regmap_update_bits(sysreg, SYSREG_EMA_CON0, EMA_CON0_MASK,
				 FIELD_PREP(EMA_CON0_MASK, EMA_LOW_VOLT));
	if (ret)
		return ret;

	return regmap_update_bits(sysreg, SYSREG_EMA_CON1, EMA_CON1_MASK,
				  EMA_CON1_FIELD(EMA_LOW_VOLT, 9) |
				  EMA_CON1_FIELD(EMA_LOW_VOLT, 12) |
				  EMA_CON1_FIELD(EMA_LOW_VOLT, 15) |
				  EMA_CON1_FIELD(EMA_LOW_VOLT, 18));
}

/* System sleep resets the timing: set it before the other CPUs start */
static void exynos5420_sram_timing_resume(void *data)
{
	if (exynos5420_set_sram_timing(data))
		pr_err("exynos5420-asv: no SRAM timing after sleep\n");
}

static const struct syscore_ops exynos5420_sram_timing_ops = {
	.resume = exynos5420_sram_timing_resume,
};

static struct syscore exynos5420_sram_timing_syscore = {
	.ops = &exynos5420_sram_timing_ops,
};

static int exynos5420_sram_timing_init(void)
{
	struct syscore *syscore = &exynos5420_sram_timing_syscore;
	struct regmap *sysreg;
	int ret;

	sysreg = syscon_regmap_lookup_by_compatible("samsung,exynos5-sysreg");
	if (IS_ERR(sysreg))
		return PTR_ERR(sysreg);

	ret = exynos5420_set_sram_timing(sysreg);
	if (ret)
		return ret;

	/* The probe can run more than once */
	if (!syscore->data) {
		syscore->data = sysreg;
		register_syscore(syscore);
	}

	return 0;
}

int exynos5420_asv_init(struct exynos_asv *asv)
{
	struct exynos_asv_subsys *subsys;
	unsigned int pkg_id, aux, sga, sgb;
	int ret;

	ret = exynos5420_sram_timing_init();
	if (ret)
		return ret;

	regmap_read(asv->chipid_regmap, EXYNOS_CHIPID_REG_PKG_ID, &pkg_id);
	regmap_read(asv->chipid_regmap, EXYNOS_CHIPID_REG_AUX_INFO, &aux);

	asv->use_sg = pkg_id & EXYNOS5420_USESG;
	if (asv->use_sg) {
		sga = FIELD_GET(EXYNOS5420_SG_A, pkg_id);
		sgb = FIELD_GET(EXYNOS5420_SG_B, pkg_id);
		asv->group = pkg_id & EXYNOS5420_SG_BSIGN ? sga + sgb :
							    sga - sgb;
	}

	/* Group 0 has the highest voltages */
	if (!asv->use_sg || asv->group >= ASV_GROUPS_NUM)
		asv->group = 0;

	subsys = &asv->subsys[EXYNOS_ASV_SUBSYS_ID_ARM];
	subsys->cpu_dt_compat = "arm,cortex-a15";
	subsys->table.num_rows = ARRAY_SIZE(asv_arm_table);
	subsys->table.num_cols = ASV_GROUPS_NUM + 1;
	subsys->table.buf = (u32 *)asv_arm_table;
	subsys->base_volt = ASV_BASE_VOLT;
	subsys->offset_volt_h = FIELD_GET(EXYNOS5420_ARM_UP, aux) * 25000;
	subsys->offset_volt_l = FIELD_GET(EXYNOS5420_ARM_DN, aux) * 25000;

	subsys = &asv->subsys[EXYNOS_ASV_SUBSYS_ID_KFC];
	subsys->cpu_dt_compat = "arm,cortex-a7";
	subsys->table.num_rows = ARRAY_SIZE(asv_kfc_table);
	subsys->table.num_cols = ASV_GROUPS_NUM + 1;
	subsys->table.buf = (u32 *)asv_kfc_table;
	subsys->base_volt = ASV_BASE_VOLT;
	subsys->offset_volt_h = FIELD_GET(EXYNOS5420_KFC_UP, aux) * 25000;
	subsys->offset_volt_l = FIELD_GET(EXYNOS5420_KFC_DN, aux) * 25000;

	asv->cold_offset = ASV_COLD_OFFSET;
	asv->cold_limit = ASV_COLD_LIMIT;
	asv->opp_get_voltage = exynos5420_asv_opp_get_voltage;

	return 0;
}
