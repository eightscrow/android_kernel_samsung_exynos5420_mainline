// SPDX-License-Identifier: GPL-2.0+
//
// max77693_charger.c - Battery charger driver for the Maxim 77693
//
// Copyright (C) 2014 Samsung Electronics
// Krzysztof Kozlowski <krzk@kernel.org>

#include <linux/devm-helpers.h>
#include <linux/extcon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <linux/mfd/max77693.h>
#include <linux/mfd/max77693-common.h>
#include <linux/mfd/max77693-private.h>

#define MAX77693_CHARGER_NAME				"max77693-charger"
#define MAX77693_TEMP_POLL_MS				10000
/* a register write that failed, usually from a busy I2C bus */
#define MAX77693_RETRY_MS				1000
#define MAX77693_MAX_RETRIES				5
/* what every source and the battery take without a known temperature */
#define MAX77693_FALLBACK_INPUT_UA			500000U
#define MAX77693_FALLBACK_CHARGE_UA			480000U
/* full from a computer takes up to three periods of ten hours */
#define MAX77693_MAX_RESTARTS				3
#define MAX77693_SWELLING_FLOAT_UV			4200000
#define MAX77693_SWELLING_HIGH_RECHG_UV			4150000
#define MAX77693_SWELLING_LOW_RECHG_UV			4050000
/* Restart threshold of the charger, below the float voltage */
#define MAX77693_RESTART_DROP_UV			100000

/* Battery temperatures in 0.1 C that limit the charge, and that end the limit */
#define MAX77693_OVERHEAT_STOP				550
#define MAX77693_OVERHEAT_RESUME			500
#define MAX77693_COLD_STOP				(-50)
#define MAX77693_COLD_RESUME				0
#define MAX77693_SWELLING_HIGH_START			450
#define MAX77693_SWELLING_HIGH_END			400
#define MAX77693_SWELLING_LOW_START			100
#define MAX77693_SWELLING_LOW_END			150

enum max77693_temp_state {
	MAX77693_TEMP_NORMAL = 0,
	MAX77693_TEMP_SWELLING_STOP,
	MAX77693_TEMP_SWELLING_RECHG,
	MAX77693_TEMP_OVERHEAT,
	MAX77693_TEMP_COLD,
};

static const char *max77693_temp_state_name(enum max77693_temp_state state)
{
	switch (state) {
	case MAX77693_TEMP_NORMAL:
		return "normal";
	case MAX77693_TEMP_SWELLING_STOP:
		return "swelling-stop";
	case MAX77693_TEMP_SWELLING_RECHG:
		return "swelling-recharge";
	case MAX77693_TEMP_OVERHEAT:
		return "overheat";
	case MAX77693_TEMP_COLD:
		return "cold";
	default:
		return "unknown";
	}
}

static bool max77693_temp_allows_charging(enum max77693_temp_state state)
{
	return state == MAX77693_TEMP_NORMAL ||
	       state == MAX77693_TEMP_SWELLING_RECHG;
}
static const char *max77693_charger_model		= "MAX77693";
static const char *max77693_charger_manufacturer	= "Maxim Integrated";

struct max77693_properties {
	u32 fast_charge_current_step;
	u32 max_fast_charge_current;
	u32 input_current_step;
	int (*cv_to_reg)(u32 uvolt, unsigned int *data);
	int (*reg_to_cv)(unsigned int data, u32 *uvolt);
};

struct max77693_charger {
	struct device		*dev;
	struct max77693_dev	*max77693;
	struct power_supply	*charger;
	struct power_supply_desc psy_desc;
	const struct max77693_properties *props;

	u32 constant_volt;
	bool dt_constant_volt;
	u32 min_system_volt;
	u32 thermal_regulation_temp;
	u32 fast_charge_timer;
	u32 top_off_current;
	u32 batttery_overcurrent;
	u32 fast_charge_current;
	u32 charge_input_threshold_volt;

	u32 dcp_input_current;
	u32 cdp_input_current;
	u32 cdp_charge_current;
	u32 sdp_input_current;
	u32 sdp_charge_current;
	u32 aca_input_current;
	u32 aca_charge_current;
	u32 slow_input_current;
	u32 slow_charge_current;
	u32 fast_input_current;
	u32 fast_cable_charge_current;
	u32 current_input_limit;
	u32 cable_input_current;
	u32 cable_charge_current;
	u32 active_constant_volt;
	bool cable_charging;
	bool cable_otg;
	unsigned int retries;
	unsigned int expired_restarts;

	struct mutex lock;
	bool has_temp_supply;
	struct power_supply *temp_psy;
	struct delayed_work temp_work;
	enum max77693_temp_state temp_state;
	unsigned int temp_read_errors;
	bool temp_fallback_active;

	/* USB cable notifications */
	struct {
		struct extcon_dev *edev;
		struct notifier_block nb;
		struct work_struct work;
	} cable;
};

static int max77693_cv_to_reg(u32 uvolt, unsigned int *data)
{
	/*
	 * 0x00 - 3.650 V
	 * 0x01 - 3.675 V
	 * ...
	 * 0x1b - 4.325 V
	 * 0x1c - 4.340 V
	 * 0x1d - 4.350 V
	 * 0x1e - 4.375 V
	 * 0x1f - 4.400 V
	 */
	if (uvolt >= 3650000 && uvolt < 4340000)
		*data = (uvolt - 3650000) / 25000;
	else if (uvolt >= 4340000 && uvolt < 4350000)
		*data = 0x1c;
	else if (uvolt >= 4350000 && uvolt <= 4400000)
		*data = 0x1d + (uvolt - 4350000) / 25000;
	else
		return -EINVAL;

	return 0;
}

static int max77693_reg_to_cv(unsigned int data, u32 *uvolt)
{
	if (data <= 0x1b)
		*uvolt = 3650000 + data * 25000;
	else if (data == 0x1c)
		*uvolt = 4340000;
	else if (data <= 0x1f)
		*uvolt = 4350000 + (data - 0x1d) * 25000;
	else
		return -EINVAL;

	return 0;
}

static int max77888_cv_to_reg(u32 uvolt, unsigned int *data)
{
	/*
	 * 0x00 - 3.725 V, 25 mV steps up to 0x1f - 4.500 V.
	 * 0x13 - 4.200 V, 0x19 - 4.350 V.
	 */
	if (uvolt < 3725000 || uvolt > 4500000)
		return -EINVAL;

	*data = (uvolt - 3725000) / 25000;
	return 0;
}

static int max77888_reg_to_cv(unsigned int data, u32 *uvolt)
{
	if (data > 0x1f)
		return -EINVAL;

	*uvolt = 3725000 + data * 25000;
	return 0;
}

static const struct max77693_properties max77693_props = {
	.fast_charge_current_step = 33300,	/* 33.3mA steps */
	.max_fast_charge_current = 2100000,
	.input_current_step = 20000,		/* 20mA steps */
	.cv_to_reg = max77693_cv_to_reg,
	.reg_to_cv = max77693_reg_to_cv,
};

static const struct max77693_properties max77888_props = {
	.fast_charge_current_step = 40000,	/* 40mA steps */
	.max_fast_charge_current = 2520000,
	.input_current_step = 25000,		/* 25mA steps */
	.cv_to_reg = max77888_cv_to_reg,
	.reg_to_cv = max77888_reg_to_cv,
};

static int max77693_get_charger_state(struct regmap *regmap, int *val)
{
	int ret;
	unsigned int data;

	ret = regmap_read(regmap, MAX77693_CHG_REG_CHG_DETAILS_01, &data);
	if (ret < 0)
		return ret;

	data &= CHG_DETAILS_01_CHG_MASK;
	data >>= CHG_DETAILS_01_CHG_SHIFT;

	switch (data) {
	case MAX77693_CHARGING_PREQUALIFICATION:
	case MAX77693_CHARGING_FAST_CONST_CURRENT:
	case MAX77693_CHARGING_FAST_CONST_VOLTAGE:
	case MAX77693_CHARGING_TOP_OFF:
	/* In high temp the charging current is reduced, but still charging */
	case MAX77693_CHARGING_HIGH_TEMP:
		*val = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case MAX77693_CHARGING_DONE:
		*val = POWER_SUPPLY_STATUS_FULL;
		break;
	case MAX77693_CHARGING_TIMER_EXPIRED:
	case MAX77693_CHARGING_THERMISTOR_SUSPEND:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case MAX77693_CHARGING_OFF:
	case MAX77693_CHARGING_OVER_TEMP:
	case MAX77693_CHARGING_WATCHDOG_EXPIRED:
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		break;
	case MAX77693_CHARGING_RESERVED:
	default:
		*val = POWER_SUPPLY_STATUS_UNKNOWN;
	}

	return 0;
}

static int max77693_get_charge_type(struct regmap *regmap, int *val)
{
	int ret;
	unsigned int data;

	ret = regmap_read(regmap, MAX77693_CHG_REG_CHG_DETAILS_01, &data);
	if (ret < 0)
		return ret;

	data &= CHG_DETAILS_01_CHG_MASK;
	data >>= CHG_DETAILS_01_CHG_SHIFT;

	switch (data) {
	case MAX77693_CHARGING_PREQUALIFICATION:
	/*
	 * Top-off: trickle or fast? In top-off the current varies between
	 * 100 and 250 mA. It is higher than prequalification current.
	 */
	case MAX77693_CHARGING_TOP_OFF:
		*val = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case MAX77693_CHARGING_FAST_CONST_CURRENT:
	case MAX77693_CHARGING_FAST_CONST_VOLTAGE:
	/* In high temp the charging current is reduced, but still charging */
	case MAX77693_CHARGING_HIGH_TEMP:
		*val = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	case MAX77693_CHARGING_DONE:
	case MAX77693_CHARGING_TIMER_EXPIRED:
	case MAX77693_CHARGING_THERMISTOR_SUSPEND:
	case MAX77693_CHARGING_OFF:
	case MAX77693_CHARGING_OVER_TEMP:
	case MAX77693_CHARGING_WATCHDOG_EXPIRED:
		*val = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	case MAX77693_CHARGING_RESERVED:
	default:
		*val = POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
	}

	return 0;
}

/*
 * Supported health statuses:
 *  - POWER_SUPPLY_HEALTH_DEAD
 *  - POWER_SUPPLY_HEALTH_GOOD
 *  - POWER_SUPPLY_HEALTH_OVERVOLTAGE
 *  - POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE
 *  - POWER_SUPPLY_HEALTH_UNKNOWN
 *  - POWER_SUPPLY_HEALTH_UNSPEC_FAILURE
 */
static int max77693_get_battery_health(struct regmap *regmap, int *val)
{
	int ret;
	unsigned int data;

	ret = regmap_read(regmap, MAX77693_CHG_REG_CHG_DETAILS_01, &data);
	if (ret < 0)
		return ret;

	data &= CHG_DETAILS_01_BAT_MASK;
	data >>= CHG_DETAILS_01_BAT_SHIFT;

	switch (data) {
	case MAX77693_BATTERY_NOBAT:
		*val = POWER_SUPPLY_HEALTH_DEAD;
		break;
	case MAX77693_BATTERY_PREQUALIFICATION:
	case MAX77693_BATTERY_GOOD:
	case MAX77693_BATTERY_LOWVOLTAGE:
		*val = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case MAX77693_BATTERY_TIMER_EXPIRED:
		/*
		 * Took longer to charge than expected, charging suspended.
		 * Damaged battery?
		 */
		*val = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
		break;
	case MAX77693_BATTERY_OVERVOLTAGE:
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		break;
	case MAX77693_BATTERY_OVERCURRENT:
		*val = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
		break;
	case MAX77693_BATTERY_RESERVED:
	default:
		*val = POWER_SUPPLY_HEALTH_UNKNOWN;
		break;
	}

	return 0;
}

static int max77693_get_present(struct regmap *regmap, int *val)
{
	unsigned int data;
	int ret;

	/*
	 * Read CHG_INT_OK register. High DETBAT bit here should be
	 * equal to value 0x0 in CHG_DETAILS_01/BAT field.
	 */
	ret = regmap_read(regmap, MAX77693_CHG_REG_CHG_INT_OK, &data);
	if (ret < 0)
		return ret;

	*val = (data & CHG_INT_OK_DETBAT_MASK) ? 0 : 1;

	return 0;
}

static int max77693_get_online(struct regmap *regmap, int *val)
{
	unsigned int data;
	int ret;

	ret = regmap_read(regmap, MAX77693_CHG_REG_CHG_INT_OK, &data);
	if (ret < 0)
		return ret;

	*val = (data & CHG_INT_OK_CHGIN_MASK) ? 1 : 0;

	return 0;
}

/*
 * There are *two* current limit registers:
 * - CHGIN limit, which limits the input current from the external charger;
 * - Fast charge current limit, which limits the current going to the battery.
 */

static int max77693_get_input_current_limit(struct max77693_charger *chg, int *val)
{
	unsigned int data;
	int ret;

	ret = regmap_read(chg->max77693->regmap, MAX77693_CHG_REG_CHG_CNFG_09, &data);
	if (ret < 0)
		return ret;

	data &= CHG_CNFG_09_CHGIN_ILIM_MASK;
	data >>= CHG_CNFG_09_CHGIN_ILIM_SHIFT;

	if (data <= 0x03)
		/* The first four values (0x00..0x03) are 60mA */
		*val = 60000;
	else
		*val = data * chg->props->input_current_step;

	return 0;
}

static int max77693_get_fast_charge_current(struct max77693_charger *chg, int *val)
{
	unsigned int data;
	int ret;

	ret = regmap_read(chg->max77693->regmap, MAX77693_CHG_REG_CHG_CNFG_02, &data);
	if (ret < 0)
		return ret;

	data &= CHG_CNFG_02_CC_MASK;
	data >>= CHG_CNFG_02_CC_SHIFT;

	*val = data * chg->props->fast_charge_current_step;

	return 0;
}

static int max77693_get_constant_volt(struct max77693_charger *chg, int *val)
{
	unsigned int data;
	u32 uvolt;
	int ret;

	ret = regmap_read(chg->max77693->regmap, MAX77693_CHG_REG_CHG_CNFG_04, &data);
	if (ret < 0)
		return ret;

	data &= CHG_CNFG_04_CHGCVPRM_MASK;
	data >>= CHG_CNFG_04_CHGCVPRM_SHIFT;

	ret = chg->props->reg_to_cv(data, &uvolt);
	if (ret)
		return ret;

	*val = uvolt;
	return 0;
}

static enum power_supply_property max77693_charger_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static int max77693_charger_get_property(struct power_supply *psy,
			    enum power_supply_property psp,
			    union power_supply_propval *val)
{
	struct max77693_charger *chg = power_supply_get_drvdata(psy);
	struct regmap *regmap = chg->max77693->regmap;
	int ret = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (chg->cable_charging &&
		    !max77693_temp_allows_charging(chg->temp_state))
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else
			ret = max77693_get_charger_state(regmap, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = max77693_get_charge_type(regmap, &val->intval);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		if (chg->temp_state == MAX77693_TEMP_OVERHEAT)
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (chg->temp_state == MAX77693_TEMP_COLD)
			val->intval = POWER_SUPPLY_HEALTH_COLD;
		else
			ret = max77693_get_battery_health(regmap, &val->intval);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		ret = max77693_get_present(regmap, &val->intval);
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		ret = max77693_get_online(regmap, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		/* what the cable allows, not what is drawn now */
		val->intval = chg->cable_charging ? chg->cable_input_current : 0;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = max77693_get_input_current_limit(chg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = max77693_get_fast_charge_current(chg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = max77693_get_constant_volt(chg, &val->intval);
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = max77693_charger_model;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = max77693_charger_manufacturer;
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static const struct power_supply_desc max77693_charger_desc = {
	.name		= MAX77693_CHARGER_NAME,
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= max77693_charger_props,
	.num_properties	= ARRAY_SIZE(max77693_charger_props),
	.get_property	= max77693_charger_get_property,
};

static ssize_t device_attr_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count,
		int (*fn)(struct max77693_charger *, unsigned long))
{
	struct max77693_charger *chg = dev_get_drvdata(dev);
	unsigned long val;
	int ret;

	ret = kstrtoul(buf, 10, &val);
	if (ret)
		return ret;

	ret = fn(chg, val);
	if (ret)
		return ret;

	return count;
}

static ssize_t fast_charge_timer_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct max77693_charger *chg = dev_get_drvdata(dev);
	unsigned int data, val;
	int ret;

	ret = regmap_read(chg->max77693->regmap, MAX77693_CHG_REG_CHG_CNFG_01,
			&data);
	if (ret < 0)
		return ret;

	data &= CHG_CNFG_01_FCHGTIME_MASK;
	data >>= CHG_CNFG_01_FCHGTIME_SHIFT;
	switch (data) {
	case 0x1 ... 0x7:
		/* Starting from 4 hours, step by 2 hours */
		val = 4 + (data - 1) * 2;
		break;
	case 0x0:
	default:
		val = 0;
		break;
	}

	return sysfs_emit(buf, "%u\n", val);
}

static int max77693_set_fast_charge_timer(struct max77693_charger *chg,
		unsigned long hours)
{
	unsigned int data;

	/*
	 * 0x00 - disable
	 * 0x01 - 4h
	 * 0x02 - 6h
	 * ...
	 * 0x07 - 16h
	 * Round down odd values.
	 */
	switch (hours) {
	case 4 ... 16:
		data = (hours - 4) / 2 + 1;
		break;
	case 0:
		/* Disable */
		data = 0;
		break;
	default:
		return -EINVAL;
	}
	data <<= CHG_CNFG_01_FCHGTIME_SHIFT;

	return regmap_update_bits(chg->max77693->regmap,
			MAX77693_CHG_REG_CHG_CNFG_01,
			CHG_CNFG_01_FCHGTIME_MASK, data);
}

static ssize_t fast_charge_timer_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	return device_attr_store(dev, attr, buf, count,
			max77693_set_fast_charge_timer);
}

static ssize_t top_off_threshold_current_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct max77693_charger *chg = dev_get_drvdata(dev);
	unsigned int data, val;
	int ret;

	ret = regmap_read(chg->max77693->regmap, MAX77693_CHG_REG_CHG_CNFG_03,
			&data);
	if (ret < 0)
		return ret;

	data &= CHG_CNFG_03_TOITH_MASK;
	data >>= CHG_CNFG_03_TOITH_SHIFT;

	if (data <= 0x04)
		val = 100000 + data * 25000;
	else
		val = data * 50000;

	return sysfs_emit(buf, "%u\n", val);
}

static int max77693_set_top_off_threshold_current(struct max77693_charger *chg,
		unsigned long uamp)
{
	unsigned int data;

	if (uamp < 100000 || uamp > 350000)
		return -EINVAL;

	if (uamp <= 200000)
		data = (uamp - 100000) / 25000;
	else
		/* (200000, 350000> */
		data = uamp / 50000;

	data <<= CHG_CNFG_03_TOITH_SHIFT;

	return regmap_update_bits(chg->max77693->regmap,
			MAX77693_CHG_REG_CHG_CNFG_03,
			CHG_CNFG_03_TOITH_MASK, data);
}

static ssize_t top_off_threshold_current_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	return device_attr_store(dev, attr, buf, count,
			max77693_set_top_off_threshold_current);
}

static ssize_t top_off_timer_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct max77693_charger *chg = dev_get_drvdata(dev);
	unsigned int data, val;
	int ret;

	ret = regmap_read(chg->max77693->regmap, MAX77693_CHG_REG_CHG_CNFG_03,
			&data);
	if (ret < 0)
		return ret;

	data &= CHG_CNFG_03_TOTIME_MASK;
	data >>= CHG_CNFG_03_TOTIME_SHIFT;

	val = data * 10;

	return sysfs_emit(buf, "%u\n", val);
}

static int max77693_set_top_off_timer(struct max77693_charger *chg,
		unsigned long minutes)
{
	unsigned int data;

	if (minutes > 70)
		return -EINVAL;

	data = minutes / 10;
	data <<= CHG_CNFG_03_TOTIME_SHIFT;

	return regmap_update_bits(chg->max77693->regmap,
			MAX77693_CHG_REG_CHG_CNFG_03,
			CHG_CNFG_03_TOTIME_MASK, data);
}

static ssize_t top_off_timer_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	return device_attr_store(dev, attr, buf, count,
			max77693_set_top_off_timer);
}

static DEVICE_ATTR_RW(fast_charge_timer);
static DEVICE_ATTR_RW(top_off_threshold_current);
static DEVICE_ATTR_RW(top_off_timer);

static int max77693_set_constant_volt(struct max77693_charger *chg,
		unsigned int uvolt)
{
	unsigned int data;
	int ret;

	if (uvolt > 4400000 && (!chg->dt_constant_volt || uvolt > chg->constant_volt)) {
		dev_err(chg->dev, "Refusing charging constant voltage above 4.4 V: %u\n",
			uvolt);
		return -EINVAL;
	}

	ret = chg->props->cv_to_reg(uvolt, &data);
	if (ret) {
		dev_err(chg->dev, "Wrong value for charging constant voltage\n");
		return ret;
	}

	data <<= CHG_CNFG_04_CHGCVPRM_SHIFT;

	dev_dbg(chg->dev, "Charging constant voltage: %u (0x%x)\n", uvolt,
			data);

	return regmap_update_bits(chg->max77693->regmap,
			MAX77693_CHG_REG_CHG_CNFG_04,
			CHG_CNFG_04_CHGCVPRM_MASK, data);
}

static int max77693_set_min_system_volt(struct max77693_charger *chg,
		unsigned int uvolt)
{
	unsigned int data;

	if (uvolt < 3000000 || uvolt > 3700000) {
		dev_err(chg->dev, "Wrong value for minimum system regulation voltage\n");
		return -EINVAL;
	}

	data = (uvolt - 3000000) / 100000;

	data <<= CHG_CNFG_04_MINVSYS_SHIFT;

	dev_dbg(chg->dev, "Minimum system regulation voltage: %u (0x%x)\n",
			uvolt, data);

	return regmap_update_bits(chg->max77693->regmap,
			MAX77693_CHG_REG_CHG_CNFG_04,
			CHG_CNFG_04_MINVSYS_MASK, data);
}

static int max77693_set_thermal_regulation_temp(struct max77693_charger *chg,
		unsigned int cels)
{
	unsigned int data;

	switch (cels) {
	case 70:
	case 85:
	case 100:
	case 115:
		data = (cels - 70) / 15;
		break;
	default:
		dev_err(chg->dev, "Wrong value for thermal regulation loop temperature\n");
		return -EINVAL;
	}

	data <<= CHG_CNFG_07_REGTEMP_SHIFT;

	dev_dbg(chg->dev, "Thermal regulation loop temperature: %u (0x%x)\n",
			cels, data);

	return regmap_update_bits(chg->max77693->regmap,
			MAX77693_CHG_REG_CHG_CNFG_07,
			CHG_CNFG_07_REGTEMP_MASK, data);
}

static int max77693_set_batttery_overcurrent(struct max77693_charger *chg,
		unsigned int uamp)
{
	unsigned int data;

	if (uamp && (uamp < 2000000 || uamp > 3500000)) {
		dev_err(chg->dev, "Wrong value for battery overcurrent\n");
		return -EINVAL;
	}

	if (uamp)
		data = ((uamp - 2000000) / 250000) + 1;
	else
		data = 0; /* disable */

	data <<= CHG_CNFG_12_B2SOVRC_SHIFT;

	dev_dbg(chg->dev, "Battery overcurrent: %u (0x%x)\n", uamp, data);

	return regmap_update_bits(chg->max77693->regmap,
			MAX77693_CHG_REG_CHG_CNFG_12,
			CHG_CNFG_12_B2SOVRC_MASK, data);
}

static int max77693_set_input_current_limit(struct max77693_charger *chg,
		unsigned int uamp)
{
	unsigned int data;

	if (uamp < 60000 || uamp > 2540000) {
		dev_err(chg->dev, "Wrong value for input current limit");
		return -EINVAL;
	};

	data = uamp / chg->props->input_current_step;

	data <<= CHG_CNFG_09_CHGIN_ILIM_SHIFT;

	dev_dbg(chg->dev, "Input current limit: %u (0x%x)\n", uamp, data);

	return regmap_update_bits(chg->max77693->regmap,
			MAX77693_CHG_REG_CHG_CNFG_09,
			CHG_CNFG_09_CHGIN_ILIM_MASK, data);
}

static int max77693_set_fast_charge_current(struct max77693_charger *chg,
		unsigned int uamp)
{
	unsigned int data;

	if (uamp > chg->props->max_fast_charge_current) {
		dev_err(chg->dev, "Wrong value for fast charge current\n");
		return -EINVAL;
	}

	data = uamp / chg->props->fast_charge_current_step;

	data <<= CHG_CNFG_02_CC_SHIFT;

	dev_dbg(chg->dev, "Fast charge current: %u (0x%x)\n", uamp, data);

	return regmap_update_bits(chg->max77693->regmap,
			MAX77693_CHG_REG_CHG_CNFG_02,
			CHG_CNFG_02_CC_MASK, data);
}

static int max77693_set_charge_input_threshold_volt(struct max77693_charger *chg,
		unsigned int uvolt)
{
	unsigned int data;

	switch (uvolt) {
	case 4300000:
		data = 0x0;
		break;
	case 4700000:
	case 4800000:
	case 4900000:
		data = ((uvolt - 4700000) / 100000) + 1;
		break;
	default:
		dev_err(chg->dev, "Wrong value for charge input voltage regulation threshold\n");
		return -EINVAL;
	}

	data <<= CHG_CNFG_12_VCHGINREG_SHIFT;

	dev_dbg(chg->dev, "Charge input voltage regulation threshold: %u (0x%x)\n",
			uvolt, data);

	return regmap_update_bits(chg->max77693->regmap,
			MAX77693_CHG_REG_CHG_CNFG_12,
			CHG_CNFG_12_VCHGINREG_MASK, data);
}

static int max77693_set_buck_and_charging(struct max77693_charger *chg,
					  bool buck_enable, bool chg_enable)
{
	unsigned int data = 0;

	if (buck_enable)
		data |= CHG_CNFG_00_BUCK_MASK;
	if (chg_enable)
		data |= CHG_CNFG_00_CHG_MASK;

	return regmap_update_bits(chg->max77693->regmap,
			MAX77693_CHG_REG_CHG_CNFG_00,
			CHG_CNFG_00_CHG_MASK | CHG_CNFG_00_BUCK_MASK,
			data);
}

static int max77693_apply_current_limits(struct max77693_charger *chg,
					 unsigned int input_current,
					 unsigned int charge_current)
{
	int ret;

	if (input_current >= chg->current_input_limit) {
		ret = max77693_set_fast_charge_current(chg, charge_current);
		if (ret) {
			dev_err(chg->dev, "failed to set charge current (%d)\n", ret);
			return ret;
		}
		ret = max77693_set_input_current_limit(chg, input_current);
		if (ret) {
			dev_err(chg->dev, "failed to set input current (%d)\n", ret);
			return ret;
		}
	} else {
		ret = max77693_set_input_current_limit(chg, input_current);
		if (ret) {
			dev_err(chg->dev, "failed to set input current (%d)\n", ret);
			return ret;
		}
		ret = max77693_set_fast_charge_current(chg, charge_current);
		if (ret) {
			dev_err(chg->dev, "failed to set charge current (%d)\n", ret);
			return ret;
		}
	}

	chg->current_input_limit = input_current;
	return 0;
}

/* The limits of the cable, lower while the battery temperature is unknown */
static int max77693_apply_cable_limits(struct max77693_charger *chg)
{
	unsigned int input_current = chg->cable_input_current;
	unsigned int charge_current = chg->cable_charge_current;

	if (chg->temp_fallback_active) {
		input_current = min(input_current,
				    MAX77693_FALLBACK_INPUT_UA);
		charge_current = min(charge_current,
				     MAX77693_FALLBACK_CHARGE_UA);
	}

	return max77693_apply_current_limits(chg, input_current,
					     charge_current);
}

/* Charge only when every limit has reached the chip */
static int max77693_enable_charging(struct max77693_charger *chg,
				    u32 constant_volt)
{
	int ret = 0;

	if (chg->active_constant_volt != constant_volt) {
		ret = max77693_set_constant_volt(chg, constant_volt);
		if (!ret)
			chg->active_constant_volt = constant_volt;
	}
	if (!ret)
		ret = max77693_apply_cable_limits(chg);
	if (ret) {
		max77693_set_buck_and_charging(chg, true, false);
		return ret;
	}

	return max77693_set_buck_and_charging(chg, true, true);
}

/*
 * The fuel gauge that reports the battery temperature lists this charger
 * as its supplier, so it registers only after the charger does. Look it
 * up when it is first needed instead of deferring the charger probe.
 */
static struct power_supply *max77693_temp_psy(struct max77693_charger *chg)
{
	struct power_supply *psy;

	if (chg->temp_psy || !chg->has_temp_supply)
		return chg->temp_psy;

	psy = power_supply_get_by_reference(dev_fwnode(chg->dev),
					    "maxim,temperature-supply");
	if (IS_ERR_OR_NULL(psy))
		return NULL;

	chg->temp_psy = psy;
	return psy;
}

static void max77693_put_temp_psy(void *data)
{
	struct max77693_charger *chg = data;

	if (chg->temp_psy)
		power_supply_put(chg->temp_psy);
}

/*
 * After the fast charge timer expired the charger stays off until its mode
 * is written again. Do that once the battery has dropped as far as for a
 * restart after a finished charge. A weak source needs more than one period,
 * a battery that is not full after all of them does not get another one until
 * the cable is out.
 */
static void max77693_restart_expired(struct max77693_charger *chg, int vbat)
{
	unsigned int data;

	if (regmap_read(chg->max77693->regmap, MAX77693_CHG_REG_CHG_DETAILS_01,
			&data))
		return;

	data = (data & CHG_DETAILS_01_CHG_MASK) >> CHG_DETAILS_01_CHG_SHIFT;
	if (data == MAX77693_CHARGING_DONE)
		chg->expired_restarts = 0;
	if (data != MAX77693_CHARGING_TIMER_EXPIRED ||
	    vbat >= chg->active_constant_volt - MAX77693_RESTART_DROP_UV ||
	    chg->expired_restarts >= MAX77693_MAX_RESTARTS)
		return;

	chg->expired_restarts++;
	dev_info(chg->dev, "charge timer expired, charging again at %d uV\n",
		 vbat);
	max77693_set_buck_and_charging(chg, true, false);
}

static int max77693_temp_eval_locked(struct max77693_charger *chg)
{
	union power_supply_propval temp_val, vbat_val;
	enum max77693_temp_state old = chg->temp_state;
	enum max77693_temp_state next;
	struct power_supply *temp_psy;
	int temp, vbat = 0;
	bool vbat_ok;
	u32 target_cv;
	int ret;

	temp_psy = max77693_temp_psy(chg);
	ret = temp_psy ? power_supply_get_property(temp_psy,
						   POWER_SUPPLY_PROP_TEMP,
						   &temp_val) : -ENODEV;
	if (ret) {
		if (++chg->temp_read_errors == 3) {
			dev_warn(chg->dev,
				 "failed to read battery temperature 3 times, limiting charge current\n");
			chg->temp_fallback_active = true;
		}
		if (!max77693_temp_allows_charging(chg->temp_state))
			return max77693_set_buck_and_charging(chg, true, false);
		return max77693_enable_charging(chg, chg->active_constant_volt);
	}

	chg->temp_read_errors = 0;
	chg->temp_fallback_active = false;

	temp = temp_val.intval;
	vbat_ok = !power_supply_get_property(temp_psy,
					     POWER_SUPPLY_PROP_VOLTAGE_NOW,
					     &vbat_val);
	if (vbat_ok)
		vbat = vbat_val.intval;

	if (temp >= MAX77693_OVERHEAT_STOP ||
	    (old == MAX77693_TEMP_OVERHEAT && temp >= MAX77693_OVERHEAT_RESUME)) {
		next = MAX77693_TEMP_OVERHEAT;
	} else if (temp <= MAX77693_COLD_STOP ||
		   (old == MAX77693_TEMP_COLD && temp <= MAX77693_COLD_RESUME)) {
		next = MAX77693_TEMP_COLD;
	} else if (temp >= MAX77693_SWELLING_HIGH_START || temp <= MAX77693_SWELLING_LOW_START ||
		   ((old == MAX77693_TEMP_SWELLING_STOP ||
		     old == MAX77693_TEMP_SWELLING_RECHG) &&
		    (temp < MAX77693_SWELLING_LOW_END || temp > MAX77693_SWELLING_HIGH_END))) {
		if (old == MAX77693_TEMP_SWELLING_RECHG) {
			next = MAX77693_TEMP_SWELLING_RECHG;
		} else if (old == MAX77693_TEMP_SWELLING_STOP && vbat_ok) {
			int rechg_uv = (temp <= MAX77693_SWELLING_LOW_END) ?
				MAX77693_SWELLING_LOW_RECHG_UV :
				MAX77693_SWELLING_HIGH_RECHG_UV;
			next = (vbat < rechg_uv) ?
				MAX77693_TEMP_SWELLING_RECHG :
				MAX77693_TEMP_SWELLING_STOP;
		} else {
			next = MAX77693_TEMP_SWELLING_STOP;
		}
	} else {
		next = MAX77693_TEMP_NORMAL;
	}

	target_cv = (next == MAX77693_TEMP_SWELLING_RECHG) ?
		MAX77693_SWELLING_FLOAT_UV : chg->constant_volt;
	chg->temp_state = next;
	if (max77693_temp_allows_charging(next)) {
		if (vbat_ok)
			max77693_restart_expired(chg, vbat);
		ret = max77693_enable_charging(chg, target_cv);
	} else {
		ret = max77693_set_buck_and_charging(chg, true, false);
	}

	if (next != old) {
		dev_info(chg->dev,
			 "battery temperature state: %s -> %s (temp=%d dC, vbat=%d uV)\n",
			 max77693_temp_state_name(old),
			 max77693_temp_state_name(next), temp, vbat);
		power_supply_changed(chg->charger);
	}

	return ret;
}

static int max77693_set_otg(struct max77693_charger *chg, bool enable)
{
	unsigned int data;
	int ret;

	/* The boost output feeds the USB port in host mode */
	ret = regmap_write(chg->max77693->regmap,
			   MAX77693_CHG_REG_CHG_CNFG_11,
			   enable ? CHG_CNFG_11_VBYPSET_5V :
				    CHG_CNFG_11_VBYPSET_3V);
	if (ret)
		return ret;

	if (enable)
		data = CHG_CNFG_00_OTG_MASK | CHG_CNFG_00_BOOST_MASK |
				CHG_CNFG_00_DIS_MUIC_CTRL_MASK;
	else
		data = ~(CHG_CNFG_00_OTG_MASK | CHG_CNFG_00_BOOST_MASK |
				CHG_CNFG_00_DIS_MUIC_CTRL_MASK);

	return regmap_update_bits(chg->max77693->regmap,
			MAX77693_CHG_REG_CHG_CNFG_00,
			CHG_CNFG_00_OTG_MASK | CHG_CNFG_00_BOOST_MASK |
			CHG_CNFG_00_DIS_MUIC_CTRL_MASK,
			data);
}

static int max77693_start_charging(struct max77693_charger *chg)
{
	int ret;

	/* never feed the port and charge from it at the same time */
	ret = max77693_set_otg(chg, false);
	if (ret) {
		max77693_set_buck_and_charging(chg, true, false);
		return ret;
	}

	if (chg->has_temp_supply)
		return max77693_temp_eval_locked(chg);

	return max77693_enable_charging(chg, chg->constant_volt);
}

static int max77693_stop_charging(struct max77693_charger *chg)
{
	int ret, err;

	ret = max77693_set_buck_and_charging(chg, false, false);

	if (chg->temp_state != MAX77693_TEMP_NORMAL) {
		dev_info(chg->dev, "battery temperature state: %s -> normal (cable removed)\n",
			 max77693_temp_state_name(chg->temp_state));
		chg->temp_state = MAX77693_TEMP_NORMAL;
	}
	chg->temp_read_errors = 0;
	chg->temp_fallback_active = false;
	chg->expired_restarts = 0;

	err = max77693_apply_cable_limits(chg);
	if (!ret)
		ret = err;

	/* host mode only once charging is off */
	err = max77693_set_otg(chg, chg->cable_otg && !ret);
	return ret ?: err;
}

/*
 * Bring the chip to the state of the cable. Runs after each cable event and,
 * as long as the cable charges or a write has failed, again from temp_work.
 */
static void max77693_update_locked(struct max77693_charger *chg)
{
	unsigned int delay = 0;
	int ret;

	ret = chg->cable_charging ? max77693_start_charging(chg) :
				    max77693_stop_charging(chg);
	if (ret) {
		dev_err_ratelimited(chg->dev, "failed to update charging (%d)\n",
				    ret);
		/* without a cable nothing charges: do not try for ever */
		if (chg->cable_charging || chg->retries < MAX77693_MAX_RETRIES)
			delay = MAX77693_RETRY_MS;
		chg->retries++;
	} else {
		chg->retries = 0;
		if (chg->cable_charging && chg->has_temp_supply)
			delay = MAX77693_TEMP_POLL_MS;
	}

	if (delay)
		mod_delayed_work(system_freezable_wq, &chg->temp_work,
				 msecs_to_jiffies(delay));
	else
		cancel_delayed_work(&chg->temp_work);

	/* The battery temperature is watched only while the system runs */
	if (chg->cable_charging || delay)
		pm_stay_awake(chg->dev);
	else
		pm_relax(chg->dev);
}

static void max77693_temp_work(struct work_struct *work)
{
	struct max77693_charger *chg = container_of(work, struct max77693_charger,
						    temp_work.work);

	mutex_lock(&chg->lock);
	if (chg->cable_charging || chg->retries)
		max77693_update_locked(chg);
	mutex_unlock(&chg->lock);
}

static void max77693_charger_extcon_work(struct work_struct *work)
{
	struct max77693_charger *chg = container_of(work, struct max77693_charger,
						  cable.work);
	struct extcon_dev *edev = chg->cable.edev;
	bool set_charging, set_otg;
	unsigned int input_current, charge_current;
	enum power_supply_type psy_type = POWER_SUPPLY_TYPE_USB;
	int connector, state;

	for (connector = EXTCON_USB_HOST; connector <= EXTCON_CHG_USB_PD;
	     connector++) {
		state = extcon_get_state(edev, connector);
		if (state == 1)
			break;
	}

	switch (connector) {
	case EXTCON_CHG_USB_SDP:
		input_current = chg->sdp_input_current;
		charge_current = chg->sdp_charge_current;
		psy_type = POWER_SUPPLY_TYPE_USB;
		set_charging = true;
		set_otg = false;
		break;
	case EXTCON_CHG_USB_CDP:
		input_current = chg->cdp_input_current;
		charge_current = chg->cdp_charge_current;
		psy_type = POWER_SUPPLY_TYPE_USB_CDP;
		set_charging = true;
		set_otg = false;
		break;
	case EXTCON_CHG_USB_SLOW:
		input_current = chg->slow_input_current;
		charge_current = chg->slow_charge_current;
		psy_type = POWER_SUPPLY_TYPE_USB;
		set_charging = true;
		set_otg = false;
		break;
	case EXTCON_CHG_USB_ACA:
		input_current = chg->aca_input_current;
		charge_current = chg->aca_charge_current;
		psy_type = POWER_SUPPLY_TYPE_USB_ACA;
		set_charging = true;
		set_otg = false;
		break;
	case EXTCON_CHG_USB_FAST:
		input_current = chg->fast_input_current;
		charge_current = chg->fast_cable_charge_current;
		psy_type = POWER_SUPPLY_TYPE_USB_DCP;
		set_charging = true;
		set_otg = false;
		break;
	case EXTCON_CHG_USB_DCP:
	case EXTCON_CHG_USB_PD:
		input_current = chg->dcp_input_current;
		charge_current = chg->fast_charge_current;
		psy_type = POWER_SUPPLY_TYPE_USB_DCP;
		set_charging = true;
		set_otg = false;
		break;
	case EXTCON_USB_HOST:
		input_current = 500000; /* 500 mA */
		charge_current = chg->sdp_charge_current;
		psy_type = POWER_SUPPLY_TYPE_USB;
		set_charging = false;
		set_otg = true;
		break;
	default:
		input_current = 500000; /* 500 mA */
		charge_current = chg->sdp_charge_current;
		psy_type = POWER_SUPPLY_TYPE_USB;
		set_charging = false;
		set_otg = false;
		break;
	}

	dev_dbg(chg->dev, "cable update: connector=%d input=%u uA charge=%u uA chg=%d otg=%d\n",
		 connector, input_current, charge_current, set_charging, set_otg);

	mutex_lock(&chg->lock);

	chg->psy_desc.type = psy_type;
	/* the full current only after a first good temperature */
	if (set_charging && !chg->cable_charging)
		chg->temp_fallback_active = chg->has_temp_supply;
	chg->cable_charging = set_charging;
	chg->cable_otg = set_otg;
	chg->cable_input_current = input_current;
	chg->cable_charge_current = charge_current;
	chg->retries = 0;
	max77693_update_locked(chg);

	mutex_unlock(&chg->lock);
	power_supply_changed(chg->charger);
}

static int max77693_charger_extcon_notifier(struct notifier_block *nb,
					  unsigned long event, void *param)
{
	struct max77693_charger *chg = container_of(nb, struct max77693_charger,
						    cable.nb);

	queue_work(system_freezable_wq, &chg->cable.work);

	return NOTIFY_OK;
}

/*
 * Sets charger registers to proper and safe default values.
 */
static int max77693_reg_init(struct max77693_charger *chg)
{
	int ret;
	unsigned int data;

	/* Unlock charger register protection */
	data = (0x3 << CHG_CNFG_06_CHGPROT_SHIFT);
	ret = regmap_update_bits(chg->max77693->regmap,
				MAX77693_CHG_REG_CHG_CNFG_06,
				CHG_CNFG_06_CHGPROT_MASK, data);
	if (ret) {
		dev_err(chg->dev, "Error unlocking registers: %d\n", ret);
		return ret;
	}

	ret = max77693_set_fast_charge_timer(chg, chg->fast_charge_timer);
	if (ret)
		return ret;

	/*
	 * Let the charger start again 100 mV below the float voltage. The
	 * vendor kernel and the recovery turn this off, and the chip keeps it.
	 */
	ret = regmap_update_bits(chg->max77693->regmap,
				 MAX77693_CHG_REG_CHG_CNFG_01,
				 CHG_CNFG_01_CHGRSTRT_MASK, 0);
	if (ret)
		return ret;

	ret = max77693_set_top_off_threshold_current(chg, chg->top_off_current);
	if (ret)
		return ret;

	ret = max77693_set_top_off_timer(chg, DEFAULT_TOP_OFF_TIMER);
	if (ret)
		return ret;

	ret = max77693_set_constant_volt(chg, chg->constant_volt);
	if (ret)
		return ret;
	chg->active_constant_volt = chg->constant_volt;

	ret = max77693_set_min_system_volt(chg, chg->min_system_volt);
	if (ret)
		return ret;

	ret = max77693_set_thermal_regulation_temp(chg,
			chg->thermal_regulation_temp);
	if (ret)
		return ret;

	ret = max77693_set_batttery_overcurrent(chg, chg->batttery_overcurrent);
	if (ret)
		return ret;

	ret = max77693_set_fast_charge_current(chg, chg->fast_charge_current);
	if (ret)
		return ret;

	ret = max77693_set_input_current_limit(chg,
				DEFAULT_FAST_CHARGE_CURRENT);
	if (ret)
		return ret;
	chg->current_input_limit = DEFAULT_FAST_CHARGE_CURRENT;

	return max77693_set_charge_input_threshold_volt(chg,
			chg->charge_input_threshold_volt);
}

#ifdef CONFIG_OF
static int max77693_dt_init(struct device *dev, struct max77693_charger *chg)
{
	struct device_node *np = dev->of_node;
	struct power_supply_battery_info *battery_info;
	struct device_node *np_conn, *np_edev;

	if (!np) {
		dev_err(dev, "no charger OF node\n");
		return -EINVAL;
	}

	np_conn = of_parse_phandle(np, "maxim,usb-connector", 0);
	if (np_conn) {
		np_edev = of_get_parent(np_conn);

		chg->cable.edev = extcon_find_edev_by_node(np_edev);
		if (IS_ERR(chg->cable.edev)) {
			/*
			 * In case of deferred extcon probe, defer our probe as well
			 * until it appears.
			 */
			if (PTR_ERR(chg->cable.edev) == -EPROBE_DEFER)
				return PTR_ERR(chg->cable.edev);
			/*
			 * Otherwise, ignore errors (the charger can run without a
			 * connector provided).
			 */
			dev_warn(dev, "no extcon device found in device-tree (%ld)\n",
				 PTR_ERR(chg->cable.edev));
		}
	}

	if (of_property_read_u32(np, "maxim,constant-microvolt",
			&chg->constant_volt))
		chg->constant_volt = DEFAULT_CONSTANT_VOLT;
	else
		chg->dt_constant_volt = true;

	if (of_property_read_u32(np, "maxim,min-system-microvolt",
			&chg->min_system_volt))
		chg->min_system_volt = DEFAULT_MIN_SYSTEM_VOLT;

	if (of_property_read_u32(np, "maxim,thermal-regulation-celsius",
			&chg->thermal_regulation_temp))
		chg->thermal_regulation_temp = DEFAULT_THERMAL_REGULATION_TEMP;

	if (of_property_read_u32(np, "maxim,fast-charge-timer-hours",
			&chg->fast_charge_timer))
		chg->fast_charge_timer = DEFAULT_FAST_CHARGE_TIMER;

	if (of_property_read_u32(np, "maxim,top-off-current-microamp",
			&chg->top_off_current))
		chg->top_off_current = DEFAULT_TOP_OFF_THRESHOLD_CURRENT;

	if (of_property_read_u32(np, "maxim,battery-overcurrent-microamp",
			&chg->batttery_overcurrent))
		chg->batttery_overcurrent = DEFAULT_BATTERY_OVERCURRENT;

	if (of_property_read_u32(np, "maxim,charge-input-threshold-microvolt",
			&chg->charge_input_threshold_volt))
		chg->charge_input_threshold_volt =
			DEFAULT_CHARGER_INPUT_THRESHOLD_VOLT;

	if (power_supply_get_battery_info(chg->charger, &battery_info) ||
			!battery_info->constant_charge_current_max_ua)
		chg->fast_charge_current = DEFAULT_FAST_CHARGE_CURRENT;
	else
		chg->fast_charge_current =
			battery_info->constant_charge_current_max_ua;

	if (of_property_read_u32(np, "maxim,dcp-input-current-microamp",
			&chg->dcp_input_current))
		chg->dcp_input_current = chg->fast_charge_current;

	if (of_property_read_u32(np, "maxim,cdp-input-current-microamp",
			&chg->cdp_input_current))
		chg->cdp_input_current = 500000;
	if (of_property_read_u32(np, "maxim,cdp-charge-current-microamp",
			&chg->cdp_charge_current))
		chg->cdp_charge_current = chg->fast_charge_current;

	if (of_property_read_u32(np, "maxim,sdp-input-current-microamp",
			&chg->sdp_input_current))
		chg->sdp_input_current = 500000;
	if (of_property_read_u32(np, "maxim,sdp-charge-current-microamp",
			&chg->sdp_charge_current))
		chg->sdp_charge_current = chg->fast_charge_current;

	if (of_property_read_u32(np, "maxim,aca-input-current-microamp",
			&chg->aca_input_current))
		chg->aca_input_current = chg->fast_charge_current;
	if (of_property_read_u32(np, "maxim,aca-charge-current-microamp",
			&chg->aca_charge_current))
		chg->aca_charge_current = chg->fast_charge_current;

	if (of_property_read_u32(np, "maxim,slow-input-current-microamp",
			&chg->slow_input_current))
		chg->slow_input_current = 500000;
	if (of_property_read_u32(np, "maxim,slow-charge-current-microamp",
			&chg->slow_charge_current))
		chg->slow_charge_current = chg->fast_charge_current;

	if (of_property_read_u32(np, "maxim,fast-input-current-microamp",
			&chg->fast_input_current))
		chg->fast_input_current = chg->fast_charge_current;
	if (of_property_read_u32(np, "maxim,fast-charge-current-microamp",
			&chg->fast_cable_charge_current))
		chg->fast_cable_charge_current = chg->fast_charge_current;

	chg->props = of_device_get_match_data(chg->dev);

	return 0;
}
#else /* CONFIG_OF */
static int max77693_dt_init(struct device *dev, struct max77693_charger *chg)
{
	chg->top_off_current = DEFAULT_TOP_OFF_THRESHOLD_CURRENT;
	chg->fast_charge_current = DEFAULT_FAST_CHARGE_CURRENT;
	chg->dcp_input_current = chg->fast_charge_current;
	chg->cdp_input_current = 500000;
	chg->cdp_charge_current = chg->fast_charge_current;
	chg->sdp_input_current = 500000;
	chg->sdp_charge_current = chg->fast_charge_current;
	chg->aca_input_current = chg->fast_charge_current;
	chg->aca_charge_current = chg->fast_charge_current;
	chg->slow_input_current = 500000;
	chg->slow_charge_current = chg->fast_charge_current;
	chg->fast_input_current = chg->fast_charge_current;
	chg->fast_cable_charge_current = chg->fast_charge_current;

	chg->props = &max77693_props;

	return 0;
}
#endif /* CONFIG_OF */

static int max77693_charger_probe(struct platform_device *pdev)
{
	struct max77693_charger *chg;
	struct power_supply_config psy_cfg = {};
	struct max77693_dev *max77693 = dev_get_drvdata(pdev->dev.parent);
	int ret;

	chg = devm_kzalloc(&pdev->dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	platform_set_drvdata(pdev, chg);
	chg->dev = &pdev->dev;
	chg->max77693 = max77693;
	chg->props = of_device_get_match_data(&pdev->dev) ?: &max77693_props;
	mutex_init(&chg->lock);

	chg->has_temp_supply = of_property_present(pdev->dev.of_node,
						   "maxim,temperature-supply");

	ret = devm_add_action_or_reset(&pdev->dev, max77693_put_temp_psy, chg);
	if (ret)
		return ret;

	psy_cfg.drv_data = chg;
	psy_cfg.fwnode = dev_fwnode(&pdev->dev);

	chg->psy_desc = max77693_charger_desc;
	chg->charger = devm_power_supply_register(&pdev->dev,
						  &chg->psy_desc,
						  &psy_cfg);
	if (IS_ERR(chg->charger))
		return dev_err_probe(&pdev->dev, PTR_ERR(chg->charger),
				     "failed: power supply register\n");

	ret = max77693_dt_init(&pdev->dev, chg);
	if (ret)
		return ret;

	ret = max77693_reg_init(chg);
	if (ret)
		return ret;

	ret = devm_device_init_wakeup(&pdev->dev);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(&pdev->dev, &chg->temp_work,
					  max77693_temp_work);
	if (ret)
		return ret;

	/* Set up extcon if the USB connector node was found */
	if (!IS_ERR(chg->cable.edev)) {
		ret = devm_work_autocancel(&pdev->dev, &chg->cable.work,
					   max77693_charger_extcon_work);
		if (ret) {
			dev_err(&pdev->dev, "failed: initialize extcon work\n");
			return ret;
		}

		chg->cable.nb.notifier_call = max77693_charger_extcon_notifier;

		ret = devm_extcon_register_notifier_all(&pdev->dev,
							chg->cable.edev,
							&chg->cable.nb);
		if (ret) {
			dev_err(&pdev->dev, "failed: register extcon notifier\n");
			return ret;
		}

		queue_work(system_freezable_wq, &chg->cable.work);
	}

	ret = device_create_file(&pdev->dev, &dev_attr_fast_charge_timer);
	if (ret) {
		dev_err(&pdev->dev, "failed: create fast charge timer sysfs entry\n");
		goto err;
	}

	ret = device_create_file(&pdev->dev,
			&dev_attr_top_off_threshold_current);
	if (ret) {
		dev_err(&pdev->dev, "failed: create top off current sysfs entry\n");
		goto err;
	}

	ret = device_create_file(&pdev->dev, &dev_attr_top_off_timer);
	if (ret) {
		dev_err(&pdev->dev, "failed: create top off timer sysfs entry\n");
		goto err;
	}

	return 0;

err:
	device_remove_file(&pdev->dev, &dev_attr_top_off_timer);
	device_remove_file(&pdev->dev, &dev_attr_top_off_threshold_current);
	device_remove_file(&pdev->dev, &dev_attr_fast_charge_timer);

	return ret;
}

static void max77693_charger_remove(struct platform_device *pdev)
{
	device_remove_file(&pdev->dev, &dev_attr_top_off_timer);
	device_remove_file(&pdev->dev, &dev_attr_top_off_threshold_current);
	device_remove_file(&pdev->dev, &dev_attr_fast_charge_timer);
}

static const struct of_device_id of_max77693_charger_dt_match[] = {
	{ .compatible = "maxim,max77693-charger", .data = &max77693_props, },
	{ .compatible = "maxim,max77888-charger", .data = &max77888_props, },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, of_max77693_charger_dt_match);

static const struct platform_device_id max77693_charger_id[] = {
	{ "max77693-charger", 0, },
	{ "max77888-charger", 0, },
	{ }
};
MODULE_DEVICE_TABLE(platform, max77693_charger_id);

static struct platform_driver max77693_charger_driver = {
	.driver = {
		.name	= "max77693-charger",
		.of_match_table = of_max77693_charger_dt_match,
	},
	.probe		= max77693_charger_probe,
	.remove		= max77693_charger_remove,
	.id_table	= max77693_charger_id,
};
module_platform_driver(max77693_charger_driver);

MODULE_AUTHOR("Krzysztof Kozlowski <krzk@kernel.org>");
MODULE_DESCRIPTION("Maxim 77693 charger driver");
MODULE_LICENSE("GPL");
