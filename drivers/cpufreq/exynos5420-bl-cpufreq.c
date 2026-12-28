// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos5420 big.LITTLE cpufreq for boards without CCI (Samsung firmware with
 * the coherency interconnect disabled, e.g. the Galaxy Tab S): all online
 * CPUs run on one cluster at a time, like the vendor "IKS cluster" mode.
 *
 * One policy for logical CPUs 0-3.  Its table lists the A7 (KFC) OPPs at
 * kfc_scale_pct of their clock below the A15 OPPs from a15_min_khz up.
 * The core tracks the requested clock. One worker programs the active
 * cluster and handles crossings so a target cannot block CPU hotplug.
 * Never reprogram the PLL of a powered-off cluster.
 *
 * Parameters (/sys/module/exynos5420_bl_cpufreq/parameters/, also on the
 * kernel command line as exynos5420_bl_cpufreq.<name>=):
 *   enable		0 = A15 only (a min-frequency request keeps the policy on
 *			the A15 OPPs)
 *   down_ms, up_ms, min_residency_ms	migration delays
 *   boost_khz		A7 clock (real kHz) held as the floor on input, 0 = off
 *   boost_ms		how long after the last input event
 *   boost_a15_khz	A15 floor (kHz) at the first input event of an interaction
 *			(none for boost_ms), 0 = off; a big floor skips
 *			up_ms/min_residency_ms (a parallel switch takes ~2 ms)
 *   boost_a15_ms	how long that A15 floor holds; then the A7 floor applies
 *   boost_kick		write anything: boost as if an input event arrived
 *   read-only: kfc_scale_pct, a15_min_khz (load time) and counters
 *
 * Built in, it takes over from cpufreq-dt on Exynos5420 boards whose CCI is
 * disabled in the device tree (cpufreq-dt-platdev skips them).
 */

#define pr_fmt(fmt) "bl-cpufreq: " fmt

#include <linux/arch_topology.h>
#include <linux/clk.h>
#include <linux/sched.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_opp.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/reboot.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>
#include <linux/soc/samsung/exynos5420-cluster.h>

#define BL_KFC		BIT(31)		/* freq table driver_data: A7 entry */
#define BL_KHZ(dd)	((dd) & ~BL_KFC)
#define BL_MAX_OPPS	24

struct bl_cluster {
	const char *name;
	struct device *dev;		/* cpu0 (A15) / exynos5420_kfc_device() (A7): owns clock + supply */
	struct clk *clk;
	int opp_token;
	bool have_table;
	unsigned int nr;
	unsigned int khz[BL_MAX_OPPS];	/* real kHz, ascending */
};

static struct bl_cluster bl[2] = {
	[EXYNOS5420_CLUSTER_A15] = { .name = "A15" },
	[EXYNOS5420_CLUSTER_KFC] = { .name = "A7" },
};

static struct cpufreq_frequency_table *bl_table;
static struct freq_qos_request bl_min_req, bl_boost_req;
static bool bl_min_req_added, bl_boost_req_added;

static DEFINE_MUTEX(bl_mutex);		/* rate changes + migrations */
static struct workqueue_struct *bl_wq;	/* high priority: a clock must not wait for the load it is for */
static struct delayed_work bl_work;
static unsigned int bl_want;		/* last requested table index */
static bool bl_frozen;			/* suspend: no migrations */
static unsigned long bl_retry_at;
static bool bl_retry;
static unsigned long bl_last_switch;

static bool enable = true;
static unsigned int down_ms = 1000;
static unsigned int up_ms = 300;
static unsigned int min_residency_ms = 500;
static unsigned int boost_khz = 800000;
static unsigned int boost_ms = 1000;
static unsigned int boost_a15_khz = 1600000;	/* 0 = touch never moves to the A15s */
static unsigned int boost_a15_ms = 200;
static unsigned int kfc_scale_pct = 64;
static unsigned int a15_min_khz = 900000;
static unsigned int switches_down, switches_up, switches_refused, switch_failures;
static unsigned int last_switch_us, max_switch_us;
static unsigned int applied_khz;
static unsigned int rate_errors;

module_param(applied_khz, uint, 0444);
MODULE_PARM_DESC(applied_khz, "Active clock in policy units");
module_param(rate_errors, uint, 0444);

static int bl_enable_set(const char *val, const struct kernel_param *kp);
static const struct kernel_param_ops bl_enable_ops = {
	.set = bl_enable_set,
	.get = param_get_bool,
};
module_param_cb(enable, &bl_enable_ops, &enable, 0644);
MODULE_PARM_DESC(enable, "use the A7 cluster (0: A15 OPPs only)");
module_param(down_ms, uint, 0644);
MODULE_PARM_DESC(down_ms, "Low demand required to move to the A7s");
module_param(up_ms, uint, 0644);
MODULE_PARM_DESC(up_ms, "High demand required to move to the A15s");
module_param(min_residency_ms, uint, 0644);
MODULE_PARM_DESC(min_residency_ms, "Minimum big residence before an automatic downshift");
module_param(boost_khz, uint, 0644);
MODULE_PARM_DESC(boost_khz, "A7 floor (real kHz) while the user interacts, 0 = off");
module_param(boost_ms, uint, 0644);
MODULE_PARM_DESC(boost_ms, "boost hold time after the last input event");
module_param(boost_a15_khz, uint, 0644);
MODULE_PARM_DESC(boost_a15_khz, "A15 floor (kHz) at the start of an interaction, 0 = off");
module_param(boost_a15_ms, uint, 0644);
MODULE_PARM_DESC(boost_a15_ms, "how long the A15 floor holds after the first input event");
static int bl_kick_set(const char *val, const struct kernel_param *kp);
static const struct kernel_param_ops bl_kick_ops = { .set = bl_kick_set };
module_param_cb(boost_kick, &bl_kick_ops, NULL, 0200);
MODULE_PARM_DESC(boost_kick, "write: boost as if an input event arrived");
module_param(kfc_scale_pct, uint, 0444);
MODULE_PARM_DESC(kfc_scale_pct, "A7 OPPs listed at this % of their clock (load time)");
module_param(a15_min_khz, uint, 0444);
MODULE_PARM_DESC(a15_min_khz, "lowest A15 OPP listed (load time)");
module_param(switches_down, uint, 0444);
module_param(switches_up, uint, 0444);
module_param(switches_refused, uint, 0444);
module_param(switch_failures, uint, 0444);
module_param(last_switch_us, uint, 0444);
module_param(max_switch_us, uint, 0444);

static unsigned int bl_cluster_of(unsigned int idx)
{
	return bl_table[idx].driver_data & BL_KFC ? EXYNOS5420_CLUSTER_KFC :
						    EXYNOS5420_CLUSTER_A15;
}

static unsigned int bl_max_khz;
static unsigned int applied_scale;	/* of all CPUs, for the scheduler */

/* The active clock is known at each transition, without sampling a counter. */
static void bl_scale_tick(void)
{
	this_cpu_write(arch_freq_scale, READ_ONCE(applied_scale));
}

static struct scale_freq_data bl_scale_source = {
	.source = SCALE_FREQ_SOURCE_CPUFREQ,
	.set_freq_scale = bl_scale_tick,
};

static unsigned int bl_read_clock(unsigned int cl)
{
	unsigned int khz = clk_get_rate(bl[cl].clk) / 1000;

	return cl == EXYNOS5420_CLUSTER_KFC ? khz / 100 * kfc_scale_pct : khz;
}

/* Called with bl_mutex held or during policy initialization. */
static void bl_publish(unsigned int cl)
{
	unsigned int khz = bl_read_clock(cl);
	unsigned long scale;
	unsigned int cpu;

	if (WARN_ON_ONCE(!khz))
		return;
	scale = (min(khz, bl_max_khz) << SCHED_CAPACITY_SHIFT) / bl_max_khz;
	WRITE_ONCE(applied_khz, khz);
	WRITE_ONCE(applied_scale, scale);
	for_each_possible_cpu(cpu)
		WRITE_ONCE(per_cpu(arch_freq_scale, cpu), scale);
}

static int bl_set_rate(unsigned int cl, unsigned int khz)
{
	int ret = dev_pm_opp_set_rate(bl[cl].dev, khz * 1000UL);

	bl_publish(cl);
	if (ret) {
		rate_errors++;
		pr_err_ratelimited("%s: %u kHz: %d\n", bl[cl].name, khz, ret);
	}
	return ret;
}

static unsigned int bl_a15_lo;	/* first listed A15 OPP index */

/*
 * The A7 clock while that cluster is off: the rate of the boot loader. The
 * firmware runs the A7 at it in system sleep, and the clock driver writes the
 * PLL back after a wake, when the cluster is off again.
 */
#define BL_KFC_PARK_KHZ	600000

static int bl_migrate(unsigned int cl)
{
	int ret;

	if (cl == EXYNOS5420_CLUSTER_A15) {
		ret = bl_set_rate(EXYNOS5420_CLUSTER_KFC, BL_KFC_PARK_KHZ);
		if (ret)
			return ret;
	}
	ret = exynos5420_cluster_migrate(cl);
	bl_publish(exynos5420_cluster_current());
	return ret;
}

static unsigned int bl_a15_min(void)
{
	return bl[EXYNOS5420_CLUSTER_A15].khz[bl_a15_lo];
}

static void bl_request(void)
{
	if (!READ_ONCE(bl_frozen))
		mod_delayed_work(bl_wq, &bl_work, 0);
}

/*
 * Hotplug can stop the governor during migration. Never wait here. Not
 * ->target_index(): the core drops that call when a new limit leaves the
 * requested clock as it is, but the limit can end the delay of a migration.
 */
static int bl_target(struct cpufreq_policy *policy, unsigned int khz,
		     unsigned int relation)
{
	struct cpufreq_freqs freqs = { .old = policy->cur, .new = khz };
	int idx = cpufreq_frequency_table_get_index(policy, khz);

	if (idx < 0)
		return idx;
	if (freqs.old != freqs.new)
		cpufreq_freq_transition_begin(policy, &freqs);
	WRITE_ONCE(bl_want, idx);
	bl_request();
	if (freqs.old != freqs.new)
		cpufreq_freq_transition_end(policy, &freqs, 0);
	return 0;
}

static unsigned int bl_refused_in_row;
static unsigned long bl_sample;
static unsigned long bl_credit;		/* demand for the other cluster, survives short reversals */
static bool bl_pending;

static void bl_reset_demand(void)
{
	bl_pending = false;
	bl_sample = jiffies;
	bl_credit = 0;
	bl_last_switch = jiffies;
	bl_retry = false;
}

/* Only the worker schedules timers. An immediate request always wins. */
static void bl_later(unsigned long delay)
{
	if (!READ_ONCE(bl_frozen))
		queue_delayed_work(bl_wq, &bl_work, delay);
}

/* Charge the time since the last sample to the previous request. */
static unsigned long bl_delay(unsigned int here, bool opposite, bool force)
{
	bool big = here == EXYNOS5420_CLUSTER_A15;
	unsigned long now = jiffies;
	unsigned long elapsed = now - bl_sample;
	unsigned long limit, delay, end;

	limit = msecs_to_jiffies(big ? READ_ONCE(down_ms) : READ_ONCE(up_ms));
	bl_sample = now;
	bl_credit = min(bl_credit, limit);
	if (bl_pending)
		bl_credit += min(elapsed, limit - bl_credit);
	else
		bl_credit -= min(bl_credit, min(elapsed, limit) * (big ? 1 : 2));

	bl_pending = opposite;
	if (!opposite || force)
		return 0;

	delay = limit - bl_credit;
	end = bl_last_switch + msecs_to_jiffies(READ_ONCE(min_residency_ms));
	if (big && time_before(now, end))
		delay = max(delay, end - now);
	return delay;
}

static unsigned int bl_limit(unsigned int idx, unsigned int floor,
			     unsigned int cap)
{
	while (bl_table[idx].frequency < floor &&
	       bl_table[idx + 1].frequency != CPUFREQ_TABLE_END)
		idx++;
	while (idx && bl_table[idx].frequency > cap)
		idx--;
	return idx;
}

static void bl_work_fn(struct work_struct *work)
{
	struct cpufreq_policy *policy;
	unsigned int idx, here, cl, khz, floor, cap;
	unsigned long delay, now;
	bool force, attempted = false;
	ktime_t t0;
	int ret;

	policy = cpufreq_cpu_get(0);
	if (!policy)
		return;

	mutex_lock(&bl_mutex);
	if (READ_ONCE(bl_frozen))
		goto out;

again:
	floor = READ_ONCE(policy->min);
	cap = READ_ONCE(policy->max);
	idx = bl_limit(READ_ONCE(bl_want), floor, cap);
	cl = bl_cluster_of(idx);
	here = exynos5420_cluster_current();
	force = cap < bl_a15_min() || floor >= bl_a15_min();
	delay = bl_delay(here, cl != here, force);

	if (cl == here)
		khz = BL_KHZ(bl_table[idx].driver_data);
	else if (cl == EXYNOS5420_CLUSTER_KFC)
		khz = bl_a15_min();
	else
		khz = bl[here].khz[bl[here].nr - 1];

	if (bl_set_rate(here, khz)) {
		bl_later(msecs_to_jiffies(20));
		goto out;
	}
	if (cl == here) {
		bl_retry = false;
		bl_refused_in_row = 0;
		goto out;
	}

	now = jiffies;
	if (bl_retry && time_before(now, bl_retry_at))
		delay = max(delay, bl_retry_at - now);
	if (attempted && !delay) {
		bl_later(0);
		goto out;
	}
	if (delay) {
		bl_later(delay);
		goto out;
	}

	/* A request or cap may have changed during the voltage step. */
	if (READ_ONCE(bl_frozen))
		goto out;
	if (idx != bl_limit(READ_ONCE(bl_want), READ_ONCE(policy->min),
			    READ_ONCE(policy->max))) {
		bl_later(0);
		goto out;
	}

	t0 = ktime_get();
	attempted = true;
	ret = bl_migrate(cl);
	last_switch_us = ktime_us_delta(ktime_get(), t0);
	max_switch_us = max(max_switch_us, last_switch_us);
	bl_retry = ret != 0;
	if (ret == -EAGAIN) {
		switches_refused++;
		bl_refused_in_row = min(bl_refused_in_row + 1, 5U);
		bl_retry_at = jiffies + msecs_to_jiffies(20 * bl_refused_in_row);
	} else if (ret) {
		switch_failures++;
		pr_err_ratelimited("migration to %s failed: %d\n", bl[cl].name, ret);
		bl_retry_at = jiffies + HZ;
	} else {
		bl_refused_in_row = 0;
		bl_reset_demand();
		if (cl == EXYNOS5420_CLUSTER_KFC)
			switches_down++;
		else
			switches_up++;
	}

	/* Recheck both the limits and the latest request on the active side. */
	if (!READ_ONCE(bl_frozen))
		goto again;
out:
	mutex_unlock(&bl_mutex);
	cpufreq_cpu_put(policy);
}

/* Back on the A15s (suspend, reboot, unload); bl_mutex not held. */
static int bl_to_a15(unsigned int tries)
{
	int ret = 0;

	cancel_delayed_work_sync(&bl_work);
	mutex_lock(&bl_mutex);
	if (exynos5420_cluster_current() != EXYNOS5420_CLUSTER_A15) {
		while ((ret = bl_migrate(EXYNOS5420_CLUSTER_A15)) == -EAGAIN && --tries)
			msleep(20);
		if (ret) {
			switch_failures++;
			pr_err("migration to A15 failed: %d\n", ret);
		} else {
			switches_up++;
		}
	}
	bl_reset_demand();
	mutex_unlock(&bl_mutex);
	return ret;
}

static int bl_init(struct cpufreq_policy *policy)
{
	unsigned int cpu;

	if (policy->cpu > 3 || nr_cpu_ids != 4)
		return -ENODEV;
	for (cpu = 0; cpu < 4; cpu++)
		cpumask_set_cpu(cpu, policy->cpus);
	policy->freq_table = bl_table;
	policy->cpuinfo.transition_latency = 140 * NSEC_PER_USEC;
	policy->dvfs_possible_from_any_cpu = true;
	policy->suspend_freq = dev_pm_opp_get_suspend_opp_freq(bl[EXYNOS5420_CLUSTER_A15].dev) / 1000;
	/* The core tracks commands. Reading a park as a target loses reversals. */
	policy->cur = bl_read_clock(exynos5420_cluster_current());
	if (!policy->cur)
		return -EIO;
	WRITE_ONCE(bl_want, bl_limit(0, policy->cur, UINT_MAX));
	bl_publish(exynos5420_cluster_current());
	/* Prevent the core from installing the requested rate while parked. */
	topology_set_scale_freq_source(&bl_scale_source, policy->cpus);
	return 0;
}

static void bl_exit(struct cpufreq_policy *policy)
{
	topology_clear_scale_freq_source(SCALE_FREQ_SOURCE_CPUFREQ,
					 policy->related_cpus);
}

/*
 * Before system sleep and a restart. Not cpufreq_generic_suspend(): with a
 * switch pending, policy->cur is the requested clock and not the real one, so
 * that could skip the change. No migration here, CPU hotplug is off.
 */
static int bl_suspend(struct cpufreq_policy *policy)
{
	int ret = 0;

	mutex_lock(&bl_mutex);
	if (policy->suspend_freq &&
	    exynos5420_cluster_current() == EXYNOS5420_CLUSTER_A15)
		ret = bl_set_rate(EXYNOS5420_CLUSTER_A15, policy->suspend_freq);
	mutex_unlock(&bl_mutex);
	return ret;
}

static struct cpufreq_driver bl_driver = {
	.name		= "exynos5420-bl",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_NEED_UPDATE_LIMITS |
			  CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target		= bl_target,
	.init		= bl_init,
	.exit		= bl_exit,
	.suspend	= bl_suspend,
};

static int bl_enable_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	if (ret || !bl_min_req_added)
		return ret;
	ret = freq_qos_update_request(&bl_min_req, enable ? 0 : bl_a15_min());
	return ret < 0 ? ret : 0;
}

/*
 * Input boost: a freq QoS floor at the listed frequency of the A7 OPP
 * boost_khz (A7 range only, so it never forces a migration), dropped
 * boost_ms after the last event.  Events arrive in atomic context; the QoS
 * update sleeps, so it runs from a work item, at most every 50 ms.
 */
static DEFINE_SPINLOCK(bl_input_lock);
static struct delayed_work bl_boost_work;
static unsigned long bl_first, bl_last;
static bool bl_active, bl_input_ready;

/* listed frequency of the lowest A15 OPP >= boost_a15_khz, 0 if none */
static unsigned int bl_boost_a15_listed(void)
{
	unsigned int i;

	if (!READ_ONCE(boost_a15_khz) || !bl_table || !READ_ONCE(enable))
		return 0;
	for (i = 0; bl_table[i].frequency != CPUFREQ_TABLE_END; i++)
		if (!(bl_table[i].driver_data & BL_KFC) &&
		    BL_KHZ(bl_table[i].driver_data) >= READ_ONCE(boost_a15_khz))
			return bl_table[i].frequency;
	return 0;
}

static unsigned int bl_boost_listed(void)
{
	unsigned int i;

	if (!READ_ONCE(boost_khz) || !bl_table)
		return 0;
	for (i = 0; bl_table[i].frequency != CPUFREQ_TABLE_END; i++)
		if (bl_table[i].driver_data & BL_KFC &&
		    BL_KHZ(bl_table[i].driver_data) >= READ_ONCE(boost_khz))
			return bl_table[i].frequency;
	return 0;
}

/* One writer owns both phases and the expiry of the input vote. */
static void bl_boost_fn(struct work_struct *work)
{
	unsigned long flags, now, first_end, end;
	unsigned int floor = 0;

	spin_lock_irqsave(&bl_input_lock, flags);
	now = jiffies;
	first_end = bl_first + msecs_to_jiffies(READ_ONCE(boost_a15_ms));
	end = bl_last + msecs_to_jiffies(READ_ONCE(boost_ms));
	if (time_before(now, first_end))
		floor = bl_boost_a15_listed();
	if (floor)
		end = first_end;
	else if (time_before(now, end))
		floor = bl_boost_listed();
	else
		bl_active = false;
	if (bl_active && bl_input_ready)
		queue_delayed_work(system_wq, &bl_boost_work, end - now);
	spin_unlock_irqrestore(&bl_input_lock, flags);

	freq_qos_update_request(&bl_boost_req, floor);
}

static void bl_kick(void)
{
	unsigned long flags, now;

	spin_lock_irqsave(&bl_input_lock, flags);
	now = jiffies;
	if (!bl_input_ready || (!READ_ONCE(boost_khz) && !READ_ONCE(boost_a15_khz)))
		goto out;
	if (bl_active && time_before(now, bl_last + msecs_to_jiffies(50)))
		goto out;
	if (!bl_active || time_after_eq(now, bl_last + msecs_to_jiffies(READ_ONCE(boost_ms))))
		bl_first = now;
	bl_active = true;
	bl_last = now;
	mod_delayed_work(system_wq, &bl_boost_work, 0);
out:
	spin_unlock_irqrestore(&bl_input_lock, flags);
}

static int bl_kick_set(const char *val, const struct kernel_param *kp)
{
	bl_kick();
	return 0;
}

static void bl_input_event(struct input_handle *handle, unsigned int type,
			   unsigned int code, int value)
{
	if (type == EV_ABS || type == EV_KEY)
		bl_kick();
}

static int bl_input_connect(struct input_handler *handler,
			    struct input_dev *dev, const struct input_device_id *id)
{
	struct input_handle *handle;
	int ret;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;
	handle->dev = dev;
	handle->handler = handler;
	handle->name = "bl-cpufreq";
	ret = input_register_handle(handle);
	if (ret)
		goto free;
	ret = input_open_device(handle);
	if (ret)
		goto unreg;
	return 0;
unreg:
	input_unregister_handle(handle);
free:
	kfree(handle);
	return ret;
}

static void bl_input_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

/* touchscreens (multitouch) and keys/buttons */
static const struct input_device_id bl_input_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_ABSBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = { [BIT_WORD(ABS_MT_POSITION_X)] = BIT_MASK(ABS_MT_POSITION_X) },
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_KEY) },
	},
	{ }
};

static struct input_handler bl_input_handler = {
	.event		= bl_input_event,
	.connect	= bl_input_connect,
	.disconnect	= bl_input_disconnect,
	.name		= "exynos5420-bl-boost",
	.id_table	= bl_input_ids,
};
static bool bl_input_registered;

static int bl_pm_notify(struct notifier_block *nb, unsigned long ev, void *p)
{
	switch (ev) {
	case PM_SUSPEND_PREPARE:
		/* the suspend path switches CPU0 itself and resumes on the A15s */
		WRITE_ONCE(bl_frozen, true);
		if (bl_to_a15(5)) {
			/* no PM_POST_SUSPEND for the notifier that failed */
			WRITE_ONCE(bl_frozen, false);
			bl_request();
			return NOTIFY_BAD;
		}
		break;
	case PM_POST_SUSPEND:
		WRITE_ONCE(bl_frozen, false);
		bl_request();
		break;
	}
	return NOTIFY_OK;
}

/*
 * A reset keeps the CPU supplies. Restart from the A15s, where bl_suspend()
 * then sets a voltage that is enough for the boot loader.
 */
static int bl_reboot_notify(struct notifier_block *nb, unsigned long ev, void *p)
{
	WRITE_ONCE(bl_frozen, true);
	bl_to_a15(50);
	return NOTIFY_OK;
}

static struct notifier_block bl_reboot_nb = {
	.notifier_call = bl_reboot_notify,
};

/*
 * Before cpu_hotplug_pm_callback() (priority 0), which disables CPU hotplug
 * at PM_SUSPEND_PREPARE: the migration takes CPUs 1-3 offline.
 */
static struct notifier_block bl_pm_nb = {
	.notifier_call = bl_pm_notify,
	.priority = 1,
};

static void bl_put_cluster(struct bl_cluster *c, const struct cpumask *cpus)
{
	if (c->have_table && cpus)
		dev_pm_opp_of_cpumask_remove_table(cpus);
	else if (c->have_table)
		dev_pm_opp_of_remove_table(c->dev);
	if (c->opp_token > 0)
		dev_pm_opp_put_regulators(c->opp_token);
	if (!IS_ERR_OR_NULL(c->clk))
		clk_put(c->clk);
	c->have_table = false;
	c->opp_token = 0;
	c->clk = NULL;
}

/* @cpus: the CPUs that share the table of @dev, NULL if it is no CPU */
static int bl_get_cluster(struct bl_cluster *c, struct device *dev,
			  const struct cpumask *cpus)
{
	const char *reg[] = { "cpu", NULL };
	unsigned long hz = 0;
	int ret;

	c->dev = dev;
	if (!c->dev)
		return -ENODEV;
	c->clk = clk_get(c->dev, NULL);
	if (IS_ERR(c->clk))
		return PTR_ERR(c->clk);
	c->opp_token = dev_pm_opp_set_regulators(c->dev, reg);
	if (c->opp_token < 0)
		return c->opp_token;
	ret = cpus ? dev_pm_opp_of_cpumask_add_table(cpus) :
		     dev_pm_opp_of_add_table(c->dev);
	if (ret)
		return ret;
	c->have_table = true;

	c->nr = 0;
	while (c->nr < BL_MAX_OPPS) {
		struct dev_pm_opp *opp = dev_pm_opp_find_freq_ceil(c->dev, &hz);
		bool turbo;

		if (IS_ERR(opp))
			break;
		turbo = dev_pm_opp_is_turbo(opp);
		dev_pm_opp_put(opp);
		if (!turbo)
			c->khz[c->nr++] = hz / 1000;
		hz++;
	}
	return c->nr ? 0 : -ENODEV;
}

static struct cpumask bl_a15_cpus;

static int bl_probe(struct platform_device *pdev)
{
	struct bl_cluster *a15 = &bl[EXYNOS5420_CLUSTER_A15];
	struct bl_cluster *kfc = &bl[EXYNOS5420_CLUSTER_KFC];
	struct cpufreq_policy *policy;
	unsigned int i, n = 0;
	int ret;

	if (cpufreq_get_current_driver()) {
		pr_err("another cpufreq driver (%s) is bound: unbind cpufreq-dt first\n",
		       cpufreq_get_current_driver());
		return -EBUSY;
	}
	if (exynos5420_cluster_current() != EXYNOS5420_CLUSTER_A15)
		return -EBUSY;

	for (i = 0; i < 4; i++)
		cpumask_set_cpu(i, &bl_a15_cpus);
	ret = bl_get_cluster(a15, get_cpu_device(0), &bl_a15_cpus);
	if (!ret)
		ret = bl_get_cluster(kfc, exynos5420_kfc_device(), NULL);
	if (ret) {
		dev_err_probe(&pdev->dev, ret, "OPP setup failed\n");
		goto put;
	}

	bl_table = kcalloc(a15->nr + kfc->nr + 1, sizeof(*bl_table), GFP_KERNEL);
	if (!bl_table) {
		ret = -ENOMEM;
		goto put;
	}
	if (kfc_scale_pct < 10 || kfc_scale_pct > 100) {
		ret = -EINVAL;
		goto put;
	}
	for (i = 0; i < kfc->nr; i++, n++) {
		bl_table[n].frequency = kfc->khz[i] / 100 * kfc_scale_pct;
		bl_table[n].driver_data = kfc->khz[i] | BL_KFC;
	}
	for (bl_a15_lo = 0; bl_a15_lo < a15->nr - 1 &&
	     a15->khz[bl_a15_lo] < a15_min_khz; bl_a15_lo++)
		;
	for (i = bl_a15_lo; i < a15->nr; i++, n++) {
		if (a15->khz[i] <= bl_table[n - 1].frequency) {
			pr_err("A15 %u kHz overlaps the A7 range\n", a15->khz[i]);
			ret = -EINVAL;
			goto put;
		}
		bl_table[n].frequency = a15->khz[i];
		bl_table[n].driver_data = a15->khz[i];
	}
	bl_max_khz = bl_table[n - 1].frequency;
	bl_table[n].frequency = CPUFREQ_TABLE_END;

	INIT_DELAYED_WORK(&bl_work, bl_work_fn);
	bl_reset_demand();
	WRITE_ONCE(bl_frozen, false);
	ret = register_pm_notifier(&bl_pm_nb);
	if (ret)
		goto put;
	register_reboot_notifier(&bl_reboot_nb);
	ret = cpufreq_register_driver(&bl_driver);
	if (ret) {
		WRITE_ONCE(bl_frozen, true);
		cancel_delayed_work_sync(&bl_work);
		unregister_reboot_notifier(&bl_reboot_nb);
		unregister_pm_notifier(&bl_pm_nb);
		goto put;
	}

	policy = cpufreq_cpu_get(0);
	if (policy) {
		ret = freq_qos_add_request(&policy->constraints, &bl_min_req,
					   FREQ_QOS_MIN, enable ? 0 : bl_a15_min());
		bl_min_req_added = ret >= 0;
		ret = freq_qos_add_request(&policy->constraints, &bl_boost_req,
					   FREQ_QOS_MIN, 0);
		bl_boost_req_added = ret >= 0;
		cpufreq_cpu_put(policy);
	}
	INIT_DELAYED_WORK(&bl_boost_work, bl_boost_fn);
	spin_lock_irq(&bl_input_lock);
	bl_active = false;
	bl_input_ready = bl_boost_req_added;
	spin_unlock_irq(&bl_input_lock);
	bl_input_registered = !input_register_handler(&bl_input_handler);
	pr_info("A7 %u-%u MHz (as %u-%u), A15 %u-%u MHz, %s\n",
		kfc->khz[0] / 1000, kfc->khz[kfc->nr - 1] / 1000,
		kfc->khz[0] / 1000 * kfc_scale_pct / 100,
		kfc->khz[kfc->nr - 1] / 1000 * kfc_scale_pct / 100,
		bl_a15_min() / 1000, a15->khz[a15->nr - 1] / 1000,
		enable ? "A7 enabled" : "A15 only (enable=1 for the A7s)");
	pr_info("migrate up %u ms / down %u ms / min %u ms, input boost %u MHz for %u ms\n",
		up_ms, down_ms, min_residency_ms, boost_khz / 1000, boost_ms);
	return 0;

put:
	kfree(bl_table);
	bl_table = NULL;
	bl_put_cluster(kfc, NULL);
	bl_put_cluster(a15, &bl_a15_cpus);
	return ret;
}
static void bl_remove(struct platform_device *pdev)
{
	if (bl_input_registered)
		input_unregister_handler(&bl_input_handler);
	bl_input_registered = false;
	spin_lock_irq(&bl_input_lock);
	bl_input_ready = false;
	spin_unlock_irq(&bl_input_lock);
	cancel_delayed_work_sync(&bl_boost_work);
	WRITE_ONCE(bl_frozen, true);
	bl_to_a15(50);
	if (bl_boost_req_added)
		freq_qos_remove_request(&bl_boost_req);
	bl_boost_req_added = false;
	if (bl_min_req_added)
		freq_qos_remove_request(&bl_min_req);
	bl_min_req_added = false;
	cpufreq_unregister_driver(&bl_driver);
	cancel_delayed_work_sync(&bl_work);
	unregister_reboot_notifier(&bl_reboot_nb);
	unregister_pm_notifier(&bl_pm_nb);
	kfree(bl_table);
	bl_put_cluster(&bl[EXYNOS5420_CLUSTER_KFC], NULL);
	bl_put_cluster(&bl[EXYNOS5420_CLUSTER_A15], &bl_a15_cpus);
	bl_table = NULL;
}

static struct platform_driver bl_platform_driver = {
	.probe	= bl_probe,
	.remove	= bl_remove,
	.driver	= { .name = "exynos5420-bl-cpufreq" },
};
static struct platform_device *bl_pdev;

static int __init bl_cpufreq_init(void)
{
	int ret;

	if (!exynos5420_bl_cpufreq_wanted())
		return -ENODEV;
	bl_wq = alloc_workqueue("bl-cpufreq", WQ_UNBOUND | WQ_HIGHPRI, 1);
	if (!bl_wq)
		return -ENOMEM;
	ret = platform_driver_register(&bl_platform_driver);
	if (ret) {
		destroy_workqueue(bl_wq);
		return ret;
	}
	bl_pdev = platform_device_register_simple("exynos5420-bl-cpufreq", -1, NULL, 0);
	if (IS_ERR(bl_pdev)) {
		platform_driver_unregister(&bl_platform_driver);
		destroy_workqueue(bl_wq);
		return PTR_ERR(bl_pdev);
	}
	return 0;
}
module_init(bl_cpufreq_init);

static void __exit bl_cpufreq_exit(void)
{
	platform_device_unregister(bl_pdev);
	platform_driver_unregister(&bl_platform_driver);
	destroy_workqueue(bl_wq);
}
module_exit(bl_cpufreq_exit);

MODULE_DESCRIPTION("Exynos5420 A15/A7 cluster-migrating cpufreq (no CCI)");
MODULE_LICENSE("GPL");
