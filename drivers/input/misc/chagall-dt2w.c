// SPDX-License-Identifier: GPL-2.0-only
/*
 * Double-tap-to-wake input handler for the Samsung Galaxy Tab S 10.5.
 *
 * Listens passively to the touchscreen and optional flip-cover lid switch
 * and emits KEY_WAKEUP from a separate virtual input device when enabled
 * and armed. In that state the touchscreen also ends system sleep, and the
 * touch that did it counts as the first tap.
 *
 * Copyright (C) 2026 eightscrow
 */

#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/suspend.h>

#define DT2W_TOUCHSCREEN	"Synaptics s5710"
#define DT2W_TAP_MAX_MS		300
#define DT2W_GAP_MAX_MS		400
#define DT2W_LOCKOUT_MS		1000
#define DT2W_HOLD_MS		1000	/* stay awake for the second tap */
#define DT2W_TAP_MOVE_PCT	3
#define DT2W_DOUBLE_DIST_PCT	8
#define DT2W_MAX_SLOTS		16

static bool enabled;
module_param(enabled, bool, 0664);
MODULE_PARM_DESC(enabled, "Enable double-tap-to-wake detection");

static bool armed;
module_param(armed, bool, 0664);
MODULE_PARM_DESC(armed, "Arm double-tap-to-wake while the display is off");

struct chagall_dt2w_ctx {
	struct input_dev *vdev;
	spinlock_t lock;

	struct notifier_block pm_nb;
	struct wakeup_source *hold_ws;	/* waits for the second tap */
	struct device *wake_dev;	/* the touchscreen controller */
	struct wakeup_source *wake_ws;	/* active after it ended sleep */
	bool after_wake;

	bool lid_closed;
	int x_range;
	int y_range;

	int slot;
	unsigned long slot_mask;
	bool has_btn_touch;
	bool btn_touch;
	bool prev_down;
	bool multi_touch;

	int cur_x;
	int cur_y;
	int down_x;
	int down_y;
	int max_dx;
	int max_dy;
	ktime_t down_time;

	bool have_first_tap;
	int first_x;
	int first_y;
	ktime_t first_up_time;
	ktime_t lockout_until;
};

struct chagall_dt2w_handle {
	struct input_handle handle;
	bool is_touch;
	bool is_lid;
};

static struct chagall_dt2w_ctx *dt2w_ctx;

static void dt2w_reset_locked(struct chagall_dt2w_ctx *ctx)
{
	ctx->have_first_tap = false;
	ctx->multi_touch = false;
	ctx->max_dx = 0;
	ctx->max_dy = 0;
}

/*
 * Is this the second tap after a touch that ended system sleep? The system
 * takes about as long to resume as a tap lasts, so a finger that is on the
 * screen by then is taken for the second tap already.
 */
static bool dt2w_after_wake_locked(struct chagall_dt2w_ctx *ctx, ktime_t now)
{
	struct wakeup_source *ws = ctx->wake_ws;
	s64 ms;

	if (!ws || !ws->active)
		return false;
	ms = ktime_ms_delta(now, ws->last_time);
	return ms >= 0 && ms <= DT2W_TAP_MAX_MS + DT2W_GAP_MAX_MS;
}

static bool dt2w_handle_sync_locked(struct chagall_dt2w_ctx *ctx)
{
	bool is_down = ctx->has_btn_touch ? ctx->btn_touch : !!(ctx->slot_mask & BIT(0));
	bool active = READ_ONCE(enabled) && READ_ONCE(armed) && !ctx->lid_closed;
	bool emit_wakeup = false;
	ktime_t now;

	if (!active) {
		dt2w_reset_locked(ctx);
		ctx->prev_down = is_down;
		return false;
	}

	now = ktime_get();

	if (!ctx->prev_down && is_down) {
		ctx->down_time = now;
		ctx->after_wake = dt2w_after_wake_locked(ctx, now);
		ctx->down_x = ctx->cur_x;
		ctx->down_y = ctx->cur_y;
		ctx->max_dx = 0;
		ctx->max_dy = 0;
		ctx->multi_touch = hweight_long(ctx->slot_mask) > 1;
	} else if (ctx->prev_down && is_down) {
		int dx = abs(ctx->cur_x - ctx->down_x);
		int dy = abs(ctx->cur_y - ctx->down_y);

		if (dx > ctx->max_dx)
			ctx->max_dx = dx;
		if (dy > ctx->max_dy)
			ctx->max_dy = dy;
		if (hweight_long(ctx->slot_mask) > 1)
			ctx->multi_touch = true;
	} else if (ctx->prev_down && !is_down) {
		s64 tap_ms = ktime_ms_delta(now, ctx->down_time);
		int max_move_x = max(1, (ctx->x_range * DT2W_TAP_MOVE_PCT) / 100);
		int max_move_y = max(1, (ctx->y_range * DT2W_TAP_MOVE_PCT) / 100);
		bool valid_tap = !ctx->multi_touch &&
				 tap_ms >= 0 && tap_ms <= DT2W_TAP_MAX_MS &&
				 ctx->max_dx <= max_move_x &&
				 ctx->max_dy <= max_move_y;

		if (valid_tap && ktime_compare(now, ctx->lockout_until) >= 0) {
			int max_dist_x = max(1, (ctx->x_range * DT2W_DOUBLE_DIST_PCT) / 100);
			int max_dist_y = max(1, (ctx->y_range * DT2W_DOUBLE_DIST_PCT) / 100);

			/* The gap runs from the first release to the second press. */
			if (ctx->after_wake ||
			    (ctx->have_first_tap &&
			     ktime_ms_delta(ctx->down_time, ctx->first_up_time) <=
			     DT2W_GAP_MAX_MS &&
			     abs(ctx->down_x - ctx->first_x) <= max_dist_x &&
			     abs(ctx->down_y - ctx->first_y) <= max_dist_y)) {
				ctx->have_first_tap = false;
				ctx->lockout_until = ktime_add_ms(now, DT2W_LOCKOUT_MS);
				emit_wakeup = true;
			} else {
				ctx->have_first_tap = true;
				ctx->first_up_time = now;
				ctx->first_x = ctx->down_x;
				ctx->first_y = ctx->down_y;
				__pm_wakeup_event(ctx->hold_ws, DT2W_HOLD_MS);
			}
		} else {
			ctx->have_first_tap = false;
		}
		ctx->multi_touch = false;
	}

	ctx->prev_down = is_down;
	return emit_wakeup;
}

static void chagall_dt2w_event(struct input_handle *handle, unsigned int type,
			       unsigned int code, int value)
{
	struct chagall_dt2w_handle *h = container_of(handle,
						     struct chagall_dt2w_handle,
						     handle);
	struct chagall_dt2w_ctx *ctx = dt2w_ctx;
	unsigned long flags;
	bool emit_wakeup = false;

	spin_lock_irqsave(&ctx->lock, flags);

	if (h->is_lid && type == EV_SW && code == SW_LID) {
		ctx->lid_closed = !!value;
		if (ctx->lid_closed)
			dt2w_reset_locked(ctx);
		spin_unlock_irqrestore(&ctx->lock, flags);
		return;
	}

	if (!h->is_touch) {
		spin_unlock_irqrestore(&ctx->lock, flags);
		return;
	}

	switch (type) {
	case EV_ABS:
		switch (code) {
		case ABS_MT_SLOT:
			ctx->slot = value;
			break;
		case ABS_MT_TRACKING_ID:
			if (ctx->slot >= 0 && ctx->slot < DT2W_MAX_SLOTS) {
				if (value >= 0)
					ctx->slot_mask |= BIT(ctx->slot);
				else
					ctx->slot_mask &= ~BIT(ctx->slot);
			}
			if (ctx->slot > 0 && value >= 0)
				ctx->multi_touch = true;
			break;
		case ABS_MT_POSITION_X:
		case ABS_X:
			if (ctx->slot == 0 || code == ABS_X)
				ctx->cur_x = value;
			break;
		case ABS_MT_POSITION_Y:
		case ABS_Y:
			if (ctx->slot == 0 || code == ABS_Y)
				ctx->cur_y = value;
			break;
		}
		break;
	case EV_KEY:
		if (code == BTN_TOUCH) {
			ctx->has_btn_touch = true;
			ctx->btn_touch = !!value;
		}
		break;
	case EV_SYN:
		if (code == SYN_REPORT)
			emit_wakeup = dt2w_handle_sync_locked(ctx);
		break;
	}

	spin_unlock_irqrestore(&ctx->lock, flags);

	if (emit_wakeup) {
		input_report_key(ctx->vdev, KEY_WAKEUP, 1);
		input_sync(ctx->vdev);
		input_report_key(ctx->vdev, KEY_WAKEUP, 0);
		input_sync(ctx->vdev);
	}
}

static bool chagall_dt2w_is_touch(struct input_dev *dev)
{
	return dev->name && !strcmp(dev->name, DT2W_TOUCHSCREEN);
}

static bool chagall_dt2w_is_lid(struct input_dev *dev)
{
	return test_bit(EV_SW, dev->evbit) && test_bit(SW_LID, dev->swbit);
}

static bool chagall_dt2w_match(struct input_handler *handler,
			       struct input_dev *dev)
{
	if (dt2w_ctx && dev == dt2w_ctx->vdev)
		return false;

	return chagall_dt2w_is_touch(dev) || chagall_dt2w_is_lid(dev);
}

static void dt2w_drop_wake_dev(struct chagall_dt2w_ctx *ctx)
{
	unsigned long flags;

	spin_lock_irqsave(&ctx->lock, flags);
	ctx->wake_ws = NULL;
	spin_unlock_irqrestore(&ctx->lock, flags);
	put_device(ctx->wake_dev);
	ctx->wake_dev = NULL;
}

static int chagall_dt2w_connect(struct input_handler *handler,
				struct input_dev *dev,
				const struct input_device_id *id)
{
	struct chagall_dt2w_handle *h;
	struct chagall_dt2w_ctx *ctx = dt2w_ctx;
	unsigned long flags;
	int ret;

	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;

	h->handle.dev = dev;
	h->handle.handler = handler;
	h->handle.name = "chagall-dt2w";
	h->is_touch = chagall_dt2w_is_touch(dev);
	h->is_lid = chagall_dt2w_is_lid(dev);

	if (h->is_touch) {
		struct device *wake_dev = dev->dev.parent;

		while (wake_dev && !device_can_wakeup(wake_dev))
			wake_dev = wake_dev->parent;
		ctx->wake_dev = get_device(wake_dev);
	}

	ret = input_register_handle(&h->handle);
	if (ret)
		goto err_free;

	ret = input_open_device(&h->handle);
	if (ret)
		goto err_unregister;

	spin_lock_irqsave(&ctx->lock, flags);
	if (h->is_touch) {
		int xr = 0, yr = 0;

		if (test_bit(ABS_MT_POSITION_X, dev->absbit))
			xr = input_abs_get_max(dev, ABS_MT_POSITION_X) -
			     input_abs_get_min(dev, ABS_MT_POSITION_X);
		else if (test_bit(ABS_X, dev->absbit))
			xr = input_abs_get_max(dev, ABS_X) -
			     input_abs_get_min(dev, ABS_X);

		if (test_bit(ABS_MT_POSITION_Y, dev->absbit))
			yr = input_abs_get_max(dev, ABS_MT_POSITION_Y) -
			     input_abs_get_min(dev, ABS_MT_POSITION_Y);
		else if (test_bit(ABS_Y, dev->absbit))
			yr = input_abs_get_max(dev, ABS_Y) -
			     input_abs_get_min(dev, ABS_Y);

		ctx->x_range = xr > 0 ? xr : 2560;
		ctx->y_range = yr > 0 ? yr : 1600;
		ctx->slot = 0;
		ctx->slot_mask = 0;
		ctx->has_btn_touch = test_bit(BTN_TOUCH, dev->keybit);
		ctx->btn_touch = false;
		ctx->prev_down = false;
		dt2w_reset_locked(ctx);
	}
	if (h->is_lid)
		ctx->lid_closed = !!test_bit(SW_LID, dev->sw);
	spin_unlock_irqrestore(&ctx->lock, flags);

	return 0;

err_unregister:
	input_unregister_handle(&h->handle);
err_free:
	if (h->is_touch)
		dt2w_drop_wake_dev(ctx);
	kfree(h);
	return ret;
}

static void chagall_dt2w_disconnect(struct input_handle *handle)
{
	struct chagall_dt2w_handle *h = container_of(handle,
						     struct chagall_dt2w_handle,
						     handle);

	input_close_device(handle);
	input_unregister_handle(handle);
	if (h->is_touch)
		dt2w_drop_wake_dev(dt2w_ctx);
	kfree(h);
}

/* Let the touchscreen end system sleep only while double taps count */
static int chagall_dt2w_pm_event(struct notifier_block *nb,
				 unsigned long event, void *unused)
{
	struct chagall_dt2w_ctx *ctx = container_of(nb, struct chagall_dt2w_ctx,
						    pm_nb);
	unsigned long flags;
	bool wake;

	if (event != PM_SUSPEND_PREPARE || !ctx->wake_dev)
		return NOTIFY_DONE;

	spin_lock_irqsave(&ctx->lock, flags);
	wake = READ_ONCE(enabled) && READ_ONCE(armed) && !ctx->lid_closed;
	ctx->wake_ws = NULL;
	spin_unlock_irqrestore(&ctx->lock, flags);

	if (wake != device_may_wakeup(ctx->wake_dev))
		device_set_wakeup_enable(ctx->wake_dev, wake);

	spin_lock_irqsave(&ctx->lock, flags);
	ctx->wake_ws = ctx->wake_dev->power.wakeup;
	spin_unlock_irqrestore(&ctx->lock, flags);

	return NOTIFY_OK;
}

static const struct input_device_id chagall_dt2w_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT |
			 INPUT_DEVICE_ID_MATCH_ABSBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = { [BIT_WORD(ABS_MT_POSITION_X)] =
			    BIT_MASK(ABS_MT_POSITION_X) },
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT |
			 INPUT_DEVICE_ID_MATCH_SWBIT,
		.evbit = { BIT_MASK(EV_SW) },
		.swbit = { [BIT_WORD(SW_LID)] = BIT_MASK(SW_LID) },
	},
	{ },
};

static struct input_handler chagall_dt2w_handler = {
	.event = chagall_dt2w_event,
	.match = chagall_dt2w_match,
	.connect = chagall_dt2w_connect,
	.disconnect = chagall_dt2w_disconnect,
	.name = "chagall-dt2w",
	.id_table = chagall_dt2w_ids,
};

static int __init chagall_dt2w_init(void)
{
	struct chagall_dt2w_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	spin_lock_init(&ctx->lock);
	ctx->x_range = 2560;
	ctx->y_range = 1600;

	ctx->vdev = input_allocate_device();
	if (!ctx->vdev) {
		kfree(ctx);
		return -ENOMEM;
	}

	ctx->vdev->name = "chagall-dt2w";
	ctx->vdev->id.bustype = BUS_VIRTUAL;
	input_set_capability(ctx->vdev, EV_KEY, KEY_WAKEUP);

	ret = input_register_device(ctx->vdev);
	if (ret) {
		input_free_device(ctx->vdev);
		kfree(ctx);
		return ret;
	}

	ctx->hold_ws = wakeup_source_register(NULL, "chagall-dt2w");
	dt2w_ctx = ctx;

	ret = input_register_handler(&chagall_dt2w_handler);
	if (ret) {
		dt2w_ctx = NULL;
		wakeup_source_unregister(ctx->hold_ws);
		input_unregister_device(ctx->vdev);
		kfree(ctx);
		return ret;
	}

	ctx->pm_nb.notifier_call = chagall_dt2w_pm_event;
	register_pm_notifier(&ctx->pm_nb);

	return 0;
}

static void __exit chagall_dt2w_exit(void)
{
	unregister_pm_notifier(&dt2w_ctx->pm_nb);
	input_unregister_handler(&chagall_dt2w_handler);
	if (dt2w_ctx) {
		wakeup_source_unregister(dt2w_ctx->hold_ws);
		input_unregister_device(dt2w_ctx->vdev);
		kfree(dt2w_ctx);
		dt2w_ctx = NULL;
	}
}

module_init(chagall_dt2w_init);
module_exit(chagall_dt2w_exit);

MODULE_DESCRIPTION("Double-tap wake input handler for Samsung Galaxy Tab S");
MODULE_LICENSE("GPL");
