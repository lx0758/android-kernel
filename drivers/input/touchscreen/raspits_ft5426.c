// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT5426 touchscreen driver for the Raspberry Pi 7" panel.
 *
 * The board's DSI connector exposes only I2C and no touch interrupt line,
 * so this driver polls the controller at a fixed rate instead of using an
 * IRQ.  Coordinates and orientation are taken from the device tree.
 *
 * The controller latches a new report into a register window at its own
 * report rate, so every poll reads the status byte and the point records in
 * one burst.  Reading the status and the coordinates with two separate
 * transfers can mix two frames, which pairs a "pressed" status with the
 * coordinates of the next (or an already lifted) contact and makes the
 * pointer teleport.  Each point is also validated against its event flag and
 * keyed by the contact id assigned by the controller, so a second finger, a
 * ghost point or a lift can never be reported with another contact's
 * coordinates.
 *
 * On top of that a spike gate drops samples that cross more than half of an
 * axis in one poll, and a dead band removes the one to two pixel flicker of a
 * resting finger.  The dead band is left as soon as the contact moves, so a
 * drag never steps or stalls; both filters only hold impossible samples and
 * add no latency to real motion.
 *
 * While the display is off and the user enabled "tap to wake", the driver
 * also watches the same frame stream for a double tap and reports KEY_WAKEUP
 * instead of forwarding the touches.  The product keeps the system out of
 * auto-suspend, so the poll loop is still running at that point; the DSI
 * connector has no touch interrupt line, so a suspended system cannot be
 * woken this way.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/ktime.h>
#include <linux/kstrtox.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include "raspits_ft5426.h"

/* Give up on a stuck contact after this many consecutive failed polls. */
#define FT5426_MAX_READ_ERRORS	10

struct ft5426_point {
	u16 prev_x;			/* last accepted raw sample */
	u16 prev_y;
	u16 report_x;			/* last position forwarded to input */
	u16 report_y;
	u8 seen;			/* consecutive polls this contact was present */
	u8 missing;			/* consecutive polls this contact was absent */
	bool tracking;			/* finger is moving, bypass the dead band */
	bool down;			/* forwarded to the input layer as down */
};

/* One completed tap, kept until the next tap can form a double tap. */
struct ft5426_tap {
	bool valid;
	ktime_t time;			/* press time of the tap */
	u16 x;
	u16 y;
};

struct ft5426_data {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct delayed_work work;
	struct mutex lock;	/* protects stopping, work scheduling and sysfs */
	bool stopping;
	u8 read_errors;
	u8 fw_version;
	u16 gate_x;			/* max plausible jump per poll, per axis */
	u16 gate_y;
	struct ft5426_point points[FT5426_MAX_TOUCH_POINTS];

	/* Double-tap gesture state (only used while gesture_wake is set). */
	bool gesture_wake;
	bool gesture_down;
	ktime_t press_time;
	ktime_t cooldown_until;
	u16 press_x;
	u16 press_y;
	u32 press_move2;
	struct ft5426_tap last_tap;
};

static int ft5426_read(struct i2c_client *client, u8 reg, u8 *buf, int len)
{
	struct i2c_msg msgs[] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;

	return ret == 2 ? 0 : -EIO;
}

static int ft5426_read_reg(struct i2c_client *client, u8 reg, u8 *val)
{
	return ft5426_read(client, reg, val, 1);
}

static int ft5426_detect(struct i2c_client *client, u8 *fw_version)
{
	u8 version;
	int ret = -ENODEV;
	int i;

	for (i = 0; i < 5; i++) {
		ret = ft5426_read_reg(client, FT5426_REG_FW_VER, &version);
		if (!ret)
			break;
		if (ret != -ENXIO && ret != -EAGAIN)
			break;
		msleep(100);
	}

	/*
	 * -ENXIO/-EAGAIN can mean the I2C bus is not usable yet (for example
	 * the panel is still powering up); let the driver core retry later.
	 * Any other error means the controller is not there.
	 */
	if (ret == -ENXIO || ret == -EAGAIN) {
		dev_dbg(&client->dev, "FT5426 not ready yet: %d\n", ret);
		return -EPROBE_DEFER;
	}

	if (ret) {
		dev_err(&client->dev, "FT5426 not responding: %d\n", ret);
		return -ENODEV;
	}

	*fw_version = version;
	return 0;
}

/*
 * Spike gate: a sample that crosses more than half of the axis range in one
 * poll is a controller glitch and the previous position is kept.  Every other
 * sample is forwarded as-is, so real motion (including a fast flick) never
 * gains a poll of latency.
 */
static u16 ft5426_gate_axis(u16 sample, u16 *prev, u16 limit)
{
	if (abs((int)sample - (int)*prev) > (int)limit)
		return *prev;

	*prev = sample;
	return sample;
}

/*
 * Dead band only until the contact starts moving: below FT5426_START_MOVE_PX
 * a change is sensor flicker, but after the first move every change is
 * forwarded for the rest of the touch, so slow drags move smoothly and never
 * re-enter the dead band between controller updates.
 */
static bool ft5426_accept_position(u16 *reported, u16 sample, bool *tracking)
{
	int delta = abs((int)sample - (int)*reported);

	if (!*tracking && delta < FT5426_START_MOVE_PX)
		return false;

	*reported = sample;
	*tracking = true;
	return true;
}

static void ft5426_report_point(struct ft5426_data *ts, u8 id)
{
	struct ft5426_point *pt = &ts->points[id];

	input_mt_slot(ts->input, id);
	input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
	input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, 1);
	touchscreen_report_pos(ts->input, &ts->prop, pt->report_x,
			       pt->report_y, true);
	pt->down = true;
}

static void ft5426_sync(struct ft5426_data *ts)
{
	input_mt_report_pointer_emulation(ts->input, true);
	input_sync(ts->input);
}

/* Release every contact the input layer still sees as down. */
static bool ft5426_release_all(struct ft5426_data *ts)
{
	int id;
	bool released = false;

	for (id = 0; id < FT5426_MAX_TOUCH_POINTS; id++) {
		struct ft5426_point *pt = &ts->points[id];

		if (!pt->down)
			continue;

		input_mt_slot(ts->input, id);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
		pt->down = false;
		pt->seen = 0;
		pt->missing = 0;
		pt->tracking = false;
		released = true;
	}

	return released;
}

static int ft5426_pick_slot(const bool *present, u8 preferred)
{
	int i;

	if (preferred < FT5426_MAX_TOUCH_POINTS && !present[preferred])
		return preferred;

	for (i = 0; i < FT5426_MAX_TOUCH_POINTS; i++)
		if (!present[i])
			return i;

	return -1;
}

static u32 ft5426_dist2(u16 x1, u16 y1, u16 x2, u16 y2)
{
	s32 dx = (s32)x1 - (s32)x2;
	s32 dy = (s32)y1 - (s32)y2;

	return dx * dx + dy * dy;
}

/* Report a wake key so the framework turns the display back on. */
static void ft5426_wake(struct ft5426_data *ts, ktime_t now)
{
	struct input_dev *input = ts->input;

	input_report_key(input, KEY_WAKEUP, 1);
	input_sync(input);
	input_report_key(input, KEY_WAKEUP, 0);
	input_sync(input);

	ts->cooldown_until = ktime_add_ms(now, FT5426_WAKE_COOLDOWN_MS);
	ts->gesture_down = false;
	ts->last_tap.valid = false;
	dev_dbg(&ts->client->dev, "double tap: wake key sent\n");
}

/*
 * Gesture mode consumes the frame instead of forwarding it: a tap is a short
 * press that does not move, a double tap is two taps close in time and place.
 * The first tap is only stored; if the second one matches, a wake key is sent.
 */
static void ft5426_gesture_frame(struct ft5426_data *ts, const bool *present,
				 const u16 *raw_x, const u16 *raw_y)
{
	ktime_t now = ktime_get();
	int id;
	int active = -1;
	s64 gap;

	/* One wake is enough until the display has had time to come back. */
	if (ktime_before(now, ts->cooldown_until))
		return;

	for (id = 0; id < FT5426_MAX_TOUCH_POINTS; id++) {
		if (!present[id])
			continue;
		active = id;
		break;
	}

	if (active >= 0) {
		if (!ts->gesture_down) {
			ts->gesture_down = true;
			ts->press_time = now;
			ts->press_x = raw_x[active];
			ts->press_y = raw_y[active];
			ts->press_move2 = 0;
			return;
		}

		ts->press_move2 = max(ts->press_move2,
				      ft5426_dist2(raw_x[active], raw_y[active],
						   ts->press_x, ts->press_y));
		return;
	}

	if (!ts->gesture_down)
		return;

	ts->gesture_down = false;

	/* Held too long or dragged: not a tap, and it breaks any sequence. */
	if (ktime_ms_delta(now, ts->press_time) > FT5426_TAP_MAX_HOLD_MS ||
	    ts->press_move2 > FT5426_TAP_MAX_MOVE_PX * FT5426_TAP_MAX_MOVE_PX) {
		ts->last_tap.valid = false;
		return;
	}

	if (ts->last_tap.valid) {
		gap = ktime_ms_delta(ts->press_time, ts->last_tap.time);
		if (gap >= 0 && gap <= FT5426_TAP_GAP_MS &&
		    ft5426_dist2(ts->press_x, ts->press_y, ts->last_tap.x,
				 ts->last_tap.y) <=
			    FT5426_TAP_MAX_DIST_PX * FT5426_TAP_MAX_DIST_PX) {
			ft5426_wake(ts, now);
			return;
		}
	}

	ts->last_tap.valid = true;
	ts->last_tap.time = ts->press_time;
	ts->last_tap.x = ts->press_x;
	ts->last_tap.y = ts->press_y;
}

static ssize_t gesture_wake_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct ft5426_data *ts = i2c_get_clientdata(to_i2c_client(dev));

	return sysfs_emit(buf, "%d\n", ts->gesture_wake ? 1 : 0);
}

static ssize_t gesture_wake_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct ft5426_data *ts = i2c_get_clientdata(to_i2c_client(dev));
	bool enable;
	int ret;
	int id;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&ts->lock);
	if (ts->stopping) {
		mutex_unlock(&ts->lock);
		return -EBUSY;
	}
	if (ts->gesture_wake != enable) {
		ts->gesture_wake = enable;
		ts->gesture_down = false;
		ts->last_tap.valid = false;
		ts->cooldown_until = 0;
		for (id = 0; id < FT5426_MAX_TOUCH_POINTS; id++) {
			ts->points[id].seen = 0;
			ts->points[id].missing = 0;
			ts->points[id].tracking = false;
		}

		/*
		 * Entering gesture mode with a finger down would otherwise
		 * leave the slot reported as down until the next touch.
		 */
		if (enable && ft5426_release_all(ts))
			ft5426_sync(ts);
	}
	mutex_unlock(&ts->lock);

	return count;
}
static DEVICE_ATTR_RW(gesture_wake);

static ssize_t fw_version_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct ft5426_data *ts = i2c_get_clientdata(to_i2c_client(dev));

	return sysfs_emit(buf, "0x%02x\n", ts->fw_version);
}
static DEVICE_ATTR_RO(fw_version);

static struct attribute *ft5426_attrs[] = {
	&dev_attr_gesture_wake.attr,
	&dev_attr_fw_version.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ft5426);

static void ft5426_work(struct work_struct *work)
{
	struct ft5426_data *ts = container_of(to_delayed_work(work),
					      struct ft5426_data, work);
	struct i2c_client *client = ts->client;
	struct input_dev *input = ts->input;
	u8 buf[1 + FT5426_POINT_LEN * FT5426_MAX_TOUCH_POINTS];
	u16 raw_x[FT5426_MAX_TOUCH_POINTS];
	u16 raw_y[FT5426_MAX_TOUCH_POINTS];
	bool present[FT5426_MAX_TOUCH_POINTS] = { false };
	bool dirty = false;
	u8 status;
	int i, id;
	int ret;

	mutex_lock(&ts->lock);
	if (ts->stopping)
		goto out_unlock;

	/*
	 * A single burst from TD_STATUS through P5 keeps status and
	 * coordinates within one controller frame.
	 */
	ret = ft5426_read(client, FT5426_REG_TD_STATUS, buf, sizeof(buf));
	if (ret) {
		dev_warn_ratelimited(&client->dev, "frame read failed: %d\n", ret);
		ts->gesture_down = false;
		/*
		 * A short glitch (the camera shares this bus) is harmless and
		 * the next poll recovers.  A series of failures means the
		 * controller stopped answering: drop the contacts instead of
		 * leaving a finger stuck down on screen.
		 */
		if (++ts->read_errors >= FT5426_MAX_READ_ERRORS) {
			ts->read_errors = 0;
			if (ft5426_release_all(ts))
				ft5426_sync(ts);
		}
		goto out_resched;
	}
	ts->read_errors = 0;

	status = buf[0] & 0x0f;
	if (status > FT5426_MAX_TOUCH_POINTS)
		status = FT5426_MAX_TOUCH_POINTS;

	for (i = 0; i < status; i++) {
		const u8 *p = &buf[1 + i * FT5426_POINT_LEN];
		u8 event = p[0] >> FT5426_EVENT_SHIFT;
		u8 slot;

		/* A lifted or reserved point carries no usable coordinates. */
		if (event != FT5426_EVENT_DOWN && event != FT5426_EVENT_CONTACT)
			continue;

		slot = (p[2] >> FT5426_ID_SHIFT) & FT5426_ID_MASK;
		slot = ft5426_pick_slot(present, slot);
		if (slot < 0)
			continue;

		present[slot] = true;
		raw_x[slot] = ((p[0] & 0x0f) << 8) | p[1];
		raw_y[slot] = ((p[2] & 0x0f) << 8) | p[3];
	}

	/*
	 * Gesture mode owns the frame: touches are not forwarded, the frame
	 * only feeds the double-tap detector.
	 */
	if (ts->gesture_wake) {
		ft5426_gesture_frame(ts, present, raw_x, raw_y);
		goto out_resched;
	}

	for (id = 0; id < FT5426_MAX_TOUCH_POINTS; id++) {
		struct ft5426_point *pt = &ts->points[id];
		u16 x, y;
		bool moved;

		if (!present[id]) {
			pt->seen = 0;
			if (!pt->down)
				continue;

			/*
			 * A single missed frame is common when the controller
			 * updates while we read; only release after it stays
			 * gone.  Otherwise a drag would be chopped into a
			 * series of taps.
			 */
			if (++pt->missing < FT5426_RELEASE_FRAMES)
				continue;

			input_mt_slot(input, id);
			input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
			pt->down = false;
			pt->missing = 0;
			dirty = true;
			continue;
		}

		pt->missing = 0;
		if (pt->seen == 0) {
			/* Seed the gate with the first sample of the contact. */
			pt->prev_x = raw_x[id];
			pt->prev_y = raw_y[id];
			x = raw_x[id];
			y = raw_y[id];
		} else {
			x = ft5426_gate_axis(raw_x[id], &pt->prev_x, ts->gate_x);
			y = ft5426_gate_axis(raw_y[id], &pt->prev_y, ts->gate_y);
		}

		if (pt->seen < FT5426_SETTLE_FRAMES)
			pt->seen++;
		if (pt->seen < FT5426_SETTLE_FRAMES)
			continue;

		if (!pt->down) {
			pt->report_x = x;
			pt->report_y = y;
			pt->tracking = false;
			ft5426_report_point(ts, id);
			dirty = true;
			continue;
		}

		moved = ft5426_accept_position(&pt->report_x, x, &pt->tracking);
		moved |= ft5426_accept_position(&pt->report_y, y, &pt->tracking);
		if (moved) {
			ft5426_report_point(ts, id);
			dirty = true;
		}
	}

	if (dirty)
		ft5426_sync(ts);

out_resched:
	if (!ts->stopping)
		schedule_delayed_work(&ts->work,
				      msecs_to_jiffies(FT5426_POLL_INTERVAL_MS));
out_unlock:
	mutex_unlock(&ts->lock);
}

static int ft5426_probe(struct i2c_client *client)
{
	struct ft5426_data *ts;
	struct input_dev *input;
	int ret;

	ts = devm_kzalloc(&client->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	mutex_init(&ts->lock);
	i2c_set_clientdata(client, ts);

	ret = ft5426_detect(client, &ts->fw_version);
	if (ret)
		return ret;

	input = devm_input_allocate_device(&client->dev);
	if (!input)
		return -ENOMEM;

	ts->input = input;
	input->name = "ft5426-touch";
	input->id.bustype = BUS_I2C;

	input_set_capability(input, EV_KEY, BTN_TOUCH);
	/* Only used by the double-tap gesture to wake the display. */
	input_set_capability(input, EV_KEY, KEY_WAKEUP);

	/*
	 * The axes must be registered before touchscreen_parse_properties(),
	 * otherwise touchscreen_set_params() refuses to apply the DT values
	 * and prop.max_x/max_y stay zero.
	 */
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, 0, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, 0, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);

	touchscreen_parse_properties(input, true, &ts->prop);
	if (!ts->prop.max_x || !ts->prop.max_y) {
		dev_err(&client->dev, "missing touchscreen-size-x/y in DT\n");
		return -EINVAL;
	}

	/*
	 * A glitch is only meaningful relative to the panel size; a real finger
	 * cannot cross half an axis within one poll.
	 */
	ts->gate_x = max_t(u16, ts->prop.max_x / FT5426_SPIKE_DIV, 1);
	ts->gate_y = max_t(u16, ts->prop.max_y / FT5426_SPIKE_DIV, 1);

	input_set_abs_params(input, ABS_X, 0, ts->prop.max_x, 0, 0);
	input_set_abs_params(input, ABS_Y, 0, ts->prop.max_y, 0, 0);

	ret = input_mt_init_slots(input, FT5426_MAX_TOUCH_POINTS,
				  INPUT_MT_DIRECT);
	if (ret)
		return ret;

	ret = input_register_device(input);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&ts->work, ft5426_work);
	schedule_delayed_work(&ts->work, 0);

	return 0;
}

static void ft5426_stop(struct ft5426_data *ts)
{
	mutex_lock(&ts->lock);
	ts->stopping = true;
	mutex_unlock(&ts->lock);

	cancel_delayed_work_sync(&ts->work);
}

static void ft5426_remove(struct i2c_client *client)
{
	struct ft5426_data *ts = i2c_get_clientdata(client);

	ft5426_stop(ts);
	input_unregister_device(ts->input);
}

static int ft5426_suspend(struct device *dev)
{
	struct ft5426_data *ts = i2c_get_clientdata(to_i2c_client(dev));

	ft5426_stop(ts);

	mutex_lock(&ts->lock);
	if (ft5426_release_all(ts))
		ft5426_sync(ts);
	mutex_unlock(&ts->lock);

	return 0;
}

static int ft5426_resume(struct device *dev)
{
	struct ft5426_data *ts = i2c_get_clientdata(to_i2c_client(dev));
	int id;

	mutex_lock(&ts->lock);
	ts->stopping = false;
	ts->read_errors = 0;
	/*
	 * The HAL is not told about a suspend/resume cycle, so it would still
	 * believe gesture mode is active.  Reset it here: after a manual
	 * suspend the display is normally back on, and a stale gesture mode
	 * would swallow every touch.
	 */
	ts->gesture_wake = false;
	ts->gesture_down = false;
	ts->last_tap.valid = false;
	ts->cooldown_until = 0;
	for (id = 0; id < FT5426_MAX_TOUCH_POINTS; id++) {
		ts->points[id].down = false;
		ts->points[id].seen = 0;
		ts->points[id].missing = 0;
		ts->points[id].tracking = false;
	}
	mutex_unlock(&ts->lock);

	schedule_delayed_work(&ts->work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft5426_pm_ops, ft5426_suspend, ft5426_resume);

static const struct i2c_device_id ft5426_id[] = {
	{ "raspits_ft5426", 0 },
	{ "ft5426", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ft5426_id);

static const struct of_device_id ft5426_of_match[] = {
	{ .compatible = "focaltech,ft5426" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft5426_of_match);

static struct i2c_driver ft5426_driver = {
	.driver = {
		.name = "raspits_ft5426",
		.of_match_table = ft5426_of_match,
		.dev_groups = ft5426_groups,
		.pm = &ft5426_pm_ops,
	},
	.probe = ft5426_probe,
	.remove = ft5426_remove,
	.id_table = ft5426_id,
};
module_i2c_driver(ft5426_driver);

MODULE_DESCRIPTION("FocalTech FT5426 touchscreen for Raspberry Pi 7\" panel");
MODULE_LICENSE("GPL v2");