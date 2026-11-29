/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _RASPITS_FT5426_H_
#define _RASPITS_FT5426_H_

/*
 * FT5426 reports up to ten contacts.  The 7" panel never needs more than
 * five in practice and each extra point record costs six bytes on the I2C
 * bus that is also used by the panel controller, so five is a sane cap.
 */
#define FT5426_MAX_TOUCH_POINTS	5
#define FT5426_POINT_LEN	6

/*
 * The controller reports at roughly 100 Hz; poll at the same rate so each
 * poll normally sees a fresh report instead of duplicates, and keep the bus
 * budget for the 31-byte burst (about 3 ms on a 100 kHz bus).
 */
#define FT5426_POLL_INTERVAL_MS	10

#define FT5426_REG_TD_STATUS	0x02
#define FT5426_REG_FW_VER	0xA6

/* Event flag lives in the top two bits of Pn_XH. */
#define FT5426_EVENT_SHIFT	6
#define FT5426_EVENT_DOWN	0x00
#define FT5426_EVENT_UP		0x01
#define FT5426_EVENT_CONTACT	0x02
#define FT5426_EVENT_RESERVED	0x03

/* Contact id lives in the high nibble of Pn_YH. */
#define FT5426_ID_SHIFT		4
#define FT5426_ID_MASK		0x0f

/* Persistence required before a new contact is forwarded to the input layer. */
#define FT5426_SETTLE_FRAMES	2

/* A contact is released after this many consecutive polls without it. */
#define FT5426_RELEASE_FRAMES	2

/*
 * A sample that crosses more than half of the axis range in a single poll is
 * a controller glitch and the previous position is kept; anything smaller is
 * forwarded immediately.  Half an axis in 10 ms is 20000 px/s on this panel,
 * well beyond what a finger can reach, so even the fastest flick is never
 * held back while a teleport still is.
 */
#define FT5426_SPIKE_DIV	2

/*
 * While a contact has not moved, reported positions only follow changes of
 * at least FT5426_START_MOVE_PX pixels, which removes the one to two pixel
 * flicker of a resting finger.  Once the contact has moved, every change is
 * forwarded for the rest of the touch: no stepping while dragging and no
 * re-entering the dead band between controller updates.
 */
#define FT5426_START_MOVE_PX	3

/*
 * Double-tap wake gesture, measured on raw controller coordinates.  A tap is
 * a press shorter than FT5426_TAP_MAX_HOLD_MS that moves no more than
 * FT5426_TAP_MAX_MOVE_PX; two taps form a double tap when their presses are
 * at most FT5426_TAP_GAP_MS apart and their centers at most
 * FT5426_TAP_MAX_DIST_PX apart.  After a wake the detector stays quiet for
 * FT5426_WAKE_COOLDOWN_MS so one double tap only wakes the display once.
 */
#define FT5426_TAP_MAX_HOLD_MS	250
#define FT5426_TAP_MAX_MOVE_PX	24
#define FT5426_TAP_GAP_MS	350
#define FT5426_TAP_MAX_DIST_PX	48
#define FT5426_WAKE_COOLDOWN_MS	600

#endif /* _RASPITS_FT5426_H_ */