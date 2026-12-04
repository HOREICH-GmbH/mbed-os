/** \addtogroup hal */
/** @{*/
/*
 * Copyright (c) 2026 HOREICH GmbH
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License"); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef MBED_RTC_ALARM_API_H
#define MBED_RTC_ALARM_API_H

#include <stdint.h>

#include "device.h"

#if DEVICE_RTC_ALARM

#ifdef __cplusplus
extern "C" {
#endif

/**
 * \defgroup hal_rtc_alarm RTC alarm hal
 *
 * One one-shot alarm on the RTC's calendar, beside the calendar (rtc_api.h) and the low-power ticker.
 *
 * The low-power ticker counts down: setting the time does not move a timeout armed on it. This alarm is
 * compared by the hardware against the calendar itself, so it fires when the calendar reaches its time,
 * however the calendar got there - which is what a measurement grid on the wall clock wants. It wakes
 * the device from deep sleep.
 *
 * Times are the calendar in seconds since 1970-01-01T00:00:00, the scale rtc_read() has - but signed and
 * also defined where rtc_read() is not: an RTC whose time was never set runs from its reset value, a date
 * before 1970, and reads negative here (rtc_read() returns 0 there).
 *
 * Every write of the calendar (rtc_write(): set_time() and anything else that sets the time) is applied to
 * an armed alarm, as its mode says:
 * - RTC_ALARM_WALL_CLOCK: the alarm stays at its calendar time. A time set at or past it fires it at once
 *   (the calendar would never meet it); any other write reports RTC_ALARM_TIME_CHANGED, so the owner can
 *   choose an earlier time when the clock went back.
 * - RTC_ALARM_ELAPSED: the alarm moves with the time written by the same jump, so the time left before it
 *   is kept - a relative grid, or one that waits for a clock.
 *
 * The handler runs in interrupt context. There is one alarm: arming it again replaces the alarm armed.
 *
 * @{
 */

/** How a write of the calendar treats an armed alarm. */
typedef enum {
    RTC_ALARM_WALL_CLOCK = 0, /**< stays at its calendar time */
    RTC_ALARM_ELAPSED    = 1, /**< moves with the time written */
} rtc_alarm_mode_t;

/** Why the handler was called. */
typedef enum {
    RTC_ALARM_DUE          = 0, /**< the calendar reached the alarm's time (or was set past it); it is no longer armed */
    RTC_ALARM_TIME_CHANGED = 1, /**< RTC_ALARM_WALL_CLOCK only: the time was set, the alarm is still armed */
} rtc_alarm_event_t;

typedef void (*rtc_alarm_handler_t)(rtc_alarm_event_t event);

/** The calendar now, in seconds since 1970 - negative before then (an RTC never set).
 *
 * Initializes the RTC if it is not yet.
 */
int64_t rtc_alarm_now(void);

/** Arm the alarm for the calendar time @p when, replacing an armed one.
 *
 * A @p when not after now fires at once (from the interrupt, not from this call). A @p when more than
 * the hardware can reach in one step (some four weeks: the match is day of month + time) is reached
 * through intermediate alarms the handler does not see.
 *
 * @param when     the calendar time, in seconds (rtc_alarm_now()'s scale)
 * @param mode     how a later write of the calendar treats it
 * @param handler  called in interrupt context
 */
void rtc_alarm_set(int64_t when, rtc_alarm_mode_t mode, rtc_alarm_handler_t handler);

/** Disarm the alarm. Its handler is not called after this returns. */
void rtc_alarm_cancel(void);

/** The time the alarm is armed for, moved by every write in RTC_ALARM_ELAPSED; after it fired, the time it
 * fired for. 0 before the first rtc_alarm_set().
 */
int64_t rtc_alarm_target(void);

/** True while an alarm is armed. */
int rtc_alarm_armed(void);

/**@}*/

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_RTC_ALARM */

#endif /* MBED_RTC_ALARM_API_H */

/** @}*/
