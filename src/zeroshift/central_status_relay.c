// SPDX-License-Identifier: MIT
/*
 * Right-central build: show the right half's state on the left OLED.
 *
 * ZMK only sends battery levels from peripherals to the central, and never the
 * central's host profile. Here the right central relays its battery level and
 * active profile to the left peripheral. The left raises the level as
 * zmk_peripheral_battery_state_changed (source 0) and the profile as
 * nice_oled_central_profile_changed for the display. The left asks after the
 * split link connects, and keeps asking until it gets an answer, so it does
 * not wait for the next change.
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/logging/log.h>
#include <zmk/battery.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
#include <zmk/ble.h>
#include <zmk/events/ble_active_profile_changed.h>
#else
#include <zmk/events/split_peripheral_status_changed.h>
#if IS_ENABLED(CONFIG_NICE_OLED_ZMK_0_4_PERIPHERAL_SHOW_CENTRAL_PROFILE)
#include <nice_oled/central_profile.h>
#endif
#endif
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define STATUS_CONNECTED BIT(0)
#define STATUS_BONDED BIT(1)

struct polaris_central_status {
    uint8_t level;
    uint8_t profile;
    uint8_t flags;
    uint8_t source;
} __packed;
struct polaris_status_query {
    uint8_t source;
} __packed;
ZMK_EVENT_DECLARE(polaris_central_status);
ZMK_EVENT_DECLARE(polaris_status_query);
ZMK_EVENT_IMPL(polaris_central_status);
ZMK_EVENT_IMPL(polaris_status_query);
ZMK_RELAY_EVENT_CENTRAL_TO_PERIPHERAL(polaris_central_status, Pcs, source)
ZMK_RELAY_EVENT_PERIPHERAL_TO_CENTRAL(polaris_status_query, Psq, source)

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
ZMK_RELAY_EVENT_HANDLE(polaris_status_query, Psq, source)

static void send_status(uint8_t level) {
    int profile = zmk_ble_active_profile_index();
    uint8_t flags = (zmk_ble_active_profile_is_connected() ? STATUS_CONNECTED : 0) |
                    (!zmk_ble_active_profile_is_open() ? STATUS_BONDED : 0);
    raise_polaris_central_status((struct polaris_central_status){
        .level = level,
        .profile = profile < 0 ? 0 : profile,
        .flags = flags,
        .source = ZMK_RELAY_EVENT_SOURCE_SELF,
    });
}

static int central_event(const zmk_event_t *eh) {
    const struct zmk_battery_state_changed *battery = as_zmk_battery_state_changed(eh);
    if (battery) {
        send_status(battery->state_of_charge);
        return ZMK_EV_EVENT_BUBBLE;
    }
    if (as_zmk_ble_active_profile_changed(eh)) {
        send_status(zmk_battery_state_of_charge());
        return ZMK_EV_EVENT_BUBBLE;
    }
    if (as_polaris_status_query(eh)) {
        send_status(zmk_battery_state_of_charge());
        return ZMK_EV_EVENT_HANDLED;
    }
    return ZMK_EV_EVENT_BUBBLE;
}
ZMK_LISTENER(polaris_central_status_source, central_event);
ZMK_SUBSCRIPTION(polaris_central_status_source, zmk_battery_state_changed);
ZMK_SUBSCRIPTION(polaris_central_status_source, zmk_ble_active_profile_changed);
ZMK_SUBSCRIPTION(polaris_central_status_source, polaris_status_query);
#else
ZMK_RELAY_EVENT_HANDLE(polaris_central_status, Pcs, source)

/* Ask shortly after connecting, then again until the right half answers. A query
 * sent before the central subscribes to the relay characteristic is dropped. */
#define QUERY_DELAY_MS 2000
#define QUERY_RETRY_MS 5000
static atomic_t linked;
static atomic_t received;

static void query(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(query_work, query);
static void query(struct k_work *work) {
    ARG_UNUSED(work);
    if (!atomic_get(&linked) || atomic_get(&received)) return;
    raise_polaris_status_query((struct polaris_status_query){.source = ZMK_RELAY_EVENT_SOURCE_SELF});
    k_work_reschedule(&query_work, K_MSEC(QUERY_RETRY_MS));
}

static int peripheral_event(const zmk_event_t *eh) {
    const struct polaris_central_status *status = as_polaris_central_status(eh);
    if (status) {
        atomic_set(&received, true);
        raise_zmk_peripheral_battery_state_changed(
            (struct zmk_peripheral_battery_state_changed){.source = 0, .state_of_charge = status->level});
#if IS_ENABLED(CONFIG_NICE_OLED_ZMK_0_4_PERIPHERAL_SHOW_CENTRAL_PROFILE)
        raise_nice_oled_central_profile_changed((struct nice_oled_central_profile_changed){
            .index = status->profile,
            .connected = status->flags & STATUS_CONNECTED,
            .bonded = status->flags & STATUS_BONDED,
        });
#endif
        return ZMK_EV_EVENT_HANDLED;
    }
    const struct zmk_split_peripheral_status_changed *link =
        as_zmk_split_peripheral_status_changed(eh);
    if (link) {
        atomic_set(&received, false);
        atomic_set(&linked, link->connected);
        if (link->connected) {
            k_work_reschedule(&query_work, K_MSEC(QUERY_DELAY_MS));
        } else {
            k_work_cancel_delayable(&query_work);
        }
    }
    return ZMK_EV_EVENT_BUBBLE;
}
ZMK_LISTENER(polaris_central_status_sink, peripheral_event);
ZMK_SUBSCRIPTION(polaris_central_status_sink, polaris_central_status);
ZMK_SUBSCRIPTION(polaris_central_status_sink, zmk_split_peripheral_status_changed);
#endif
