// SPDX-License-Identifier: MIT
/*
 * Right-central build: show the right half's battery on the left OLED.
 *
 * ZMK only sends battery levels from peripherals to the central. Here the
 * right central relays its own level to the left peripheral, which raises it
 * as zmk_peripheral_battery_state_changed (source 0) for the display. The left
 * asks again after the split link connects, so it does not wait for the next
 * battery change.
 */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zmk/battery.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#if !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
#include <zmk/events/split_peripheral_status_changed.h>
#endif
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

struct polaris_central_battery {
    uint8_t level;
    uint8_t source;
} __packed;
struct polaris_battery_query {
    uint8_t source;
} __packed;
ZMK_EVENT_DECLARE(polaris_central_battery);
ZMK_EVENT_DECLARE(polaris_battery_query);
ZMK_EVENT_IMPL(polaris_central_battery);
ZMK_EVENT_IMPL(polaris_battery_query);
ZMK_RELAY_EVENT_CENTRAL_TO_PERIPHERAL(polaris_central_battery, Pcb, source)
ZMK_RELAY_EVENT_PERIPHERAL_TO_CENTRAL(polaris_battery_query, Pbq, source)

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
ZMK_RELAY_EVENT_HANDLE(polaris_battery_query, Pbq, source)

static void send_level(uint8_t level) {
    raise_polaris_central_battery(
        (struct polaris_central_battery){.level = level, .source = ZMK_RELAY_EVENT_SOURCE_SELF});
}

static int central_event(const zmk_event_t *eh) {
    const struct zmk_battery_state_changed *battery = as_zmk_battery_state_changed(eh);
    if (battery) {
        send_level(battery->state_of_charge);
        return ZMK_EV_EVENT_BUBBLE;
    }
    if (as_polaris_battery_query(eh)) {
        send_level(zmk_battery_state_of_charge());
        return ZMK_EV_EVENT_HANDLED;
    }
    return ZMK_EV_EVENT_BUBBLE;
}
ZMK_LISTENER(polaris_central_battery_source, central_event);
ZMK_SUBSCRIPTION(polaris_central_battery_source, zmk_battery_state_changed);
ZMK_SUBSCRIPTION(polaris_central_battery_source, polaris_battery_query);
#else
ZMK_RELAY_EVENT_HANDLE(polaris_central_battery, Pcb, source)

/* Ask shortly after connecting, and once more in case the first query was early. */
#define QUERY_DELAY_MS 2000
#define QUERY_RETRY_MS 10000
static bool received;

static void query(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(query_work, query);
static void query(struct k_work *work) {
    ARG_UNUSED(work);
    if (received) return;
    raise_polaris_battery_query((struct polaris_battery_query){.source = ZMK_RELAY_EVENT_SOURCE_SELF});
}

static void retry(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(retry_work, retry);
static void retry(struct k_work *work) { query(work); }

static int peripheral_event(const zmk_event_t *eh) {
    const struct polaris_central_battery *level = as_polaris_central_battery(eh);
    if (level) {
        received = true;
        raise_zmk_peripheral_battery_state_changed(
            (struct zmk_peripheral_battery_state_changed){.source = 0, .state_of_charge = level->level});
        return ZMK_EV_EVENT_HANDLED;
    }
    const struct zmk_split_peripheral_status_changed *status =
        as_zmk_split_peripheral_status_changed(eh);
    if (status) {
        received = false;
        if (status->connected) {
            k_work_reschedule(&query_work, K_MSEC(QUERY_DELAY_MS));
            k_work_reschedule(&retry_work, K_MSEC(QUERY_RETRY_MS));
        }
    }
    return ZMK_EV_EVENT_BUBBLE;
}
ZMK_LISTENER(polaris_central_battery_sink, peripheral_event);
ZMK_SUBSCRIPTION(polaris_central_battery_sink, polaris_central_battery);
ZMK_SUBSCRIPTION(polaris_central_battery_sink, zmk_split_peripheral_status_changed);
#endif
