/*
 * Pingu Typing BLE Beacon for ZMK Central (OffsetKey Right)
 *
 * Uses standard Legacy Non-Connectable BLE advertising (NO BT_EXT_ADV!)
 * so it never conflicts with ZMK's Bluetooth controller or RAM budget.
 *
 * Payload (6-byte Manufacturer Specific Data):
 *   [0..1] = 0xFF, 0xFF (Custom Company ID)
 *   [2..3] = 'P' (0x50), 'G' (0x47)
 *   [4]    = seq (1..255, increments per keypress)
 *   [5]    = hand (1 = Left, 2 = Right, 3 = Both/Thumb)
 */

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/logging/log.h>

#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>

LOG_MODULE_REGISTER(pingu_beacon, CONFIG_ZMK_LOG_LEVEL);

static uint8_t s_mfg_data[6] = { 0xFF, 0xFF, 0x50, 0x47, 0x00, 0x01 };
static uint8_t s_seq = 0;
static bool s_pingu_adv_active = false;

static void pingu_adv_stop_handler(struct k_work *work)
{
    ARG_UNUSED(work);
    if (s_pingu_adv_active) {
        (void)bt_le_adv_stop();
        s_pingu_adv_active = false;
    }
}

static K_WORK_DELAYABLE_DEFINE(s_pingu_stop_work, pingu_adv_stop_handler);

static void pingu_adv_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);

    /* Never touch BLE during early boot so USB/OLED/split always initialize cleanly */
    if (k_uptime_get() < 4000 || !bt_is_ready()) {
        return;
    }

    struct bt_data ad[] = {
        BT_DATA(BT_DATA_MANUFACTURER_DATA, s_mfg_data, sizeof(s_mfg_data)),
    };

    if (s_pingu_adv_active) {
        int err = bt_le_adv_update_data(ad, ARRAY_SIZE(ad), NULL, 0);
        if (err) {
            s_pingu_adv_active = false;
        } else {
            k_work_reschedule(&s_pingu_stop_work, K_MSEC(90));
            return;
        }
    }

    const struct bt_le_adv_param param = BT_LE_ADV_PARAM_INIT(
        0, /* Non-connectable legacy ADV_NONCONN_IND */
        BT_GAP_ADV_FAST_INT_MIN_1,
        BT_GAP_ADV_FAST_INT_MAX_1,
        NULL
    );

    int err = bt_le_adv_start(&param, ad, ARRAY_SIZE(ad), NULL, 0);
    if (err == 0) {
        s_pingu_adv_active = true;
        k_work_reschedule(&s_pingu_stop_work, K_MSEC(90));
    }
    /* If err == -EALREADY, ZMK's own connectable adv is running; leave it untouched */
}

static K_WORK_DEFINE(s_pingu_adv_work, pingu_adv_work_handler);

static uint8_t classify_hand(uint32_t position)
{
    if (position >= 68) {
        return 3; /* Both flippers (Space / Thumb cluster) */
    }
    return ((position % 14) < 7) ? 1 : 2;
}

static int pingu_position_listener(const zmk_event_t *eh)
{
    const struct zmk_position_state_changed *ev = as_zmk_position_state_changed(eh);
    if (!ev || !ev->state) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    s_seq++;
    if (s_seq == 0) {
        s_seq = 1;
    }
    s_mfg_data[4] = s_seq;
    s_mfg_data[5] = classify_hand(ev->position);

    k_work_submit(&s_pingu_adv_work);
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pingu_beacon, pingu_position_listener);
ZMK_SUBSCRIPTION(pingu_beacon, zmk_position_state_changed);
