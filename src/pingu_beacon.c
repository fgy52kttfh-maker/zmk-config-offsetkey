/*
 * Pingu Typing BLE Beacon for ZMK Central (OffsetKey Right)
 *
 * Broadcasts a 6-byte Manufacturer Specific Data payload on every keypress:
 *   [0..1] = 0xFF, 0xFF (Custom Company ID)
 *   [2..3] = 'P' (0x50), 'G' (0x47)
 *   [4]    = seq (1..255, increments per keypress)
 *   [5]    = hand (1 = Left, 2 = Right, 3 = Both/Thumb)
 *
 * Uses a dedicated non-connectable Extended Advertising set so it never
 * interferes with ZMK's primary BLE HID profiles or USB connection.
 */

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/logging/log.h>

#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>

LOG_MODULE_REGISTER(pingu_beacon, CONFIG_ZMK_LOG_LEVEL);

static struct bt_le_ext_adv *s_adv_set = NULL;
static uint8_t s_mfg_data[6] = { 0xFF, 0xFF, 0x50, 0x47, 0x00, 0x01 };
static uint8_t s_seq = 0;

static void pingu_adv_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);

    if (!s_adv_set) {
        struct bt_le_adv_param param = BT_LE_ADV_PARAM_INIT(
            BT_LE_ADV_OPT_NONE,
            BT_GAP_ADV_FAST_INT_MIN_1, /* 30 ms */
            BT_GAP_ADV_FAST_INT_MAX_1, /* 60 ms */
            NULL
        );
        int err = bt_le_ext_adv_create(&param, NULL, &s_adv_set);
        if (err) {
            LOG_WRN("Failed to create Pingu ext adv set (%d)", err);
            return;
        }
    }

    struct bt_data ad[] = {
        BT_DATA(BT_DATA_MANUFACTURER_DATA, s_mfg_data, sizeof(s_mfg_data)),
    };

    (void)bt_le_ext_adv_stop(s_adv_set);
    int err = bt_le_ext_adv_set_data(s_adv_set, ad, ARRAY_SIZE(ad), NULL, 0);
    if (err) {
        LOG_WRN("Failed to set Pingu adv data (%d)", err);
        return;
    }

    /* Burst 3 advertising packets and automatically stop to save battery */
    struct bt_le_ext_adv_start_param start_param = {
        .timeout = 0,
        .num_events = 3,
    };
    err = bt_le_ext_adv_start(s_adv_set, &start_param);
    if (err && err != -EALREADY) {
        LOG_WRN("Failed to start Pingu adv (%d)", err);
    }
}

static K_WORK_DEFINE(s_pingu_adv_work, pingu_adv_work_handler);

static uint8_t classify_hand(uint32_t position)
{
    /* OffsetKey split layout: roughly 14-15 columns per row;
     * lower half of each row = left hand, upper half = right hand.
     * Bottom thumb/space keys (position >= 68) trigger both flippers.
     */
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
