#include "ble_payload.h"
#include "packet.h"

#include <errno.h>
#include <stdbool.h>
#include <string.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/direction.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#define PER_ADV_INTERVAL (40 + CONFIG_APP_TAG_ID % 4)

BUILD_ASSERT(CONFIG_BT_CTLR_ADV_DATA_LEN_MAX >= PKT_MAX_LEN + 4,
             "Controller buffer must hold company ID, packet and AD framing");
static struct bt_le_ext_adv *adv_set;
static bool ready;
static ble_payload_stats_t stats;
static uint8_t mfg_data[2 + PKT_MAX_LEN];
static const struct bt_data identity[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_NO_BREDR),
    BT_DATA_BYTES(BT_DATA_UUID16_ALL, 0xaa, 0xfe),
    BT_DATA_BYTES(BT_DATA_SVC_DATA16,
        0xaa, 0xfe, 0x00, 0x00,
        'N', 'I', 'N', 'A', '-', 'B', '4', 'T', 'A', 'G',
        0x00, 0x00, 0x00, 0x00, 0x00, CONFIG_APP_TAG_ID, 0x00, 0x00)
};

int ble_payload_init(void)
{
    int err;
    const struct bt_le_adv_param param =
        BT_LE_ADV_PARAM_INIT(BT_LE_ADV_OPT_EXT_ADV,
            BT_GAP_ADV_FAST_INT_MIN_2, BT_GAP_ADV_FAST_INT_MAX_2, NULL);
    const struct bt_le_per_adv_param periodic = {
        .interval_min = PER_ADV_INTERVAL,
        .interval_max = PER_ADV_INTERVAL,
        .options = BT_LE_ADV_OPT_USE_TX_POWER,
    };
    const struct bt_df_adv_cte_tx_param cte = {
        .cte_len = 20,
        .cte_count = 1,
        .cte_type = BT_DF_CTE_TYPE_AOA,
        .num_ant_ids = 0,
        .ant_ids = NULL,
    };
    struct bt_le_ext_adv_start_param start = {0};
    if (ready) {
        return 0;
    }
    err = bt_enable(NULL);
    if (!err) {
        err = bt_le_ext_adv_create(&param, NULL, &adv_set);
    }
    if (!err) {
        err = bt_le_ext_adv_set_data(adv_set, identity, ARRAY_SIZE(identity), NULL, 0);
    }
    if (!err) {
        err = bt_df_set_adv_cte_tx_param(adv_set, &cte);
    }
    if (!err) {
        err = bt_le_per_adv_set_param(adv_set, &periodic);
    }
    if (!err) {
        err = bt_df_adv_cte_tx_enable(adv_set);
    }
    if (!err) {
        err = bt_le_per_adv_start(adv_set);
    }
    if (!err) {
        err = bt_le_ext_adv_start(adv_set, &start);
    }
    if (err) {
        printk("BLE initialization failed: %d\n", err);
        return err;
    }
    ready = true;
    printk("BLE ready: tag=0000000000%02X interval=%dus CTE=160us max_data=%d\n",
           CONFIG_APP_TAG_ID, PER_ADV_INTERVAL * 1250, CONFIG_BT_CTLR_ADV_DATA_LEN_MAX);
    return 0;
}

void ble_set_payload(const uint8_t *buf, size_t len)
{
    int err = 0;
    packet_t decoded;
    if (!ready) {
        err = -EAGAIN;
    } else if (!buf || len < PKT_HEADER_LEN + PKT_TRAILER_LEN || len > PKT_MAX_LEN) {
        err = -EINVAL;
    } else if (packet_decode(buf, len, &decoded) != 0) {
        err = -EBADMSG;
    } else {
        mfg_data[0] = 0xff;
        mfg_data[1] = 0xff;
        memcpy(mfg_data + 2, buf, len);
        const struct bt_data data = {
            .type = BT_DATA_MANUFACTURER_DATA,
            .data_len = (uint8_t)(len + 2),
            .data = mfg_data,
        };
        err = bt_le_per_adv_set_data(adv_set, &data, 1);
    }
    stats.last_error = err;
    if (err) {
        stats.errors++;
        if (stats.errors <= 3 || stats.errors % 100 == 0) {
            printk("BLE payload failed: len=%u err=%d\n", (unsigned int)len, err);
        }
    } else {
        stats.forwarded++;
    }
}

void ble_payload_get_stats(ble_payload_stats_t *out)
{
    *out = stats;
}


//Implementation approach inspired by ChatGPT