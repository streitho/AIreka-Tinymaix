#include "m0s_ble.h"
#include "m0s_display.h"

#if defined(AI_ENABLE_BLE)

#include <stdio.h>
#include <string.h>

#include <bflb_platform.h>
#include <bl702_glb.h>
#include <bl702_sec_eng.h>
#include "ble_lib_api.h"
#include "bluetooth.h"
#include "conn.h"
#include "gap.h"
#include "gatt.h"
#include "hci_core.h"
#include "hci_driver.h"
#include "uuid.h"

#define AIREKA_BLE_NAME "AIreka-M0sense"

static struct bt_conn *s_conn = NULL;
static bool            s_notify_en = false;
static char            s_last_tele[96] = "AIreka-Tinymaix Ready";

static void ccc_cfg_changed(const struct bt_gatt_attr *attr, u16_t value)
{
    (void)attr;
    s_notify_en = (value == BT_GATT_CCC_NOTIFY);
}

static ssize_t read_tele_cb(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                            void *buf, u16_t len, u16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset, s_last_tele, strlen(s_last_tele));
}

static ssize_t write_ctrl_cb(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                             const void *buf, u16_t len, u16_t offset, u8_t flags)
{
    (void)conn; (void)attr; (void)offset; (void)flags;
    if (len >= 1) {
        const char *cmd = (const char *)buf;
        if (cmd[0] >= '0' && cmd[0] <= '3') {
            m0s_ai_set_mode((m0s_ai_mode_t)(cmd[0] - '0'));
        } else if ((cmd[0] == 'L' || cmd[0] == 'l') && len >= 2) {
            m0s_display_set_lcd_enabled(cmd[1] != '0');
        }
    }
    return len;
}

static struct bt_gatt_attr s_aireka_attrs[] = {
    BT_GATT_PRIMARY_SERVICE(BT_UUID_DECLARE_16(0xFFF0)),
    BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_16(0xFFF1),
                           BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ, read_tele_cb, NULL, NULL),
    BT_GATT_CCC(ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
    BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_16(0xFFF2),
                           BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_WRITE, NULL, write_ctrl_cb, NULL),
};

static struct bt_gatt_service s_aireka_svc = BT_GATT_SERVICE(s_aireka_attrs);

static void start_advertising(void)
{
    struct bt_le_adv_param param = {
        .options = (BT_LE_ADV_OPT_CONNECTABLE | BT_LE_ADV_OPT_ONE_TIME),
        .interval_min = BT_GAP_ADV_FAST_INT_MIN_3,
        .interval_max = BT_GAP_ADV_FAST_INT_MAX_3,
    };
    struct bt_data ad[] = {
        BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_NO_BREDR | BT_LE_AD_GENERAL)),
        BT_DATA(BT_DATA_NAME_COMPLETE, AIREKA_BLE_NAME, sizeof(AIREKA_BLE_NAME) - 1),
    };
    bt_le_adv_start(&param, ad, ARRAY_SIZE(ad), NULL, 0);
}

static void on_connected(struct bt_conn *conn, u8_t err)
{
    if (!err) {
        s_conn = conn;
    }
}

static void on_disconnected(struct bt_conn *conn, u8_t reason)
{
    (void)conn; (void)reason;
    s_conn = NULL;
    s_notify_en = false;
    start_advertising();
}

static struct bt_conn_cb s_conn_cbs = {
    .connected = on_connected,
    .disconnected = on_disconnected,
};

static void bt_ready_cb(int err)
{
    if (err != 0) return;
    bt_set_name(AIREKA_BLE_NAME);
    bt_conn_cb_register(&s_conn_cbs);
    bt_gatt_service_register(&s_aireka_svc);
    start_advertising();
}

int m0s_ble_init(void)
{
    GLB_Set_EM_Sel(GLB_EM_8KB);
    ble_controller_init(configMAX_PRIORITIES - 1);
    hci_driver_init();
    bt_enable(bt_ready_cb);
    return 0;
}

bool m0s_ble_is_connected(void)
{
    return s_conn != NULL;
}

void m0s_ble_notify_result(const m0s_ai_result_t *ai, const m0s_imu_sample_t *imu)
{
    if (!ai) return;
    snprintf(s_last_tele, sizeof(s_last_tele),
             "{\"m\":\"%s\",\"c\":%d,\"l\":\"%s\",\"p\":%.2f,\"us\":%lu,\"g\":%.2f}",
             m0s_ai_mode_name(ai->mode),
             ai->top_class,
             ai->top_label ? ai->top_label : "-",
             (double)ai->top_prob,
             (unsigned long)ai->infer_us,
             imu ? (double)imu->acc_mag_g : 0.0);

    if (s_conn && s_notify_en) {
        bt_gatt_notify(s_conn, &s_aireka_attrs[1], s_last_tele, (u16_t)strlen(s_last_tele));
    }
}

#else

int  m0s_ble_init(void) { return 0; }
bool m0s_ble_is_connected(void) { return false; }
void m0s_ble_notify_result(const m0s_ai_result_t *ai, const m0s_imu_sample_t *imu)
{
    (void)ai; (void)imu;
}

#endif /* AI_ENABLE_BLE */
