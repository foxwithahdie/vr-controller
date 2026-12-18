/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */
/* Includes */
#include "gatt_svc.h"
#include "common.h"
#include "led.h"

/* Private function declarations */
static int led_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg);
static int controller_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                                 struct ble_gatt_access_ctxt *ctxt, void *arg);

/* Private variables */
/*
 * VR controller service (custom 128-bit UUIDs)
 *   service:        7a1c0001-6d2e-4b8f-9c3a-1f5e8d2b4c60
 *   controller chr: 7a1c0002-6d2e-4b8f-9c3a-1f5e8d2b4c60
 * BLE_UUID128_INIT takes the bytes in reverse (little-endian) order.
 */
static const ble_uuid128_t controller_svc_uuid =
    BLE_UUID128_INIT(0x60, 0x4c, 0x2b, 0x8d, 0x5e, 0x1f, 0x3a, 0x9c, 0x8f, 0x4b,
                     0x2e, 0x6d, 0x01, 0x00, 0x1c, 0x7a);
static const ble_uuid128_t controller_chr_uuid =
    BLE_UUID128_INIT(0x60, 0x4c, 0x2b, 0x8d, 0x5e, 0x1f, 0x3a, 0x9c, 0x8f, 0x4b,
                     0x2e, 0x6d, 0x02, 0x00, 0x1c, 0x7a);
static uint16_t controller_chr_val_handle;

// Who is subscribed to controller notifications (only one connection)
static uint16_t controller_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static bool controller_notify_enabled = false;

/* Automation IO service */
static const ble_uuid16_t auto_io_svc_uuid = BLE_UUID16_INIT(0x1815);
static uint16_t led_chr_val_handle;
static const ble_uuid128_t led_chr_uuid =
    BLE_UUID128_INIT(0x23, 0xd1, 0xbc, 0xea, 0x5f, 0x78, 0x23, 0x15, 0xde, 0xef,
                     0x12, 0x12, 0x25, 0x15, 0x00, 0x00);

/* GATT services table */
static const struct ble_gatt_svc_def gatt_svr_svcs[] = {
    /* VR controller service */
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &controller_svc_uuid.u,
        .characteristics =
            (struct ble_gatt_chr_def[]){
                {/* Controller state: 20-byte ControllerInfo packet */
                 .uuid = &controller_chr_uuid.u,
                 .access_cb = controller_chr_access,
                 .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                 .val_handle = &controller_chr_val_handle},
                {0}},
    },

    /* Automation IO service */
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &auto_io_svc_uuid.u,
        .characteristics =
            (struct ble_gatt_chr_def[]){/* LED characteristic */
                                        {.uuid = &led_chr_uuid.u,
                                         .access_cb = led_chr_access,
                                         .flags = BLE_GATT_CHR_F_WRITE,
                                         .val_handle = &led_chr_val_handle},
                                        {0}},
    },

    {
        0, /* No more services. */
    },
};

/* Private functions */
static int led_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg) {
    /* Handle access events */
    /* Note: LED characteristic is write only */
    switch (ctxt->op) {

    /* Write characteristic event */
    case BLE_GATT_ACCESS_OP_WRITE_CHR:
        /* Verify connection handle */
        if (conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            ESP_LOGI(TAG, "characteristic write; conn_handle=%d attr_handle=%d",
                     conn_handle, attr_handle);
        } else {
            ESP_LOGI(TAG,
                     "characteristic write by nimble stack; attr_handle=%d",
                     attr_handle);
        }

        /* Verify attribute handle */
        if (attr_handle == led_chr_val_handle) {
            /* Verify access buffer length */
            if (ctxt->om->om_len == 1) {
                /* Turn the LED on or off according to the operation bit */
                if (ctxt->om->om_data[0]) {
                    led_on();
                    ESP_LOGI(TAG, "led turned on!");
                } else {
                    led_off();
                    ESP_LOGI(TAG, "led turned off!");
                }
            } else {
                goto error;
            }
            return 0;
        }
        goto error;

    /* Unknown event */
    default:
        goto error;
    }

error:
    ESP_LOGE(TAG,
             "unexpected access operation to led characteristic, opcode: %d",
             ctxt->op);
    return BLE_ATT_ERR_UNLIKELY;
}

// A read returns the newest controller packet (all zeros if disconnected).
static int controller_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                                 struct ble_gatt_access_ctxt *ctxt, void *arg) {
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR ||
        attr_handle != controller_chr_val_handle) {
        ESP_LOGE(TAG, "unexpected access to controller characteristic, op: %d",
                 ctxt->op);
        return BLE_ATT_ERR_UNLIKELY;
    }

    ControllerInfo info;
    controller_spi_get_latest(&info);
    int rc = os_mbuf_append(ctxt->om, &info, sizeof(info));
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* Public functions */
void gatt_svc_notify_controller(const ControllerInfo *info) {
    if (!controller_notify_enabled ||
        controller_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        return; // nobody listening
    }

    struct os_mbuf *om = ble_hs_mbuf_from_flat(info, sizeof(*info));
    if (om == NULL) {
        return; // out of BLE buffers; the next packet will try again
    }
    // ble_gatts_notify_custom frees om, even on failure
    ble_gatts_notify_custom(controller_conn_handle, controller_chr_val_handle,
                            om);
}

void gatt_svr_reset_controller_subscription(void) {
    controller_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    controller_notify_enabled = false;
}

/*
 *  Handle GATT attribute register events
 *      - Service register event
 *      - Characteristic register event
 *      - Descriptor register event
 */
void gatt_svr_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg) {
    /* Local variables */
    char buf[BLE_UUID_STR_LEN];

    /* Handle GATT attributes register events */
    switch (ctxt->op) {

    /* Service register event */
    case BLE_GATT_REGISTER_OP_SVC:
        ESP_LOGD(TAG, "registered service %s with handle=%d",
                 ble_uuid_to_str(ctxt->svc.svc_def->uuid, buf),
                 ctxt->svc.handle);
        break;

    /* Characteristic register event */
    case BLE_GATT_REGISTER_OP_CHR:
        ESP_LOGD(TAG,
                 "registering characteristic %s with "
                 "def_handle=%d val_handle=%d",
                 ble_uuid_to_str(ctxt->chr.chr_def->uuid, buf),
                 ctxt->chr.def_handle, ctxt->chr.val_handle);
        break;

    /* Descriptor register event */
    case BLE_GATT_REGISTER_OP_DSC:
        ESP_LOGD(TAG, "registering descriptor %s with handle=%d",
                 ble_uuid_to_str(ctxt->dsc.dsc_def->uuid, buf),
                 ctxt->dsc.handle);
        break;

    /* Unknown event */
    default:
        assert(0);
        break;
    }
}

/*
 *  GATT server subscribe event callback
 */

void gatt_svr_subscribe_cb(struct ble_gap_event *event) {
    /* Check connection handle */
    if (event->subscribe.conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGI(TAG, "subscribe event; conn_handle=%d attr_handle=%d",
                 event->subscribe.conn_handle, event->subscribe.attr_handle);
    } else {
        ESP_LOGI(TAG, "subscribe by nimble stack; attr_handle=%d",
                 event->subscribe.attr_handle);
    }

    /* Track who wants controller notifications */
    if (event->subscribe.attr_handle == controller_chr_val_handle) {
        controller_conn_handle = event->subscribe.conn_handle;
        controller_notify_enabled = event->subscribe.cur_notify;
        ESP_LOGI(TAG, "controller notifications %s",
                 controller_notify_enabled ? "on" : "off");
    }
}

/*
 *  GATT server initialization
 *      1. Initialize GATT service
 *      2. Update NimBLE host GATT services counter
 *      3. Add GATT services to server
 */
int gatt_svc_init(void) {
    /* Local variables */
    int rc = 0;

    /* 1. GATT service initialization */
    ble_svc_gatt_init();

    /* 2. Update GATT services counter */
    rc = ble_gatts_count_cfg(gatt_svr_svcs);
    if (rc != 0) {
        return rc;
    }

    /* 3. Add GATT services */
    rc = ble_gatts_add_svcs(gatt_svr_svcs);
    if (rc != 0) {
        return rc;
    }

    return 0;
}
