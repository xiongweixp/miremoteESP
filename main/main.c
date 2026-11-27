#include <stdbool.h>
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "tinyusb.h"
#include "class/hid/hid_device.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"

#define BUTTON GPIO_NUM_0
#define REPORT_ID 1
#define CONFIG_DESC_LEN (TUD_CONFIG_DESC_LEN + TUD_HID_DESC_LEN)
#define REMOTE_KEYBOARD_HANDLE 47

static const char *TAG = "hid_keyboard";
static const char *BLE_TAG = "ble_scan";

/* BLE addresses are stored least-significant byte first by NimBLE. */
static const uint8_t target_address[] = {0x39, 0x1f, 0x52, 0x29, 0xeb, 0x08};
static uint8_t own_addr_type;
static uint16_t service_start, service_end;
static struct { uint16_t value, end, cccd; } reports[16];
static unsigned report_count, report_index;
static bool discovering;
static uint16_t remote_keys;
static QueueHandle_t key_events;
void ble_store_config_init(void);

enum { KEY_F5 = 1, KEY_UP = 2, KEY_DOWN = 4, KEY_LEFT = 8, KEY_RIGHT = 16, KEY_ENTER = 32, KEY_ESCAPE = 64, KEY_BACKSPACE = 128, KEY_CTRL_Y = 256, KEY_CTRL_Z = 512, KEY_ALT_ENTER = 1024 };

static void forward_key_state(uint16_t keys)
{
    if (keys == remote_keys) return;
    if (xQueueSend(key_events, &keys, 0) == pdTRUE)
        remote_keys = keys;
    else
        ESP_LOGE(BLE_TAG, "USB key event queue full");
}

static void start_scan(void);
static void next_report(uint16_t conn);

static int subscribe_done(uint16_t conn, const struct ble_gatt_error *error,
                          struct ble_gatt_attr *attr, void *arg)
{
    (void)attr; (void)arg;
    ESP_LOGI(BLE_TAG, "Report handle=%u subscription status=%d",
             reports[report_index].value, error->status);
    ++report_index;
    next_report(conn);
    return 0;
}

static int descriptor_found(uint16_t conn, const struct ble_gatt_error *error,
                            uint16_t value, const struct ble_gatt_dsc *dsc, void *arg)
{
    (void)value; (void)arg;
    if (error->status == 0) {
        if (ble_uuid_u16(&dsc->uuid.u) == 0x2902) reports[report_index].cccd = dsc->handle;
    } else if (error->status == BLE_HS_EDONE) {
        if (reports[report_index].cccd) {
            const uint8_t enable[] = {1, 0};
            int rc = ble_gattc_write_flat(conn, reports[report_index].cccd,
                                          enable, sizeof(enable), subscribe_done, NULL);
            if (rc == 0) return 0;
            ESP_LOGE(BLE_TAG, "Subscription failed to start: %d", rc);
        } else ESP_LOGW(BLE_TAG, "No CCCD for report handle=%u", reports[report_index].value);
        ++report_index;
        next_report(conn);
    } else ESP_LOGE(BLE_TAG, "Descriptor discovery failed: %d", error->status);
    return 0;
}

static void next_report(uint16_t conn)
{
    while (report_index < report_count) {
        if (reports[report_index].end > reports[report_index].value) {
            int rc = ble_gattc_disc_all_dscs(conn, reports[report_index].value,
                                            reports[report_index].end, descriptor_found, NULL);
            if (rc == 0) return;
            ESP_LOGE(BLE_TAG, "Descriptor discovery could not start: %d", rc);
        }
        ++report_index;
    }
    ESP_LOGI(BLE_TAG, "HID discovery complete; press a button and inspect report bytes");
}

static int characteristic_found(uint16_t conn, const struct ble_gatt_error *error,
                                const struct ble_gatt_chr *chr, void *arg)
{
    (void)arg;
    if (error->status == 0) {
        if (report_count && reports[report_count - 1].end == service_end)
            reports[report_count - 1].end = chr->def_handle - 1;
        uint16_t uuid = ble_uuid_u16(&chr->uuid.u);
        if ((uuid == 0x2a4d || uuid == 0x2a22 || uuid == 0x2a33) &&
            (chr->properties & BLE_GATT_CHR_PROP_NOTIFY)) {
            if (report_count < sizeof(reports) / sizeof(reports[0])) {
                reports[report_count].value = chr->val_handle;
                reports[report_count].end = service_end;
                reports[report_count++].cccd = 0;
            } else ESP_LOGW(BLE_TAG, "Too many HID reports");
        }
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(BLE_TAG, "Found %u notifying HID report characteristics", report_count);
        report_index = 0;
        next_report(conn);
    } else ESP_LOGE(BLE_TAG, "Characteristic discovery failed: %d", error->status);
    return 0;
}

static int service_found(uint16_t conn, const struct ble_gatt_error *error,
                         const struct ble_gatt_svc *svc, void *arg)
{
    (void)arg;
    if (error->status == 0) {
        if (!service_start) { service_start = svc->start_handle; service_end = svc->end_handle; }
    } else if (error->status == BLE_HS_EDONE) {
        if (!service_start) ESP_LOGW(BLE_TAG, "No BLE HID service found");
        else {
            int rc = ble_gattc_disc_all_chrs(conn, service_start, service_end, characteristic_found, NULL);
            if (rc) ESP_LOGE(BLE_TAG, "Characteristic discovery could not start: %d", rc);
        }
    } else ESP_LOGE(BLE_TAG, "Service discovery failed: %d", error->status);
    return 0;
}

static void discover_hid(uint16_t conn)
{
    if (discovering) return;
    discovering = true;
    service_start = service_end = 0;
    report_count = report_index = 0;
    int rc = ble_gattc_disc_svc_by_uuid(conn, BLE_UUID16_DECLARE(0x1812), service_found, NULL);
    if (rc) ESP_LOGE(BLE_TAG, "HID service discovery could not start: %d", rc);
}

static int scan_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_DISC: {
        const struct ble_gap_disc_desc *disc = &event->disc;
        if (memcmp(disc->addr.val, target_address, sizeof(target_address)) != 0) break;
        ESP_LOGI(BLE_TAG, "Target found, address type=%u RSSI=%d; connecting", disc->addr.type, disc->rssi);
        int rc = ble_gap_disc_cancel();
        if (rc == 0) rc = ble_gap_connect(own_addr_type, &disc->addr, 30000, NULL, scan_event, NULL);
        if (rc) { ESP_LOGE(BLE_TAG, "Connect failed to start: %d", rc); start_scan(); }
        break;
    }
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status) {
            ESP_LOGW(BLE_TAG, "Connection failed: %d", event->connect.status);
            start_scan();
        } else {
            ESP_LOGI(BLE_TAG, "Connected; initiating pairing/encryption");
            int rc = ble_gap_security_initiate(event->connect.conn_handle);
            if (rc) { ESP_LOGW(BLE_TAG, "Security could not start: %d; trying discovery", rc); discover_hid(event->connect.conn_handle); }
        }
        break;
    case BLE_GAP_EVENT_ENC_CHANGE:
        ESP_LOGI(BLE_TAG, "Encryption status=%d", event->enc_change.status);
        discover_hid(event->enc_change.conn_handle);
        break;
    case BLE_GAP_EVENT_PASSKEY_ACTION:
        ESP_LOGW(BLE_TAG, "Pairing requires user interaction (action=%d), which is not supported", event->passkey.params.action);
        break;
    case BLE_GAP_EVENT_NOTIFY_RX: {
        uint16_t len = OS_MBUF_PKTLEN(event->notify_rx.om);
        uint8_t data[256];
        uint16_t copied = len < sizeof(data) ? len : sizeof(data);
        if (os_mbuf_copydata(event->notify_rx.om, 0, copied, data) == 0) {
            ESP_LOGI(BLE_TAG, "HID report handle=%u length=%u%s", event->notify_rx.attr_handle, len,
                     copied < len ? " (truncated)" : "");
            ESP_LOG_BUFFER_HEX(BLE_TAG, data, copied);
            if (event->notify_rx.attr_handle == REMOTE_KEYBOARD_HANDLE && len == 8) {
                uint16_t keys = 0;
                for (unsigned i = 2; i < 8; ++i) {
                    switch (data[i]) {
                    case HID_KEY_F5: keys |= KEY_F5; break;
                    case HID_KEY_ARROW_UP: keys |= KEY_UP; break;
                    case HID_KEY_ARROW_DOWN: keys |= KEY_DOWN; break;
                    case HID_KEY_ARROW_LEFT: keys |= KEY_LEFT; break;
                    case HID_KEY_ARROW_RIGHT: keys |= KEY_RIGHT; break;
                    case HID_KEY_ENTER: keys |= KEY_ENTER; break;
                    case HID_KEY_POWER: keys |= KEY_ESCAPE; break;
                    case 0xf1: keys |= KEY_BACKSPACE; break;
                    case HID_KEY_VOLUME_UP: keys |= KEY_CTRL_Y; break;
                    case HID_KEY_VOLUME_DOWN: keys |= KEY_CTRL_Z; break;
                    case 0x65: keys |= KEY_ALT_ENTER; break;
                    default: break;
                    }
                }
                forward_key_state(keys);
            }
        }
        break;
    }
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGW(BLE_TAG, "Disconnected: reason=%d; scanning again", event->disconnect.reason);
        forward_key_state(0);
        discovering = false;
        start_scan();
        break;
    default: break;
    }
    return 0;
}

static void start_scan(void)
{
    struct ble_gap_disc_params params = {0};
    params.filter_duplicates = 1;
    int rc = ble_gap_disc(own_addr_type, BLE_HS_FOREVER, &params, scan_event, NULL);
    if (rc) ESP_LOGE(BLE_TAG, "Could not start scan: %d", rc);
    else ESP_LOGI(BLE_TAG, "Scanning for 08:EB:29:52:1F:39");
}

static void ble_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc == 0) rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc) ESP_LOGE(BLE_TAG, "Could not determine BLE address: %d", rc);
    else start_scan();
}

static void ble_host_task(void *arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}
static const uint8_t report_desc[] = {
    TUD_HID_REPORT_DESC_KEYBOARD(HID_REPORT_ID(REPORT_ID))
};
static const char *string_desc[] = {
    (const char[]){0x09, 0x04}, "ESP32-S3", "HID Keyboard Test", "001", "Keyboard"
};
static const uint8_t config_desc[] = {
    TUD_CONFIG_DESCRIPTOR(1, 1, 0, CONFIG_DESC_LEN, 0, 100),
    TUD_HID_DESCRIPTOR(0, 4, HID_ITF_PROTOCOL_NONE, sizeof(report_desc), 0x81, 16, 10),
};

uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    (void)instance;
    return report_desc;
}

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id,
                               hid_report_type_t type, uint8_t *buffer, uint16_t len)
{
    (void)instance; (void)report_id; (void)type; (void)buffer; (void)len;
    return 0;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id,
                           hid_report_type_t type, uint8_t const *buffer, uint16_t len)
{
    (void)instance; (void)report_id; (void)type; (void)buffer; (void)len;
}

static bool send_report(uint8_t modifier, uint8_t key)
{
    for (int i = 0; i < 100; ++i) {
        if (!tud_mounted()) return false;
        if (tud_hid_ready()) {
            uint8_t keys[6] = {key};
            if (tud_hid_keyboard_report(REPORT_ID, modifier, keys)) return true;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

static void send_test(void)
{
    static const uint8_t keys[] = {
        HID_KEY_H, HID_KEY_E, HID_KEY_L, HID_KEY_L, HID_KEY_O,
        HID_KEY_SPACE, HID_KEY_E, HID_KEY_S, HID_KEY_P, HID_KEY_ENTER
    };
    for (unsigned i = 0; i < sizeof(keys); ++i) {
        if (!send_report(0, keys[i]) || !send_report(0, 0)) {
            ESP_LOGW(TAG, "USB keyboard unavailable; message stopped");
            return;
        }
    }
    ESP_LOGI(TAG, "Sent keyboard test");
}

void app_main(void)
{
    key_events = xQueueCreate(32, sizeof(uint16_t));
    assert(key_events != NULL);
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = ble_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_store_config_init();
    nimble_port_freertos_init(ble_host_task);

    const gpio_config_t button = {
        .pin_bit_mask = 1ULL << BUTTON,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&button));
    const tinyusb_config_t usb = {
        .device_descriptor = NULL,
        .string_descriptor = string_desc,
        .string_descriptor_count = sizeof(string_desc) / sizeof(string_desc[0]),
        .external_phy = false,
        .configuration_descriptor = config_desc,
    };
    ESP_ERROR_CHECK(tinyusb_driver_install(&usb));
    ESP_LOGI(TAG, "Connect native USB and press BOOT to send hello esp");

    bool last = gpio_get_level(BUTTON);
    bool stable = last;
    int same_samples = 0;
    uint16_t usb_keys = 0;
    while (true) {
        uint16_t state;
        while (xQueueReceive(key_events, &state, 0) == pdTRUE) {
            uint8_t keys[6] = {0};
            unsigned n = 0;
            if ((state & KEY_F5) && n < 6) keys[n++] = HID_KEY_F20;
            if ((state & KEY_UP) && n < 6) keys[n++] = HID_KEY_ARROW_UP;
            if ((state & KEY_DOWN) && n < 6) keys[n++] = HID_KEY_ARROW_DOWN;
            if ((state & KEY_LEFT) && n < 6) keys[n++] = HID_KEY_ARROW_LEFT;
            if ((state & KEY_RIGHT) && n < 6) keys[n++] = HID_KEY_ARROW_RIGHT;
            if ((state & (KEY_ENTER | KEY_ALT_ENTER)) && n < 6) keys[n++] = HID_KEY_ENTER;
            if ((state & KEY_ESCAPE) && n < 6) keys[n++] = HID_KEY_ESCAPE;
            if ((state & KEY_BACKSPACE) && n < 6) keys[n++] = HID_KEY_BACKSPACE;
            if ((state & KEY_CTRL_Y) && n < 6) keys[n++] = HID_KEY_Y;
            if ((state & KEY_CTRL_Z) && n < 6) keys[n++] = HID_KEY_Z;
            uint8_t modifier = (state & (KEY_F5 | KEY_CTRL_Y | KEY_CTRL_Z)) ? KEYBOARD_MODIFIER_LEFTCTRL : 0;
            if (state & KEY_ALT_ENTER) modifier |= KEYBOARD_MODIFIER_LEFTALT;
            bool sent = false;
            for (int i = 0; i < 100 && tud_mounted(); ++i) {
                if (tud_hid_ready() && tud_hid_keyboard_report(REPORT_ID,
                        modifier, keys)) {
                    sent = true;
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            if (sent) {
                usb_keys = state;
                ESP_LOGI(TAG, "USB key state=0x%04x", state);
            } else {
                usb_keys = 0;
                ESP_LOGW(TAG, "USB keyboard unavailable; key event dropped");
            }
        }
        bool reading = gpio_get_level(BUTTON);
        if (reading == last) {
            if (same_samples < 3) ++same_samples;
        } else {
            same_samples = 0;
            last = reading;
        }
        if (same_samples == 3 && stable != reading) {
            stable = reading;
            if (!stable && tud_mounted() && !usb_keys) send_test();
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
