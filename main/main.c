#include <stdbool.h>
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_system.h"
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
#include "host/ble_store.h"
#include "setup.h"
#include "usb_audio.h"

#define BUTTON GPIO_NUM_0
#define REPORT_ID 1
#define MIC_DESC_LEN (TUD_AUDIO10_MIC_ONE_CH_DESC_LEN(1) - TUD_AUDIO10_DESC_FEATURE_UNIT_LEN(1))
#define CONFIG_DESC_LEN (TUD_CONFIG_DESC_LEN + TUD_HID_DESC_LEN + MIC_DESC_LEN)

static const char *TAG = "hid_keyboard";
static const char *BLE_TAG = "ble_scan";

/* BLE addresses are stored least-significant byte first by NimBLE. */
static uint8_t target_address[6];
static uint8_t target_addr_type;
static bool target_has_type;
static uint8_t own_addr_type;
static uint16_t service_start, service_end;
static struct { uint16_t value, end, cccd; } reports[16];
static unsigned report_count, report_index;
static bool discovering;
static struct { uint16_t start, end; } gatt_services[32];
static unsigned gatt_service_count, gatt_service_index;
static struct { uint16_t value, end, reference; uint8_t report_id, report_type; } hid_inventory[40];
static unsigned hid_inventory_count, hid_inventory_index;
static unsigned feature_index;
static bool feature_ready, feature_active, feature_pending, voice_pressed;
static uint16_t feature_conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t hid_map_handle;
static uint8_t hid_map[2048];
static size_t hid_map_len;
static bool hid_map_valid;
static bool keyboard_report_ids[256];
static bool keyboard_wide_ids[256], keyboard_wide;
static uint16_t keyboard_handle;
static struct { uint16_t uuid, handle; } device_info[9];
static unsigned device_info_count, device_info_index;
static uint16_t atvv_start, atvv_end;
static struct { uint16_t value, end, cccd; } atvv_notify[8];
static unsigned atvv_count, atvv_index;
static uint16_t atvv_tx, atvv_ctl, atvv_rx;
static uint16_t atvv_key_handle;
static uint8_t atvv_version, atvv_codec, atvv_stream;
static bool atvv_key_pressed;
static uint8_t atvv_mode;

static uint16_t device_info_start;
static uint16_t battery_service_start;
static uint16_t gap_service_start;
static uint16_t remote_keys;
static QueueHandle_t key_events;
static bool mtu_started;
void ble_store_config_init(void);

enum { KEY_F5 = 1, KEY_UP = 2, KEY_DOWN = 4, KEY_LEFT = 8, KEY_RIGHT = 16, KEY_ENTER = 32, KEY_ESCAPE = 64, KEY_BACKSPACE = 128, KEY_CTRL_Y = 256, KEY_CTRL_Z = 512, KEY_CTRL_V = 1024, KEY_CTRL_C = 2048 };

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
static void discover_hid(uint16_t conn);
static void feature_read_next(uint16_t conn);

static bool is_feature_report(uint16_t handle)
{
    for (unsigned i = 0; i < hid_inventory_count; ++i)
        if (hid_inventory[i].value == handle && hid_inventory[i].report_type == 3) return true;
    return false;
}

static int feature_read_done(uint16_t conn, const struct ble_gatt_error *error,
                             struct ble_gatt_attr *attr, void *arg)
{
    (void)arg;
    if (!feature_ready || conn != feature_conn) return 0;
    unsigned i = feature_index;
    if (error->status == 0 && attr) {
        uint8_t data[256];
        uint16_t len = OS_MBUF_PKTLEN(attr->om);
        ESP_LOGI(BLE_TAG, "Feature sample handle=%u id=%u voice=%u length=%u (single read)",
                 hid_inventory[i].value, hid_inventory[i].report_id, voice_pressed, len);
        if (len <= sizeof(data) && os_mbuf_copydata(attr->om, 0, len, data) == 0) {
            ESP_LOG_BUFFER_HEX(BLE_TAG, data, len);
        }
        else ESP_LOGW(BLE_TAG, "Feature sample could not be copied");
    } else {
        ESP_LOGW(BLE_TAG, "Feature sample handle=%u id=%u voice=%u status=%d",
                 hid_inventory[i].value, hid_inventory[i].report_id, voice_pressed, error->status);
    }
    ++feature_index;
    feature_read_next(conn);
    return 0;
}

static void feature_read_next(uint16_t conn)
{
    if (!feature_ready) { feature_active = false; return; }
    while (feature_index < hid_inventory_count) {
        if (hid_inventory[feature_index].report_type == 3) {
            int rc = ble_gattc_read(conn, hid_inventory[feature_index].value, feature_read_done, NULL);
            if (rc == 0) return;
            ESP_LOGW(BLE_TAG, "Feature read could not start handle=%u status=%d",
                     hid_inventory[feature_index].value, rc);
        }
        ++feature_index;
    }
    ESP_LOGI(BLE_TAG, "Feature sweep complete voice=%u", voice_pressed);
    feature_active = false;
    if (feature_pending) {
        feature_pending = false;
        feature_active = true;
        feature_index = 0;
        ESP_LOGI(BLE_TAG, "Feature sweep starting voice=%u", voice_pressed);
        feature_read_next(conn);
    }
}

static void request_feature_sweep(uint16_t conn)
{
    if (!feature_ready) return;
    if (feature_active) { feature_pending = true; return; }
    feature_active = true;
    feature_index = 0;
    ESP_LOGI(BLE_TAG, "Feature sweep starting voice=%u", voice_pressed);
    feature_read_next(conn);
}

static void discover_next_gatt_service(uint16_t conn);
static void inspect_hid_references(uint16_t conn);
static void read_next_device_info(uint16_t conn);
static int hid_map_read(uint16_t conn, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg);

static void atvv_subscribe_next(uint16_t conn);

static int atvv_write_done(uint16_t conn, const struct ble_gatt_error *error,
                           struct ble_gatt_attr *attr, void *arg)
{
    (void)conn; (void)attr; (void)arg;
    ESP_LOGI(BLE_TAG, "ATVV command write status=%d", error->status);
    return 0;
}

static void atvv_write(uint16_t conn, const uint8_t *data, size_t len)
{
    if (!atvv_tx) return;
    ESP_LOGI(BLE_TAG, "ATVV command handle=%u length=%u", atvv_tx, (unsigned)len);
    ESP_LOG_BUFFER_HEX(BLE_TAG, data, len);
    int rc = ble_gattc_write_flat(conn, atvv_tx, data, len, atvv_write_done, NULL);
    if (rc) ESP_LOGW(BLE_TAG, "ATVV command could not start: %d", rc);
}

static int atvv_caps_written(uint16_t conn, const struct ble_gatt_error *error,
                             struct ble_gatt_attr *attr, void *arg)
{
    (void)attr; (void)arg;
    ESP_LOGI(BLE_TAG, "ATVV GET_CAPS write status=%d", error->status);
    device_info_index = 0;
    read_next_device_info(conn);
    return 0;
}

static int atvv_subscribed(uint16_t conn, const struct ble_gatt_error *error,
                           struct ble_gatt_attr *attr, void *arg)
{
    (void)attr; (void)arg;
    ESP_LOGI(BLE_TAG, "ATVV notify handle=%u subscription status=%d",
             atvv_notify[atvv_index].value, error->status);
    ++atvv_index;
    atvv_subscribe_next(conn);
    return 0;
}

static int atvv_descriptor(uint16_t conn, const struct ble_gatt_error *error,
                           uint16_t value, const struct ble_gatt_dsc *dsc, void *arg)
{
    (void)value; (void)arg;
    if (error->status == 0) {
        if (ble_uuid_u16(&dsc->uuid.u) == 0x2902) atvv_notify[atvv_index].cccd = dsc->handle;
        return 0;
    }
    if (error->status == BLE_HS_EDONE && atvv_notify[atvv_index].cccd) {
        const uint8_t enable[] = {1, 0};
        int rc = ble_gattc_write_flat(conn, atvv_notify[atvv_index].cccd,
                                      enable, sizeof(enable), atvv_subscribed, NULL);
        if (!rc) return 0;
        ESP_LOGW(BLE_TAG, "ATVV subscription could not start: %d", rc);
    } else {
        ESP_LOGW(BLE_TAG, "ATVV descriptor discovery status=%d handle=%u",
                 error->status, atvv_notify[atvv_index].value);
    }
    ++atvv_index;
    atvv_subscribe_next(conn);
    return 0;
}

static void atvv_subscribe_next(uint16_t conn)
{
    while (atvv_index < atvv_count) {
        if (atvv_notify[atvv_index].end > atvv_notify[atvv_index].value) {
            int rc = ble_gattc_disc_all_dscs(conn, atvv_notify[atvv_index].value,
                                             atvv_notify[atvv_index].end, atvv_descriptor, NULL);
            if (!rc) return;
            ESP_LOGW(BLE_TAG, "ATVV descriptor discovery could not start: %d", rc);
        }
        ++atvv_index;
    }
    if (atvv_tx && atvv_count) {
        const uint8_t caps[] = {0x0a, 0x01, 0x00, 0x00, 0x03, 0x03};
        ESP_LOGI(BLE_TAG, "ATVV sending GET_CAPS");
        int rc = ble_gattc_write_flat(conn, atvv_tx, caps, sizeof(caps), atvv_caps_written, NULL);
        if (!rc) return;
        ESP_LOGW(BLE_TAG, "ATVV GET_CAPS could not start: %d", rc);
    }
    device_info_index = 0;
    read_next_device_info(conn);
}

static int atvv_service_check(uint16_t conn, const struct ble_gatt_error *error,
                              const struct ble_gatt_svc *svc, void *arg)
{
    (void)arg;
    if (error->status == 0) {
        ESP_LOGI(BLE_TAG, "ATVV service found start=%u end=%u", svc->start_handle, svc->end_handle);
    } else {
        ESP_LOGI(BLE_TAG, "ATVV service query complete status=%d", error->status);
        atvv_index = 0;
        atvv_subscribe_next(conn);
    }
    return 0;
}

static int device_info_read(uint16_t conn, const struct ble_gatt_error *error,
                            struct ble_gatt_attr *attr, void *arg)
{
    (void)arg;
    if (error->status == 0 && attr) {
        uint8_t data[128];
        uint16_t len = OS_MBUF_PKTLEN(attr->om);
        ESP_LOGI(BLE_TAG, "Device info uuid=0x%04x length=%u",
                 device_info[device_info_index].uuid, len);
        if (len <= sizeof(data) && os_mbuf_copydata(attr->om, 0, len, data) == 0) {
            ESP_LOG_BUFFER_HEX(BLE_TAG, data, len);
            if (device_info[device_info_index].uuid == 0x2a00)
                setup_set_connected_name(data, len);
            else if (device_info[device_info_index].uuid == 0x2a19 && len == 1)
                setup_set_battery_level(data[0]);
        }
    } else ESP_LOGW(BLE_TAG, "Device info read status=%d", error->status);
    ++device_info_index;
    read_next_device_info(conn);
    return 0;
}

static void read_next_device_info(uint16_t conn)
{
    while (device_info_index < device_info_count) {
        int rc = ble_gattc_read(conn, device_info[device_info_index].handle, device_info_read, NULL);
        if (rc == 0) return;
        ESP_LOGW(BLE_TAG, "Device info read could not start: %d", rc);
        ++device_info_index;
    }
    ESP_LOGI(BLE_TAG, "Reading HID report map");
    if (hid_map_handle) {
        int rc = ble_gattc_read_long(conn, hid_map_handle, 0, hid_map_read, NULL);
        if (rc == 0) return;
        ESP_LOGW(BLE_TAG, "HID report map read could not start: %d", rc);
    }
    hid_inventory_index = 0;
    inspect_hid_references(conn);
}

/* Accept the standard eight-byte keyboard layout used by the forwarding code. */
static void identify_keyboard_reports(void)
{
    struct globals { uint32_t page, size, count, id; } g = {0}, stack[8];
    uint32_t bits[256] = {0};
    bool modifiers[256] = {0}, keys[256] = {0}, atvv_keys[256] = {0};
    unsigned depth = 0;
    uint32_t usage = 0, usage_min = 0, usage_max = 0;
    for (size_t pos = 0; pos < hid_map_len;) {
        uint8_t prefix = hid_map[pos++];
        if (prefix == 0xfe) {
            if (pos + 2 > hid_map_len) return;
            size_t len = hid_map[pos];
            pos += 2;
            if (len > hid_map_len - pos) return;
            pos += len;
            continue;
        }
        unsigned size = prefix & 3;
        if (size == 3) size = 4;
        if (size > hid_map_len - pos) return;
        uint32_t value = 0;
        for (unsigned i = 0; i < size; ++i) value |= (uint32_t)hid_map[pos++] << (8 * i);
        unsigned type = (prefix >> 2) & 3, tag = prefix >> 4;
        if (type == 1) {
            switch (tag) {
            case 0: g.page = value; break;
            case 7: g.size = value; break;
            case 8: if (!value || value > 255) return; g.id = value; break;
            case 9: g.count = value; break;
            case 10: if (depth == 8) return; stack[depth++] = g; break;
            case 11: if (!depth) return; g = stack[--depth]; break;
            }
        } else if (type == 2) {
            if (tag == 0) usage = value;
            else if (tag == 1) usage_min = value;
            else if (tag == 2) usage_max = value;
        } else if (type == 0) {
            if (tag == 8) {
                if (g.size > 65535 || g.count > 65535 || g.size * g.count > 65535 ||
                    bits[g.id] + g.size * g.count > 65535) return;
                if (g.page == 7 && bits[g.id] == 0 && g.size == 1 && g.count == 8 &&
                    (value & 3) == 2 && usage_min == 0xe0 && usage_max == 0xe7)
                    modifiers[g.id] = true;
                if (g.page == 7 && bits[g.id] == 16 && g.size == 8 && g.count == 6 &&
                    (value & 3) == 0 && (usage_min || usage_max || usage))
                    keys[g.id] = true;
                if (atvv_start && g.page == 7 && bits[g.id] == 0 && g.size == 16 &&
                    g.count == 3 && (value & 3) == 0 && usage_min == 0 && usage_max == 0xfe)
                    atvv_keys[g.id] = true;
                bits[g.id] += g.size * g.count;
            }
            usage = usage_min = usage_max = 0;
        }
    }
    for (unsigned i = 0; i < 256; ++i) {
        keyboard_wide_ids[i] = atvv_keys[i] && bits[i] == 48;
        keyboard_report_ids[i] = (modifiers[i] && keys[i] && bits[i] == 64) ||
                                 keyboard_wide_ids[i];
    }
}

static int hid_reference_read(uint16_t conn, const struct ble_gatt_error *error,
                              struct ble_gatt_attr *attr, void *arg)
{
    (void)arg;
    if (error->status == 0 && attr && OS_MBUF_PKTLEN(attr->om) == 2) {
        uint8_t data[2];
        if (os_mbuf_copydata(attr->om, 0, sizeof(data), data) == 0) {
            hid_inventory[hid_inventory_index].report_id = data[0];
            hid_inventory[hid_inventory_index].report_type = data[1];
            ESP_LOGI(BLE_TAG, "HID reference value=%u report_id=%u report_type=%u",
                     hid_inventory[hid_inventory_index].value, data[0], data[1]);
        }
    } else {
        ESP_LOGW(BLE_TAG, "HID reference read status=%d", error->status);
    }
    ++hid_inventory_index;
    inspect_hid_references(conn);
    return 0;
}

static int hid_reference_found(uint16_t conn, const struct ble_gatt_error *error,
                               uint16_t value, const struct ble_gatt_dsc *dsc, void *arg)
{
    (void)value; (void)arg;
    if (error->status == 0) {
        if (ble_uuid_u16(&dsc->uuid.u) == 0x2908)
            hid_inventory[hid_inventory_index].reference = dsc->handle;
    } else {
        uint16_t reference = hid_inventory[hid_inventory_index].reference;
        if (error->status != BLE_HS_EDONE)
            ESP_LOGW(BLE_TAG, "HID descriptor discovery status=%d", error->status);
        if (reference) {
            int rc = ble_gattc_read(conn, reference, hid_reference_read, NULL);
            if (rc == 0) return 0;
            ESP_LOGW(BLE_TAG, "HID reference read could not start: %d", rc);
        }
        ++hid_inventory_index;
        inspect_hid_references(conn);
    }
    return 0;
}

static void inspect_hid_references(uint16_t conn)
{
    while (hid_inventory_index < hid_inventory_count) {
        unsigned i = hid_inventory_index;
        if (hid_inventory[i].end > hid_inventory[i].value) {
            int rc = ble_gattc_disc_all_dscs(conn, hid_inventory[i].value,
                                             hid_inventory[i].end, hid_reference_found, NULL);
            if (rc == 0) return;
            ESP_LOGW(BLE_TAG, "HID descriptor discovery could not start: %d", rc);
        }
        ++hid_inventory_index;
    }
    ESP_LOGI(BLE_TAG, "HID report inventory complete; starting HID subscription");
    for (unsigned i = 0; i < hid_inventory_count; ++i) {
        if (hid_inventory[i].report_type == 1 && keyboard_report_ids[hid_inventory[i].report_id]) {
            if (keyboard_handle) {
                ESP_LOGW(BLE_TAG, "Multiple standard keyboard reports; forwarding disabled");
                keyboard_handle = 0;
                break;
            }
            keyboard_handle = hid_inventory[i].value;
            keyboard_wide = keyboard_wide_ids[hid_inventory[i].report_id];
            ESP_LOGI(BLE_TAG, "Standard keyboard input handle=%u report_id=%u",
                     keyboard_handle, hid_inventory[i].report_id);
        }
    }
    if (!keyboard_handle) ESP_LOGW(BLE_TAG, "No unambiguous standard keyboard input report found");
    discover_hid(conn);
}

static int hid_map_read(uint16_t conn, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg)
{
    (void)arg;
    if (error->status == 0 && attr) {
        uint8_t data[256];
        uint16_t len = OS_MBUF_PKTLEN(attr->om);
        if (len <= sizeof(data) && os_mbuf_copydata(attr->om, 0, len, data) == 0) {
            ESP_LOGI(BLE_TAG, "HID report map offset=%u length=%u", attr->offset, len);
            ESP_LOG_BUFFER_HEX(BLE_TAG, data, len);
            if (attr->offset != hid_map_len || len > sizeof(hid_map) - hid_map_len)
                hid_map_valid = false;
            else if (hid_map_valid) {
                memcpy(hid_map + hid_map_len, data, len);
                hid_map_len += len;
            }
        } else { hid_map_valid = false; ESP_LOGW(BLE_TAG, "HID report map chunk too large: %u", len); }
    } else {
        if (error->status != BLE_HS_EDONE)
            ESP_LOGW(BLE_TAG, "HID report map read status=%d", error->status);
        if (error->status == BLE_HS_EDONE && hid_map_valid) identify_keyboard_reports();
        hid_inventory_index = 0;
        inspect_hid_references(conn);
    }
    return 0;
}

static int gatt_characteristic_found(uint16_t conn, const struct ble_gatt_error *error,
                                     const struct ble_gatt_chr *chr, void *arg)
{
    (void)arg;
    if (error->status == 0) {
        char uuid[BLE_UUID_STR_LEN];
        ESP_LOGI(BLE_TAG, "GATT characteristic uuid=%s definition=%u value=%u properties=0x%02x",
                 ble_uuid_to_str(&chr->uuid.u, uuid), chr->def_handle, chr->val_handle,
                 chr->properties);
        unsigned i = gatt_service_index;
        if (gatt_services[i].start == atvv_start && atvv_start) {
            if (strcmp(uuid, "ab5e0002-5a21-4f05-bc7d-af01f617b664") == 0)
                atvv_tx = chr->val_handle;
            if (strcmp(uuid, "ab5e0004-5a21-4f05-bc7d-af01f617b664") == 0)
                atvv_ctl = chr->val_handle;
            if (strcmp(uuid, "ab5e0003-5a21-4f05-bc7d-af01f617b664") == 0)
                atvv_rx = chr->val_handle;
            if (atvv_count && atvv_notify[atvv_count - 1].end == atvv_end)
                atvv_notify[atvv_count - 1].end = chr->def_handle - 1;
            if ((chr->properties & BLE_GATT_CHR_PROP_NOTIFY) && atvv_count < 8) {
                atvv_notify[atvv_count].value = chr->val_handle;
                atvv_notify[atvv_count].end = atvv_end;
                atvv_notify[atvv_count++].cccd = 0;
            }
        }
        if (gatt_services[i].start == device_info_start || gatt_services[i].start == gap_service_start ||
            gatt_services[i].start == battery_service_start) {
            uint16_t type = ble_uuid_u16(&chr->uuid.u);
            if ((type == 0x2a00 || type == 0x2a29 || type == 0x2a24 || type == 0x2a26 ||
                 type == 0x2a27 || type == 0x2a28 || type == 0x2a50 ||
                 (type == 0x2a19 && gatt_services[i].start == battery_service_start)) &&
                device_info_count < sizeof(device_info) / sizeof(device_info[0])) {
                device_info[device_info_count].uuid = type;
                device_info[device_info_count++].handle = chr->val_handle;
            }
        }
        if (gatt_services[i].start == service_start) {
            if (hid_inventory_count && hid_inventory[hid_inventory_count - 1].end == service_end)
                hid_inventory[hid_inventory_count - 1].end = chr->def_handle - 1;
            uint16_t type = ble_uuid_u16(&chr->uuid.u);
            if (type == 0x2a4b) hid_map_handle = chr->val_handle;
            if (type == 0x2a4d && hid_inventory_count < sizeof(hid_inventory) / sizeof(hid_inventory[0])) {
                hid_inventory[hid_inventory_count].value = chr->val_handle;
                hid_inventory[hid_inventory_count].end = service_end;
                hid_inventory[hid_inventory_count].report_id = 0;
                hid_inventory[hid_inventory_count].report_type = 0;
                hid_inventory[hid_inventory_count++].reference = 0;
            }
        }
    } else if (error->status == BLE_HS_EDONE) {
        ++gatt_service_index;
        discover_next_gatt_service(conn);
    } else {
        ESP_LOGW(BLE_TAG, "GATT characteristic discovery failed: %d", error->status);
        ++gatt_service_index;
        discover_next_gatt_service(conn);
    }
    return 0;
}

static void discover_next_gatt_service(uint16_t conn)
{
    while (gatt_service_index < gatt_service_count) {
        unsigned i = gatt_service_index;
        ESP_LOGI(BLE_TAG, "GATT inspecting service start=%u end=%u",
                 gatt_services[i].start, gatt_services[i].end);
        int rc = ble_gattc_disc_all_chrs(conn, gatt_services[i].start,
                                         gatt_services[i].end, gatt_characteristic_found, NULL);
        if (rc == 0) return;
        ESP_LOGW(BLE_TAG, "GATT characteristic discovery could not start: %d", rc);
        ++gatt_service_index;
    }
    ESP_LOGI(BLE_TAG, "GATT inventory complete; checking ATVV service");
    static const ble_uuid128_t atvv_uuid = BLE_UUID128_INIT(
        0x64, 0xb6, 0x17, 0xf6, 0x01, 0xaf, 0x7d, 0xbc,
        0x05, 0x4f, 0x21, 0x5a, 0x01, 0x00, 0x5e, 0xab);
    int rc = ble_gattc_disc_svc_by_uuid(conn, &atvv_uuid.u, atvv_service_check, NULL);
    if (rc == 0) return;
    ESP_LOGW(BLE_TAG, "ATVV service query could not start: %d", rc);
    device_info_index = 0;
    read_next_device_info(conn);
}

static int gatt_service_found(uint16_t conn, const struct ble_gatt_error *error,
                              const struct ble_gatt_svc *svc, void *arg)
{
    (void)arg;
    if (error->status == 0) {
        char uuid[BLE_UUID_STR_LEN];
        ESP_LOGI(BLE_TAG, "GATT service uuid=%s start=%u end=%u",
                 ble_uuid_to_str(&svc->uuid.u, uuid), svc->start_handle, svc->end_handle);
        if (strcmp(uuid, "ab5e0001-5a21-4f05-bc7d-af01f617b664") == 0) {
            atvv_start = svc->start_handle;
            atvv_end = svc->end_handle;
        }
        if (ble_uuid_u16(&svc->uuid.u) == 0x1812 && !service_start) {
            service_start = svc->start_handle;
            service_end = svc->end_handle;
        }
        if (ble_uuid_u16(&svc->uuid.u) == 0x180a) device_info_start = svc->start_handle;
        if (ble_uuid_u16(&svc->uuid.u) == 0x180f) battery_service_start = svc->start_handle;
        if (ble_uuid_u16(&svc->uuid.u) == 0x1800) gap_service_start = svc->start_handle;
        if (gatt_service_count < sizeof(gatt_services) / sizeof(gatt_services[0])) {
            gatt_services[gatt_service_count].start = svc->start_handle;
            gatt_services[gatt_service_count++].end = svc->end_handle;
        } else {
            ESP_LOGW(BLE_TAG, "GATT service inventory full; characteristics will be skipped");
        }
    } else if (error->status == BLE_HS_EDONE) {
        discover_next_gatt_service(conn);
    } else {
        ESP_LOGW(BLE_TAG, "GATT service discovery failed: %d; trying HID", error->status);
        discover_hid(conn);
    }
    return 0;
}

static void discover_gatt(uint16_t conn)
{
    if (discovering) return;
    discovering = true;
    gatt_service_count = gatt_service_index = 0;
    atvv_start = atvv_end = 0;
    atvv_tx = atvv_ctl = atvv_rx = 0;
    atvv_key_handle = 0;
    atvv_version = atvv_codec = atvv_stream = 0;
    atvv_mode = 0;
    atvv_key_pressed = false;
    atvv_count = atvv_index = 0;
    service_start = service_end = hid_map_handle = 0;
    keyboard_handle = 0;
    keyboard_wide = false;
    hid_map_len = 0;
    hid_map_valid = true;
    memset(keyboard_report_ids, 0, sizeof(keyboard_report_ids));
    memset(keyboard_wide_ids, 0, sizeof(keyboard_wide_ids));
    hid_inventory_count = hid_inventory_index = 0;
    device_info_start = gap_service_start = battery_service_start = 0;
    device_info_count = device_info_index = 0;
    int rc = ble_gattc_disc_all_svcs(conn, gatt_service_found, NULL);
    if (rc) {
        ESP_LOGW(BLE_TAG, "GATT service discovery could not start: %d; trying HID", rc);
        discover_hid(conn);
    }
}

static int mtu_exchanged(uint16_t conn, const struct ble_gatt_error *error,
                         uint16_t mtu, void *arg)
{
    (void)arg;
    ESP_LOGI(BLE_TAG, "ATT MTU exchange status=%d mtu=%u", error->status, mtu);
    struct ble_gap_conn_desc desc;
    if (ble_gap_conn_find(conn, &desc) == 0) discover_gatt(conn);
    return 0;
}

static void start_mtu_exchange(uint16_t conn)
{
    if (mtu_started) return;
    mtu_started = true;
    int rc = ble_gattc_exchange_mtu(conn, mtu_exchanged, NULL);
    if (rc) {
        ESP_LOGW(BLE_TAG, "ATT MTU exchange could not start: %d", rc);
        discover_gatt(conn);
    }
}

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
    feature_conn = conn;
    feature_ready = true;
    request_feature_sweep(conn);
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
    service_start = service_end = 0;
    report_count = report_index = 0;
    int rc = ble_gattc_disc_svc_by_uuid(conn, BLE_UUID16_DECLARE(0x1812), service_found, NULL);
    if (rc) ESP_LOGE(BLE_TAG, "HID service discovery could not start: %d", rc);
}

static int scan_event(struct ble_gap_event *event, void *arg)
{
    static bool remote_connected;
    static ble_addr_t connecting_address;
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_DISC: {
        const struct ble_gap_disc_desc *disc = &event->disc;
        if (setup_active()) setup_record_device(disc);
        if (remote_connected) break;
        if (setup_target_forgotten()) break;
        if (!target_has_type) break;
        if (memcmp(disc->addr.val, target_address, sizeof(target_address)) != 0) break;
        if (disc->addr.type != target_addr_type) break;
        connecting_address = disc->addr;
        setup_record_target_name(disc);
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
            if (setup_target_forgotten()) {
                ble_gap_terminate(event->connect.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
                break;
            }
            ESP_LOGI(BLE_TAG, "Connected; initiating pairing/encryption");
            remote_connected = true;
            struct ble_gap_conn_desc desc;
            if (ble_gap_conn_find(event->connect.conn_handle, &desc) == 0)
                setup_set_connected(&desc.peer_ota_addr);
            else
                setup_set_connected(&connecting_address);
            int rc = ble_gap_security_initiate(event->connect.conn_handle);
            if (rc) { ESP_LOGW(BLE_TAG, "Security could not start: %d; trying discovery", rc); start_mtu_exchange(event->connect.conn_handle); }
            if (setup_active()) start_scan();
        }
        break;
    case BLE_GAP_EVENT_ENC_CHANGE:
        ESP_LOGI(BLE_TAG, "Encryption status=%d", event->enc_change.status);
        if (event->enc_change.status == 0) {
            struct ble_gap_conn_desc desc;
            if (ble_gap_conn_find(event->enc_change.conn_handle, &desc) == 0 && desc.sec_state.bonded)
                setup_mark_bonded();
        }
        start_mtu_exchange(event->enc_change.conn_handle);
        break;
    case BLE_GAP_EVENT_PASSKEY_ACTION:
        ESP_LOGW(BLE_TAG, "Pairing requires user interaction (action=%d), which is not supported", event->passkey.params.action);
        break;
    case BLE_GAP_EVENT_NOTIFY_RX: {
        uint16_t len = OS_MBUF_PKTLEN(event->notify_rx.om);
        uint8_t data[256];
        uint16_t copied = len < sizeof(data) ? len : sizeof(data);
        if (os_mbuf_copydata(event->notify_rx.om, 0, copied, data) == 0) {
            for (unsigned i = 0; i < atvv_count; ++i) {
                if (event->notify_rx.attr_handle == atvv_notify[i].value) {
                    if (event->notify_rx.attr_handle == atvv_rx && copied == len)
                        usb_audio_atvv_data(data, len);
                    if (event->notify_rx.attr_handle == atvv_ctl && len >= 1) {
                        if (data[0] == 0x04 && len >= 4 && atvv_version == 10)
                            usb_audio_atvv_start(data[2]);
                        else if (data[0] == 0x0a && len >= 7 && atvv_version == 10)
                            usb_audio_atvv_sync((int16_t)((data[4] << 8) | data[5]), data[6]);
                        else if (data[0] == 0x00)
                            usb_audio_atvv_stop();
                    }
                    if (event->notify_rx.attr_handle == atvv_ctl && len >= 3 && data[0] == 0x0b) {
                        if (data[1] == 0 && data[2] == 4 && len >= 9) {
                            atvv_version = 4;
                            atvv_codec = (data[4] & 2) ? 2 : (data[4] & 1);
                        } else if (data[1] == 1 && data[2] == 0 && len >= 7) {
                            atvv_version = 10;
                            atvv_codec = (data[3] & 2) ? 2 : (data[3] & 1);
                            atvv_mode = data[4];
                        }
                        ESP_LOGI(BLE_TAG, "ATVV negotiated version=%u codec=%u", atvv_version, atvv_codec);
                    } else if (event->notify_rx.attr_handle == atvv_ctl && len >= 4 &&
                               data[0] == 0x04 && atvv_version == 10) {
                        atvv_stream = data[3];
                    }
                    return 0;
                }
            }
            if (len >= 20 && is_feature_report(event->notify_rx.attr_handle)) {
                usb_audio_submit(data, len);
                break;
            }

            if (atvv_version && atvv_codec && atvv_mode == 0 && len == 8) {
                bool input_report = false, pressed = false;
                for (unsigned i = 0; i < hid_inventory_count; ++i)
                    if (hid_inventory[i].value == event->notify_rx.attr_handle && hid_inventory[i].report_type == 1)
                        input_report = true;
                for (unsigned i = 2; i < 8; ++i) if (data[i] == HID_KEY_F5) pressed = true;
                if (input_report && (!atvv_key_pressed || atvv_key_handle == event->notify_rx.attr_handle) &&
                    pressed != atvv_key_pressed) {
                    atvv_key_pressed = pressed;
                    if (pressed) {
                        atvv_key_handle = event->notify_rx.attr_handle;
                        const uint8_t open[] = {0x0c, 0x00, atvv_codec};
                        atvv_stream = 0;
                        atvv_write(event->notify_rx.conn_handle, open, atvv_version == 4 ? 3 : 2);
                    } else {
                        const uint8_t close[] = {0x0d, atvv_stream};
                        atvv_write(event->notify_rx.conn_handle, close, atvv_version == 4 ? 1 : 2);
                    }
                }
            }
            if (keyboard_handle && event->notify_rx.attr_handle == keyboard_handle && len == 8) {
                uint16_t keys = 0;
                for (unsigned i = keyboard_wide ? 0 : 2; i < 8; i += keyboard_wide ? 2 : 1) {
                    unsigned code = keyboard_wide ? data[i] | (data[i + 1] << 8) : data[i];
                    switch (code) {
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
                    case 0x4a: keys |= KEY_CTRL_C; break;
                    case 0x65: keys |= KEY_CTRL_V; break;
                    default: break;
                    }
                }
                bool pressed = (keys & KEY_F5) != 0;
                if (voice_pressed != pressed) {
                    voice_pressed = pressed;
                    ESP_LOGI(BLE_TAG, "Voice key state=%u", voice_pressed);
                    if (!pressed && !atvv_version) usb_audio_stop();
                }
                forward_key_state(keys);
            }
        }
        break;
    }
    case BLE_GAP_EVENT_DISCONNECT:
        usb_audio_atvv_stop();
        ESP_LOGW(BLE_TAG, "Disconnected: reason=%d; scanning again", event->disconnect.reason);
        remote_connected = false;
        setup_set_disconnected();
        feature_ready = feature_active = feature_pending = voice_pressed = false;
        feature_conn = BLE_HS_CONN_HANDLE_NONE;
        usb_audio_stop();
        keyboard_handle = 0;
        mtu_started = false;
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
    if (setup_unpairing()) return;
    if (!target_has_type && !setup_active()) {
        ESP_LOGI(BLE_TAG, "No remote configured; press BOOT to select one");
        return;
    }
    struct ble_gap_disc_params params = {0};
    params.filter_duplicates = 1;
    if (setup_active()) {
        params.itvl = 0x80;
        params.window = 0x20;
        params.filter_duplicates = 0;
    }
    int rc = ble_gap_disc(own_addr_type, BLE_HS_FOREVER, &params, scan_event, NULL);
    if (rc) ESP_LOGE(BLE_TAG, "Could not start scan: %d", rc);
    else ESP_LOGI(BLE_TAG, "Scanning for configured remote");
}

static void ble_sync(void)
{
    ble_addr_t peers[16]; int count = 0;
    if (target_has_type && ble_store_util_bonded_peers(peers, &count, 16) == 0)
        for (int i = 0; i < count; ++i)
            if (memcmp(peers[i].val, target_address, sizeof(target_address)) == 0)
                setup_restore_bonded(&peers[i]);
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
/* Change the USB serial when the composite device identity needs re-enumeration. */
static const char *string_desc[] = {
    (const char[]){0x09, 0x04}, "ESP32-S3", "Xiaomi Voice Remote", "002", "Keyboard", "Xiaomi Voice Remote"
};

uint16_t const *__real_tud_descriptor_string_cb(uint8_t index, uint16_t langid);

uint16_t const *__wrap_tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    static const uint16_t name[] = {
        (TUSB_DESC_STRING << 8) | 20,
        0x5c0f, 0x7c73, 0x84dd, 0x7259, 0x8bed, 0x97f3, 0x9065, 0x63a7, 0x5668
    };
    if (index == 2 || index == 5) return name;
    return __real_tud_descriptor_string_cb(index, langid);
}

static const uint8_t config_desc[] = {
    TUD_CONFIG_DESCRIPTOR(1, 3, 0, CONFIG_DESC_LEN, 0, 100),
    TUD_HID_DESCRIPTOR(0, 4, HID_ITF_PROTOCOL_NONE, sizeof(report_desc), 0x81, 16, 10),
    TUD_AUDIO10_DESC_STD_AC(1, 0, 5),
    TUD_AUDIO10_DESC_CS_AC(0x0100, TUD_AUDIO10_DESC_INPUT_TERM_LEN + TUD_AUDIO10_DESC_OUTPUT_TERM_LEN, 2),
    TUD_AUDIO10_DESC_INPUT_TERM(1, AUDIO_TERM_TYPE_IN_GENERIC_MIC, 0, 1, 0, 0, 5),
    TUD_AUDIO10_DESC_OUTPUT_TERM(3, AUDIO_TERM_TYPE_USB_STREAMING, 0, 1, 0),
    TUD_AUDIO10_DESC_STD_AS_INT(2, 0, 0, 0),
    TUD_AUDIO10_DESC_STD_AS_INT(2, 1, 1, 0),
    TUD_AUDIO10_DESC_CS_AS_INT(3, 1, AUDIO10_DATA_FORMAT_TYPE_I_PCM),
    TUD_AUDIO10_DESC_TYPE_I_FORMAT(1, 2, 16, 16000),
    TUD_AUDIO10_DESC_STD_AS_ISO_EP(0x82, TUSB_XFER_ISOCHRONOUS | TUSB_ISO_EP_ATT_ASYNCHRONOUS, 32, 1, 0),
    TUD_AUDIO10_DESC_CS_AS_ISO_EP(0, AUDIO10_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_MILLISEC, 1),
};
_Static_assert(sizeof(config_desc) == CONFIG_DESC_LEN, "USB descriptor length mismatch");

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

void app_main(void)
{
    esp_reset_reason_t reset_reason = esp_reset_reason();
    const char *reason = "unknown";
    switch (reset_reason) {
    case ESP_RST_POWERON: reason = "power on"; break;
    case ESP_RST_EXT: reason = "external reset"; break;
    case ESP_RST_SW: reason = "software restart"; break;
    case ESP_RST_PANIC: reason = "panic"; break;
    case ESP_RST_INT_WDT: reason = "interrupt watchdog"; break;
    case ESP_RST_TASK_WDT: reason = "task watchdog"; break;
    case ESP_RST_WDT: reason = "watchdog"; break;
    case ESP_RST_DEEPSLEEP: reason = "deep sleep"; break;
    case ESP_RST_BROWNOUT: reason = "brownout"; break;
    default: break;
    }
    ESP_LOGW(TAG, "Reset reason: %s (%d)", reason, (int)reset_reason);
    key_events = xQueueCreate(32, sizeof(uint16_t));
    assert(key_events != NULL);
    usb_audio_init();
    ESP_ERROR_CHECK(nvs_flash_init());
    setup_load_target(target_address, &target_addr_type, &target_has_type);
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
    ESP_LOGI(TAG, "Press BOOT to start setup mode");

    bool last = gpio_get_level(BUTTON);
    bool stable = last;
    int same_samples = 0;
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
            if ((state & KEY_ENTER) && n < 6) keys[n++] = HID_KEY_ENTER;
            if ((state & KEY_ESCAPE) && n < 6) keys[n++] = HID_KEY_ESCAPE;
            if ((state & KEY_BACKSPACE) && n < 6) keys[n++] = HID_KEY_BACKSPACE;
            if ((state & KEY_CTRL_Y) && n < 6) keys[n++] = HID_KEY_Y;
            if ((state & KEY_CTRL_Z) && n < 6) keys[n++] = HID_KEY_Z;
            if ((state & KEY_CTRL_C) && n < 6) keys[n++] = HID_KEY_C;
            if ((state & KEY_CTRL_V) && n < 6) keys[n++] = HID_KEY_V;
            uint8_t modifier = (state & (KEY_F5 | KEY_CTRL_Y | KEY_CTRL_Z | KEY_CTRL_C | KEY_CTRL_V)) ? KEYBOARD_MODIFIER_LEFTCTRL : 0;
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
                ESP_LOGI(TAG, "USB key state=0x%04x", state);
            } else {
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
            if (!stable) setup_start(own_addr_type, scan_event);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
