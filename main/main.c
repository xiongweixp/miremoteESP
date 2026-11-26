#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tinyusb.h"
#include "class/hid/hid_device.h"

#define BUTTON GPIO_NUM_0
#define REPORT_ID 1
#define CONFIG_DESC_LEN (TUD_CONFIG_DESC_LEN + TUD_HID_DESC_LEN)

static const char *TAG = "hid_keyboard";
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

static bool send_report(uint8_t key)
{
    for (int i = 0; i < 100; ++i) {
        if (!tud_mounted()) return false;
        if (tud_hid_ready()) {
            uint8_t keys[6] = {key};
            if (tud_hid_keyboard_report(REPORT_ID, 0, keys)) return true;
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
        if (!send_report(keys[i]) || !send_report(0)) {
            ESP_LOGW(TAG, "USB keyboard unavailable; message stopped");
            return;
        }
    }
    ESP_LOGI(TAG, "Sent keyboard test");
}

void app_main(void)
{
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
    while (true) {
        bool reading = gpio_get_level(BUTTON);
        if (reading == last) {
            if (same_samples < 3) ++same_samples;
        } else {
            same_samples = 0;
            last = reading;
        }
        if (same_samples == 3 && stable != reading) {
            stable = reading;
            if (!stable && tud_mounted()) send_test();
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
