#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "tusb.h"
#include "sbc/sbc.h"
#include "usb_audio.h"
#include "atvv_adpcm.h"

#define FRAME_BYTES 57
#define PCM_SAMPLES 4096
#define START_SAMPLES 480
static const char *TAG = "usb_audio";
static QueueHandle_t frames;
static QueueHandle_t atvv_frames;
static int16_t pcm[PCM_SAMPLES];
static unsigned head, count;
static bool playing, streaming, draining;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

struct frame { uint8_t data[FRAME_BYTES]; };
enum { ATVV_START, ATVV_DATA, ATVV_SYNC, ATVV_STOP };
struct atvv_frame { uint16_t len; uint8_t type; uint8_t data[256]; };

static void atvv_decode_task(void *arg)
{
    (void)arg;
    struct atvv_frame frame;
    atvv_adpcm_t decoder = {0};
    bool active = false;
    unsigned repeats = 1;
    while (xQueueReceive(atvv_frames, &frame, portMAX_DELAY) == pdTRUE) {
        if (frame.type == ATVV_START) {
            active = frame.data[0] == 1 || frame.data[0] == 2;
            repeats = frame.data[0] == 1 ? 2 : 1;
            atvv_adpcm_reset(&decoder, 0, 0);
            portENTER_CRITICAL(&lock);
            head = count = 0;
            playing = draining = false;
            portEXIT_CRITICAL(&lock);
        } else if (frame.type == ATVV_SYNC) {
            atvv_adpcm_reset(&decoder, (int16_t)((frame.data[0] << 8) | frame.data[1]), frame.data[2]);
        } else if (frame.type == ATVV_STOP) {
            active = false;
            usb_audio_stop();
        } else if (frame.type == ATVV_DATA && active) {
            int16_t samples[1024];
            unsigned n = 0;
            for (unsigned i = 0; i < frame.len; ++i) {
                for (unsigned j = 0; j < 2; ++j) {
                    uint8_t nibble = j ? frame.data[i] & 15 : frame.data[i] >> 4;
                    int value = atvv_adpcm_decode(&decoder, nibble) * 10;
                    int16_t sample = value > 32767 ? 32767 : value < -32768 ? -32768 : value;
                    for (unsigned k = 0; k < repeats; ++k) samples[n++] = sample;
                }
            }
            portENTER_CRITICAL(&lock);
            if (streaming && count + n <= PCM_SAMPLES) {
                for (unsigned i = 0; i < n; ++i) pcm[(head + count + i) % PCM_SAMPLES] = samples[i];
                count += n;
            }
            portEXIT_CRITICAL(&lock);
        }
    }
}

static void atvv_enqueue(uint8_t type, const uint8_t *data, size_t len)
{
    if (!atvv_frames || len > 256) return;
    struct atvv_frame frame = {.type = type, .len = len};
    if (len) memcpy(frame.data, data, len);
    if (xQueueSend(atvv_frames, &frame, 0) != pdTRUE)
        ESP_LOGW(TAG, "ATVV audio queue full (type=%u)", type);
}

void usb_audio_atvv_start(uint8_t codec) { atvv_enqueue(ATVV_START, &codec, 1); }
void usb_audio_atvv_data(const uint8_t *data, size_t len) { atvv_enqueue(ATVV_DATA, data, len); }
void usb_audio_atvv_sync(int16_t predictor, uint8_t index)
{
    uint8_t data[] = {(uint16_t)predictor >> 8, predictor & 0xff, index};
    atvv_enqueue(ATVV_SYNC, data, sizeof(data));
}
void usb_audio_atvv_stop(void) { atvv_enqueue(ATVV_STOP, NULL, 0); }

static void decode_task(void *arg)
{
    (void)arg;
    sbc_t decoder;
    if (sbc_init_msbc(&decoder, 0) != 0) {
        ESP_LOGE(TAG, "Could not initialize mSBC decoder");
        vTaskDelete(NULL);
        return;
    }
    struct frame frame;
    while (xQueueReceive(frames, &frame, portMAX_DELAY) == pdTRUE) {
        int16_t samples[120];
        size_t written = 0;
        ssize_t consumed = sbc_decode(&decoder, frame.data, sizeof(frame.data),
                                      samples, sizeof(samples), &written);
        if (consumed != FRAME_BYTES || written != sizeof(samples)) continue;
        portENTER_CRITICAL(&lock);
        if (streaming && count + 120 <= PCM_SAMPLES) {
            for (unsigned i = 0; i < 120; ++i)
                pcm[(head + count + i) % PCM_SAMPLES] = samples[i];
            count += 120;
        }
        portEXIT_CRITICAL(&lock);
    }
}

void usb_audio_init(void)
{
    frames = xQueueCreate(32, sizeof(struct frame));
    configASSERT(frames);
    BaseType_t ok = xTaskCreate(decode_task, "msbc_decode", 4096, NULL, 5, NULL);
    configASSERT(ok == pdPASS);
    atvv_frames = xQueueCreate(32, sizeof(struct atvv_frame));
    configASSERT(atvv_frames);
    ok = xTaskCreate(atvv_decode_task, "atvv_decode", 4096, NULL, 5, NULL);
    configASSERT(ok == pdPASS);
}

void usb_audio_submit(const uint8_t *data, size_t len)
{
    if (!frames || len != 60 || data[0] != 1 || data[2] != 0xad ||
        data[3] != 0 || data[4] != 0) return;
    struct frame frame;
    memcpy(frame.data, data + 2, sizeof(frame.data));
    portENTER_CRITICAL(&lock);
    draining = false;
    portEXIT_CRITICAL(&lock);
    if (xQueueSend(frames, &frame, 0) != pdTRUE)
        ESP_LOGW(TAG, "mSBC queue full");
}

void usb_audio_stop(void)
{
    portENTER_CRITICAL(&lock);
    draining = true;
    portEXIT_CRITICAL(&lock);
}

bool tud_audio_tx_done_isr(uint8_t rhport, uint16_t sent, uint8_t func,
                           uint8_t ep, uint8_t alt)
{
    (void)rhport; (void)sent; (void)func; (void)ep; (void)alt;
    int16_t output[16] = {0};
    portENTER_CRITICAL(&lock);
    if (!playing && (count >= START_SAMPLES || (draining && count))) playing = true;
    if (playing) {
        unsigned n = count < 16 ? count : 16;
        for (unsigned i = 0; i < n; ++i) output[i] = pcm[(head + i) % PCM_SAMPLES];
        head = (head + n) % PCM_SAMPLES;
        count -= n;
        if (n < 16) playing = false;
    }
    portEXIT_CRITICAL(&lock);
    tud_audio_write(output, sizeof(output));
    return true;
}

bool tud_audio_set_itf_close_ep_cb(uint8_t rhport, tusb_control_request_t const *request)
{
    (void)rhport; (void)request;
    portENTER_CRITICAL(&lock);
    head = count = 0;
    playing = streaming = draining = false;
    portEXIT_CRITICAL(&lock);
    return true;
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *request)
{
    (void)rhport;
    if (tu_u16_low(request->wIndex) == 2 && tu_u16_low(request->wValue) == 1) {
        portENTER_CRITICAL(&lock);
        streaming = true;
        portEXIT_CRITICAL(&lock);
    }
    return true;
}
