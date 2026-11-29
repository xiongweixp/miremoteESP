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
/* 两种编码分别排队解码，避免蓝牙回调执行耗时的音频处理。 */
static QueueHandle_t frames;
static QueueHandle_t atvv_frames;
/* 两种解码路径共享 PCM 环形缓冲区，由 USB 音频回调消费。 */
static int16_t pcm[PCM_SAMPLES];
static unsigned head, count;
/* streaming 表示 USB 麦克风已打开；draining 表示语音结束后排空缓冲。 */
static bool playing, streaming, draining;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

struct frame { uint8_t data[FRAME_BYTES]; };
enum { ATVV_START, ATVV_DATA, ATVV_SYNC, ATVV_STOP };
struct atvv_frame { uint16_t len; uint8_t type; uint8_t data[256]; };

/**
 * @brief 按顺序处理 ATVV 音频和控制事件。
 * @param arg 回调或任务的用户参数，未使用时忽略。
 */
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
            /* USB 固定输出 16 kHz；8 kHz 音频通过重复采样转换。 */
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
                    /* ATVV 音频每字节包含两个 ADPCM 采样，先解高四位。 */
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

/**
 * @brief 将 ATVV 控制事件或音频数据加入解码队列。
 * @param type 待加入队列的 ATVV 事件类型。
 * @param data 待处理的数据缓冲区。
 * @param len 数据长度，单位为字节。
 */
static void atvv_enqueue(uint8_t type, const uint8_t *data, size_t len)
{
    if (!atvv_frames || len > 256) return;
    struct atvv_frame frame = {.type = type, .len = len};
    if (len) memcpy(frame.data, data, len);
    if (xQueueSend(atvv_frames, &frame, 0) != pdTRUE)
        ESP_LOGW(TAG, "ATVV audio queue full (type=%u)", type);
}

/**
 * @brief 通知解码任务开始新的 ATVV 音频流。
 * @param codec ATVV 音频编码标识。
 */
void usb_audio_atvv_start(uint8_t codec) { atvv_enqueue(ATVV_START, &codec, 1); }
/**
 * @brief 将 ATVV 音频数据交给解码任务。
 * @param data 待处理的数据缓冲区。
 * @param len 数据长度，单位为字节。
 */
void usb_audio_atvv_data(const uint8_t *data, size_t len) { atvv_enqueue(ATVV_DATA, data, len); }
/**
 * @brief 同步 ATVV ADPCM 解码器状态。
 * @param predictor ADPCM 预测值。
 * @param index ADPCM 步长索引，超出范围时限制为 88。
 */
void usb_audio_atvv_sync(int16_t predictor, uint8_t index)
{
    uint8_t data[] = {(uint16_t)predictor >> 8, predictor & 0xff, index};
    atvv_enqueue(ATVV_SYNC, data, sizeof(data));
}
/**
 * @brief 通知解码任务结束 ATVV 音频流。
 */
void usb_audio_atvv_stop(void) { atvv_enqueue(ATVV_STOP, NULL, 0); }

/**
 * @brief 从队列读取并解码 HID mSBC 音频帧。
 * @param arg 回调或任务的用户参数，未使用时忽略。
 */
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

/**
 * @brief 创建音频队列和解码任务。
 */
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

/**
 * @brief 校验并提交 HID mSBC 音频通知。
 * @param data 待处理的数据缓冲区。
 * @param len 数据长度，单位为字节。
 */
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

/**
 * @brief 标记语音结束并允许 USB 端排空缓冲。
 */
void usb_audio_stop(void)
{
    portENTER_CRITICAL(&lock);
    draining = true;
    portEXIT_CRITICAL(&lock);
}

/**
 * @brief 向 USB 主机发送下一帧音频或静音。
 * @param rhport TinyUSB 根端口编号。
 * @param sent 已发送的字节数。
 * @param func USB 音频功能编号。
 * @param ep USB 端点地址。
 * @param alt USB 接口备用设置。
 * @return 操作成功时返回 true。
 */
bool tud_audio_tx_done_isr(uint8_t rhport, uint16_t sent, uint8_t func,
                           uint8_t ep, uint8_t alt)
{
    (void)rhport; (void)sent; (void)func; (void)ep; (void)alt;
    int16_t output[16] = {0};
    portENTER_CRITICAL(&lock);
    /* 缓冲足够时开始播放；语音结束后排空剩余数据，其余时间发送静音。 */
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

/**
 * @brief USB 音频端点关闭时清理播放缓冲。
 * @param rhport TinyUSB 根端口编号。
 * @param request USB 控制请求。
 * @return 操作成功时返回 true。
 */
bool tud_audio_set_itf_close_ep_cb(uint8_t rhport, tusb_control_request_t const *request)
{
    (void)rhport; (void)request;
    portENTER_CRITICAL(&lock);
    head = count = 0;
    playing = streaming = draining = false;
    portEXIT_CRITICAL(&lock);
    return true;
}

/**
 * @brief USB 音频接口启用时开启输出状态。
 * @param rhport TinyUSB 根端口编号。
 * @param request USB 控制请求。
 * @return 操作成功时返回 true。
 */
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
