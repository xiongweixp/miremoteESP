#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief 创建音频队列和解码任务。
 */
void usb_audio_init(void);
/**
 * @brief 校验并提交 HID mSBC 音频通知。
 * @param data 待处理的数据缓冲区。
 * @param len 数据长度，单位为字节。
 */
void usb_audio_submit(const uint8_t *data, size_t len);
/**
 * @brief 标记语音结束并允许 USB 端排空缓冲。
 */
void usb_audio_stop(void);
/**
 * @brief 通知解码任务开始新的 ATVV 音频流。
 * @param codec ATVV 音频编码标识。
 */
void usb_audio_atvv_start(uint8_t codec);
/**
 * @brief 将 ATVV 音频数据交给解码任务。
 * @param data 待处理的数据缓冲区。
 * @param len 数据长度，单位为字节。
 */
void usb_audio_atvv_data(const uint8_t *data, size_t len);
/**
 * @brief 同步 ATVV ADPCM 解码器状态。
 * @param predictor ADPCM 预测值。
 * @param index ADPCM 步长索引，超出范围时限制为 88。
 */
void usb_audio_atvv_sync(int16_t predictor, uint8_t index);
/**
 * @brief 通知解码任务结束 ATVV 音频流。
 */
void usb_audio_atvv_stop(void);
