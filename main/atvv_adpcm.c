#include "atvv_adpcm.h"

static const int steps[] = {
    7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,
    73,80,88,97,107,118,130,143,157,173,190,209,230,253,279,307,337,371,408,
    449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,1707,1878,
    2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,
    7845,8630,9493,10442,11487,12635,13899,15289,16818,18500,20350,22385,
    24623,27086,29794,32767
};
static const int changes[] = {-1,-1,-1,-1,2,4,6,8};

/**
 * @brief 设置 ADPCM 解码器的预测值和步长索引。
 * @param state ADPCM 解码器状态。
 * @param predictor ADPCM 预测值。
 * @param index ADPCM 步长索引，超出范围时限制为 88。
 */
void atvv_adpcm_reset(atvv_adpcm_t *state, int16_t predictor, uint8_t index)
{
    state->predictor = predictor;
    state->index = index > 88 ? 88 : index;
}

/**
 * @brief 解码一个 ADPCM 四位数据并更新状态。
 * @param state ADPCM 解码器状态。
 * @param nibble 待解码的四位 ADPCM 数据。
 * @return 解码得到的 16 位 PCM 采样。
 */
int16_t atvv_adpcm_decode(atvv_adpcm_t *state, uint8_t nibble)
{
    /* 根据当前步长还原差值，并将预测值和步长索引限制在有效范围。 */
    int step = steps[state->index];
    int delta = (step >> 3) + ((nibble & 1) ? step >> 2 : 0) +
                ((nibble & 2) ? step >> 1 : 0) + ((nibble & 4) ? step : 0);
    int value = state->predictor + ((nibble & 8) ? -delta : delta);
    state->predictor = value > 32767 ? 32767 : value < -32768 ? -32768 : value;
    int index = state->index + changes[nibble & 7];
    state->index = index > 88 ? 88 : index < 0 ? 0 : index;
    return state->predictor;
}
