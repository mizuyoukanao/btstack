//==============================================================================================
/**
 * @file    switch2_motion.c
 * @brief   Switch 2 入力レポート 0x09 のモーションキャリア生成
 *
 * ndeadly/switch2_controller_research ではモーション領域は "Unknown packed format"
 * のままだが、PicoSwitch2 (ns2-testing, Apache-2.0) が実機で検証したクォータニオン
 * 圧縮の実装があり、Dycool/NS-PC-Control (server/src/s2_motion_carrier.cpp) がそれを
 * 整理している。本ファイルは同アルゴリズムを C へ移植したもの。
 *
 * 30 byte の構成 (実機キャプチャ btle_procon2_wake_console_decrypted.pcapng と照合済み):
 *   [0..1]   timing   = (count << 12) | imu_tick   ※ tick は count ずつ加算される
 *   [2..3]   温度      = 0x0C00 固定
 *   [4]      bit0-1   = g2 の上位 2bit
 *   [5..7]   g0 の下位 24bit
 *   [8]      bit0-1   = g0 の上位 2bit
 *   [9..11]  g1 の下位 24bit
 *   [12]     bit0-1   = g1 の上位 2bit
 *   [13..15] g2 の下位 24bit
 *   [16..27] 加速度 X/Y/Z (int32 LE、1 count = 68963。4096 count = 1g)
 *   [28..29] 0x00 0x02
 *
 * クォータニオンは「絶対値が最大の成分を省いた 3 成分」で送る。省いた成分の番号は
 * g2 の上位 2bit に載る。残り 3 成分は必ず ±1/√2 に収まるので、その範囲を
 * g0=26bit / g1=25bit / g2=24bit に量子化している
 */
//==============================================================================================

#include <math.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <time.h>
#endif

#include "switch2_motion.h"

#define MOTION_PERIOD_US      3800
#define INTEGRATION_STEP_US   4000
#define GYRO_FP_SHIFT         6
#define GYRO_JITTER_LIMIT     (6 << GYRO_FP_SHIFT)
#define GYRO_STILL_LIMIT      40
#define GYRO_WARMUP_LIMIT     40
#define GYRO_WARMUP_SAMPLES   32
#define GYRO_COUNTS_PER_DPS   16.384f
#define DEG_TO_RAD            0.01745329251994329577f
#define INV_SQRT2             0.70710678118654752440f
#define COMPONENT_EPSILON     0.00001f
#define ACCEL_PDU_PER_COUNT   68963

/**
 * マイクロ秒単位の単調増加クロック。
 * btstack_run_loop_get_time_ms() は Windows では GetSystemTime 由来で
 * 分解能が約 15.6ms しかなく、5ms 間隔の積分には粗すぎる
 */
uint64_t switch2_motion_now_us(void){
#ifdef _WIN32
    static LONGLONG cached_freq;
    LARGE_INTEGER counter;
    if (cached_freq == 0){
        LARGE_INTEGER freq;
        QueryPerformanceFrequency(&freq);
        cached_freq = (freq.QuadPart != 0) ? freq.QuadPart : 1;
    }
    QueryPerformanceCounter(&counter);
    // counter * 1000000 は桁溢れするので商と余りに分ける
    return ((uint64_t)(counter.QuadPart / cached_freq)) * 1000000ull
         + ((uint64_t)((counter.QuadPart % cached_freq) * 1000000LL / cached_freq));
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ((uint64_t) ts.tv_sec * 1000000ull) + ((uint64_t) ts.tv_nsec / 1000ull);
#endif
}

static int32_t motion_abs32(int32_t v){
    return (v < 0) ? -v : v;
}

// 切り捨ては 0 方向。算術シフトにすると微小な負の端数が
// 常時 -1 count の回転として残ってしまう
static int32_t fixed_to_counts(int32_t value){
    return value / (1 << GYRO_FP_SHIFT);
}

static int32_t bias_step(int32_t delta){
    int32_t step = delta / 256;
    if ((step == 0) && (delta >= (1 << GYRO_FP_SHIFT)))  step = 1;
    else if ((step == 0) && (delta <= -(1 << GYRO_FP_SHIFT))) step = -1;
    return step;
}

static int16_t motion_clamp_i16(int32_t value){
    if (value >  32767) return  32767;
    if (value < -32768) return -32768;
    return (int16_t) value;
}

static int32_t motion_clamp_i32(int64_t value){
    if (value >  2147483647LL) return  2147483647L;
    if (value < -2147483648LL) return -2147483647L - 1;
    return (int32_t) value;
}

static void write_i32le(uint8_t * out, int32_t value){
    uint32_t u = (uint32_t) value;
    out[0] = (uint8_t)  u;
    out[1] = (uint8_t) (u >> 8);
    out[2] = (uint8_t) (u >> 16);
    out[3] = (uint8_t) (u >> 24);
}

/**
 * 入力は Switch 1 Pro Controller の座標系 (X 前, Y 左, Z 上)。
 * Pro Controller 2 のキャリアは {-Y, +X, +Z} に載せ替える
 */
static void motion_prepare_sample(const int16_t * accel_in, const int16_t * gyro_in,
                                  int16_t * accel_out, int16_t * gyro_out){
    int32_t ax = accel_in[0];
    int32_t ay = accel_in[1];
    int32_t az = accel_in[2];

    accel_out[0] = motion_clamp_i16(-ay);
    accel_out[1] = motion_clamp_i16( ax);
    accel_out[2] = motion_clamp_i16( az);
    gyro_out[0]  = motion_clamp_i16(-(int32_t) gyro_in[1]);
    gyro_out[1]  = gyro_in[0];
    gyro_out[2]  = gyro_in[2];
}

static void normalize_quaternion(float * q){
    float norm_sq = (q[0] * q[0]) + (q[1] * q[1]) + (q[2] * q[2]) + (q[3] * q[3]);
    float inverse_norm;
    unsigned i;

    if (norm_sq <= 0.0f) return;
    // ニュートン法 2 段。平方根を使わずに正規化する
    inverse_norm = 1.5f - (0.5f * norm_sq);
    inverse_norm *= 1.5f - (0.5f * norm_sq * inverse_norm * inverse_norm);
    for (i = 0; i < 4; i++) q[i] *= inverse_norm;
}

static void integrate_body_rate(float * q, const float * omega, float dt_seconds){
    float x = q[0], y = q[1], z = q[2], w = q[3];
    float ox = omega[0], oy = omega[1], oz = omega[2];
    float half_dt = 0.5f * dt_seconds;

    q[0] += half_dt * ((w * ox) + (y * oz) - (z * oy));
    q[1] += half_dt * ((w * oy) - (x * oz) + (z * ox));
    q[2] += half_dt * ((w * oz) + (x * oy) - (y * ox));
    q[3] += half_dt * (-(x * ox) - (y * oy) - (z * oz));
    normalize_quaternion(q);
}

static uint32_t encode_component(float value, float full_scale, uint32_t max_code){
    float scaled = ((value * INV_SQRT2) + 0.5f) * full_scale;
    if (scaled <= 0.0f) return 0;
    if (scaled >= (float) max_code) return max_code;
    return (uint32_t) (scaled + 0.5f);
}

static bool encode_orientation(switch2_motion_t * state, uint32_t * orientation){
    // 無線上は w/x/y/z の順。内部は x/y/z/w
    const float wire[4] = {
        state->quaternion[3], state->quaternion[0],
        state->quaternion[1], state->quaternion[2]
    };
    unsigned omitted = state->omitted_component & 3u;
    bool boundary_reached = false;
    float sign, c0, c1, c2;
    unsigned i;

    for (i = 0; i < 4; i++){
        if ((i != omitted) && (fabsf(wire[i]) > INV_SQRT2)){
            boundary_reached = true;
            break;
        }
    }
    if (boundary_reached){
        omitted = 0;
        for (i = 1; i < 4; i++){
            if (fabsf(wire[i]) > fabsf(wire[omitted])) omitted = i;
        }
        state->omitted_component = (uint8_t) omitted;
    }

    // q と -q は同じ姿勢を表す。省いた成分を正に寄せておくと
    // 受け側が正の平方根で復元できる
    sign = (wire[omitted] < 0.0f) ? -1.0f : 1.0f;
    c0 = wire[(omitted + 1u) & 3u] * sign;
    c1 = wire[(omitted + 2u) & 3u] * sign;
    c2 = wire[(omitted + 3u) & 3u] * sign;

    if (!isfinite(c0) || !isfinite(c1) || !isfinite(c2)) return false;
    if ((fabsf(c0) > (INV_SQRT2 + COMPONENT_EPSILON))
     || (fabsf(c1) > (INV_SQRT2 + COMPONENT_EPSILON))
     || (fabsf(c2) > (INV_SQRT2 + COMPONENT_EPSILON))) return false;

    orientation[0] = encode_component(c0, 67108864.0f, 0x03FFFFFFu);
    orientation[1] = encode_component(c1, 33554432.0f, 0x01FFFFFFu);
    orientation[2] = ((uint32_t) omitted << 24) | encode_component(c2, 16777216.0f, 0x00FFFFFFu);
    return true;
}

static void set_orientation(uint8_t * pdu, const uint32_t * orientation){
    uint32_t g0 = orientation[0] & 0x03FFFFFFu;
    uint32_t g1 = orientation[1] & 0x03FFFFFFu;
    uint32_t g2 = orientation[2] & 0x03FFFFFFu;

    pdu[5]  = (uint8_t)  g0;
    pdu[6]  = (uint8_t) (g0 >> 8);
    pdu[7]  = (uint8_t) (g0 >> 16);
    pdu[8]  = (uint8_t) ((pdu[8]  & 0xFCu) | ((g0 >> 24) & 0x03u));
    pdu[9]  = (uint8_t)  g1;
    pdu[10] = (uint8_t) (g1 >> 8);
    pdu[11] = (uint8_t) (g1 >> 16);
    pdu[12] = (uint8_t) ((pdu[12] & 0xFCu) | ((g1 >> 24) & 0x03u));
    pdu[13] = (uint8_t)  g2;
    pdu[14] = (uint8_t) (g2 >> 8);
    pdu[15] = (uint8_t) (g2 >> 16);
    pdu[4]  = (uint8_t) ((pdu[4]  & 0xFCu) | ((g2 >> 24) & 0x03u));
}

static bool motion_build_carrier(switch2_motion_t * state){
    uint8_t carrier[SWITCH2_MOTION_CARRIER_SIZE];
    uint32_t orientation[3];
    unsigned axis;

    memset(carrier, 0, sizeof(carrier));
    carrier[0] = (uint8_t)  state->timing;
    carrier[1] = (uint8_t) (state->timing >> 8);
    carrier[2] = 0x00;
    carrier[3] = 0x0C;      // 実機の公称温度 0x0C00

    if (!encode_orientation(state, orientation)) return false;
    set_orientation(carrier, orientation);

    for (axis = 0; axis < 3; axis++){
        write_i32le(&carrier[16 + (axis * 4)],
                    motion_clamp_i32((int64_t) state->accel[axis] * ACCEL_PDU_PER_COUNT));
    }
    carrier[28] = 0x00;
    carrier[29] = 0x02;

    memcpy(state->carrier, carrier, sizeof(carrier));
    state->carrier_valid = true;
    return true;
}

void switch2_motion_reset(switch2_motion_t * state){
    memset(state, 0, sizeof(*state));
    state->quaternion[0] = 0.0f;
    state->quaternion[1] = 0.0f;
    state->quaternion[2] = 0.0f;
    state->quaternion[3] = 1.0f;
}

/**
 * 最新の 6 軸値を 1 サンプル分取り込み、キャリアを更新する。
 * 約 250Hz より速い呼び出しは無視する
 */
bool switch2_motion_update(switch2_motion_t * state, const int16_t accel_in[3],
                           const int16_t gyro_in[3], uint64_t now_us){
    uint64_t elapsed_us;
    int16_t  accel[3];
    int16_t  gyro[3];
    int32_t  corrected[3];
    bool     steady = true;
    unsigned axis;
    uint16_t count;

    motion_prepare_sample(accel_in, gyro_in, accel, gyro);

    if (!state->initialized){
        state->initialized = true;
        state->last_update_us = now_us;
        memcpy(state->accel, accel, sizeof(state->accel));
        for (axis = 0; axis < 3; axis++){
            state->gyro_lp[axis]   = (int32_t) gyro[axis] * (1 << GYRO_FP_SHIFT);
            state->gyro_prev[axis] = gyro[axis];
        }
        return motion_build_carrier(state);
    }

    elapsed_us = (now_us > state->last_update_us) ? (now_us - state->last_update_us) : 0;
    if (elapsed_us < MOTION_PERIOD_US) return false;
    if (elapsed_us < 500)   elapsed_us = 500;
    if (elapsed_us > 16000) elapsed_us = 16000;
    state->last_update_us = now_us;

    // 手ぶれ / 静止判定。静止しているときだけジャイロのバイアスを追従させる
    for (axis = 0; axis < 3; axis++){
        int32_t delta = (int32_t) gyro[axis] - state->gyro_prev[axis];
        state->gyro_prev[axis] = gyro[axis];
        delta = motion_abs32(delta);
        state->gyro_jitter[axis] +=
            ((delta * (1 << GYRO_FP_SHIFT)) - state->gyro_jitter[axis]) >> 3;
        if (state->gyro_jitter[axis] > GYRO_JITTER_LIMIT) steady = false;
    }
    for (axis = 0; axis < 3; axis++){
        int32_t before_bias;
        state->gyro_lp[axis] +=
            ((((int32_t) gyro[axis] * (1 << GYRO_FP_SHIFT)) - state->gyro_lp[axis]) >> 2);
        before_bias = fixed_to_counts(state->gyro_lp[axis] - state->gyro_bias[axis]);
        if (motion_abs32(before_bias) > GYRO_STILL_LIMIT) steady = false;
    }
    for (axis = 0; axis < 3; axis++){
        if (steady){
            state->gyro_bias[axis] += bias_step(state->gyro_lp[axis] - state->gyro_bias[axis]);
        }
        corrected[axis] = fixed_to_counts(
            (steady ? state->gyro_lp[axis] : ((int32_t) gyro[axis] * (1 << GYRO_FP_SHIFT)))
            - state->gyro_bias[axis]);
    }

    // 起動直後は静止しているとみなしてバイアスを一気に合わせる
    if (!state->bias_ready){
        bool warmup_still = true;
        for (axis = 0; axis < 3; axis++){
            if ((motion_abs32((int32_t) gyro[axis]) > GYRO_WARMUP_LIMIT)
             || (state->gyro_jitter[axis] > (GYRO_WARMUP_LIMIT << GYRO_FP_SHIFT))){
                warmup_still = false;
            }
        }
        if (warmup_still){
            state->bias_warmup_samples++;
            for (axis = 0; axis < 3; axis++){
                state->gyro_bias[axis] = state->gyro_lp[axis];
                corrected[axis] = 0;
            }
            if (state->bias_warmup_samples >= GYRO_WARMUP_SAMPLES) state->bias_ready = true;
        } else {
            state->bias_warmup_samples = 0;
            memset(state->gyro_bias, 0, sizeof(state->gyro_bias));
            memset(corrected, 0, sizeof(corrected));
        }
    }

    if (state->bias_ready){
        const float scale = DEG_TO_RAD / GYRO_COUNTS_PER_DPS;
        const float omega[3] = {
            corrected[0] * scale, corrected[1] * scale, corrected[2] * scale
        };
        uint64_t remaining_us = elapsed_us;
        while (remaining_us != 0){
            uint64_t step_us = (remaining_us < INTEGRATION_STEP_US) ? remaining_us : INTEGRATION_STEP_US;
            integrate_body_rate(state->quaternion, omega, (float) step_us / 1000000.0f);
            remaining_us -= step_us;
        }
    }

    // timing は 1.25ms 刻みの経過数を上位 4bit に、累積 tick を下位 12bit に持つ
    count = (uint16_t) ((elapsed_us + 625) / 1250);
    if (count < 1)  count = 1;
    if (count > 15) count = 15;
    state->imu_tick = (uint16_t) ((state->imu_tick + count) & 0x0FFFu);
    state->timing   = (uint16_t) ((count << 12) | state->imu_tick);
    memcpy(state->accel, accel, sizeof(state->accel));
    return motion_build_carrier(state);
}
