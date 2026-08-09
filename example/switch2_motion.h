//==============================================================================================
/**
 * @file    switch2_motion.h
 * @brief   Switch 2 入力レポート 0x09 のモーションキャリア生成
 *
 * Switch 2 のモーション領域は 6 軸の生値ではなく、姿勢クォータニオンを圧縮した
 * 独自形式。switch2Lib.c から切り出してあるのは、この部分だけ単体テストできる
 * ようにするため (tool には依存が btstack ではなく標準ライブラリだけになる)。
 */
//==============================================================================================

#ifndef SWITCH2_MOTION_H
#define SWITCH2_MOTION_H

#include <stdbool.h>
#include <stdint.h>

#if defined __cplusplus
extern "C" {
#endif

#define SWITCH2_MOTION_CARRIER_SIZE 30

typedef struct {
    float    quaternion[4];      // x/y/z/w
    int32_t  gyro_lp[3];         // 固定小数点、小数部 6bit
    int32_t  gyro_bias[3];
    int32_t  gyro_prev[3];
    int32_t  gyro_jitter[3];
    int16_t  accel[3];
    uint8_t  carrier[SWITCH2_MOTION_CARRIER_SIZE];
    uint64_t last_update_us;
    uint16_t imu_tick;
    uint16_t timing;
    uint16_t bias_warmup_samples;
    uint8_t  omitted_component;  // 無線上の並びは w/x/y/z
    bool     initialized;
    bool     bias_ready;
    bool     carrier_valid;
} switch2_motion_t;

/**
 * @brief 状態を初期化する (姿勢は単位クォータニオン)
 */
void switch2_motion_reset(switch2_motion_t * state);

/**
 * @brief 6 軸の最新値を 1 サンプル取り込み、キャリアを更新する
 * @param accel  加速度 X/Y/Z。Switch 1 Pro Controller の座標系・単位 (4096 count = 1g)
 * @param gyro   角速度 X/Y/Z。同上 (16.384 count = 1dps)
 * @param now_us マイクロ秒単位の単調増加クロック
 * @return       新しいキャリアを生成したら true。
 *               約 250Hz より速い呼び出しは無視され false を返す
 */
bool switch2_motion_update(switch2_motion_t * state, const int16_t accel[3],
                           const int16_t gyro[3], uint64_t now_us);

/**
 * @brief マイクロ秒単位の単調増加クロックを返す
 * @note  btstack_run_loop_get_time_ms() は Windows では分解能が約 15.6ms しかなく、
 *        5ms 間隔の積分には粗すぎるため専用のものを用意している
 */
uint64_t switch2_motion_now_us(void);

#if defined __cplusplus
}
#endif

#endif // SWITCH2_MOTION_H
