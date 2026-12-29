#ifndef SERVO_SLOW_PROF_H
#define SERVO_SLOW_PROF_H

#include "board_cfg.h"

#if BOARD_SLOW_PROF
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint16_t stage[5]; /* S0～S4，同一最慢有效拟合拍的 DWT 周期数 */
    uint16_t total;    /* 首末时间戳差，任一周期字段为 65535 表示饱和，整组不可拆算 */
    uint32_t hits;     /* 本组有效拟合拍数，饱和不回绕 */
} ServoSlowProf_t;

/* 0/1 正向无/有边沿，2/3 反向无/有边沿。ADC 单写，停扫后再读整组。 */
extern volatile ServoSlowProf_t g_slow_prof[4];

/** @brief 在编码器慢环清窗前只读本窗边沿标记。
 *  @return 至少一拍编码器计数有变化时为 true，往返抵消也算。
 */
bool Servo_Enc_ProfEdgeSeen(void);

/** @brief 在 ADC 中断内对比分箱前后有效样本数，不改变采集状态。
 *  @return 本趟已提交的有效样本数。
 */
uint32_t Servo_Scope_ProfValidSamples(void);

/** @brief 同一慢拍首末差严格增大时才整组替换，首次饱和后保留现场。
 *  @param slot 本方向及边沿类别的快照。
 *  @param stamp 六个连续 DWT 时间戳（周期），一拍内允许跨 UINT32_MAX。
 */
static inline void Servo_SlowProf_Record(volatile ServoSlowProf_t *slot, const uint32_t stamp[6])
{
    const uint32_t hits = slot->hits;
    if (hits != UINT32_MAX) slot->hits = hits + 1U;
    const uint32_t total = stamp[5] - stamp[0];
    const uint16_t peak = slot->total;
    if ((peak == UINT16_MAX) || (total <= peak)) return;
    for (unsigned i = 0; i < 5U; ++i)
    {
        const uint32_t cycles = stamp[i + 1U] - stamp[i];
        slot->stage[i] = (cycles < UINT16_MAX) ? (uint16_t)cycles : UINT16_MAX;
    }
    slot->total = (total < UINT16_MAX) ? (uint16_t)total : UINT16_MAX;
}
#endif
#endif
