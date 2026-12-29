#ifndef FOC_COGGING_H
#define FOC_COGGING_H

#include <stdbool.h>
#include <stdint.h>

#define FOC_COGGING_POINTS        256U
#define FOC_COGGING_UNIT_A        0.0001f /* 每个表值单位对应的电流，A */
#define FOC_FRICTION_RAMP_RAD_S   0.5f    /* 参考速度过零斜坡半宽，rad/s */
#define FOC_FRICTION_LIMIT_A      0.35f   /* 摩擦前馈幅值上限，A */
#define FOC_FEEDFORWARD_LIMIT_A   0.50f   /* 合成前馈幅值上限，A */

typedef struct
{
    int16_t iq_0p1ma[FOC_COGGING_POINTS]; /* 单圈箱中心补偿电流，0.1 mA/单位 */
    int32_t cal_zero_offset_counts;       /* 采表时的编码器零位，格 */
    float coulomb_a;                      /* 标称库仑摩擦电流幅值，A，非负 */
    uint8_t valid;                        /* 标定有效时非零 */
} FocCoggingTable_t;

/* 只读标定数据，未回填实测结果时无效。 */
extern const FocCoggingTable_t g_foc_cogging_table;

/**
 * @brief 核验补偿表与当前机械位置基准，供开波锁存及运行期复核。
 * @param table 只读标定数据
 * @param zero_offset_counts 当前编码器零位，格
 * @return 表有效且零位匹配时为 true，空指针返回 false。
 */
bool FOC_Cogging_CanEnable(const FocCoggingTable_t *table, int32_t zero_offset_counts);

/**
 * @brief 对一圈 4096 格的箱中心数据做环形线性插值。
 * @param table 已核验零位的只读表
 * @param mech_counts 单圈机械计数，0..4095 格
 * @return 齿槽补偿电流，A。空表、无效表或越界计数返回零。
 * @note 仅计算单项，运行期合成入口使用 FOC_Cogging_Step。
 */
float FOC_Cogging_Lookup(const FocCoggingTable_t *table, uint16_t mech_counts);

/**
 * @brief 用参考斜坡速度计算过零平滑的摩擦前馈。
 * @param speed_ramp_rad_s 参考机械角速度，rad/s
 * @param coulomb_a 标称库仑摩擦电流幅值，A，非负
 * @return 摩擦补偿电流，A，幅值不超过 0.35 A。负幅值或非有限输入返回零。
 */
float FOC_Friction_Step(float speed_ramp_rad_s, float coulomb_a);

/**
 * @brief 复核标定数据并合成齿槽与摩擦前馈（1 kHz）。
 * @param table 只读标定数据
 * @param zero_offset_counts 当前编码器零位，格
 * @param mech_counts 当前单圈机械计数，0..4095 格
 * @param speed_ramp_rad_s 参考斜坡速度，rad/s
 * @return 限幅至 ±0.50 A 的总前馈。无效输入或零位失配返回零。
 * @note 调用方负责运行模式与使能锁存，标定和快停期间禁用前馈。
 */
float FOC_Cogging_Step(const FocCoggingTable_t *table, int32_t zero_offset_counts,
                       uint16_t mech_counts, float speed_ramp_rad_s);

#endif /* FOC_COGGING_H */
