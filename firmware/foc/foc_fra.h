#ifndef FOC_FRA_H
#define FOC_FRA_H

#include <stdbool.h>
#include <stdint.h>

/* 片内正交锁相扫频（Frequency Response Analyzer）最大频点数 */
#define FOC_FRA_MAX_POINTS (16U)

typedef enum
{
    FOC_FRA_IDLE = 0,
    FOC_FRA_RUNNING,
    FOC_FRA_DONE
} FocFraState_t;

/* 单频点整周期正交相关积分结果（用于上位机直接计算幅频/相频与开环相位裕度） */
typedef struct
{
    float freq_hz;       /* 频点频率 (Hz) */
    uint32_t sample_cnt; /* 整周期积分总拍数 N */
    float ref_sin_sum;   /* 参考激励与 sin(phi) 相关累加和 (A) */
    float ref_cos_sum;   /* 参考激励与 cos(phi) 相关累加和 (A) */
    float meas_sin_sum;  /* 实测响应与 sin(phi) 相关累加和 (A) */
    float meas_cos_sum;  /* 实测响应与 cos(phi) 相关累加和 (A) */
} FocFraPoint_t;

typedef struct
{
    FocFraState_t state;                        /* 扫频状态：IDLE / RUNNING / DONE */
    float fs_hz;                                /* 控制环采样频率 (Hz) */
    float bias_a;                               /* 直流偏置电流 (A)，单极性偏置避开过零非线性 */
    float amp_a;                                /* 正弦小信号激励幅值 (A) */
    uint8_t num_points;                         /* 有效频点数（1..FOC_FRA_MAX_POINTS） */
    uint8_t cur_idx;                            /* 当前频点索引 */
    uint8_t in_measure;                         /* 0=稳态预热，1=整周期正交积分 */
    uint32_t step_cnt;                          /* 当前阶段已执行拍数 */
    float osc_cos;                              /* 递推正交振荡器当前 cos(phi_k) */
    float osc_sin;                              /* 递推正交振荡器当前 sin(phi_k) */
    float acc_ref_sin;                          /* 当前频点参考 sin 累加 (A) */
    float acc_ref_cos;                          /* 当前频点参考 cos 累加 (A) */
    float acc_meas_sin;                         /* 当前频点实测 sin 累加 (A) */
    float acc_meas_cos;                         /* 当前频点实测 cos 累加 (A) */
    float freqs_hz[FOC_FRA_MAX_POINTS];         /* 扫频频率表 (Hz) */
    float step_cos[FOC_FRA_MAX_POINTS];         /* 预计算单拍旋转步进 cos(2*pi*f/fs) */
    float step_sin[FOC_FRA_MAX_POINTS];         /* 预计算单拍旋转步进 sin(2*pi*f/fs) */
    uint32_t settle_samples[FOC_FRA_MAX_POINTS]; /* 各频点整周期预热拍数 */
    uint32_t meas_samples[FOC_FRA_MAX_POINTS];   /* 各频点整周期积分拍数 */
    FocFraPoint_t results[FOC_FRA_MAX_POINTS];   /* 全部频点相关积分结果 */
} FocFra_t;

/* 清零并复位扫频器到 IDLE */
void FOC_Fra_Init(FocFra_t *fra);

/* 主循环调用：校验参数、预计算全部频点旋转步进与整周期拍数并启动扫频（快环零三角函数调用） */
bool FOC_Fra_Start(FocFra_t *fra,
                   float fs_hz,
                   float bias_a,
                   float amp_a,
                   const float *freqs_hz,
                   uint8_t num_points,
                   float settle_s,
                   float meas_s);

/* 快环每拍调用（仅乘加，零 sinf/cosf/除法）：接收本拍实测电流，输出本拍正弦激励电流 */
bool FOC_Fra_Step(FocFra_t *fra, float meas_a, float *out_ref_a);

/* 立即中止扫频并回到 IDLE（保留清零安全状态） */
void FOC_Fra_Abort(FocFra_t *fra);

#endif /* FOC_FRA_H */
