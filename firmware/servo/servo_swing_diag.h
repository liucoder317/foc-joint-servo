#ifndef SERVO_SWING_DIAG_H
#define SERVO_SWING_DIAG_H

#include "board_cfg.h"

#if BOARD_SWING_GAP_DIAG
#include <stdint.h>

/* 仅用于本机观察。标志与录波 flags 完全隔离，每个原因每慢窗最多记一次。 */
enum
{
    SWING_DIAG_IRQ = 1U << 0,
    SWING_DIAG_PAIR = 1U << 1,
    SWING_DIAG_TIMING = 1U << 2,
    SWING_DIAG_DEADTIME = 1U << 3,
    SWING_DIAG_IQ_CFG = 1U << 4,
    SWING_DIAG_CURRENT_PI = 1U << 5,
    SWING_DIAG_SPEED_PI = 1U << 6,
    SWING_DIAG_FF = 1U << 7,
    SWING_DIAG_IQ_LIMIT = 1U << 8,
    SWING_DIAG_SPEED = 1U << 9,
    SWING_DIAG_PRE = 1U << 10,
    SWING_DIAG_FIT = 1U << 11
};

typedef struct
{
    uint32_t gap_short_irq;   /* 全趟短中断缺拍窗 */
    uint32_t gap_adc_pair;    /* 全趟 ADC 配对失败窗 */
    uint32_t gap_timing;      /* 全趟 CCR 测时无效窗 */
    uint32_t gap_deadtime;    /* 全趟死区参数变化窗 */
    uint32_t gap_iq_cfg;      /* 全趟限流配置变化窗 */
    uint32_t gap_current_pi;  /* 全趟电流 PI 无效窗 */
    uint32_t gap_speed_pi;    /* 全趟速度 PI 无效窗 */
    uint32_t gap_ff;          /* 采集拍前馈不一致 */
    uint32_t gap_iq_limit;    /* 全趟实测电流触限窗 */
    uint32_t gap_outside_fit; /* 未进入分箱的 GAP 慢窗，不计入 CSV 样本差额 */
    uint32_t fit_samples;     /* 拟合区实际提交拍数，含被拒拍 */
    uint32_t fit_bad_pre;     /* 速度判定前已有 GAP */
    uint32_t fit_bad_both;    /* 前置 GAP 且速度越窗 */
    uint32_t fit_speed_low;   /* 按规划方向归一后过慢，含反向 */
    uint32_t fit_speed_high;  /* 按规划方向归一后过快 */
    uint32_t scope_index;     /* 仅由分箱索引检查拒收 */
    uint32_t scope_nonfinite; /* 仅由分箱有限性检查拒收 */
    float fit_speed_min;      /* 剔除前方向归一速度最小值，rad/s */
    float fit_speed_max;      /* 剔除前方向归一速度最大值，rad/s */
    uint32_t pre_next;        /* 触发前 8 帧循环写指针，满环时指向最早帧 */
    uint32_t trace_count;     /* 0=未触发，1=已锁存触发拍，9=后续 8 拍齐全 */
} ServoSwingDiag_t;

typedef struct
{
    uint32_t elapsed_ticks; /* 距开波的 20 kHz 拍号，0 表示未写 */
    int32_t position;       /* 相对机械零点，格 */
    uint16_t ticks;         /* 本慢窗实际快拍数 */
    uint16_t causes;        /* SWING_DIAG_* 位并集 */
    float planned;          /* 有符号轨迹速度，rad/s */
    float reference;        /* 位置纠偏后的速度参考，rad/s */
    float mt_speed;         /* 软 M/T 反馈，rad/s */
    float fit_speed;        /* 剔除前有符号拟合速度，rad/s */
    float iq_meas;          /* 实测 q 轴电流，A */
    float iq_eff;           /* 本慢拍速度 PI 生效输出，A */
} ServoSwingFrame_t;

/* 静态 SRAM，开波准备时清零，结束后保留至下次摆臂准备。 */
extern volatile ServoSwingDiag_t g_swing_diag;
extern volatile ServoSwingFrame_t g_swing_trace[17]; /* 0..7 前环，8 触发，9..16 后续 */
#endif
#endif /* SERVO_SWING_DIAG_H */
