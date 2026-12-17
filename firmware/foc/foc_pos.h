#ifndef FOC_POS_H
#define FOC_POS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint32_t cpr;              /* 编码器每机械圈计数，格/圈 */
    float kp;                  /* 位置比例增益，(rad/s)/rad */
    float default_speed_rad_s; /* 未指定速度时的本机限速，rad/s */
    float max_speed_rad_s;     /* 本机速度硬上限，rad/s */
    float accel_rad_s2;        /* 本机硬上限内的有效加减速度幅值，rad/s² */
} FocPosCfg_t;

typedef struct
{
    int64_t measured_counts;    /* 当前实测多圈位置，格 */
    int64_t target_counts;      /* 与实测同一基准的绝对目标，格 */
    float max_speed_rad_s;      /* 指令限速，rad/s，0 沿用本机默认值 */
    float dt_s;                 /* 实际慢环窗口时长，s */
    bool has_target;            /* 本次使能已收到有效目标，之后每拍均提供活动目标 */
    bool forbid_negative_accel; /* 本窗再生限流禁止负向转矩 */
    bool forbid_positive_accel; /* 本窗再生限流禁止正向转矩 */
} FocPosInput_t;

typedef struct
{
    FocPosCfg_t cfg;        /* 本次使能的位置环参数 */
    int64_t ref_counts;     /* 轨迹参考的整数部分，格 */
    float fraction_counts;  /* 轨迹参考相对整数部分的余量，格 */
    float velocity_rad_s;   /* 轨迹参考速度，rad/s，不直接叠加到位置 P 输出 */
    float rad_per_count;    /* 每格机械角，rad/格 */
    bool tracking;          /* 本次使能已开始执行目标 */
    bool initialized;       /* 已完成合法初始化和进入点锚定 */
} FocPos_t;

typedef struct
{
    float speed_reference_rad_s; /* 纯比例位置环限幅后送给速度环的参考，rad/s */
    bool valid;                  /* 本拍输出有效 */
} FocPosOut_t;

/**
 * 每次进入位置模式用 measured_counts（实测多圈格数）重建静止参考。
 * cfg 为本机参数，pos 为独立运行状态。配置非法时清空状态并返回 false。
 */
bool FOC_Pos_Init(FocPos_t *pos, const FocPosCfg_t *cfg, int64_t measured_counts);

/**
 * 按只读快照 in 推进 pos 一拍（标称 1 kHz）。首个有效目标前保持进入点。
 * 再生限制阻止本拍加减速时暂停轨迹，位置反馈仍更新。降限立即约束输出，
 * 轨迹速度按加速度限制退坡。非法输入或跟踪中丢失目标返回全零，状态不变。
 */
FocPosOut_t FOC_Pos_Step(FocPos_t *pos, const FocPosInput_t *in);

#endif /* FOC_POS_H */
