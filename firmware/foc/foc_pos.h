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
 * @brief  校验位置环参数并以当前实测位置锚定静止轨迹参考（每次进入位置模式时调用）
 * @param  pos              位置环运行状态结构体指针
 * @param  cfg              位置环静态参数配置指针（配置非法时清空 pos 状态）
 * @param  measured_counts  进入位置模式时的实测多圈位置，单位：格
 * @return true 表示配置合法且初始化完成；false 表示指针或配置非法
 */
bool FOC_Pos_Init(FocPos_t *pos, const FocPosCfg_t *cfg, int64_t measured_counts);

/**
 * @brief  执行一拍位置轨迹规划与纯比例位置环计算（标称 1 kHz 慢环调用）
 * @note   首个有效目标到来前保持进入点静止；再生限流阻止本拍加减速时暂停轨迹但保持位置反馈；
 *         降速限幅立即约束输出，轨迹速度按加速度限制平滑退坡；任一入参非法或跟踪中丢失目标时
 *         返回全零（valid=false）且不修改内部状态。
 * @param  pos  已初始化的位置环运行状态指针
 * @param  in   本慢环窗只读测量与目标快照（含多圈实测/目标格数、指令限速、窗长 dt_s 与再生禁止标志）
 * @return 限幅后的目标角速度参考（rad/s）及有效标志
 */
FocPosOut_t FOC_Pos_Step(FocPos_t *pos, const FocPosInput_t *in);

#endif /* FOC_POS_H */
