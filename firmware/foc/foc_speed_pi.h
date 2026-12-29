#ifndef FOC_SPEED_PI_H
#define FOC_SPEED_PI_H

#include <stdbool.h>

typedef struct
{
    float kp;       /* 速度环比例增益（Proportional Gain），单位 A/(rad/s) */
    float ki;       /* 速度环积分增益（Integral Gain），单位 A/rad */
    float integral; /* 积分累计值（历史误差累加），单位 A */
} FocSpeedPi_t;

typedef struct
{
    float iq_requested; /* 限幅前的期望 q 轴目标电流，单位 A */
    float iq_effective; /* 对称限幅后的实际生效 q 轴电流，单位 A */
    bool saturated;     /* 本拍是否触发上下限幅饱和（true = 顶到 ±iq_limit） */
    bool valid;         /* 输入与状态是否合法（false 时输出全 0 且不修改积分） */
} FocSpeedPiOut_t;

/**
 * @brief  初始化速度环 PI 控制器并清零积分（上电或重设参数时调用）
 * @param  pi  速度环 PI 控制器状态指针
 * @param  kp  比例增益，单位 A/(rad/s)
 * @param  ki  积分增益，单位 A/rad
 */
void FOC_SpeedPi_Init(FocSpeedPi_t *pi, float kp, float ki);

/**
 * @brief  清零速度环积分项（故障复位或模式切换时调用，保留 kp/ki）
 * @param  pi  速度环 PI 控制器状态指针
 */
void FOC_SpeedPi_Reset(FocSpeedPi_t *pi);

typedef struct
{
    float vbus_enter_v;         /* 进入再生限流的母线电压上限阈值，单位 V（须 > vbus_exit_v） */
    float vbus_exit_v;          /* 退出再生限流的母线电压下限阈值，单位 V（须 > 0） */
    float speed_deadband_rad_s; /* 零速象限判定死区半径，单位 rad/s（须 >= 0，例如 5.0f） */
    bool active;                /* 母线高电压滞回锁存状态（true = 当前处于再生限流激活态） */
    bool initialized;           /* 是否已通过合法初始化 */
} FocRegenLimiter_t;

typedef struct
{
    float iq_min;        /* 当前允许的 q 轴电流下限，单位 A */
    float iq_max;        /* 当前允许的 q 轴电流上限，单位 A */
    float iq_effective;  /* 按 [iq_min, iq_max] 限幅后的实际生效 q 轴电流，单位 A */
    bool bus_high;       /* 本拍更新后的母线滞回锁存状态（非法入参返回 false） */
    bool regen_clamped;  /* 本拍是否因再生限流实际收紧制动象限并拦截制动指令（驱动侧限幅与 iq_limit==0 均不置 true） */
    bool valid;          /* 输入与状态是否合法（false 时输出全 0 且不修改内部滞回状态） */
} FocRegenLimiterOut_t;

/**
 * @brief  执行一拍速度环 PI 计算 + 标量对称限幅 + 条件积分抗饱和（保留既有对称语义）
 * @param  pi               速度环 PI 控制器状态指针
 * @param  speed_reference  目标机械角速度，单位 rad/s
 * @param  speed_measured   编码器实测滤波后机械角速度，单位 rad/s
 * @param  dt_s             单拍控制周期，单位 s（1 kHz 下为 1e-3 s）
 * @param  iq_limit         q 轴目标电流绝对值上限，单位 A（须 > 0）
 * @return 包含限幅前/后电流指令、饱和标志与合法性标志的结果结构体
 */
FocSpeedPiOut_t FOC_SpeedPi_Step(FocSpeedPi_t *pi,
                                 float speed_reference,
                                 float speed_measured,
                                 float dt_s,
                                 float iq_limit);

/**
 * @brief  执行一拍非对称限幅速度环 PI + 入口投影清越界积分 + 条件积分抗饱和（1 kHz 慢环调用）
 * @note   1. 强制约束 iq_min <= 0.0f 且 iq_max >= 0.0f（保证零力矩可达，[0, 0] 为合法关断，
 *            输出与积分均归零）；拒绝 kp < 0、ki < 0、dt_s < 0 或任何非有限数，失败时绝不修改 pi->integral。
 *         2. 通过入口守门后，先在局部变量将旧积分硬投影到 [iq_min, iq_max]（记为 integral_base），
 *            以在再生限流动态缩限时立即泄放旧制动积分、防止解除限流瞬间二次刹车冲击
 *            （显式接受跨象限残余制动积分在同拍误差转正时由投影带来的驱动侧阶跃）。
 *         3. 试算 err、p_term、delta_i、integral_next = integral_base + delta_i 与
 *            iq_requested = p_term + integral_next，所有中间量验有限后再提交：
 *            若 (iq_requested - iq_effective) 与 delta_i 同号则冻结并提交 integral_base，
 *            否则提交 clamp(integral_next, iq_min, iq_max)；out.iq_requested 报告试算值。
 * @param  pi               速度环 PI 控制器状态指针
 * @param  speed_reference  目标机械角速度，单位 rad/s
 * @param  speed_measured   编码器实测滤波后机械角速度，单位 rad/s
 * @param  dt_s             单拍控制周期，单位 s（须 >= 0）
 * @param  iq_min           q 轴目标电流下限，单位 A（须 <= 0.0f）
 * @param  iq_max           q 轴目标电流上限，单位 A（须 >= 0.0f）
 * @return 包含限幅前/后电流指令、饱和标志与合法性标志的结果结构体
 */
FocSpeedPiOut_t FOC_SpeedPi_StepAsym(FocSpeedPi_t *pi,
                                     float speed_reference,
                                     float speed_measured,
                                     float dt_s,
                                     float iq_min,
                                     float iq_max);

/**
 * @brief  执行一拍带电流前馈的非对称限幅速度 PI（1 kHz 慢环）。
 * @param  pi               速度 PI 状态，kp、ki 非负
 * @param  speed_reference  目标机械角速度，rad/s
 * @param  speed_measured   实测机械角速度，rad/s
 * @param  dt_s             控制周期，s，非负
 * @param  iq_min           允许电流下限，A，须 <= 0
 * @param  iq_max           允许电流上限，A，须 >= 0
 * @param  iq_ff            已限幅的合成前馈，A
 * @param  quick_stop       快停时屏蔽前馈并清积分，比例制动受调用方给定围栏约束
 * @return 总请求与限幅后电流（A）、饱和及有效标志。非法输入或试算溢出返回无效零值且不改积分。
 * @note   双向封锁 [0, 0] 时输出与积分均归零。正常拍按含前馈的总请求判定抗饱和。
 */
FocSpeedPiOut_t FOC_SpeedPi_StepAsymWithFf(FocSpeedPi_t *pi,
                                           float speed_reference, float speed_measured, float dt_s,
                                           float iq_min, float iq_max, float iq_ff, bool quick_stop);

/* 位置残差折算到 1 ms 窗，两个状态均以 rad/s 表示。 */
typedef struct
{
    float residual;
    float speed;
} FocSwingObserver_t;

/**
 * @brief 更新摆臂比例反馈的 α-β 观测器，换向不重置。
 * @param observer 两状态，首次使用前置零
 * @param displacement_speed 实测位移除以窗长，rad/s
 * @param regular 是否为已建锚后的完整 1 ms 窗；否则重锚清零
 * @return 非有限输入或试算溢出时成对清零并返回 false。
 */
bool FOC_SwingObserver_Step(FocSwingObserver_t *observer, float displacement_speed, bool regular);

/**
 * @brief 根据规划速度计算摆臂速度比例增益的平滑倍率。
 * @param planned 不含位置纠偏的规划速度，rad/s
 * @return 有限输入返回 [0.75, 1]，非法输入返回 NaN，使 PI 拒绝发布。
 */
float FOC_SwingGainScale(float planned);

/**
 * @brief 摆臂扫描速度 PI。P 使用观测速度，I 使用独立的位移误差。
 * @param pi 速度 PI 状态，kp、ki 非负
 * @param reference 目标速度，rad/s
 * @param measured 观测速度，rad/s
 * @param error_rad 本窗目标位移减实测位移，rad，建锚拍为零
 * @param iq_min 允许电流下限，A，须 <= 0
 * @param iq_max 允许电流上限，A，须 >= 0
 * @return 无前馈的围栏限幅结果，非法输入返回无效零值，保留积分。
 */
FocSpeedPiOut_t FOC_SpeedPi_StepDisplacement(FocSpeedPi_t *pi, float reference, float measured,
                                            float error_rad, float iq_min, float iq_max);

/**
 * @brief  执行一拍速度参考斜坡限幅（1 kHz 慢环调用）
 * @note   先校验指针、全部有限输入、max_accel_rad_s2 > 0 与 dt_s >= 0，随后对 dt_s == 0.0f 直接
 *         保值返回 true（不计算差值，避免极端输入差值溢出冲突）；其余情况校验 max_step 与 diff 有限，
 *         余量 <= max_step 时精确落到 target_ref_rad_s 无过冲。
 * @param  current_ref_rad_s  当前斜坡参考角速度指针（就地更新），单位 rad/s
 * @param  target_ref_rad_s   目标机械角速度，单位 rad/s
 * @param  max_accel_rad_s2   允许最大角加速度/减速度幅值，单位 rad/s^2（须 > 0）
 * @param  dt_s               单拍控制周期，单位 s（须 >= 0）
 * @return true 表示更新成功；false 表示入参非法或中间溢出（不修改 *current_ref_rad_s）
 */
bool FOC_SpeedRamp_Step(float *current_ref_rad_s,
                        float target_ref_rad_s,
                        float max_accel_rad_s2,
                        float dt_s);

/**
 * @brief  初始化带滞回双向再生限流器（上电初始化时调用）
 * @param  limiter               再生限流器状态结构体指针
 * @param  vbus_enter_v          进入再生限流母线阈值，单位 V（须 > vbus_exit_v）
 * @param  vbus_exit_v           退出再生限流母线阈值，单位 V（须 > 0）
 * @param  speed_deadband_rad_s  零速象限判定死区半径，单位 rad/s（须 >= 0）
 * @return true 表示配置合法且初始化成功；false 表示参数非法
 */
bool FOC_RegenLimiter_Init(FocRegenLimiter_t *limiter,
                           float vbus_enter_v,
                           float vbus_exit_v,
                           float speed_deadband_rad_s);

/**
 * @brief  清零再生限流滞回锁存状态（IDLE -> RUNNING 或故障复位时调用，保留阈值配置）
 * @param  limiter  再生限流器状态结构体指针
 */
void FOC_RegenLimiter_Reset(FocRegenLimiter_t *limiter);

/**
 * @brief  按当前滞回状态与转速查询非对称电流上下限（纯只读，供 1 kHz 速度环调用）
 * @param  limiter      再生限流器状态结构体指针
 * @param  speed_rad_s  实测滤波后机械角速度，单位 rad/s
 * @param  iq_limit     基础电流幅值上限，单位 A（须 >= 0）
 * @param  out_iq_min   输出电流下限指针，单位 A
 * @param  out_iq_max   输出电流上限指针，单位 A
 * @return true 表示查询成功；false 表示未初始化或入参非法（不修改输出）
 */
bool FOC_RegenLimiter_GetLimits(const FocRegenLimiter_t *limiter,
                                float speed_rad_s,
                                float iq_limit,
                                float *out_iq_min,
                                float *out_iq_max);

/**
 * @brief  更新母线滞回锁存状态并即时执行双向再生象限限流（20 kHz 快环每拍调用）
 * @note   vbus_v >= vbus_enter_v 置 active=true，vbus_v <= vbus_exit_v 清 active=false，
 *         滞回带内保持原状态；|speed_rad_s| <= speed_deadband_rad_s 时放开 [-iq_limit, +iq_limit]；
 *         regen_clamped 仅在 active && (iq_limit > 0.0f) 且 iq_cmd 落在被禁制动象限时置 true；
 *         任一入参非法或未初始化时返回全 0（valid=false）且不修改 limiter->active。
 * @param  limiter      再生限流器状态结构体指针
 * @param  vbus_v       当前实测母线电压，单位 V（须 >= 0）
 * @param  speed_rad_s  实测滤波后机械角速度，单位 rad/s
 * @param  iq_cmd       本拍期望 q 轴电流，单位 A
 * @param  iq_limit     基础电流幅值上限，单位 A（须 >= 0）
 * @return 包含非对称上下限、生效电流、滞回状态、再生钳位标志与合法性标志的结构体
 */
FocRegenLimiterOut_t FOC_RegenLimiter_Step(FocRegenLimiter_t *limiter,
                                           float vbus_v,
                                           float speed_rad_s,
                                           float iq_cmd,
                                           float iq_limit);

#endif /* FOC_SPEED_PI_H */
