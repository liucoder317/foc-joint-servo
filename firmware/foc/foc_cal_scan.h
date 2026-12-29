#ifndef FOC_CAL_SCAN_H
#define FOC_CAL_SCAN_H

#include <stdbool.h>
#include <stdint.h>

#define FOC_CAL_TICKS_PER_MS 20U /* 20 kHz 快环 */

typedef enum
{
    FOC_CAL_SCAN_NONE = 0,
    FOC_CAL_SCAN_FULL_360, /* 裸轴单向整圈 */
    FOC_CAL_SCAN_SWING     /* 摆臂往返并回零 */
} FocCalScanKind_t;

typedef enum
{
    FOC_CAL_GUARD_NONE = 0,
    FOC_CAL_GUARD_ANGLE_LIMIT,
    FOC_CAL_GUARD_TRACK_ERR,
    FOC_CAL_GUARD_STALL,
    FOC_CAL_GUARD_HIGH_CURR_TIME,
    FOC_CAL_GUARD_TOTAL_TIMEOUT,
    FOC_CAL_GUARD_REGEN_CLAMP,
    FOC_CAL_GUARD_INVALID_INPUT
} FocCalGuardReason_t;

typedef struct
{
    FocCalScanKind_t kind;        /* 扫描类型 */
    uint32_t cpr;                 /* 机械圈格数 */
    uint32_t cycles;              /* 整圈数或完整往返次数 */
    uint32_t total_max_ms;        /* 开波硬时限，ms */
    float speed_rad_s;            /* 机械速度，整圈可带方向，摆臂为正，rad/s */
    float accel_rad_s2;           /* 加减速幅值，rad/s² */
    float half_span_rad;          /* 摆臂单侧行程，rad */
    float settle_margin_rad;      /* 两端剔除角，rad */
    float guard_margin_rad;       /* 行程外保护余量，rad */
    float iq_limit_a;             /* 本次锁存的电流幅值上限，A */
} FocCalScanCfg_t;

typedef struct
{
    int64_t total_counts;         /* 实测多圈位置，格 */
    uint32_t elapsed_ticks;       /* 本次开波后累计真实快环拍数 */
    float speed_meas_rad_s;       /* 实测机械速度，rad/s */
    float iq_meas_a;              /* 实测 q 轴电流，A */
    bool regen_active;            /* 窗内曾触发再生限流 */
    bool regen_zero_forced;       /* 窗内曾强制夹零 */
} FocCalScanInput_t;

typedef struct
{
    float ref_counts;            /* 相对开波位置的轨迹参考，格 */
    float speed_rad_s;           /* 轨迹切向速度，rad/s */
    float error_counts;          /* 参考减实测，格 */
    FocCalGuardReason_t reason;  /* 首个保护原因，非 NONE 时运动输出全零 */
    bool capture;                /* 该拍进入拟合窗 */
    bool at_end;                 /* 轨迹已回到终点，进入停稳判定 */
    bool finished;               /* 实测连续停稳后发布 */
} FocCalScanOut_t;

typedef struct
{
    FocCalScanCfg_t cfg;         /* 使能时锁存 */
    int64_t zero_counts;         /* 使能时多圈原点，格 */
    int32_t measured_counts;     /* 本拍已校验的相对位置，格，供位移差分与分箱复用 */
    float ramp_s;                /* 单次加速时间，s */
    float entry_s;               /* 摆臂进场或整圈预热时间，s */
    float pass_s;                /* 摆臂单程或整圈全部采样时间，s */
    float motion_s;              /* 包含减速的运动总时长，s */
    float return_s;              /* 摆臂回零段起点，s */
    float half_ramp_s;           /* 巡航位置的时间偏置，s */
    float stall_limit_a;         /* 进展检查使能电流，A */
    float high_limit_a;          /* 持续高流门限，A */
    uint32_t estimated_ms;       /* 含停稳的理论最短用时向上取整，ms */
    int32_t guard_limit_counts;  /* 摆臂单侧硬限，格 */
    int32_t fit_limit_counts;    /* 摆臂单侧拟合窗，格 */
    uint32_t last_ticks;         /* 上次有效快环时间戳，拍 */
    uint32_t track_since;        /* 连续跟踪超差起点，拍，0 表示未计时 */
    uint32_t high_since;         /* 连续高流起点，拍，0 表示未计时 */
    uint32_t stall_since;        /* 固定进展窗起点，拍，0 表示未计时 */
    int32_t stall_origin;        /* 进展窗起始相对位置，格 */
    int32_t stall_dir;           /* 进展窗方向，±1 */
    uint32_t stopped_since;      /* 实测停稳起点，拍，0 表示未计时 */
    FocCalGuardReason_t reason;  /* 保护后保持到重新初始化 */
    bool initialized;            /* 配置已通过 */
    bool finished;               /* 正常结束后不再推进 */
} FocCalScan_t;

/**
 * @brief  校验标定扫描配置并锁存原点与各段理论时长（主循环开波前调用）
 * @note   配置范围越界或时间/行程不可达时清空 scan 状态，使旧轨迹立即失效。
 * @param  scan         标定扫描运行态指针
 * @param  cfg          标定扫描配置指针（仅只读，须满足 CPR=4096、速度/加减速/限流与安全余量约束）
 * @param  zero_counts  使能瞬间编码器多圈位置原点，单位：格
 * @return true 表示配置合法且初始化完成；false 表示入参非法或轨迹不可达
 */
bool FOC_CalScan_Init(FocCalScan_t *scan, const FocCalScanCfg_t *cfg, int64_t zero_counts);

/**
 * @brief  按 1 kHz 有效慢环窗推进一步标定轨迹并执行六重保护结算
 * @note   触发首个保护原因或正常停稳结束后锁存状态；调用方须先检查 out.reason == FOC_CAL_GUARD_NONE
 *         再消费运动输出，非 NONE 时运动输出全零。
 * @param  scan  已初始化的标定扫描运行态指针
 * @param  in    本慢环窗的只读测量快照（含多圈格数、20 kHz 累计拍数、实测转速/电流与再生标志）
 * @return 本拍轨迹参考、切向速度、跟踪误差、首因保护码、拟合窗采样标志与停稳完成标志
 */
FocCalScanOut_t FOC_CalScan_Step(FocCalScan_t *scan, const FocCalScanInput_t *in);

#endif /* FOC_CAL_SCAN_H */
