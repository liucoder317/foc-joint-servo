#ifndef SERVO_SCOPE_H
#define SERVO_SCOPE_H

#include <stdint.h>
#include <stdbool.h>

// 录波帧 flags 位定义（降采样窗内：MOE_ENABLED 取窗末有效样点，TIMING_VALID 取窗内存在有效测时，其余事件位做窗内 OR）
#define SERVO_SCOPE_FLAG_TIMING_VALID (1U << 0) // 触发-> 写CCR耗时测量有效（降采样表示窗内存在有效测时）
#define SERVO_SCOPE_FLAG_MOE_ENABLED (1U << 1)  // 端点有效帧处于 MOE = 1 开波态
#define SERVO_SCOPE_FLAG_FAULT_ANY (1U << 2)    // 当前存在任意故障锁存
#define SERVO_SCOPE_FLAG_PI_SAT (1U << 3)       // 本拍电流环触发电压圆限幅（抗饱和激活）
#define SERVO_SCOPE_FLAG_SPEED_MODE (1U << 4)   // M4.3 速度模式录波语义映射
#define SERVO_SCOPE_FLAG_REGEN_CLAMP (1U << 5)  // 本窗内触发再生限流压紧
#define SERVO_SCOPE_FLAG_GAP (1U << 6)          // 本窗内发生 ADC 配对漏采或无效样点
#define SERVO_SCOPE_FLAG_STEP_APPLIED (1U << 7) // 本窗内速度阶跃已被 1 kHz 慢环消费生效
#define SERVO_SCOPE_FLAG_DUTY_SAT (1U << 8)     /* 窗内有占空比触顶 */
#define SERVO_SCOPE_FLAG_MOE_DROP (1U << 9)
#define SERVO_SCOPE_FLAG_IQ_LIMIT (1U << 10) /* 摆臂拟合窗内触及限流 */
#define SERVO_SCOPE_FLAG_VOLT_SAT (1U << 11) /* 电流环电压圆饱和 */     /* 窗内发生封波 */
#define SERVO_SCOPE_CAL_SPEED_TICKS 2000U       /* 1 kHz 定长采集默认 2 s */

typedef enum
{
    SCOPE_OWNER_NONE = 0,
    SCOPE_OWNER_WAVEFORM,
    SCOPE_OWNER_CAL_BINS
} ServoScopeOwner_t;

typedef enum
{
    SCOPE_IDLE = 0,
    SCOPE_PREPARING, /* 主循环临界区外清零 8 KiB 期间的占位态，ISR 与其他入口一律禁写 */
    SCOPE_ARMED,
    SCOPE_RECORDING,
    SCOPE_FULL,
    SCOPE_EXPORTING
} ServoScopeState_t;

typedef enum
{
    CAL_BIN_MAP_FULL_360 = 0, /* 256 箱 = [0, 4096) 机械计数，bin = (mech_counts >> 4) & 0xFF */
    CAL_BIN_MAP_SWING_BIDIR   /* 0..127 正向稳速，128..255 反向稳速，满铺稳速窗 [-fit_span, +fit_span] */
} ServoCalBinMap_t;

typedef struct
{
    uint32_t count;      /* 本箱有效采样拍数（1 kHz） */
    float iq_mean_a;     /* Welford 在线 q 轴电流均值 (A) */
    float iq_m2;         /* Welford 二阶中心矩（钳位 >= 0） */
    float vq_mean_v;     /* Welford 在线 q 轴生效电压均值 (V) */
    float speed_mean_rs; /* Welford 在线机械角速度均值 (rad/s) */
    float vbus_mean_v;   /* Welford 在线母线电压均值 (V) */
    float id_mean_a;     /* Welford 在线 d 轴电流均值 (A) */
    uint16_t flags;      /* 20 kHz 全窗 OR 异常位（FAULT/PI_SAT/REGEN_CLAMP/GAP/DUTY_SAT/MOE_DROP） */
    uint16_t reserved;   /* 4 字节对齐 */
} ServoCalBin_t;         /* 编译期断言 sizeof == 32 且 union sizeof == 8192 */

/* 主循环在准备阶段锁存配置，导出不再读取可能已经改变的调试命令。 */
typedef struct
{
    int64_t zero_counts;      /* 开始时多圈原点，格 */
    uint32_t run_id;          /* 独立采集编号 */
    ServoCalBinMap_t map_kind;
    int32_t fit_limit_counts; /* 摆臂有效窗单侧边界，格 */
    uint32_t target_ticks;    /* 定长采集的慢环拍数，0 表示由扫描状态机结束 */
    uint32_t cycles;          /* 计划扫描圈数或往返次数 */
    float speed_rad_s;        /* 参考机械速度，rad/s */
    float iq_limit_a;         /* 电流幅值限制，A */
    float deadtime_v;         /* 死区补偿电压，V */
    uint16_t zero_mech_abz;   /* 开始时机械角，格 */
    int8_t dir_sign;          /* 整圈方向 ±1，双向摆臂为 0 */
    bool ff_enabled;
    bool (*speed_valid)(void);  /* 定长采集的运行态与代际终检，须可在关中断时调用 */
    volatile uint8_t *export_ok; /* 生命周期覆盖导出的公开回执，可为空 */          /* 本次是否启用前馈 */
} ServoCalScopeCfg_t;

typedef struct
{
    int32_t position_counts; /* 整圈为单圈机械格数，摆臂为相对开波原点的格数 */
    float iq_a;
    float pi_feedback_a; /* 速度 PI 总请求扣除前馈，A */              /* q 轴电流，A */
    float vq_v;              /* q 轴生效电压，V */
    float speed_rad_s;       /* 实测机械速度，rad/s */
    float vbus_v;            /* 母线电压，V */
    float id_a;              /* d 轴电流，A */
    uint16_t flags;          /* 本慢窗的快环事件并集 */
    int8_t dir_sign;         /* 摆臂按轨迹命令方向分流，±1 */
} ServoCalSample_t;

// 单帧固定 32 字节（256 帧 = 8 KB SRAM），4 字节自然对齐无填充洞
typedef struct
{
    uint32_t seq;          // 20 kHz ISR 帧序号（速度模式记真实 ISR 拍号）
    float id_ref;          // d 轴目标电流（A）；速度模式下为 speed_ramp_rpm
    float id_meas;         // d 轴实测电流（A）；速度模式下为 enc_speed_rpm
    float iq_meas;         // q 轴实测电流（A）
    float vd_req;          // 限幅前期望电压（V）；速度模式下为写 CCR 前定格的 speed_iq_req (A)
    float vd_eff;          // 限幅后生效电压（V）；速度模式下为写 CCR 前定格的 iq_ref_applied (A)
    float vbus;            // 本帧瞬时母线电压（V）；降采样模式下为 (上一帧, 本帧] 窗内有效最大母线电压
    uint16_t timing_ticks; // TRGO2 -> 写CCR耗时（TIM1 170 MHz 拍数；降采样取窗内最大有效值）
    uint16_t flags;        // SERVO_SCOPE_FLAG_* 状态位

} ServoScopeFrame_t;

/**
 * @brief  初始化共享 8 KiB 录波/标定分箱缓存与状态机至空闲态（仅系统上电初始化调用）
 */
void Servo_Scope_Init(void);

/**
 * @brief  查询当前 8 KiB 共享缓存的归属者（波形录波或标定分箱）
 * @return SCOPE_OWNER_NONE / SCOPE_OWNER_WAVEFORM / SCOPE_OWNER_CAL_BINS
 */
ServoScopeOwner_t Servo_Scope_GetOwner(void);

/**
 * @brief  只读查询指定写者当前是否具备向共享缓存写入数据的权限（不改变状态）
 * @param  writer  期望写入的缓存归属者类型
 * @return true 表示归属匹配且处于允许采集的状态；false 表示无写权限
 */
bool Servo_Scope_CanCapture(ServoScopeOwner_t writer);

/**
 * @brief  预留 8 KiB 共享缓存给标定分箱、在临界区外清零并发布采集态（主循环调用）
 * @note   清零期间允许 ADC/CAN/Break 抢占；最终在 PRIMASK 内复核无新故障与无 Break 挂起，失败自动回滚。
 * @param  cfg  锁存的标定分箱配置与 CSV 元数据指针（配置非法或缓存被占用返回 false）
 * @return true 表示成功切入 SCOPE_RECORDING；false 表示配置非法、缓存忙或清零期间触发故障
 */
bool Servo_Scope_ArmCalBins(const ServoCalScopeCfg_t *cfg);

/**
 * @brief  回滚尚未写入任何样本的标定分箱预留（开波失败或启动中止时由主循环调用）
 * @return true 表示已成功归还缓存至 SCOPE_IDLE；false 表示已有样本写入或归属不符
 */
bool Servo_Scope_CancelCalArm(void);

/**
 * @brief  向标定分箱累加一拍 1 kHz 稳速样本并在线更新 Welford 均值与二阶矩（慢环/ISR 调用）
 * @note   缺测可传 NULL，仍消耗定长采集的一拍并记录 GAP；达到 target_ticks 后自动冻结为 SCOPE_FULL。
 * @param  sample  本慢环窗样本快照指针（含位置格数、电流/电压/转速物理量与事件并集；NULL 表示缺样）
 */
void Servo_Scope_AccumCalBinFromIsr(const ServoCalSample_t *sample);

/**
 * @brief 记录与拟合区重叠但末拍已出界的异常窗，不伪造样本。
 * @param flags 窗内累积异常位，仅标定采集中有效。
 * @note 由 ADC 中断调用，保持总拍数与分箱统计不变。
 */
void Servo_Scope_FlagCalWindowFromIsr(uint16_t flags);

/**
 * @brief  在调用方故障终检临界区内冻结标定分箱并记录结束原因与故障掩码
 * @note   须由扫描状态机在 PRIMASK 临界区内调用；定长采集模式由 AccumCalBinFromIsr 自行冻结。
 * @param  finish_reason  扫描结束或中止原因码（0 表示正常定长/扫描完成）
 * @param  fault_mask     冻结瞬间锁存的故障掩码快照
 * @return true 表示成功冻结至 SCOPE_FULL；false 表示当前不具备标定分箱写权限
 */
bool Servo_Scope_FreezeCalBinsLocked(uint32_t finish_reason, uint32_t fault_mask);

/**
 * @brief 查询当前冻结的分箱结束原因。
 * @return 0 为正常完成，1 为中止，2 为故障。仅在冻结后有效。
 */
uint32_t Servo_Scope_CalFinishReason(void);

/**
 * @brief  在封波无故障安全态启动标定分箱 CSV 分片导出（主循环调用）
 * @return true 表示进入 SCOPE_EXPORTING；false 表示未冻结、非标定归属或当前不安全
 */
bool Servo_Scope_StartCalExport(void);

/**
 * @brief  每次主循环轮询发送一行标定分箱 CSV（含 5 行元数据/表头与 256 行分箱数据）
 * @note   仅全部行发送成功且终检安全时释放共享区回 SCOPE_IDLE；失败回退 SCOPE_FULL 允许重试。
 * @param  out_finished  可选输出本轮导出是否已结束（成功或失败均置 true；可传 NULL）
 * @return true 表示本行发送成功（或整批成功收尾）；false 表示状态不符、触发不安全条件或串口失败
 */
bool Servo_Scope_PollCalExport(bool *out_finished);

/**
 * @brief  查询最近一次标定分箱 CSV 导出是否完整且无中途故障/开波
 * @return true 表示上次标定导出成功；false 表示未导出或导出失败
 */
bool Servo_Scope_CalExportOk(void);

/**
 * @brief  以默认 1:1 采样率（20 kHz）预留波形录波缓存（主循环调用，等价于 decim=1, speed_mode=false）
 * @return true 表示成功切入 SCOPE_ARMED；false 表示缓存忙或非空闲态
 */
bool Servo_Scope_Arm(void);

/**
 * @brief  按指定降采样因子与模式预留波形录波缓存（主循环调用）
 * @param  decim       降采样因子，仅允许 {1, 20, 40, 80, 200}（20 kHz / decim 为输出帧率）
 * @param  speed_mode  true 启用速度模式字段映射与窗内峰值/事件聚合语义；false 为电流模式
 * @return true 表示参数合法且成功切入 SCOPE_ARMED；false 表示因子非法或缓存被占用
 */
bool Servo_Scope_ArmWithDecim(uint16_t decim, bool speed_mode);

/**
 * @brief  查询当前波形录波生效的降采样因子
 * @return 归属波形录波时返回配置的降采样因子，否则返回 1
 */
uint16_t Servo_Scope_GetDecim(void);

/**
 * @brief  查询当前是否处于波形录波的速度模式语义映射
 * @return true 表示当前归属波形录波且为速度模式；false 表示否
 */
bool Servo_Scope_IsSpeedMode(void);

/**
 * @brief  向波形录波写入一帧有效 20 kHz 样本（20 kHz ISR 调用，等价于 sample_valid=true）
 * @param  frame  本拍录波帧只读指针（NULL 或无写权限时忽略）
 */
void Servo_Scope_CaptureFromIsr(const ServoScopeFrame_t *frame);

/**
 * @brief  向波形录波送入一拍 20 kHz 样本并执行降采样窗内峰值/标志聚合（20 kHz ISR 调用）
 * @note   降采样时在 (上一帧, 本帧] 内保留母线最大值、测时最大值与全窗事件并集；整窗缺样写 NaN 并置 GAP。
 * @param  sample        本拍录波样本只读指针
 * @param  sample_valid  true 表示有效 ADC 采样帧；false 表示配对漏采或短缺拍补记的缺样拍
 */
void Servo_Scope_CaptureSampleFromIsr(const ServoScopeFrame_t *sample, bool sample_valid);

/**
 * @brief  在录满且 MOE=0 封波安全态下启动波形 CSV 导出并立即发送表头（主循环调用）
 * @return true 表示表头发送成功并进入 SCOPE_EXPORTING；false 表示未录满、开波中或串口发送失败
 */
bool Servo_Scope_StartExport(void);

/**
 * @brief  每次主循环轮询发送一行波形 CSV，256 帧全部发出后自动释放共享区至 SCOPE_IDLE
 * @note   每行发送前复核 MOE=0；异常开波或串口失败时退回 SCOPE_FULL 保留数据以便重试。
 * @param  out_finished  可选输出本轮导出是否已结束（成功或失败均置 true；可传 NULL）
 * @return true 表示本行发送成功；false 表示非导出态、异常开波或串口失败
 */
bool Servo_Scope_PollExport(bool *out_finished);

/**
 * @brief  读取共享录波/标定缓存的当前状态枚举
 * @return SCOPE_IDLE / SCOPE_PREPARING / SCOPE_ARMED / SCOPE_RECORDING / SCOPE_FULL / SCOPE_EXPORTING
 */
ServoScopeState_t Servo_Scope_GetState(void);

/**
 * @brief  在短临界区内原子读取录波状态与已写入帧/拍计数快照（主循环或慢环调用）
 * @param  out_state  可选输出当前状态指针（可传 NULL）
 * @param  out_count  可选输出当前累计帧数或慢环拍数指针（可传 NULL）
 */
void Servo_Scope_GetSnapshot(ServoScopeState_t *out_state, uint32_t *out_count);
#endif /* SERVO_SCOPE_H */
