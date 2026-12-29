#ifndef SERVO_APP_H
#define SERVO_APP_H

#include "servo_scope.h"
#include "foc_cal_scan.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    SERVO_STATE_INIT = 0,
    SERVO_STATE_CALIBRATING,
    SERVO_STATE_IDLE,    /* 校准通过后的安全封波待机态（MOE=0，20 kHz 采样运行） */
    SERVO_STATE_RUNNING, /* 正常开波输出态（MOE=1） */
    SERVO_STATE_FAULT,   /* 故障锁存态（MOE=0） */
    SERVO_STATE_QUICK_STOP /* 受控减速，仍开波且禁止接收新目标 */
} ServoState_t;

typedef enum
{
    SERVO_MODE_VF = 0,     /* VF 开环旋转矢量 */
    SERVO_MODE_STATIC_VEC, /* 门禁 1：静态固定矢量（Vd @ static_theta） */
    SERVO_MODE_CURR_LOCK,  /* M3.1-B：锁轴固定电角度（theta_e=0）电流闭环 */
    SERVO_MODE_CURR_ROT,   /* M4.2：有感低速旋转电流闭环（Id=0，手控小 Iq） */
    SERVO_MODE_SPEED,      /* 1 kHz 有感速度闭环 + 20 kHz 再生限流 */
    SERVO_MODE_POSITION,   /* 1 kHz 位置轨迹与比例外环 */
    SERVO_MODE_CAL_SCAN    /* 本机专用，禁止通过总线进入 */
} ServoDriveMode_t;

typedef enum
{
    CAL_RUN_IDLE = 0,
    CAL_RUN_PREPARING,
    CAL_RUN_ACTIVE,
    CAL_RUN_FINISH_PENDING,
    CAL_RUN_DONE,
    CAL_RUN_ABORTED
} ServoCalRunState_t;

typedef enum
{
    CAL_FINISH_OK = 0,
    CAL_FINISH_STOPPED,
    CAL_FINISH_FAULT
} ServoCalFinish_t;

typedef struct
{
    volatile ServoState_t state;
    volatile uint16_t adc_raw[3];   /* [0]=U, [1]=V, [2]=W */
    volatile uint16_t vbus_raw;     /* ADC2_IN1 注入 Rank 2 */
    float adc_offset[3];            /* 上电 1024 帧零偏 */
    volatile float i_abc[3];        /* 三相电流 (A)，已乘 BOARD_I_SIGN */
    volatile float vbus_v;          /* 滤波后母线电压 (V) */
    volatile uint32_t adc_irq_cnt;  /* 20 kHz 注入中断计数 */
    volatile uint32_t brk_irq_cnt;  /* TIM1 Break 中断计数 */
    volatile uint16_t ocp_dac_code; /* 写入 DAC3 的硬件过流阈值码 */
    volatile uint32_t fault_mask;   /* 故障位掩码镜像 */
    volatile uint32_t first_fault;  /* 首故障镜像 */
    volatile float vf_vq_cmd;       /* 实时调试可调：VF 开环电压幅值 (V)，限幅 [0, 1.0 V] */
    volatile float vf_omega_cmd;    /* 实时调试可调：VF 电角速度 (rad/s)，取负即反转 */
    volatile float vf_theta_e;      /* 当前开环电角度 [0, 2*pi) (rad) */
    volatile float duty[3];         /* 当前三相占空比 [0]=U, [1]=V, [2]=W */

    /* M3.0 控制、时序基线与录波遥测 */
    volatile uint8_t pwm_enable_cmd; /* Live Watch：默认 0（安全封波 IDLE）；置 1 执行预检并安全开波 */
    volatile uint8_t cal_cmd;                /* SPEED 下 1 采集，封波后 2 导出 */
    volatile uint8_t cal_export_ok;
    volatile uint8_t cogging_ff_enable;      /* 仅开波边沿接受 */
    volatile uint8_t ff_active;
    volatile uint32_t cal_speed_ticks;       /* 定长采集窗，单位 ms */
    volatile FocCalScanCfg_t cal_cfg;        /* 仅 IDLE 下配置，开波前快照 */
    volatile ServoCalRunState_t cal_state;
    volatile ServoCalFinish_t cal_finish_reason;
    volatile FocCalGuardReason_t cal_guard_reason;
    volatile uint32_t cal_elapsed_ticks;     /* 开波后经过的 20 kHz 拍数 */
    volatile float vq_eff;                   /* 死区补偿前电压圆限幅后的 q 轴电压 (V) */
    volatile float iq_ff;                    /* 实际提交的合成前馈 (A) */
    volatile uint8_t scope_cmd;      /* Live Watch：1=Arm 录波，2=安全态导出 CSV（执行后清 0） */
    volatile uint8_t drive_mode;     /* 请求模式，5=位置模式（仅允许显式远程使能） */
    volatile float static_vd_cmd;    /* 静态固定矢量 Vd (V)，硬限幅 [0, BOARD_STATIC_MAX_V] */
    volatile float static_theta_cmd; /* 静态固定矢量电角度 (rad)，如 0 / 2.094 / 4.189 */

    /* M3.1-B 锁轴电流环调试指令与遥测（theta_e = 0 静止坐标系） */
    volatile float curr_kp_cmd;             /* 电流环比例增益 (V/A)，默认 BOARD_CURR_KP_DEFAULT */
    volatile float curr_ki_cmd;             /* 电流环积分增益 (V/(A*s))，默认 BOARD_CURR_KI_DEFAULT */
    volatile float curr_v_debug_max;        /* 独立软件调试电压上限 (V)，默认 2.0 V，测抗饱和可调低 */
    volatile float deadtime_v_cmd;          /* 单相桥臂死区补偿电压 (V)，[0, BOARD_DEADTIME_V_MAX]，0=关闭 */
    volatile float id_ref_cmd;              /* d 轴目标电流 (reference, A)，矢量限幅 <= BOARD_I_CMD_MAX_A */
    volatile float iq_ref_cmd;              /* q 轴目标电流 (reference, A)，矢量限幅 <= BOARD_I_CMD_MAX_A */
    volatile float step_id_target;          /* 阶跃测试目标 Id (A)，如 +1.0 / -1.0 */
    volatile uint8_t step_trigger_cmd;      /* Live Watch 置 1：Arm 录波并在第 32 帧精准打阶跃 */
    volatile float id_meas;                 /* 实测 d 轴电流 (measured, A) */
    volatile float iq_meas;                 /* 实测 q 轴电流 (measured, A) */
    volatile float vd_req;                  /* PI 限幅前 d 轴期望电压 (requested, V) */
    volatile float vd_eff;                  /* PI 限幅后 d 轴实际生效电压 (effective, V) */
    volatile uint8_t pi_sat;                /* 最近一拍电流环是否触发电压圆饱和 (saturated, 1/0) */
    volatile ServoScopeState_t scope_state; /* 录波状态镜像 */
    volatile uint32_t scope_count;          /* 已录帧数镜像 */
    volatile uint8_t scope_export_ok;       /* 最近一次导出结果（1=成功，0=失败/未导出） */
    volatile uint32_t timing_ticks_last;    /* 最近一拍 TRGO2->写CCR 拍数 (170 MHz) */
    volatile uint32_t timing_ticks_max;     /* 历史峰值拍数（Live Watch 写 0 可清零重测） */
    volatile uint32_t timing_overrun_cnt;   /* 跨过波谷无效/超时次数 */
    volatile uint32_t adc_pair_miss_cnt;    /* ReadInjectedRaw 缺 ADC1 JEOS 返回 false 次数 */
    volatile float timing_max_us;           /* 峰值耗时 (us)，1 ms 慢环换算 */

    /* 主栈运行期高水位遥测（基于启动 0xA5A5A5A5 染色，1 ms 慢环刷新） */
    volatile uint32_t stack_size_bytes; /* 主栈总容量 (B)，取自链接符号 */
    volatile uint32_t stack_peak_bytes; /* 运行期历史峰值已用栈深 (B) */
    volatile float stack_peak_pct;      /* 历史峰值栈占用率 (%)，验收红线 < 60% */

    /* 电流环片内正交锁相扫频 FRA 指令与遥测（1=启动 50~2000 Hz 扫频，2=安全封波态导出 CSV） */
    volatile uint8_t fra_cmd;       /* Live Watch：1=启动自动扫频，2=导出 FRA CSV（执行后清 0） */
    volatile uint8_t fra_state;     /* 扫频状态镜像：0=IDLE，1=RUNNING，2=DONE */
    volatile uint8_t fra_progress;  /* 已完成频点数（0..14） */
    volatile uint8_t fra_export_ok; /* 最近一次 FRA CSV 导出结果（1=成功，0=失败/未导出） */

    /* M4.1 编码器外设与方向验证遥测（SPI 仅在 MOE=0 慢环采样，绝不进 20 kHz ISR） */
    volatile uint8_t enc_init_ok;      /* 编码器外设初始化就绪（1=TIM4/SPI1/UCPD_DBDIS 正常） */
    volatile uint16_t enc_abz_cnt;     /* TIM4->CNT 实时 16 位 ABZ 计数（0..65535，4096 CPR） */
    volatile uint8_t enc_z_pin;        /* PB8 Z 相实时电平（0/1） */
    volatile uint16_t enc_spi_raw;     /* 最近一次 KTH7823 SPI1 Mode 3 原始 16 位角（MOE=0 更新） */
    volatile uint8_t enc_spi_ok;       /* 最近一次 SPI1 读帧是否成功（1=成功，0=失败/未读） */
    volatile uint32_t enc_spi_err_cnt; /* SPI1 读帧超时/失败累计次数 */

    /* M4.2 冷启动种子、实时角度/测速与有感旋转模式遥测 */
    volatile uint8_t enc_ready;           /* 1=15 ms SPI 种子通过且 FOC_Encoder 就绪 */
    volatile uint16_t enc_seed_abz;       /* 冷启动写入 TIM4->CNT 的原始 ABZ 种子 (0..4095) */
    volatile uint32_t enc_seed_span_spi;  /* 冷启动 16 帧展开跨度（SPI 原始码） */
    volatile float enc_mech_angle_rad;    /* 当前机械角度 [0, 2*pi) (rad) */
    volatile float enc_elec_angle_rad;    /* 当前电角度 [0, 2*pi) (rad) */
    volatile float enc_speed_raw_rpm;     /* 1 kHz 未滤波原始转速 (rpm) */
    volatile float enc_speed_rpm;         /* 1 kHz 低通滤波后转速 (rpm) */
    volatile float iq_limit_cmd;          /* 旋转模式 Iq 限幅 (A)，默认 BOARD_M42_IQ_LIMIT_A */
    volatile uint8_t accepted_drive_mode; /* RUNNING 期间锁存生效的模式（禁止运行中热切） */

    /* M4.2 电零位自动标定（STATIC_VEC 两侧 ±30° 逼近 0°，封波后 SPI + ABZ 求偏移） */
    volatile uint8_t enc_zero_valid;      /* 当前运行期电零位是否有效（1=允许 CURR_ROT 开波） */
    volatile uint8_t zero_cal_cmd;        /* Live Watch：IDLE 且 pwm_enable_cmd=0 时写 1 启动，写 2 中止（执行后清 0） */
    volatile float zero_cal_vd_cmd;       /* 标定矢量电压 (V)，默认 BOARD_ZCAL_VD_DEFAULT_V，受 BOARD_STATIC_MAX_V 限幅 */
    volatile uint8_t zero_cal_state;      /* 标定阶段 ServoZeroCalState_t：10=DONE，11=FAIL */
    volatile uint8_t zero_cal_err;        /* 失败原因 ServoZeroCalErr_t（0=无） */
    volatile uint16_t zero_cal_offset;    /* 标定结果：乘 DIR 后的电零位偏移 [0, 4095] (格)，回填 BOARD_ENC_ZERO_ABZ */
    volatile uint16_t zero_cal_spi_raw;   /* 标定结果：锁定点 SPI 原始角 (计数)，回填 BOARD_ENC_ZERO_SPI_RAW */
    volatile uint32_t zero_cal_span_spi;  /* 封波快照折算后极差 (SPI 计数)，上限 BOARD_ZCAL_MAX_SAMPLE_SPAN_SPI */
    volatile int16_t zero_cal_travel_neg; /* -30° -> 0° 斜坡位移（乘 DIR，格），理论约 +85 */
    volatile int16_t zero_cal_travel_pos; /* +30° -> 0° 斜坡位移（乘 DIR，格），理论约 -85 */
    volatile int16_t zero_cal_spread_abz; /* 两侧锁定位置差 (格)，反映摩擦滞后 */

    /* M4.3 1 kHz 速度环、20 kHz 再生限流、降采样录波与母线峰值锁存 */
    volatile float speed_ref_rpm_cmd;         /* 目标机械转速 (rpm)，限幅 [-BOARD_M43_SPEED_MAX_RPM, +BOARD_M43_SPEED_MAX_RPM] */
    volatile float speed_kp_cmd;              /* 速度环 Kp (A/(rad/s)) */
    volatile float speed_ki_cmd;              /* 速度环 Ki (A/rad) */
    volatile float speed_accel_cmd;           /* 斜坡加速度 (rpm/s)，限幅 (0, BOARD_M43_ACCEL_MAX_RPM_S] */
    volatile float speed_step_target_rpm;     /* 速度阶跃测试目标转速 (rpm) */
    volatile uint8_t speed_step_trigger_cmd;  /* Live Watch 置 1：Arm 降采样录波并在第 32 帧后触发速度阶跃 */
    volatile uint16_t scope_decim_cmd;        /* 速度模式录波降采样因子（20/40/80/200，默认 20） */
    volatile uint8_t vbus_peak_clear_cmd;     /* Live Watch 置 1：请求 20 kHz ISR 单写者清零 vbus_peak_v */
    volatile float speed_ramp_rpm;            /* 斜坡限幅后的当前参考转速 (rpm) */
    volatile float speed_iq_req;              /* 1 kHz 速度 PI 限幅前试算期望 Iq (A) */
    volatile float speed_iq_eff;              /* 1 kHz 速度 PI 围栏内发布输出 Iq (A) */
    volatile float iq_ref_applied;            /* 20 kHz 最终经再生围栏夹紧送入电流环的 Iq (A) */
    volatile uint8_t speed_pi_sat;            /* 最近一拍速度 PI 是否触发非对称饱和 (1/0) */
    volatile uint8_t regen_active;            /* 再生限流母线高压滞回锁存态 (1/0) */
    volatile uint8_t regen_clamped;           /* 最近一拍 20 kHz 是否实际因再生围栏压紧指令 (1/0) */
    volatile int8_t regen_dir_state;          /* 再生方向可信度：+1 正转，-1 反转，0 不可信(高压时双封[0,0]) */
    volatile float vbus_peak_v;               /* 20 kHz 单写者锁存历史最高母线电压 (V) */
    volatile uint32_t speed_step_consume_seq; /* 速度阶跃首次被 1 kHz 慢环消费的真实 ISR 拍号 */
    volatile uint32_t speed_step_ccr_seq;     /* 速度阶跃新电流指令首次实际送入 CCR 的真实 ISR 拍号 */
    volatile int64_t enc_total_counts; /* 实测多圈位置，格 */
    volatile int64_t pos_ref_counts;   /* 轨迹参考整数部分，格 */
    volatile bool pos_continuity_lost; /* 多圈连续性已失 */
    volatile bool feedback_fresh;      /* 采样与测速时基均有效 */
    volatile bool can_session_active;  /* 运动超时停稳后仍监视联机会话 */
    volatile bool has_valid_seq;       /* 本代已接收合法位置目标 */
} ServoTelemetry_t;

extern ServoTelemetry_t g_servo;

/**
 * @brief  在安全封波空闲态切换伺服驱动模式（仅主循环调用）
 * @note   切换到 SERVO_MODE_POSITION 时要求电零位有效、多圈连续性未丢失，并按需执行 15 ms 静止种子。
 * @param  mode  目标驱动模式枚举（VF / STATIC_VEC / CURR_LOCK / CURR_ROT / SPEED / POSITION）
 * @return true 表示切换成功；false 表示当前非空闲、存在本地占用/故障、零位无效或冷启动种子失败
 */
bool Servo_App_SetMode(ServoDriveMode_t mode);

/**
 * @brief  远程使能位置闭环控制并开启联机会话看门狗（仅主循环调用）
 * @note   须先通过 Servo_App_SetMode(SERVO_MODE_POSITION) 完成封波选模与冷启动播种。
 * @return true 表示通过全部预检并成功置 MOE=1 进入 RUNNING；false 表示前置门禁或开波失败
 */
bool Servo_App_EnablePosition(void);

/**
 * @brief  向位置闭环双缓冲发布新的绝对位置目标（仅主循环在 CAN 解码校验后调用）
 * @note   拒绝重复或乱序滚码（回绕差需在 1..127），接收成功后同步刷新位置指令与总线通信时基。
 * @param  seq              上层位置指令单调滚码（8 位回绕）
 * @param  target_counts    与编码器同基准的绝对多圈目标位置，单位：格
 * @param  max_speed_rad_s  指令限速，单位：rad/s（须 >= 0，0 表示沿用本机默认限速）
 * @return true 表示目标已原子提交至活动槽；false 表示非位置运行态、参数非法、滚码过时或触发故障
 */
bool Servo_App_SetPositionTarget(uint8_t seq, int64_t target_counts, float max_speed_rad_s);

/**
 * @brief  收到合法心跳或本机管理帧时刷新总线会话通信时基（仅主循环调用，先检既有超时再续期）
 */
void Servo_App_OnBusRx(void);

/**
 * @brief  显式禁能伺服出力、终止联机会话并安全封波（同时中止进行中的电零位标定）
 */
void Servo_App_Disable(void);

/**
 * @brief  触发受控快停：速度/位置模式转入 QUICK_STOP 制动并保持会话监视，其余模式直接安全封波
 */
void Servo_App_QuickStop(void);

/**
 * @brief  锁存指定故障位、置位复位交接标志并同步故障遥测镜像（总线或本地安全事件调用）
 * @param  fault_bit  要锁存的 SERVO_FAULT_* 故障位（SERVO_FAULT_NONE 直接忽略）
 */
void Servo_App_LatchFault(uint32_t fault_bit);

/**
 * @brief  校验可复位故障条件与母线/电流/转速安全窗后原子清除故障并退回封波 IDLE（仅主循环调用）
 * @note   硬故障与不可复位故障一律拒绝；要求故障后连续安全母线窗达标且无待处理 CAN 安全事件。
 * @param  bus_off       当前 CAN 总线是否仍处于 Bus-Off 离线状态
 * @param  estop_active  当前急停条件是否仍处于激活状态
 * @return true 表示故障已清除并退回安全封波 IDLE；false 表示条件不满足或期间发生新故障
 */
bool Servo_App_ResetFault(bool bus_off, bool estop_active);

/**
 * @brief  上电初始化伺服应用层、模拟前端、1024 帧电流零偏校准、硬件过流与 CAN 外设（主函数调用一次）
 * @note   校准与母线预检通过后默认进入封波 IDLE，等待显式开波命令；任一环节异常自动锁存故障。
 */
void Servo_App_Init(void);

/**
 * @brief  主循环非阻塞轮询：执行 DWT 停摆监控、CAN 安全与通信、1 ms 慢环、零位标定、开封波及 CSV 导出
 */
void Servo_App_Poll(void);

/**
 * @brief  20 kHz ADC 注入转换完成硬实时中断回调：执行电流采样、编码器更新、FOC 闭环、1 kHz 慢环与录波
 * @note   严格遵守 TRGO2 -> 写完 3 路 CCR 硬实时预算，严禁阻塞、动态分配或调用双精度数学库。
 */
void Servo_App_OnAdcIrq(void);

/**
 * @brief  优先级 0 TIM1 硬件过流 Break 中断回调：立即硬件封波、锁存 SERVO_FAULT_OCP_HW 并递增故障代际
 * @note   遵守单写者边界，绝不抢写双缓冲快照、PI 或扫频状态，仅置位复位交接请求由主循环清理。
 */
void Servo_App_OnBreakIrq(void);

#endif /* SERVO_APP_H */
