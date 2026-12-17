#ifndef SERVO_APP_H
#define SERVO_APP_H

#include "servo_scope.h"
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
    SERVO_MODE_POSITION    /* 1 kHz 位置轨迹与比例外环 */
} ServoDriveMode_t;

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

/* 仅主循环调用。切换到位置模式时在封波态按需完成静止种子，随后才能使能。 */
bool Servo_App_SetMode(ServoDriveMode_t mode);
bool Servo_App_EnablePosition(void);
/* 上层已校验帧格式与范围，传入滚码、绝对位置（格）、限速（rad/s，0 为默认）。 */
bool Servo_App_SetPositionTarget(uint8_t seq, int64_t target_counts, float max_speed_rad_s);
void Servo_App_OnBusRx(void); /* 合法心跳或本机管理帧，仅刷新总线时基 */
void Servo_App_Disable(void); /* 显式禁能并结束会话 */
void Servo_App_QuickStop(void); /* 位置模式受控快停，保持会话监视 */
void Servo_App_LatchFault(uint32_t fault_bit); /* 总线安全事件对应的本机故障位 */
bool Servo_App_ResetFault(bool bus_off, bool estop_active); /* 当前离线、急停状态，成功仅退回封波待机 */

void Servo_App_Init(void);
void Servo_App_Poll(void);
void Servo_App_OnAdcIrq(void);
void Servo_App_OnBreakIrq(void);

#endif /* SERVO_APP_H */
