#ifndef BOARD_CFG_H
#define BOARD_CFG_H

/* ADC 与板级模拟前端参数 */
#define BOARD_ADC_VREF_V (3.3f)
#define BOARD_ADC_FULL_SCALE (4096.0f) /* 统一使用标准 12-bit 满量程 4096 */
#define BOARD_SHUNT_OHM (0.005f)
#define BOARD_OPAMP_GAIN (11.0f / 1.5f)
#define BOARD_I_PER_LSB (BOARD_ADC_VREF_V / (BOARD_ADC_FULL_SCALE * BOARD_SHUNT_OHM * BOARD_OPAMP_GAIN))

#define BOARD_VBUS_DIV_RATIO (26.0f) /* (75 kOhm + 3 kOhm) / 3 kOhm，已结合原理图与万用表核实 */
#define BOARD_VBUS_PER_LSB ((BOARD_ADC_VREF_V / BOARD_ADC_FULL_SCALE) * BOARD_VBUS_DIV_RATIO)

/* PWM 参数（20 kHz Center-Aligned 1 @ 170 MHz） */
#define BOARD_PWM_ARR (4250U)
#define BOARD_PWM_FREQ_HZ (20000.0f)
#define BOARD_PWM_TS_S (1.0f / BOARD_PWM_FREQ_HZ) /* 50 us */

/* M2.4 VF 开环默认参数（42EM64 相电阻约 0.23 Ohm，0.4 V 堵转电流约 1.7 A） */
#define BOARD_VF_DEFAULT_VQ_V (0.0f)
#define BOARD_VF_MAX_VQ_V (1.0f)
#define BOARD_VF_DEFAULT_OMEGA_E (12.5663706f) /* 2*pi*2 rad/s，电频率 2 Hz */

/* 上电零偏校准参数 */
#define BOARD_CALIB_SAMPLES (1024U)
#define BOARD_CALIB_TIMEOUT_MS (200U)
#define BOARD_CALIB_MIN_LSB (1800.0f)
#define BOARD_CALIB_MAX_LSB (2300.0f)

/* 保护阈值与消抖 */
#define BOARD_VBUS_OVP_V (32.0f)
#define BOARD_VBUS_UVP_V (18.0f)
#define BOARD_VBUS_FAULT_CNT (5U)
#define BOARD_OCP_HW_A (6.0f) /* W 相 COMP1 + DAC3 硬件过流阈值 */
#define BOARD_OCP_SW_A (3.0f) /* M2.4 首次转动采用三相双向 3 A 软件过流阈值 */
#define BOARD_OCP_SW_CNT (2U) /* 连续 2 帧 = 100 us */

/* 心跳灯周期 */
#define BOARD_LED_BLINK_MS (500U)

/* M3.0 电流极性，调制边界与录波参数 */
#define BOARD_I_SIGN (-1.0f)             /* M3.0 门禁1 实测实锤硬件低桥正增益采样与 FOC 约定反号 */
#define BOARD_TIM1_CLK_HZ (170000000.0f) /* TIM1 计数器时钟频率 */
#define BOARD_PWM_D_MAX (0.90f)          /* 候选调制上限：峰前/峰后各 2.5us 低桥窗口 */
#define BOARD_I_CMD_MAX_A (2.2f)         /*统一电流指令上限（低于3.0A 软过流）*/
#define BOARD_STATIC_MAX_V (0.9f)        /* 静态固定矢量电压硬上限(V)；扣 0.29 V 死区后堵转约 1.9 A，低于 3 A 软过流 */
#define BOARD_SCOPE_FRAMES (256U)        /* 256 帧 @20 khz = 12.8ms*/

/* 锁轴电流环实测辨识默认参数（500 Hz 带宽：实测 L_eff ≈ 350 uH, R_eff = 0.317 Ohm）与调试安全限幅 */
#define BOARD_CURR_KP_DEFAULT (1.15f)       /* 实板积分辨识 L_eff ≈ 350 uH -> Kp ≈ 1.15 V/A */
#define BOARD_CURR_KI_DEFAULT (996.0f)      /* 实板 8 点双极性 I-V 拟合 R_eff = 0.317 Ohm -> Ki = R_eff * 2*pi*500 ≈ 996 V/(A*s) */
#define BOARD_CURR_V_DEBUG_DEFAULT_V (6.0f) /* 旋转态默认电压上限 6.0 V（M4.3 500 rpm 实测基线，远低于 11.09 V） */
#define BOARD_CURR_V_DEBUG_MAX_V (11.1f)    /* 调试上限硬封顶，再与本拍 SVPWM 调制圆取小 */
#define BOARD_STEP_PRE_FRAMES (32U)         /* 阶跃前导稳态帧数（32 帧 = 1.6 ms，后 224 帧阶跃） */

/* 死区电压前馈补偿参数（单相桥臂等效死区压降 V_leg = 0.75 * V_dead_d） */
#define BOARD_DEADTIME_V_DEFAULT (0.22f)  /* 8 点双极性 I-V 实测 V_dead_d = 0.2915 V -> V_leg = 0.2186 V ≈ 0.22 V */
#define BOARD_DEADTIME_V_MAX (0.50f)      /* 单相桥臂死区补偿电压硬上限 (V) */
#define BOARD_DEADTIME_I_THRESH_A (0.08f) /* 过零线性斜坡阈值 (A)，高于空载约 ±0.05 A 采样噪声 */

/* 电流环片内扫频 FRA 参数（0.60 A ± 0.35 A = [0.25, 0.95] A 单极性小信号，避开过零死区非线性） */
#define BOARD_FRA_BIAS_A (0.60f)
#define BOARD_FRA_AMP_A (0.35f)
#define BOARD_FRA_SETTLE_S (0.020f) /* 每频点预热约 20 ms（自动对齐整周期） */
#define BOARD_FRA_MEAS_S (0.040f)   /* 每频点积分约 40 ms（自动对齐整周期） */

/* 中断抢占优先级分级（NVIC_PRIORITYGROUP_4，数值越小优先级越高） */
#define BOARD_IRQ_PRIO_BREAK (0U) /* TIM1 硬件过流 Break：最高优先级，永不被 BASEPRI 常规临界区屏蔽 */
#define BOARD_IRQ_PRIO_FAST (1U)  /* 20 kHz ADC 注入快环，同时作为 BASEPRI 常规临界区屏蔽门槛 */
#define BOARD_IRQ_PRIO_CAN (3U)   /* FDCAN1 接收与错误事件，可被快环和 Break 抢占 */

/* 主栈启动染色魔数与运行期高水位告警红线（2048 B 主栈，< 60% 即 < 1228 B） */
#define BOARD_STACK_PAINT_PATTERN (0xA5A5A5A5UL)
#define BOARD_STACK_WARN_PCT (60.0f)

/* M4.1 编码器硬件常数（方向与分辨率已实测；丝印与两帧 CRC 排除支持 KTH7823-N，多角度复验待 M4.2 前补测） */
#define BOARD_ENC_CPR (4096)          /* TIM4 4 倍频每机械圈计数（ARR = 0xFFFF = 16 圈） */
#define BOARD_ENC_POLE_PAIRS (4U)     /* 42EM64 PMSM 极对数 */
#define BOARD_ENC_SPI_TO_ABZ_SIGN (1) /* 实测 dSPI/dABZ = 15037/940 = 15.997，SPI 与 ABZ 同向 */
#define BOARD_ENC_ABZ_DIR (1)         /* 低压 VF +12.57 rad/s 正转时 TIM4->CNT 严格递增 */

/* M4.2 编码器冷启动种子、电零位与保护门槛（零位常数上板标定后回填） */
#define BOARD_ENC_SPI_MODULUS (65536UL)   /* KTH7823-N 16 位纯角满量程 */
#define BOARD_ENC_SPI_TO_ABZ_DIV (16U)    /* SPI 与 ABZ 分辨率换算比 65536 / 4096 */
#define BOARD_ENC_ZERO_SPI_RAW (9872U)    /* 等效 16 位 SPI 记录值 = 617 * 16 (0x2690，不参与运行期冷启动种子，非原始 SPI 样本均值) */
#define BOARD_ENC_ZERO_ABZ (617)          /* 4 个采样零位整数折回均值 [0, 4095]（按整数 ABZ 计最大绝对残差 5 格 = 1.758° 电角） */
#define BOARD_ENC_ZERO_VALID (1U)         /* 1=仅限当前已标定电机与编码器配对；更换电机或挪动编码器后须重新标定 */
#define BOARD_ENC_CYCLES_PER_MS (170000UL)/* 170 MHz SYSCLK 下每毫秒 DWT 周期数（5.88 ns 分辨率） */
#define BOARD_ENC_SEED_TIMEOUT_MS (40U)   /* 15 ms 静止窗冷启动总耗时硬上限 (ms) */
#define BOARD_ENC_SEED_SAMPLES (16U)      /* 1 ms 间隔采 16 帧 = 15 ms 静止窗 */
#define BOARD_ENC_SEED_MAX_SPAN_ABZ (8U)  /* 静止窗允许极差 <= 8 ABZ 计数 (<= 128 SPI 计数) */
#define BOARD_ENC_SEED_FINAL_ERR_ABZ (4U) /* 最终基准帧相对均值偏差 <= 4 ABZ 计数 (<= 64 SPI 计数) */
#define BOARD_ENC_MAX_STEP_RAW (64U)      /* 20 kHz 单拍跳变红线：> 64 格拒收并立即封波 */
#define BOARD_ENC_SPEED_LPF_ALPHA (0.20f) /* 1 kHz 一阶低通系数（fc = 35.66 Hz，直流群延迟 4.0 ms） */
#define BOARD_M42_IQ_LIMIT_A (0.8f)       /* M4.2 低速旋转阶段默认 Iq 限幅 (A) */
#define BOARD_ENC_STALL_MIN_I_A (0.45f)   /* 高转矩-零速冻结电流下限：max(0.45, 0.60 * iq_limit) */
#define BOARD_ENC_STALL_RATIO (0.60f)
#define BOARD_ENC_FREEZE_RPM (20.0f)      /* 高转矩-零速冻结转速门限 (rpm) */
#define BOARD_ENC_FREEZE_MS (200U)        /* 高转矩-零速冻结持续时间 (ms) */
#define BOARD_M42_OVERSPEED_RPM (1500.0f) /* M4.2 超速保护线 (rpm，M4.3 放宽至 3000 rpm) */
#define BOARD_ENC_OVERSPEED_TICKS (3U)    /* 1 kHz 测速连续超限拍数（3 ms）触发封波 */

/* M4.2 电零位自动标定：STATIC_VEC 开环矢量先后从 -30° / +30° 电角斜坡逼近 0°，
 * 两侧锁定位置取中点抵消摩擦滞后；封波静置后读 SPI 绝对角并用 ABZ 增量折算回锁定点 */
#define BOARD_ZCAL_VD_DEFAULT_V (0.90f)      /* 默认标定矢量电压 (V)，运行时再受 BOARD_STATIC_MAX_V 限幅；0.5/0.6 V 实测摩擦滞后过大 */
#define BOARD_ZCAL_SIDE_RAD (0.52359878f)    /* 两侧预置电角 30° (rad) */
#define BOARD_ZCAL_START_TIMEOUT_MS (50U)    /* 置开波请求后等待进入 RUNNING 的上限 (ms) */
#define BOARD_ZCAL_PREPOS_MS (400U)          /* 每侧预置角静置时间 (ms) */
#define BOARD_ZCAL_RAMP_MS (400U)            /* 每侧 30° -> 0° 斜坡时间 (ms) */
#define BOARD_ZCAL_HOLD_MS (500U)            /* 每侧 0° 保持时间 (ms) */
#define BOARD_ZCAL_SETTLE_WIN_MS (100U)      /* 保持段末尾静止判定窗 (ms) */
#define BOARD_ZCAL_SETTLE_ABZ (2)            /* 静止判定窗内允许 ABZ 变化 (格) */
#define BOARD_ZCAL_TRAVEL_MIN_ABZ (35)       /* 斜坡段转子位移下限 (格)；理论 30°/4 对极 = 85.3 格，有摩擦时约 85 - spread */
#define BOARD_ZCAL_TRAVEL_MAX_ABZ (120)      /* 斜坡段转子位移上限 (格) */
#define BOARD_ZCAL_MAX_SPREAD_ABZ (32)       /* 两侧锁定位置差上限 (格)，32 格 = 2.8° 机械 = 11.3° 电角，由中点抵消 */
#define BOARD_ZCAL_RELEASE_MS (150U)         /* 封波后转子静置时间 (ms) */
#define BOARD_ZCAL_SAMPLES (16U)             /* 封波后 SPI + ABZ 快照帧数 */
#define BOARD_ZCAL_SAMPLE_GAP_MS (2U)        /* 快照间隔 (ms) */
#define BOARD_ZCAL_MAX_SAMPLE_SPAN_SPI (64U) /* 折算到锁定点后的快照极差上限 (SPI 计数，= 4 ABZ 格) */


/* M4.3 软 M/T、净位移堵转、速度环与 27/26 V 提前再生限流参数 */
#define BOARD_ENC_MT_TIMEOUT_TICKS (1000U)        /* 20 kHz 下精确 50 ms 无脉冲断档重锚 */
#define BOARD_ENC_MT_MAX_DT_TICKS (4U)            /* 单次最大允许跨拍 4 (200 us) */
#define BOARD_M43_REGEN_DIR_STALE_TICKS (6U)      /* 静默 6 拍 1/T 上界 48.83 rpm < 50 rpm，立即撤信 */
#define BOARD_ENC_FREEZE_TICKS (4000U)            /* 固定 200 ms 堵转窗 = 4000 个 20 kHz 快环拍 */
#define BOARD_ENC_FREEZE_MIN_COUNTS (273U)        /* 20 rpm * 0.2 s * 4096 / 60 = 273 格 */
#define BOARD_ENC_FREEZE_MAX_LOW_WINS (10U)       /* 单 4000 拍窗内最多累计容忍 10 个低实测电流慢窗 */
#define BOARD_M43_SPEED_MAX_RPM (2000.0f)         /* 速度指令软限幅 (rpm) */
#define BOARD_M43_OVERSPEED_RPM (3000.0f)         /* 速度模式超速红线 (rpm) */
#define BOARD_M43_IQ_LIMIT_A (1.5f)               /* 速度模式默认及硬限幅 Iq (A，再与 BOARD_I_CMD_MAX_A 取小) */
#define BOARD_M43_SPEED_KP_DEFAULT (0.025f)       /* 速度环台架整定比例增益 A/(rad/s) */
#define BOARD_M43_SPEED_KI_DEFAULT (0.90f)        /* 速度环台架整定积分增益 A/rad */
#define BOARD_M43_ACCEL_DEFAULT_RPM_S (2000.0f)   /* 默认斜坡加速度 (rpm/s) */
#define BOARD_M43_ACCEL_MAX_RPM_S (5000.0f)       /* 最大允许斜坡加速度 (rpm/s) */
#define BOARD_M43_REGEN_ENTER_V (27.0f)           /* 提前介入再生限流母线电压 (V，29.0 V 留作验收线) */
#define BOARD_M43_REGEN_EXIT_V (26.0f)            /* 退出再生限流母线电压 (V) */
#define BOARD_M43_REGEN_DEADBAND_RPM (50.0f)      /* 再生方向有效转速门限 (rpm) */
#define BOARD_M43_CURR_ROT_RECOVER_A_S (20.0f)    /* CURR_ROT 再生解限后 Iq 平滑恢复斜率 (A/s，防止一步回跳) */
#define BOARD_PWM_PERIOD_CYCLES (8500UL)          /* 20 kHz 单拍 DWT 周期数 (50 us @ 170 MHz) */
#define BOARD_IRQ_SHORT_GAP_MIN_CYCLES (12750UL)  /* 1.5 拍 DWT 间隔 (75 us)，短缺拍 1~3 拍识别门槛 */
#define BOARD_IRQ_MAX_GAP_CYCLES (38250UL)        /* DWT 间隔 >= 4.5 拍 (225 us @ 170 MHz) 即整 IRQ 缺失 */
/* 位置外环复用速度环硬上限，毫秒门限已预留 1 ms 时基量化余量。 */
#define BOARD_POS_KP (18.0f)                         /* 位置比例增益，1/s */
#ifndef BOARD_CAL_SCAN_ENABLED
#define BOARD_CAL_SCAN_ENABLED 0 /* 0=运行态裁剪离线标定扫描与分箱录波；1=bench_cal 完整标定档 */
#endif
#ifndef BOARD_SWING_GAP_DIAG
#define BOARD_SWING_GAP_DIAG 0 /* 1=摆臂 GAP 对账与 Watch 现场；封板置 0 编译移除 */
#endif
#ifndef BOARD_SLOW_PROF
#define BOARD_SLOW_PROF 0 /* 仅剖析摆臂有效拟合拍；置 0 时移除打点、读口和 Watch 快照 */
#endif
#if !BOARD_CAL_SCAN_ENABLED && (BOARD_SWING_GAP_DIAG || BOARD_SLOW_PROF)
#error "BOARD_SWING_GAP_DIAG and BOARD_SLOW_PROF require BOARD_CAL_SCAN_ENABLED=1"
#endif
#define BOARD_SWING_POS_KP (26.0f)                   /* 摆臂扫描位置比例增益，1/s */
#define BOARD_SWING_SPEED_KP (0.29f)                 /* 巡航速度比例增益，A/(rad/s) */
#define BOARD_SWING_SPEED_KI (15.0f)                 /* 实际位移误差积分增益，A/rad */
#define BOARD_SWING_ACCEL_RAD_S2 (2.90f)             /* 仅摆臂开波锁存，rad/s² */
#define BOARD_SWING_HOLD_POS_KP (6.0f)               /* 摆臂终点停稳位置比例增益，1/s */
#define BOARD_SWING_HOLD_SPEED_KP (0.08f)            /* 摆臂终点停稳测速比例增益，A/(rad/s) */
#define BOARD_SWING_HOLD_SPEED_KI (1.0f)             /* 摆臂终点停稳测速积分增益，A/rad */
#define BOARD_POS_DEFAULT_RPM (600.0f)               /* 默认速度上限，rpm */
#define BOARD_POS_ACCEL_RPM_S (2000.0f)              /* 默认加减速度，rpm/s */
#define BOARD_POS_CMD_TIMEOUT_MS (51U)               /* 目标失效时间，ms */
#define BOARD_POS_BUS_TIMEOUT_MS (301U)              /* 联机会话看门狗，ms */
#define BOARD_QSTOP_DECEL_RPM_S BOARD_M43_ACCEL_MAX_RPM_S /* 快停减速度，rpm/s */
#define BOARD_QSTOP_STILL_RPM (5.0f)                 /* 停稳速度上界，rpm */
#define BOARD_QSTOP_STILL_MS (51U)                   /* 连续停稳窗口，ms */
#define BOARD_QSTOP_TIMEOUT_MS (501U)                /* 快停兜底时限，ms */
#define BOARD_RESET_VBUS_MIN_V (19.0f)               /* 复位母线下界，V */
#define BOARD_RESET_VBUS_MAX_V (31.0f)               /* 复位母线上界，V */
#define BOARD_RESET_VBUS_TICKS (5U)                  /* 连续合格慢环拍数 */
#define BOARD_RESET_CURRENT_A (0.5f)                 /* 复位相电流幅值上界，A */
#define BOARD_RESET_SPEED_RPM (20.0f)                /* 复位转速幅值上界，rpm */
#endif                                    /* BOARD_CFG_H */
