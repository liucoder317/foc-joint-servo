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
#define BOARD_STATIC_MAX_V (0.6f)        /* 门禁1 静态固定矢量测试电压硬上限(V) */
#define BOARD_SCOPE_FRAMES (256U)        /* 256 帧 @20 khz = 12.8ms*/

/* 锁轴电流环实测辨识默认参数（500 Hz 带宽：实测 L_eff ≈ 350 uH, R_eff = 0.317 Ohm）与调试安全限幅 */
#define BOARD_CURR_KP_DEFAULT (1.15f)         /* 实板积分辨识 L_eff ≈ 350 uH -> Kp ≈ 1.15 V/A */
#define BOARD_CURR_KI_DEFAULT (996.0f)        /* 实板 8 点双极性 I-V 拟合 R_eff = 0.317 Ohm -> Ki = R_eff * 2*pi*500 ≈ 996 V/(A*s) */
#define BOARD_CURR_V_DEBUG_DEFAULT_V (2.0f)   /* 独立低电压调试上限默认 2.0 V（远低于 11.09 V） */
#define BOARD_CURR_V_DEBUG_MAX_V (11.1f)      /* 调试上限硬封顶，再与本拍 SVPWM 调制圆取小 */
#define BOARD_STEP_PRE_FRAMES (32U)           /* 阶跃前导稳态帧数（32 帧 = 1.6 ms，后 224 帧阶跃） */

/* 死区电压前馈补偿参数（单相桥臂等效死区压降 V_leg = 0.75 * V_dead_d） */
#define BOARD_DEADTIME_V_DEFAULT (0.22f)      /* 8 点双极性 I-V 实测 V_dead_d = 0.2915 V -> V_leg = 0.2186 V ≈ 0.22 V */
#define BOARD_DEADTIME_V_MAX (0.50f)          /* 单相桥臂死区补偿电压硬上限 (V) */
#define BOARD_DEADTIME_I_THRESH_A (0.08f)     /* 过零线性斜坡阈值 (A)，高于空载约 ±0.05 A 采样噪声 */

/* 电流环片内扫频 FRA 参数（0.60 A ± 0.35 A = [0.25, 0.95] A 单极性小信号，避开过零死区非线性） */
#define BOARD_FRA_BIAS_A (0.60f)
#define BOARD_FRA_AMP_A (0.35f)
#define BOARD_FRA_SETTLE_S (0.020f)           /* 每频点预热约 20 ms（自动对齐整周期） */
#define BOARD_FRA_MEAS_S (0.040f)             /* 每频点积分约 40 ms（自动对齐整周期） */

/* 中断抢占优先级分级（NVIC_PRIORITYGROUP_4，数值越小优先级越高） */
#define BOARD_IRQ_PRIO_BREAK (0U) /* TIM1 硬件过流 Break：最高优先级，永不被 BASEPRI 常规临界区屏蔽 */
#define BOARD_IRQ_PRIO_FAST (1U)  /* 20 kHz ADC 注入快环，同时作为 BASEPRI 常规临界区屏蔽门槛 */

/* 主栈启动染色魔数与运行期高水位告警红线（2048 B 主栈，< 60% 即 < 1228 B） */
#define BOARD_STACK_PAINT_PATTERN (0xA5A5A5A5UL)
#define BOARD_STACK_WARN_PCT (60.0f)

/* M4.1 编码器硬件常数（方向与分辨率已实测；丝印与两帧 CRC 排除支持 KTH7823-N，多角度复验待 M4.2 前补测） */
#define BOARD_ENC_CPR (4096)              /* TIM4 4 倍频每机械圈计数（ARR = 0xFFFF = 16 圈） */
#define BOARD_ENC_POLE_PAIRS (4U)         /* 42EM64 PMSM 极对数 */
#define BOARD_ENC_SPI_TO_ABZ_SIGN (1)     /* 实测 dSPI/dABZ = 15037/940 = 15.997，SPI 与 ABZ 同向 */
#define BOARD_ENC_ABZ_DIR (1)             /* 低压 VF +12.57 rad/s 正转时 TIM4->CNT 严格递增 */

#endif /* BOARD_CFG_H */
