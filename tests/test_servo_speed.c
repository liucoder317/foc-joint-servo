#include "test_servo_fixture.h"

/* M4.3 Stage C T3 反例（S5/P1-3）：降采样合法值、帧间单拍 30.5 V 尖峰、D=200 STEP_APPLIED 跨窗锁存与全空窗 NAN */
static void test_scope_m43_decimation_aggregation_gap_and_step_event(void)
{
    MockBsp_Reset();
    Servo_Scope_Init();

    /* 1. 非法 decim 必须拒收 */
    ASSERT_TRUE(!Servo_Scope_ArmWithDecim(0U, true));
    ASSERT_TRUE(!Servo_Scope_ArmWithDecim(10U, true));
    ASSERT_TRUE(!Servo_Scope_ArmWithDecim(100U, true));
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE);

    /* 2. D=200：第 0 帧单点直录，第 1 窗（200 拍）第 15 拍注入 30.5 V + STEP_APPLIED + REGEN_CLAMP，
          第 2 窗全空（200 拍均 sample_valid=false），其余填满 256 帧后导出核验 CSV */
    ASSERT_TRUE(Servo_Scope_ArmWithDecim(200U, true));
    ASSERT_TRUE(Servo_Scope_GetDecim() == 200U);
    ASSERT_TRUE(Servo_Scope_IsSpeedMode());
    ASSERT_TRUE(!Servo_Scope_ArmWithDecim(20U, true)); /* 录波期间禁止重臂 */

    uint32_t seq = 1000U;
    ServoScopeFrame_t s;
    memset(&s, 0, sizeof(s));
    s.seq = seq++;
    s.id_ref = 300.0f;
    s.id_meas = 299.5f;
    s.vbus = 24.0f;
    s.timing_ticks = 1900U;
    s.flags = SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED;
    Servo_Scope_CaptureSampleFromIsr(&s, true); /* 第 0 帧 */
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_RECORDING);

    /* 第 1 窗（200 拍）：第 15 拍尖峰 30.5 V + STEP_APPLIED + REGEN_CLAMP + timing=2350，其余恢复 24.0 V */
    for (uint32_t k = 1U; k <= 200U; k++)
    {
        memset(&s, 0, sizeof(s));
        s.seq = seq++;
        s.id_ref = 400.0f;
        s.id_meas = 380.0f;
        s.iq_meas = 0.5f;
        s.vd_req = 0.6f;
        s.vd_eff = 0.5f;
        s.vbus = (k == 15U) ? 30.5f : 24.0f;
        s.timing_ticks = (k == 15U) ? 2350U : 1950U;
        s.flags = SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED;
        if (k == 15U)
        {
            s.flags |= SERVO_SCOPE_FLAG_STEP_APPLIED | SERVO_SCOPE_FLAG_REGEN_CLAMP;
        }
        Servo_Scope_CaptureSampleFromIsr(&s, true);
    }

    /* 第 2 窗（200 拍全无效）：不得伪造 0 V，必须标 GAP 且 vbus = nan */
    for (uint32_t k = 1U; k <= 200U; k++)
    {
        memset(&s, 0, sizeof(s));
        s.seq = seq++;
        Servo_Scope_CaptureSampleFromIsr(&s, false);
    }

    /* 补齐剩余 253 帧至 256 帧满 */
    for (uint32_t f = 3U; f < BOARD_SCOPE_FRAMES; f++)
    {
        for (uint32_t k = 1U; k <= 200U; k++)
        {
            memset(&s, 0, sizeof(s));
            s.seq = seq++;
            s.id_ref = 400.0f;
            s.id_meas = 400.0f;
            s.vbus = 24.1f;
            s.timing_ticks = 2000U;
            s.flags = SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED;
            Servo_Scope_CaptureSampleFromIsr(&s, true);
        }
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);

    /* 安全态（MOE=0）导出 CSV，核对第 1 帧包含 30.50、2350 与 STEP_APPLIED/REGEN_CLAMP/SPEED_MODE，第 2 帧含 GAP */
    g_mock_bsp.moe_enabled = false;
    ASSERT_TRUE(Servo_Scope_StartExport());
    ASSERT_TRUE(!Servo_Scope_ArmWithDecim(1U, false)); /* 导出期间禁止重臂 */
    bool finished = false;
    while (!finished)
    {
        ASSERT_TRUE(Servo_Scope_PollExport(&finished));
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "1200,400.0000,380.0000,0.5000,0.6000,0.5000,30.50,2350,") != NULL);
    /* 验证第 1 帧 flags = TIMING_VALID(1) | MOE(2) | SPEED_MODE(16) | REGEN_CLAMP(32) | STEP_APPLIED(128) = 179 */
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, ",30.50,2350,179\r\n") != NULL);
    /* 验证第 2 帧 seq=1400 为空窗（flags = SPEED_MODE(16) | GAP(64) = 80，不含 0.00 V 伪造值） */
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "1400,0.0000,0.0000,0.0000,0.0000,0.0000,") != NULL);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, ",0,80\r\n") != NULL);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "1400,0.0000,0.0000,0.0000,0.0000,0.0000,0.00,") == NULL);
}

/* M4.3 Stage C T4 反例 1（P0-1/S3/S4/P1-1）：热复位滞回带首样锁存、跨使能保持、CURR_ROT 再生双封、末拍解限防回弹与 vbus_peak 清零 */
static void test_app_m43_regen_cross_enable_thermal_reset_and_window_lock(void)
{
    /* 1. 热复位首样 26.5 V（滞回带 26~27 V 内）自动锁存 regen_active=1，降至 26.0 V 自动退出 */
    MockBsp_Reset();
    MockBsp_SetVbusVolts(26.5f);
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_mock_bsp.auto_adc_on_tick = false;
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.regen_active == 1U);
    ASSERT_TRUE(g_servo.vbus_peak_v >= 26.4f);

    MockBsp_SetVbusVolts(26.0f);
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.regen_active == 0U);

    /* 2. CURR_ROT 同样受 27/26 V 再生限流保护，且停机回 IDLE 后在 26.5 V 重使能绝不清零 regen_active */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100 */
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.iq_limit_cmd = 1.2f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    /* 先在 24 V 冲高到 27.2 V 触发锁存 */
    MockBsp_SetVbusVolts(27.2f);
    g_servo.iq_ref_cmd = -0.5f;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.regen_active == 1U);
    /* 静止方向不可信（dir == 0）+ 高压 => 显式双封 [0, 0] */
    ASSERT_TRUE(g_servo.regen_dir_state == 0);
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.0f, 1e-6f);
    ASSERT_TRUE(g_servo.regen_clamped == 1U);

    /* 停机回 IDLE，母线落至 26.5 V（滞回带内），重新使能进入 RUNNING：regen_active 必须保持为 1 */
    MockBsp_SetVbusVolts(26.5f);
    g_mock_bsp.auto_adc_on_tick = true;
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.regen_active == 1U);

    /* vbus_peak_v 单写者锁存最高值 27.2 V；清零指令由 ISR 消费后重锁 26.5 V */
    ASSERT_TRUE(g_servo.vbus_peak_v >= 27.1f);
    g_servo.vbus_peak_clear_cmd = 1U;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_servo.vbus_peak_v, 26.5f, 0.1f);

    /* 3. SERVO_MODE_SPEED 慢窗末拍解除滞回防旧制动回弹（P1-1 核心反例） */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.iq_limit_cmd = 2.0f; /* SPEED 模式须被硬上限 1.5 A 钳位 */
    g_servo.speed_kp_cmd = 0.02f;
    g_servo.speed_ki_cmd = 0.50f;
    g_servo.speed_accel_cmd = 5000.0f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_SPEED);

    /* 先在 24 V 下稳定正转 ~293 rpm（每拍 +1 格）并建立负制动积分（给较低目标 100 rpm 减速） */
    uint16_t raw = g_mock_bsp.enc_abz_cnt;
    g_servo.speed_ref_rpm_cmd = 300.0f;
    Servo_App_Poll();
    for (uint32_t w = 0U; w < 20U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + 1U);
            g_mock_bsp.enc_abz_cnt = raw;
            Servo_App_OnAdcIrq();
        }
    }
    ASSERT_TRUE(g_servo.regen_dir_state == 1);

    /* 切低目标 100 rpm 跑 5 窗产生负制动输出（speed_iq_eff < 0） */
    g_servo.speed_ref_rpm_cmd = 100.0f;
    Servo_App_Poll();
    for (uint32_t w = 0U; w < 5U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + 1U);
            g_mock_bsp.enc_abz_cnt = raw;
            Servo_App_OnAdcIrq();
        }
    }
    ASSERT_TRUE(g_servo.speed_iq_eff < -0.05f);

    /* 新一慢窗：前 19 拍母线飙至 27.3 V（压紧交集 [0, 1.5]），第 20 拍骤降回 25.0 V 退出滞回 */
    for (uint32_t k = 1U; k <= 20U; k++)
    {
        MockBsp_SetVbusVolts((k < 20U) ? 27.3f : 25.0f);
        raw = (uint16_t)(raw + 1U);
        g_mock_bsp.enc_abz_cnt = raw;
        Servo_App_OnAdcIrq();
        /* 包含第 20 拍在内：写 CCR 时绝不能因末拍退出滞回而突然回弹负制动指令 */
        ASSERT_TRUE(g_servo.iq_ref_applied >= 0.0f);
    }
    /* 第 20 拍 1 kHz 速度 PI 用本窗最严交集 [0, 1.5] 结算后，发布的 held eff 须 >= 0（旧负积分已泄放） */
    ASSERT_TRUE(g_servo.speed_iq_eff >= 0.0f);
}

/* M4.3 Stage C T4 反例 2（P0-3/P1-1/P1-3）：连续 4 次 miss 当场封波、DWT 整 IRQ 缺失、Break 抢占发布、速度阶跃与双向互斥 */
static void test_app_m43_miss_4th_fault_dwt_irq_gap_break_gen_and_speed_step(void)
{
    /* 1. 连续第 4 次配对 miss 在 miss 分支当场封波锁 ENC_ERR（不等下次成功采样），且 miss 期间不污染 vbus_peak_v */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    const float peak_before_miss = g_servo.vbus_peak_v;
    MockBsp_SetVbusVolts(31.0f);
    g_mock_bsp.read_injected_ok = false;
    for (uint32_t m = 1U; m <= 3U; m++)
    {
        Servo_App_OnAdcIrq();
        ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
        ASSERT_FLOAT_NEAR(g_servo.vbus_peak_v, peak_before_miss, 1e-4f);
    }
    Servo_App_OnAdcIrq(); /* 第 4 次连续 miss：当场封波 */
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 2. 整 IRQ 缺失硬件 DWT 独立检测（两拍间隔 > 225 us = 38250 cycles 当场封波锁 ADC_ERR） */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    g_mock_bsp.enc_cycles += 8500U; /* 50 us 正常 */
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    g_mock_bsp.enc_cycles += 40000U; /* 235 us > 225 us 整 IRQ 缺失 */
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ADC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 3. Break 抢占 1 kHz 速度 PI 发布临界区：拒绝旧代发布且清零 speed_iq_eff */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.speed_ref_rpm_cmd = 400.0f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    g_servo.speed_ref_rpm_cmd = 400.0f;
    Servo_App_Poll();

    for (uint32_t k = 1U; k <= 19U; k++)
    {
        Servo_App_OnAdcIrq();
    }
    /* 在第 20 拍 1 kHz 速度 PI 算完准备进入 PRIMASK 发布前注入优先级 0 Break */
    g_mock_bsp.inject_break_before_fault_critical = true;
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_OCP_HW);
    ASSERT_FLOAT_NEAR(g_servo.speed_iq_eff, 0.0f, 0.0f);

    /* 4. 速度阶跃同步触发 + D=20 降采样 CSV + 同轮双命令互斥 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.scope_decim_cmd = 20U;
    g_servo.speed_step_target_rpm = 400.0f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    /* 同次 Poll 同时写 speed_step_trigger_cmd 与 scope_cmd 须双向互斥拒收 */
    g_servo.speed_step_trigger_cmd = 1U;
    g_servo.scope_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE);

    /* 单独触发速度阶跃（D=20），跑满 256 帧（第 0 帧 + 255*20 = 5101 拍）并验证事件拍号与 CSV */
    g_servo.speed_step_trigger_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_ARMED);
    for (uint32_t k = 0U; k < 5120U; k++)
    {
        Servo_App_OnAdcIrq();
        if (Servo_Scope_GetState() == SCOPE_FULL)
        {
            break;
        }
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    ASSERT_TRUE(g_servo.speed_step_consume_seq > 0U);
    ASSERT_TRUE(g_servo.speed_step_ccr_seq > g_servo.speed_step_consume_seq);

    /* 封波安全态导出 CSV，核对含 STEP_APPLIED 位（128）且共导出 1 头 + 256 行 */
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    g_servo.scope_cmd = 2U;
    Servo_App_Poll();
    for (uint32_t i = 0U; i < 300U; i++)
    {
        if (Servo_Scope_GetState() != SCOPE_EXPORTING)
        {
            break;
        }
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.scope_export_ok == 1U);
    ASSERT_TRUE(g_mock_bsp.uart_lines == (BOARD_SCOPE_FRAMES + 1U));
}

/* M4.3 Stage C 自查补强反例：IDLE 长断档重同步、总 IRQ 完全停摆 Poll 级 225 us 封波、CURR_ROT 解限平滑恢复、导出失败重试 */
static void test_app_m43_idle_gap_curr_rot_slew_total_irq_hang_and_export_retry(void)
{
    /* 1. 总 IRQ 完全停摆（不再进入 Servo_App_OnAdcIrq，仅硬件 DWT 走过 235 us）：Servo_App_Poll 须当场封波锁 ADC_ERR */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    g_mock_bsp.enc_cycles += 40000U; /* 235 us 无任何 ADC ISR 进入 */
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ADC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 2. IDLE 态连续 10 拍 pair miss 断档后恢复有效采样再开波：不得误报 ENC_ERR 或虚高 11x 转速 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);

    g_mock_bsp.read_injected_ok = false;
    for (uint32_t m = 0U; m < 10U; m++)
    {
        g_mock_bsp.enc_abz_cnt = (uint16_t)(g_mock_bsp.enc_abz_cnt + 1U);
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);

    g_mock_bsp.read_injected_ok = true;
    Servo_App_OnAdcIrq(); /* IDLE 恢复首拍：自动重同步测速基准 */
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);
    g_mock_bsp.auto_adc_on_tick = true;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);

    /* 3. CURR_ROT 再生压紧后 1 kHz 解限：不得一步回跳满额 -1.0 A，须按 20 A/s (1 mA/拍) 平滑恢复 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.iq_limit_cmd = 1.2f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    uint16_t raw = g_mock_bsp.enc_abz_cnt;
    for (uint32_t w = 0U; w < 10U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + 1U);
            g_mock_bsp.enc_abz_cnt = raw;
            Servo_App_OnAdcIrq();
        }
    }
    ASSERT_TRUE(g_servo.regen_dir_state == 1);

    /* 施加 -1.0 A 制动指令 + 27.3 V 高压，窗内被压死在 0.0 A */
    g_servo.iq_ref_cmd = -1.0f;
    Servo_App_Poll();
    MockBsp_SetVbusVolts(27.3f);
    for (uint32_t k = 0U; k < 19U; k++)
    {
        raw = (uint16_t)(raw + 1U);
        g_mock_bsp.enc_abz_cnt = raw;
        Servo_App_OnAdcIrq();
        ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.0f, 1e-6f);
    }
    /* 第 20 拍电压降至 25.0 V 退出滞回：当拍写 CCR 仍锁 0.0 A，1 kHz 结算后下一拍仅斜坡迈出 -0.001 A */
    MockBsp_SetVbusVolts(25.0f);
    raw = (uint16_t)(raw + 1U);
    g_mock_bsp.enc_abz_cnt = raw;
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.0f, 1e-6f);

    raw = (uint16_t)(raw + 1U);
    g_mock_bsp.enc_abz_cnt = raw;
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, -0.001f, 1e-4f);

    /* 4. 录波导出失败重试：UART 失败保留 SCOPE_FULL 与锁定 decim/mode，恢复 UART 后重试导出成功回 IDLE */
    MockBsp_Reset();
    Servo_Scope_Init();
    ASSERT_TRUE(Servo_Scope_ArmWithDecim(20U, true));
    uint32_t seq = 1U;
    ServoScopeFrame_t sf;
    memset(&sf, 0, sizeof(sf));
    sf.vbus = 24.0f;
    sf.timing_ticks = 2000U;
    sf.flags = SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED;
    for (uint32_t i = 0U; i < (1U + (BOARD_SCOPE_FRAMES - 1U) * 20U); i++)
    {
        sf.seq = seq++;
        Servo_Scope_CaptureSampleFromIsr(&sf, true);
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);

    g_mock_bsp.moe_enabled = false;
    g_mock_bsp.uart_ok = false;
    ASSERT_TRUE(!Servo_Scope_StartExport());
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    ASSERT_TRUE(Servo_Scope_GetDecim() == 20U);
    ASSERT_TRUE(Servo_Scope_IsSpeedMode());

    g_mock_bsp.uart_ok = true;
    g_mock_bsp.uart_len = 0U;
    g_mock_bsp.uart_lines = 0U;
    ASSERT_TRUE(Servo_Scope_StartExport());
    bool done = false;
    while (!done)
    {
        ASSERT_TRUE(Servo_Scope_PollExport(&done));
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE);
    ASSERT_TRUE(g_mock_bsp.uart_lines == (BOARD_SCOPE_FRAMES + 1U));
}

/* M4.3 Stage C Gate 2 修复回归：短缺拍测速/GAP、窗内斜坡冻结、CURR_ROT 立即撤扭、IDLE 滑行>64格、4001拍/199ms抖动、跨Poll互斥与超时掩盖 */
static void test_app_m43_gate2_fixes_short_gap_freeze_slew_mutex_and_timing_mask(void)
{
    /* 1. 短缺拍（100 us = 17000 cycles = 2 拍）：1000 rpm 走 7 格不得误算成 2000 rpm，且撤方向信任并标录波 GAP */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.scope_decim_cmd = 20U;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    uint16_t raw = g_mock_bsp.enc_abz_cnt;
    /* 先以约 1025 rpm（每拍约 3.5 格：交替 +3/+4 格）稳定跑 15 窗 */
    for (uint32_t w = 0U; w < 15U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + ((k & 1U) ? 4U : 3U));
            g_mock_bsp.enc_abz_cnt = raw;
            g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
            Servo_App_OnAdcIrq();
        }
    }
    ASSERT_TRUE(g_servo.regen_dir_state == 1);
    ASSERT_TRUE(Servo_Scope_ArmWithDecim(20U, true));
    /* 首拍落第 0 帧 */
    raw = (uint16_t)(raw + 3U);
    g_mock_bsp.enc_abz_cnt = raw;
    g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
    Servo_App_OnAdcIrq();

    /* 注入 1 次 100 us (2 拍) 短缺拍 + 7 格位移（仍为 ~1025 rpm，而非 2050 rpm） */
    raw = (uint16_t)(raw + 7U);
    g_mock_bsp.enc_abz_cnt = raw;
    g_mock_bsp.enc_cycles += (2U * BOARD_PWM_PERIOD_CYCLES);
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.regen_dir_state == 0); /* 短缺拍必须立即撤方向信任 */
    /* 补齐本 1 kHz 窗，验证测速接近 1025 rpm 而非翻倍到 2000 rpm */
    for (uint32_t k = 0U; k < 20U; k++)
    {
        raw = (uint16_t)(raw + ((k & 1U) ? 4U : 3U));
        g_mock_bsp.enc_abz_cnt = raw;
        g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
        Servo_App_OnAdcIrq();
    }
    const float rpm_after_gap = Servo_Enc_GetSpeedRadS() * 9.5492966f;
    ASSERT_TRUE((rpm_after_gap > 850.0f) && (rpm_after_gap < 1250.0f));

    /* 2. 末拍退出滞回时速度斜坡仍按窗内约束冻结（不偷跑） */
    g_servo.speed_ref_rpm_cmd = 1000.0f;
    g_servo.speed_accel_cmd = 5000.0f;
    Servo_App_Poll();
    /* 直接以斜坡首次更新对齐慢环，不能假定前面的缺拍恰好停在窗末。 */
    for (uint32_t k = 0U; (k < 20U) && (g_servo.speed_ramp_rpm == 0.0f); k++)
    {
        raw = (uint16_t)(raw + 3U);
        g_mock_bsp.enc_abz_cnt = raw;
        g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
        Servo_App_OnAdcIrq();
    }
    ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm, 5.0f, 1e-3f);
    for (uint32_t w = 0U; w < 4U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + ((k & 1U) ? 4U : 3U));
            g_mock_bsp.enc_abz_cnt = raw;
            g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
            Servo_App_OnAdcIrq();
        }
    }
    const float ramp_before = g_servo.speed_ramp_rpm;
    ASSERT_TRUE(ramp_before > 10.0f);
    g_servo.speed_ref_rpm_cmd = 0.0f; /* 目标低于当前斜坡：请求减速（需要负转矩，被正向再生围栏禁止） */
    Servo_App_Poll();
    for (uint32_t k = 1U; k <= 20U; k++)
    {
        MockBsp_SetVbusVolts((k < 20U) ? 27.3f : 25.0f);
        raw = (uint16_t)(raw + ((k & 1U) ? 4U : 3U));
        g_mock_bsp.enc_abz_cnt = raw;
        g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.regen_active == 0U);
    ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm, ramp_before, 1e-3f);
    for (uint32_t k = 1U; k <= 20U; k++)
    {
        raw = (uint16_t)(raw + 3U);
        g_mock_bsp.enc_abz_cnt = raw;
        g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
        Servo_App_OnAdcIrq();
        ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm, (k < 20U) ? ramp_before : ramp_before - 5.0f, 1e-3f);
    }

    /* 3. CURR_ROT 再生解限恢复中途主动撤扭/反向：立即放行不拖尾 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.iq_limit_cmd = 1.2f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    raw = g_mock_bsp.enc_abz_cnt;
    for (uint32_t w = 0U; w < 10U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + 1U);
            g_mock_bsp.enc_abz_cnt = raw;
            Servo_App_OnAdcIrq();
        }
    }
    g_servo.iq_ref_cmd = -1.0f;
    Servo_App_Poll();
    MockBsp_SetVbusVolts(27.3f);
    for (uint32_t k = 0U; k < 19U; k++)
    {
        raw = (uint16_t)(raw + 1U);
        g_mock_bsp.enc_abz_cnt = raw;
        Servo_App_OnAdcIrq();
    }
    MockBsp_SetVbusVolts(25.0f);
    raw = (uint16_t)(raw + 1U);
    g_mock_bsp.enc_abz_cnt = raw;
    Servo_App_OnAdcIrq(); /* 1 kHz 解限 */
    for (uint32_t k = 0U; k < 50U; k++)
    {
        raw = (uint16_t)(raw + 1U);
        g_mock_bsp.enc_abz_cnt = raw;
        Servo_App_OnAdcIrq();
    }
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, -0.050f, 2e-3f);
    /* 中途直接撤扭到 +0.3 A：下一拍立刻放行 +0.3 A，绝不拖着 -0.049 A */
    g_servo.iq_ref_cmd = 0.3f;
    Servo_App_Poll();
    raw = (uint16_t)(raw + 1U);
    g_mock_bsp.enc_abz_cnt = raw;
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.3f, 1e-5f);

    /* 4. IDLE 态滑行超 64 格 + 11 次 pair miss 断档后恢复：重锚位置不误锁 ENC_ERR */
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    g_mock_bsp.read_injected_ok = false;
    for (uint32_t m = 0U; m < 11U; m++)
    {
        raw = (uint16_t)(raw + 8U); /* 累计滑行 88 格 > 64 格 */
        g_mock_bsp.enc_abz_cnt = raw;
        Servo_App_OnAdcIrq();
    }
    g_mock_bsp.read_injected_ok = true;
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);

    /* 5. 堵转窗 4001 拍缺样按比例抬高门限(274 格) + 199 ms 命令抖动到 0.89 A 不清锚 */
    for (uint32_t counts = 273U; counts <= 274U; counts++)
    {
        MockBsp_Reset();
        g_mock_bsp.enc_cycles_step_on_read = BOARD_ENC_CYCLES_PER_MS;
        g_mock_bsp.enc_spi_raw = 1600U;
        Servo_Fault_Init();
        ASSERT_TRUE(Servo_Enc_Init());
        ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
        ASSERT_TRUE(Servo_Enc_ColdStartSeed());
        g_mock_bsp.enc_cycles_step_on_read = 0U;
        Servo_Enc_SyncSpeedBaseline();
        raw = 100U;
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, 1.1f, 1.5f, false)); /* 立锚 */
        for (uint32_t w = 1U; w <= 199U; w++)
        {
            if (w <= 136U)
            {
                raw = (uint16_t)(raw + 2U); /* 累计走 272 格 */
            }
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
            /* 第 199 窗命令短跌到 0.89 A（< 0.90 A 但非撤扭），不得清锚 */
            const float cmd_iq = (w == 199U) ? 0.89f : 1.1f;
            ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, cmd_iq, 1.1f, 1.5f, false));
        }
        /* 第 200 窗跨 21 拍：累计 4001 拍，273 格须拒绝，274 格恰好通过。 */
        g_mock_bsp.enc_abz_cnt = (uint16_t)(100U + counts);
        ASSERT_TRUE(Servo_Enc_StepFastDt(2U));
        const bool ok = Servo_Enc_Step1kHzMt(21U, true, true, BOARD_M43_OVERSPEED_RPM,
                                               1.1f, 1.1f, 1.5f, false);
        ASSERT_TRUE(ok == (counts == 274U));
        ASSERT_TRUE(Servo_Fault_GetFirst() == ((counts == 274U) ? SERVO_FAULT_NONE : SERVO_FAULT_ENC_ERR));
    }

    /* 6. 跨 Poll 互斥（已激活阶跃不被下一轮 FRA 抢走）+ 窗内 19 正常 + 1 超时不掩盖 TIMING_VALID 失效 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    g_servo.step_id_target = 0.5f;
    g_servo.step_trigger_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_ARMED);
    g_servo.fra_cmd = 1U;
    Servo_App_Poll(); /* 下一轮 Poll 尝试启动 FRA 必须被拒绝 */
    ASSERT_TRUE(g_servo.fra_state == 0U);

    MockBsp_Reset();
    Servo_Scope_Init();
    ASSERT_TRUE(Servo_Scope_ArmWithDecim(20U, true));
    ServoScopeFrame_t tf;
    memset(&tf, 0, sizeof(tf));
    tf.vbus = 24.0f;
    tf.timing_ticks = 2000U;
    tf.flags = SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED;
    tf.seq = 1U;
    Servo_Scope_CaptureSampleFromIsr(&tf, true); /* 第 0 帧 */
    for (uint32_t k = 1U; k <= 20U; k++)
    {
        tf.seq = 1U + k;
        tf.flags = (k == 10U) ? SERVO_SCOPE_FLAG_MOE_ENABLED
                              : (SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED);
        tf.timing_ticks = (k == 10U) ? 0U : 2000U;
        Servo_Scope_CaptureSampleFromIsr(&tf, true);
    }
    for (uint32_t f = 2U; f < BOARD_SCOPE_FRAMES; f++)
    {
        for (uint32_t k = 1U; k <= 20U; k++)
        {
            tf.seq++;
            tf.flags = SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED;
            tf.timing_ticks = 2000U;
            Servo_Scope_CaptureSampleFromIsr(&tf, true);
        }
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    g_mock_bsp.moe_enabled = false;
    ASSERT_TRUE(Servo_Scope_StartExport());
    bool ex_done = false;
    while (!ex_done)
    {
        ASSERT_TRUE(Servo_Scope_PollExport(&ex_done));
    }
    /* 第 1 帧 seq=21 的 flags 只能有 MOE(2) | SPEED_MODE(16) = 18，不能含 TIMING_VALID(1) */
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "21,0.0000,0.0000,0.0000,0.0000,0.0000,24.00,2000,18\r\n") != NULL);
}

static void test_app_idle_irq_gap_and_running_deadline(void)
{
    ASSERT_TRUE(speed_test_start());
    /* 6.144 格/拍约 1800 rpm；停机到恢复之间不进 ISR，也没有配对漏采。 */
    for (uint32_t k = 0U; k < 400U; k++)
    {
        speed_test_tick((k % 7U == 0U) ? 7U : 6U);
    }
    ASSERT_TRUE(Servo_Enc_GetSpeedRadS() > 175.0f);
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    const uint32_t misses = g_servo.adc_pair_miss_cnt;
    g_mock_bsp.enc_cycles += 12U * BOARD_PWM_PERIOD_CYCLES;
    g_mock_bsp.enc_abz_cnt = (uint16_t)(g_mock_bsp.enc_abz_cnt + 74U);
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.adc_pair_miss_cnt == misses);
    ASSERT_TRUE(Servo_Enc_GetAbzCnt() == g_mock_bsp.enc_abz_cnt);
    ASSERT_FLOAT_NEAR(Servo_Enc_GetSpeedRadS(), 0.0f, 0.0f);
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);
    speed_test_tick(6U);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !Servo_Fault_HasAny());

    ASSERT_TRUE(BOARD_IRQ_MAX_GAP_CYCLES == 38250U);
    for (uint32_t poll = 0U; poll <= 1U; poll++)
    {
        ASSERT_TRUE(speed_test_start());
        speed_test_tick(0U);
        g_mock_bsp.enc_cycles += BOARD_IRQ_MAX_GAP_CYCLES - 1U;
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
        g_mock_bsp.enc_cycles++;
        if (poll != 0U)
        {
            Servo_App_Poll();
        }
        else
        {
            Servo_App_OnAdcIrq();
        }
        ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ADC_ERR);
        ASSERT_TRUE((g_servo.state == SERVO_STATE_FAULT) && !g_mock_bsp.moe_enabled);
    }
}

static void test_app_speed_step_break_during_duty_write(void)
{
    ASSERT_TRUE(speed_test_start());
    g_servo.speed_step_target_rpm = 400.0f;
    g_servo.speed_step_trigger_cmd = 1U;
    Servo_App_Poll();
    for (uint32_t k = 0U; (k < 800U) && (g_servo.speed_step_consume_seq == 0U); k++)
    {
        speed_test_tick(0U);
    }
    const uint32_t consumed = g_servo.speed_step_consume_seq;
    ASSERT_TRUE((consumed != 0U) && (g_servo.speed_step_ccr_seq == 0U));
    g_mock_bsp.set_duty_hook = Servo_App_OnBreakIrq;
    speed_test_tick(0U);
    ASSERT_TRUE(g_mock_bsp.set_duty_hook == NULL);
    ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_OCP_HW) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.speed_step_consume_seq == consumed);
    ASSERT_TRUE(g_servo.speed_step_ccr_seq == 0U);
}

static void test_app_fra_export_reverse_gates(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    g_servo.fra_cmd = 1U;
    Servo_App_Poll();
    for (uint32_t k = 0U; k < 16791U; k++)
    {
        Servo_App_OnAdcIrq();
    }
    g_servo.pwm_enable_cmd = 0U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE((g_servo.fra_state == 2U) && (g_servo.state == SERVO_STATE_IDLE));

    /* 在同一毫秒内手动封波，排除 RUNNING 和 MOE 两个门禁的干扰，只剩标定持权。 */
    g_mock_bsp.auto_adc_on_tick = true; /* 开波预检等待一帧新鲜 ADC */
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(Servo_ZeroCal_IsActive() && (g_servo.state == SERVO_STATE_RUNNING));
    const uint32_t locked_tick = BSP_Power_GetTickMs();
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(Servo_ZeroCal_IsActive() && (g_servo.fra_state == 2U));
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(BSP_Power_GetTickMs() == locked_tick);
    ASSERT_TRUE((g_servo.fra_cmd == 0U) && (g_mock_bsp.uart_lines == 0U));
    g_servo.zero_cal_cmd = 2U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(!Servo_ZeroCal_IsActive() && !Servo_Fault_HasAny());

    g_servo.scope_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_ARMED);
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE((g_servo.fra_cmd == 0U) && (g_mock_bsp.uart_lines == 0U));
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_RECORDING);
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE((g_servo.fra_cmd == 0U) && (g_mock_bsp.uart_lines == 0U));
    for (uint32_t k = 1U; k < BOARD_SCOPE_FRAMES; k++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.uart_lines == 2U);
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.uart_lines == 3U);
    const char *first = strchr(g_mock_bsp.uart_buf, '\n');
    ASSERT_TRUE(first != NULL);
    const char *second = strchr(first + 1, '\n');
    ASSERT_TRUE(second != NULL);
    float f1 = 0.0f;
    float f2 = 0.0f;
    ASSERT_TRUE((sscanf(first + 1, "%f", &f1) == 1) && (sscanf(second + 1, "%f", &f2) == 1));
    ASSERT_TRUE(f2 > f1);
    for (uint32_t k = 0U; k < 12U; k++)
    {
        Servo_App_Poll();
    }
    ASSERT_TRUE((g_mock_bsp.uart_lines == 15U) && (g_servo.fra_export_ok == 1U));
    ASSERT_TRUE(strstr(first, "freq_hz") == NULL);
}

static void test_app_regen_last_tick_scope_flags(void)
{
    for (uint32_t motor = 0U; motor <= 1U; motor++)
    {
        ASSERT_TRUE(speed_test_start());
        const float target = (motor != 0U) ? 500.0f : 5.0f;
        const float req = (motor != 0U) ? 2.0f : -0.2f;
        g_servo.iq_limit_cmd = 1.5f;
        g_servo.speed_kp_cmd = 0.0f;
        g_servo.speed_ki_cmd = 0.0f;
        g_servo.speed_accel_cmd = 5000.0f;
        g_servo.speed_ref_rpm_cmd = target;
        Servo_App_Poll();
        /* 以首次更新同步慢窗。每拍 +1 格 = 292.96875 rpm，等滤波及斜坡收敛。 */
        for (uint32_t k = 0U; (k < 20U) && (g_servo.speed_ramp_rpm == 0.0f); k++)
        {
            speed_test_tick(1U);
        }
        ASSERT_TRUE(g_servo.speed_ramp_rpm > 0.0f);
        for (uint32_t k = 1U; k < 120U * 20U; k++)
        {
            speed_test_tick(1U);
        }
        ASSERT_TRUE(Servo_Scope_ArmWithDecim(20U, true));
        speed_test_tick(1U); /* 第 0 帧与慢窗末拍对齐 */
        ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm, target, 1e-3f);
        ASSERT_TRUE(g_servo.regen_dir_state == 1);
        g_servo.speed_kp_cmd = req / ((target - 292.96875f) * 0.104719755f);
        Servo_App_Poll();
        MockBsp_SetVbusVolts(27.3f);
        for (uint32_t k = 1U; k < 20U; k++)
        {
            speed_test_tick(1U);
            ASSERT_TRUE((g_servo.regen_active == 1U) && (g_servo.regen_clamped == 0U));
            ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, 0.0f, 0.0f);
        }
        MockBsp_SetVbusVolts(25.0f);
        speed_test_tick(1U); /* 旧请求 0，只有慢环刚发布的制动限流能触发第 1 帧事件 */
        ASSERT_TRUE(g_servo.regen_active == 0U);
        ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, req, 1e-4f);
        ASSERT_FLOAT_NEAR(g_servo.speed_iq_eff, (motor != 0U) ? 1.5f : 0.0f, 1e-5f);

        /* 再让快环看到上窗试算值，正向普通饱和也不能误记再生事件。 */
        MockBsp_SetVbusVolts(27.3f);
        for (uint32_t k = 0U; k < 20U; k++)
        {
            speed_test_tick(1U);
            ASSERT_TRUE((g_servo.regen_clamped != 0U) == (motor == 0U));
        }
        g_servo.pwm_enable_cmd = 0U;
        Servo_App_Poll();
        for (uint32_t k = 3U * 20U; k <= (BOARD_SCOPE_FRAMES * 20U); k++)
        {
            if (Servo_Scope_GetState() == SCOPE_FULL)
            {
                break;
            }
            speed_test_tick(1U);
        }
        ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
        ASSERT_TRUE(Servo_Scope_StartExport());
        bool done = false;
        for (uint32_t i = 0U; i < BOARD_SCOPE_FRAMES; i++)
        {
            const uint32_t pos = g_mock_bsp.uart_len;
            ASSERT_TRUE(Servo_Scope_PollExport(&done));
            if (i <= 2U)
            {
                unsigned int flags = 0U;
                ASSERT_TRUE(sscanf(&g_mock_bsp.uart_buf[pos], "%*u,%*f,%*f,%*f,%*f,%*f,%*f,%*u,%u", &flags) == 1);
                ASSERT_TRUE((flags & SERVO_SCOPE_FLAG_SPEED_MODE) != 0U);
                ASSERT_TRUE(((flags & SERVO_SCOPE_FLAG_REGEN_CLAMP) != 0U) == ((i != 0U) && (motor == 0U)));
            }
        }
        ASSERT_TRUE(done);
    }
}

/* 正转再生只禁负半轴；调大普通限幅不能把旧窗正向上限误算成再生。 */
static void test_app_regen_limit_raise_within_window(void)
{
    for (uint32_t mode = 0U; mode < 2U; mode++)
    {
        const bool speed = (mode != 0U);
        ASSERT_TRUE(rotation_test_start(speed ? SERVO_MODE_SPEED : SERVO_MODE_CURR_ROT));
        g_servo.iq_limit_cmd = 1.5f;
        g_servo.speed_kp_cmd = 0.0f;
        g_servo.speed_ki_cmd = 0.0f;
        g_servo.speed_accel_cmd = 5000.0f;
        g_servo.speed_ref_rpm_cmd = 500.0f;
        Servo_App_Poll();
        /* 每拍 +1 格，对齐首次非零测速的慢窗末拍，再等斜坡与滤波收敛。 */
        for (uint32_t k = 0U; (k < 60U) && (Servo_Enc_GetSpeedRadS() == 0.0f); k++)
        {
            speed_test_tick(1U);
        }
        ASSERT_TRUE(Servo_Enc_GetSpeedRadS() > 0.0f);
        for (uint32_t k = 0U; k < 120U * 20U; k++)
        {
            speed_test_tick(1U);
        }
        ASSERT_TRUE(g_servo.regen_dir_state == 1);
        g_servo.speed_kp_cmd = 1.0f / ((500.0f - 292.96875f) * 0.104719755f);
        Servo_App_Poll();
        for (uint32_t k = 1U; k < 20U; k++)
        {
            speed_test_tick(1U);
        }
        ASSERT_TRUE(Servo_Scope_ArmWithDecim(speed ? 20U : 1U, speed));
        speed_test_tick(1U); /* 第 0 帧：速度环预先发布 +1 A，验证快环硬围栏。 */
        if (speed)
        {
            ASSERT_FLOAT_NEAR(g_servo.speed_iq_eff, 1.0f, 1e-4f);
        }
        g_servo.iq_limit_cmd = 0.5f;
        g_servo.iq_ref_cmd = 0.5f;
        Servo_App_Poll();
        MockBsp_SetVbusVolts(27.3f);
        for (uint32_t k = 1U; k <= 20U; k++)
        {
            if (k == 10U)
            {
                g_servo.iq_limit_cmd = 1.5f;
                g_servo.iq_ref_cmd = 1.0f;
                Servo_App_Poll();
            }
            if (k == 20U)
            {
                MockBsp_SetVbusVolts(25.0f);
            }
            speed_test_tick(1U);
            ASSERT_TRUE((g_servo.regen_active != 0U) == (k < 20U));
            ASSERT_TRUE(g_servo.regen_clamped == 0U);
            ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.5f, 1e-5f);
        }
        if (speed)
        {
            ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, 1.0f, 1e-4f);
            ASSERT_FLOAT_NEAR(g_servo.speed_iq_eff, 0.5f, 1e-5f);
        }
        speed_test_tick(1U);
        /* CURR_ROT 不应按 20 A/s 慢爬；SPEED 仍持有上窗 PI 的有效值。 */
        ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, speed ? 0.5f : 1.0f, 1e-5f);
        ASSERT_TRUE(g_servo.regen_clamped == 0U);
        if (!speed)
        {
            /* 同一新窗先复现普通调限，再于末拍降压时请求负转矩，禁负掩码仍须有效。 */
            MockBsp_SetVbusVolts(27.3f);
            g_servo.iq_limit_cmd = 0.5f;
            Servo_App_Poll();
            speed_test_tick(1U);
            g_servo.iq_limit_cmd = 1.5f;
            Servo_App_Poll();
            for (uint32_t k = 3U; k < 20U; k++)
            {
                speed_test_tick(1U);
                ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.5f, 1e-5f);
                ASSERT_TRUE(g_servo.regen_clamped == 0U);
            }
            MockBsp_SetVbusVolts(25.0f);
            g_servo.iq_ref_cmd = -0.2f;
            Servo_App_Poll();
            speed_test_tick(1U);
            ASSERT_TRUE((g_servo.regen_active == 0U) && (g_servo.regen_clamped == 1U));
            ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.0f, 0.0f);
        }
        g_servo.pwm_enable_cmd = 0U;
        Servo_App_Poll();
        for (uint32_t k = 0U; (k < 20U * BOARD_SCOPE_FRAMES) && (Servo_Scope_GetState() != SCOPE_FULL); k++)
        {
            speed_test_tick(1U);
        }
        ASSERT_TRUE(Servo_Scope_StartExport());
        bool done = false;
        for (uint32_t i = 0U; i < BOARD_SCOPE_FRAMES; i++)
        {
            const uint32_t pos = g_mock_bsp.uart_len;
            ASSERT_TRUE(Servo_Scope_PollExport(&done));
            if (i <= (speed ? 1U : 40U))
            {
                unsigned int flags = 0U;
                ASSERT_TRUE(sscanf(&g_mock_bsp.uart_buf[pos], "%*u,%*f,%*f,%*f,%*f,%*f,%*f,%*u,%u", &flags) == 1);
                ASSERT_TRUE((flags & SERVO_SCOPE_FLAG_MOE_ENABLED) != 0U);
                ASSERT_TRUE(((flags & SERVO_SCOPE_FLAG_REGEN_CLAMP) != 0U) == (i == 40U));
            }
        }
        ASSERT_TRUE(done);
    }
}

static void test_scope_moe_drop_inside_decimated_window(void)
{
    MockBsp_Reset();
    Servo_Scope_Init();
    ASSERT_TRUE(Servo_Scope_ArmWithDecim(20U, true));
    ServoScopeFrame_t sample = {0};
    sample.vbus = 24.0f;
    sample.timing_ticks = 2000U;
    for (uint32_t k = 0U; k <= (BOARD_SCOPE_FRAMES - 1U) * 20U; k++)
    {
        sample.seq = k;
        sample.flags = SERVO_SCOPE_FLAG_TIMING_VALID;
        if (k != 10U)
        {
            sample.flags |= SERVO_SCOPE_FLAG_MOE_ENABLED;
        }
        Servo_Scope_CaptureSampleFromIsr(&sample, true);
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    ASSERT_TRUE(Servo_Scope_StartExport());
    bool done = false;
    for (uint32_t i = 0U; i < BOARD_SCOPE_FRAMES; i++)
    {
        const uint32_t pos = g_mock_bsp.uart_len;
        ASSERT_TRUE(Servo_Scope_PollExport(&done));
        unsigned int seq = 0U;
        unsigned int flags = 0U;
        ASSERT_TRUE(sscanf(&g_mock_bsp.uart_buf[pos], "%u,%*f,%*f,%*f,%*f,%*f,%*f,%*u,%u", &seq, &flags) == 2);
        ASSERT_TRUE(seq == i * 20U);
        /* 仅第 1 窗丢失 MOE；测时仍有效，无 GAP/FAULT，下一窗恢复。 */
        ASSERT_TRUE(flags == (SERVO_SCOPE_FLAG_SPEED_MODE | SERVO_SCOPE_FLAG_TIMING_VALID |
                              ((i == 1U) ? 0U : SERVO_SCOPE_FLAG_MOE_ENABLED)));
    }
    ASSERT_TRUE(done);
}

/* 普通 SPEED 保留 Watch 增益，快停第一慢窗清积分、只按滤波速度制动。 */
static void test_speed_watch_and_quick_stop(void)
{
    ASSERT_TRUE(speed_test_start());
    g_servo.speed_kp_cmd = 0.02f;
    g_servo.speed_ki_cmd = 0.50f;
    g_servo.speed_ref_rpm_cmd = 100.0f;
    g_servo.speed_accel_cmd = 5000.0f;
    Servo_App_Poll();
    float integral = 0.0f;
    for (unsigned w = 0; w < 10U; ++w)
    {
        for (unsigned i = 0; i < 20U; ++i) speed_test_tick(i % 4U == 0U ? 1U : 0U);
        const float err = g_servo.speed_ramp_rpm * 0.104719755f - Servo_Enc_GetSpeedRadS();
        integral += 0.50f * err * (20.0f * BOARD_PWM_TS_S);
        ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, 0.02f * err + integral, 1e-5f);
    }
    ASSERT_TRUE(fabsf(integral) > 0.001f);
    Servo_App_QuickStop();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_QUICK_STOP && !g_servo.speed_iq_req);
    for (unsigned i = 0; i < 20U; ++i) speed_test_tick(i % 4U == 0U ? 1U : 0U);
    const float err = g_servo.speed_ramp_rpm * 0.104719755f - Servo_Enc_GetSpeedRadS();
    ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, 0.02f * err, 1e-5f);
    ASSERT_TRUE(g_servo.speed_iq_eff <= 0.0f && !g_servo.iq_ff);
}

int main(void)
{
    RUN_TEST(test_speed_watch_and_quick_stop);
    RUN_TEST(test_scope_m43_decimation_aggregation_gap_and_step_event);
    RUN_TEST(test_app_m43_regen_cross_enable_thermal_reset_and_window_lock);
    RUN_TEST(test_app_m43_miss_4th_fault_dwt_irq_gap_break_gen_and_speed_step);
    RUN_TEST(test_app_m43_idle_gap_curr_rot_slew_total_irq_hang_and_export_retry);
    RUN_TEST(test_app_m43_gate2_fixes_short_gap_freeze_slew_mutex_and_timing_mask);
    RUN_TEST(test_app_idle_irq_gap_and_running_deadline);
    RUN_TEST(test_app_speed_step_break_during_duty_write);
    RUN_TEST(test_app_fra_export_reverse_gates);
    RUN_TEST(test_app_regen_last_tick_scope_flags);
    RUN_TEST(test_app_regen_limit_raise_within_window);
    RUN_TEST(test_scope_moe_drop_inside_decimated_window);

    TEST_SUMMARY();
}
