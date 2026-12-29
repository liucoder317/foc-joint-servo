#include "test_servo_fixture.h"

static void test_app_m41_encoder_telemetry_and_moe_spi_gate(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_abz_cnt = 1024U;
    g_mock_bsp.enc_z_pin = true;
    g_mock_bsp.enc_spi_raw = 0x4321U;
    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(g_servo.enc_init_ok == 1U);
    ASSERT_TRUE(g_servo.enc_abz_cnt == 1024U);
    ASSERT_TRUE(g_servo.enc_z_pin == 1U);

    /* IDLE (MOE=0) 下每 10 ms 采一次 SPI，同步更新 ABZ 与 Z */
    g_mock_bsp.enc_abz_cnt = 4096U;
    g_mock_bsp.enc_z_pin = false;
    g_mock_bsp.enc_spi_raw = 0xABCDU;
    for (uint32_t ms = 0U; ms < 10U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.enc_abz_cnt == 4096U);
    ASSERT_TRUE(g_servo.enc_z_pin == 0U);
    ASSERT_TRUE(g_servo.enc_spi_ok == 1U);
    ASSERT_TRUE(g_servo.enc_spi_raw == 0xABCDU);
    ASSERT_TRUE(g_mock_bsp.enc_spi_read_cnt == 1U);
    ASSERT_TRUE(!g_mock_bsp.enc_spi_called_while_moe);

    /* 开波进入 RUNNING (MOE=1) 后：ABZ 仍刷新，但严禁调用 SPI 读帧 */
    g_servo.drive_mode = (uint8_t)SERVO_MODE_VF;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_mock_bsp.moe_enabled);

    g_mock_bsp.enc_abz_cnt = 8192U;
    for (uint32_t ms = 0U; ms < 25U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.enc_abz_cnt == 8192U);
    ASSERT_TRUE(g_mock_bsp.enc_spi_read_cnt == 1U);
    ASSERT_TRUE(!g_mock_bsp.enc_spi_called_while_moe);
}

static void test_app_m41_encoder_failure_paths_and_fault_spi_gate(void)
{
    /* 1. 编码器初始化失败不得阻断 VF / CURR_LOCK 启动（P0-1 + M4.1 P2 #4） */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_init_ok = false;
    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(g_servo.enc_init_ok == 0U);
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_mock_bsp.enc_spi_read_cnt == 0U);

    /* 2. IDLE 下 SPI 读帧失败累计错误计数；进入 FAULT 后（即使 MOE=0）严禁再读 SPI（M4.1 P2 #3 & #4） */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_ok = false;
    Servo_App_Init();
    for (uint32_t ms = 0U; ms < 10U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.enc_spi_ok == 0U);
    ASSERT_TRUE(g_servo.enc_spi_err_cnt == 1U);
    const uint32_t reads_before_fault = g_mock_bsp.enc_spi_read_cnt;

    Servo_App_OnBreakIrq();
    g_mock_bsp.enc_spi_ok = true;
    for (uint32_t ms = 0U; ms < 25U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_mock_bsp.enc_spi_read_cnt == reads_before_fault);
}

static void test_app_m42_zero_valid_and_cold_start_seed_gates(void)
{
    /* 1. 零位无效时拒绝 CURR_ROT 开波，但保持 IDLE 允许切回 CURR_LOCK 标定 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 0x1234U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_IsZeroValid() == (BOARD_ENC_ZERO_VALID != 0U));
    ASSERT_TRUE(Servo_Enc_SetZeroValid(false, 0));
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    /* 2. 全 0x0000 与全 0xFFFF 保守拒开闸门均锁存 SERVO_FAULT_ENC_ERR */
    const uint16_t bad_endpoints[2] = {0x0000U, 0xFFFFU};
    for (uint32_t c = 0U; c < 2U; c++)
    {
        MockBsp_Reset();
        g_mock_bsp.auto_adc_on_tick = true;
        g_mock_bsp.enc_spi_raw = bad_endpoints[c];
        Servo_App_Init();
        ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));
        g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
        g_servo.pwm_enable_cmd = 1U;
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
        ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
        ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    }

    /* 3. 15 ms 静止窗超差（span > 128 SPI 计数）拒开并锁 SERVO_FAULT_ENC_ERR */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    uint16_t moving_seq[17];
    for (uint32_t i = 0U; i < 17U; i++)
    {
        moving_seq[i] = (uint16_t)(1000U + (i * 20U)); /* span = 300 > 128 */
    }
    g_mock_bsp.enc_spi_seq = moving_seq;
    g_mock_bsp.enc_spi_seq_len = 17U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 4. 最终基准帧偏离均值 > 64 SPI 计数拒开并锁 SERVO_FAULT_ENC_ERR */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    uint16_t final_drift_seq[17];
    for (uint32_t i = 0U; i < 16U; i++)
    {
        final_drift_seq[i] = 4000U;
    }
    final_drift_seq[16] = 4065U; /* 偏差 65 > 64 */
    g_mock_bsp.enc_spi_seq = final_drift_seq;
    g_mock_bsp.enc_spi_seq_len = 17U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);

    /* 5. 合法跨零 15 ms 序列（1*65520 + 15*16 -> mean=14, span=32, x_final=16 -> seed_abz=1）成功开波 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    uint16_t good_seq[17];
    good_seq[0] = 65520U;
    for (uint32_t i = 1U; i < 17U; i++)
    {
        good_seq[i] = 16U;
    }
    g_mock_bsp.enc_spi_seq = good_seq;
    g_mock_bsp.enc_spi_seq_len = 17U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 1));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.enc_ready == 1U);
    ASSERT_TRUE(g_servo.enc_seed_abz == 1U);
    ASSERT_TRUE(g_servo.enc_seed_span_spi == 32U);
    ASSERT_TRUE(g_mock_bsp.enc_abz_cnt == 1U);
    ASSERT_FLOAT_NEAR(g_servo.enc_elec_angle_rad, 0.0f, 1e-5f);
}

static void test_app_m42_curr_rot_park_iq_and_hot_mode_switch_blocked(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    /* 16*256 = 4096 -> seed_abz = 256；zero_offset = 0 -> 电角度 = 256*4/4096 * 2*pi = pi/2 */
    g_mock_bsp.enc_spi_raw = (uint16_t)(256U * 16U);
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_ROT);

    /* 运行中热改 drive_mode 必须被忽略，仍锁死在 SERVO_MODE_CURR_ROT */
    g_servo.drive_mode = (uint8_t)SERVO_MODE_VF;
    g_servo.curr_kp_cmd = 1.0f;
    g_servo.curr_ki_cmd = 0.0f;
    g_servo.iq_limit_cmd = 0.8f;
    g_servo.iq_ref_cmd = 1.5f; /* 超 0.8 A 限幅 -> 钳位至 +0.8 A */
    g_servo.deadtime_v_cmd = 0.0f;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_ROT);

    /* 在 theta_e = pi/2 下注入 Ia = +1.0 A, Ib = Ic = -0.5 A（i_alpha = +1.0, i_beta = 0）：
       Park(pi/2) -> id = +i_beta = 0, iq = -i_alpha = -1.0 A（区别于静止系 iq = 0！） */
    const uint16_t du = (uint16_t)(1.0f / BOARD_I_PER_LSB + 0.5f);
    const uint16_t dvw = (uint16_t)(0.5f / BOARD_I_PER_LSB + 0.5f);
    MockBsp_SetPhaseCurrentRaw((uint16_t)(2048U - du),
                               (uint16_t)(2048U + dvw),
                               (uint16_t)(2048U + dvw));
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_servo.vf_theta_e, 1.5707963f, 1e-4f);
    ASSERT_FLOAT_NEAR(g_servo.id_meas, 0.0f, 0.05f);
    ASSERT_TRUE(g_servo.iq_meas < -0.90f); /* 证实经过 Park，绝非静止系 beta=0 */
    /* iq_ref=0.8, iq_meas≈-1.0 -> vq_req = 1.0*(0.8 - (-1.0)) ≈ +1.8 V */
    ASSERT_TRUE(g_servo.vd_eff > 1.5f);

    /* 严禁运行中修改电零位 */
    ASSERT_TRUE(!Servo_Enc_SetZeroValid(true, 100));
}

static void test_app_m42_jump_overspeed_freeze_and_dt_comp(void)
{
    /* 1. 单拍跳变：+64 接受，+65 拒收并立即封波锁 SERVO_FAULT_ENC_ERR（不污染角度） */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100 */
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    g_mock_bsp.enc_abz_cnt = 164U; /* +64 合法 */
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    const float valid_elec = Servo_Enc_GetElecAngle();

    g_mock_bsp.enc_abz_cnt = 229U; /* +65 异常跳变 */
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_FLOAT_NEAR(Servo_Enc_GetElecAngle(), valid_elec, 1e-6f);

    /* 2. 超速连续 3 拍触发 + 停机再启动必须清零旧计数 + 漏采 dt_s 精确补偿 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100 */
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    /* 以每拍 +30 格 = 600 格/ms ≈ 8789 rpm 快速拉高滤波转速，连续 2 拍超 1500 rpm 后立即停机 */
    uint16_t cnt = 100U;
    uint32_t overspeed_ms = 0U;
    for (uint32_t ms = 0U; ms < 20U; ms++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            cnt = (uint16_t)(cnt + 30U);
            g_mock_bsp.enc_abz_cnt = cnt;
            Servo_App_OnAdcIrq();
        }
        ServoEncTelemetry_t t;
        Servo_Enc_GetTelemetry(&t);
        if (fabsf(t.speed_rpm) > BOARD_M42_OVERSPEED_RPM)
        {
            overspeed_ms++;
            if (overspeed_ms == 2U)
            {
                break;
            }
        }
    }
    ASSERT_TRUE(overspeed_ms == 2U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING); /* 仅 2 拍尚未触发 */

    /* 停机回 IDLE 再重开波：超速计数必须已清零（再超 2 拍仍不触发，第 3 拍才触发） */
    g_mock_bsp.auto_adc_on_tick = true;
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    uint32_t post_restart_over = 0U;
    for (uint32_t ms = 0U; ms < 25U; ms++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            cnt = (uint16_t)(cnt + 30U);
            g_mock_bsp.enc_abz_cnt = cnt;
            Servo_App_OnAdcIrq();
        }
        if (g_servo.state == SERVO_STATE_FAULT)
        {
            post_restart_over++;
            break;
        }
        ServoEncTelemetry_t t;
        Servo_Enc_GetTelemetry(&t);
        if (fabsf(t.speed_rpm) > BOARD_M42_OVERSPEED_RPM)
        {
            post_restart_over++;
        }
    }
    ASSERT_TRUE(post_restart_over == 3U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_OVERSPEED);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 3. 高转矩-零速冻结保护：低需求不误报、中断后清零重计、持续 >= 200 ms 封波锁 ENC_ERR */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100，zero = 100 -> theta_e = 0 */
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    /* 注入旋转系 iq_meas ≈ +0.7 A（theta_e = 0 时 i_beta = (ia + 2*ib)/sqrt(3) = +0.7 A -> ia=0, ib=+0.606 A） */
    const uint16_t dv_iq = (uint16_t)(0.606f / BOARD_I_PER_LSB + 0.5f);
    MockBsp_SetPhaseCurrentRaw(2048U, (uint16_t)(2048U - dv_iq), (uint16_t)(2048U + dv_iq));

    /* 3a. 需求 iq_ref = 0.2 A (< 0.48 A 门槛) 持续 250 ms 不得误报 */
    g_servo.iq_limit_cmd = 0.8f;
    g_servo.iq_ref_cmd = 0.2f;
    Servo_App_Poll();
    for (uint32_t k = 0U; k < 5000U; k++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    /* 3b. 需求 iq_ref = 0.6 A (> 0.48 A) 持续 190 ms -> 尚未触发；清需求 1 ms 必须清零计时 */
    g_servo.iq_ref_cmd = 0.6f;
    Servo_App_Poll();
    for (uint32_t k = 0U; k < 3800U; k++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    g_servo.iq_ref_cmd = 0.0f;
    Servo_App_Poll();
    for (uint32_t k = 0U; k < 20U; k++)
    {
        Servo_App_OnAdcIrq();
    }

    /* 3c. 重新拉高需求 0.6 A 跑 190 ms 仍不得触发，再跑 15 ms (>= 200 ms) 必须封波锁 ENC_ERR */
    g_servo.iq_ref_cmd = 0.6f;
    Servo_App_Poll();
    for (uint32_t k = 0U; k < 3800U; k++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    for (uint32_t k = 0U; k < 300U; k++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 4. 漏采 dt_s 补偿：第 20 拍漏采后第 21 拍以 dt_s = 1.05 ms 算速（零 5% 比例误差） */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    uint16_t raw = 100U;
    for (uint32_t k = 1U; k <= 21U; k++)
    {
        raw = (uint16_t)(raw + 2U); /* 恒定每拍 +2 格 = 40000 格/s = 585.9375 rpm */
        g_mock_bsp.enc_abz_cnt = raw;
        g_mock_bsp.read_injected_ok = (k != 20U);
        Servo_App_OnAdcIrq();
    }
    g_mock_bsp.read_injected_ok = true;
    ServoEncTelemetry_t t_dt;
    Servo_Enc_GetTelemetry(&t_dt);
    /* 21 拍总增量 42 格 / (4096 * 0.00105 s) * 60 = 585.9375 rpm（若按错 1 ms 会算成 615.23 rpm） */
    ASSERT_FLOAT_NEAR(t_dt.speed_raw_rpm, 585.9375f, 1.0f);
}

static void test_app_m42_p1_cold_start_highres_window_and_non_burst_spacing(void)
{
    /* 1. 验证首帧在毫秒末尾启动、且第 5 帧出现 3 ms 延迟时：
          每相邻两帧真实间隔仍严格 >= 1.000 ms（绝不连续补读），且首末真实跨度 >= 15.000 ms */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 0x2000U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));

    g_mock_bsp.enc_spi_read_cnt = 0U;
    g_mock_bsp.enc_spi_ts_cnt = 0U;
    g_mock_bsp.enc_cycles = 168300U; /* 模拟 0.99 ms 处于毫秒区间末尾 */
    g_mock_bsp.enc_spi_delay_after_idx = 5U;
    g_mock_bsp.enc_spi_delay_cycles = 3U * BOARD_ENC_CYCLES_PER_MS; /* 第 5 帧后模拟 3 ms 延迟 */

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_mock_bsp.enc_spi_ts_cnt == 17U);

    for (uint32_t i = 1U; i < 16U; i++)
    {
        const uint32_t dt_cyc = (uint32_t)(g_mock_bsp.enc_spi_timestamps[i] -
                                           g_mock_bsp.enc_spi_timestamps[i - 1U]);
        ASSERT_TRUE(dt_cyc >= BOARD_ENC_CYCLES_PER_MS);
    }
    const uint32_t total_cyc = (uint32_t)(g_mock_bsp.enc_spi_timestamps[15] -
                                          g_mock_bsp.enc_spi_timestamps[0]);
    ASSERT_TRUE(total_cyc >= (15U * BOARD_ENC_CYCLES_PER_MS));

    /* 2a. 验证冷启动开始前 DWT 已停摆：BSP_Encoder_ReadSpiRaw 必须立刻有界退出失败并锁 ENC_ERR */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 0x2000U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));
    g_mock_bsp.enc_cycles_frozen = true;
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
    ASSERT_TRUE(g_servo.enc_spi_err_cnt >= 1U);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 2b. 验证首帧读完后、帧间等待期间 DWT 停摆：外层 tick 超时兜底安全退出并锁 ENC_ERR */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 0x2000U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));
    g_mock_bsp.enc_freeze_after_spi_reads = 1U;
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
}

static void test_app_m42_p1_moving_idle_to_running_first_speed_accurate(void)
{
    /* 带速切换回归：IDLE 运动 19 拍后切入 RUNNING 继续以 +1 格/拍 (292.97 rpm) 运动，
       首个 1 kHz 测速结果必须精确等于 292.97 rpm，绝不能翻倍为 571.29 rpm */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100 */
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));

    /* 首次切入 CURR_ROT 完成冷启动种子，随后立刻停回 IDLE */
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    g_mock_bsp.auto_adc_on_tick = false;

    /* 在 IDLE 下以恒定 +1 格/拍 (292.96875 rpm) 连续转动 39 拍（超过 1 个完整窗口 + 19 拍余量），
       然后带速重新开波进入 RUNNING（含 precheck 期间持续按 +1 格/拍转动），
       直接断言开波后每一拍（含首个 1 kHz 窗口）实测转速均精确为 292.96875 rpm，绝不翻倍为 571.29 rpm */
    uint16_t cnt = 100U;
    g_mock_bsp.enc_abz_cnt = cnt;
    for (uint32_t k = 0U; k < 39U; k++)
    {
        cnt = (uint16_t)(cnt + 1U);
        g_mock_bsp.enc_abz_cnt = cnt;
        Servo_App_OnAdcIrq();
    }
    ServoEncTelemetry_t t_check;
    Servo_Enc_GetTelemetry(&t_check);
    ASSERT_FLOAT_NEAR(t_check.speed_raw_rpm, 292.96875f, 0.5f);

    /* 带速重新使能进入 RUNNING：开启 enc_abz_step_per_adc = +1 保证 precheck 期间转轴匀速不顿挫 */
    g_mock_bsp.enc_abz_step_per_adc = 1;
    g_mock_bsp.auto_adc_on_tick = true;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    g_mock_bsp.enc_abz_step_per_adc = 0;
    cnt = g_mock_bsp.enc_abz_cnt;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    /* 在 RUNNING 下继续以恒定 +1 格/拍推进 40 拍：首个与后续每个 1 kHz 更新窗口必须严格保持 292.96875 rpm */
    for (uint32_t k = 0U; k < 40U; k++)
    {
        cnt = (uint16_t)(cnt + 1U);
        g_mock_bsp.enc_abz_cnt = cnt;
        Servo_App_OnAdcIrq();
        Servo_Enc_GetTelemetry(&t_check);
        ASSERT_FLOAT_NEAR(t_check.speed_raw_rpm, 292.96875f, 0.5f);
    }
}

static void test_app_m42_p1_step_rejected_during_fra_stays_zero_after_done(void)
{
    /* 激励互斥回归：FRA 运行期间触发阶跃必须被互斥拒绝，FRA 完成后后续多拍保持严格 0 参考 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    g_servo.curr_kp_cmd = 1.0f;
    g_servo.curr_ki_cmd = 0.0f;
    g_servo.fra_cmd = 1U;
    Servo_App_Poll();

    /* FRA 运行中尝试触发 +1.0 A 阶跃：必须被拒绝，不得激活阶跃覆写 */
    for (uint32_t i = 0U; i < 10U; i++)
    {
        Servo_App_OnAdcIrq();
    }
    g_servo.step_id_target = 1.0f;
    g_servo.step_trigger_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.step_trigger_cmd == 0U);

    /* 跑完剩余全部 FRA 拍直至 DONE */
    uint32_t guard = 0U;
    while ((g_servo.fra_state != 2U) && (guard < 25000U))
    {
        Servo_App_OnAdcIrq();
        guard++;
        if ((guard % 200U) == 0U)
        {
            MockBsp_AdvanceMs(1U);
            Servo_App_Poll();
        }
    }
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.fra_state == 2U);

    /* FRA 完成后继续运行 50 拍：严禁复活旧阶跃 +1.0 A，必须保持 0 V / 0 A */
    for (uint32_t i = 0U; i < 50U; i++)
    {
        Servo_App_OnAdcIrq();
        ASSERT_FLOAT_NEAR(g_servo.vd_req, 0.0f, 1e-6f);
        ASSERT_FLOAT_NEAR(g_servo.vd_eff, 0.0f, 1e-6f);
        ASSERT_FLOAT_NEAR(g_servo.id_ref_cmd, 0.0f, 1e-6f);
    }
}

/* M4.3 Stage C T2 反例 1（S2）：方向 6 拍过期撤信、第 7 拍不借旧速复活、窗内末拍反转冲突与干净窗重获 */
static void test_enc_m43_direction_clean_window_and_stale_revoke(void)
{
    MockBsp_Reset();
    g_mock_bsp.enc_cycles_step_on_read = BOARD_ENC_CYCLES_PER_MS;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100 */
    Servo_Fault_Init();
    ASSERT_TRUE(Servo_Enc_Init());
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    ASSERT_TRUE(Servo_Enc_ColdStartSeed());
    g_mock_bsp.enc_cycles_step_on_read = 0U;
    Servo_Enc_SyncSpeedBaseline();
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0); /* 刚就绪无速度，方向不可信 */

    /* 1. 稳定正转 ~146.5 rpm（每 2 拍 +1 格 => 每 20 拍 +10 格）：跑 15 个干净 1 kHz 窗让 LPF 越过 50 rpm */
    uint16_t raw = 100U;
    for (uint32_t w = 0U; w < 15U; w++)
    {
        for (uint32_t k = 1U; k <= 20U; k++)
        {
            if ((k % 2U) == 0U)
            {
                raw = (uint16_t)(raw + 1U);
            }
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false));
    }
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 1);

    /* 2. 静默 5 拍仍有效，第 6 拍 1/T 上界 48.83 rpm < 50 rpm 立即在 20 kHz 撤信 */
    for (uint32_t k = 1U; k <= 5U; k++)
    {
        g_mock_bsp.enc_abz_cnt = raw;
        ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 1);
    }
    g_mock_bsp.enc_abz_cnt = raw;
    ASSERT_TRUE(Servo_Enc_StepFastDt(1U)); /* 第 6 拍静默：立即撤信并标脏 */
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);

    /* 3. 第 7 拍来 +1 格（间隔 7 拍仅 41.85 rpm < 50 rpm）：绝不能借旧窗速度复活为 +1 */
    raw = (uint16_t)(raw + 1U);
    g_mock_bsp.enc_abz_cnt = raw;
    ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);
    for (uint32_t k = 8U; k <= 20U; k++)
    {
        if ((k % 2U) == 0U)
        {
            raw = (uint16_t)(raw + 1U);
        }
        g_mock_bsp.enc_abz_cnt = raw;
        ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    }
    /* 脏窗结算仍不得恢复方向可信 */
    ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false));
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);

    /* 下一个完整干净窗持续同向 > 50 rpm，结算后应恢复为 +1 */
    for (uint32_t k = 1U; k <= 20U; k++)
    {
        if ((k % 2U) == 0U)
        {
            raw = (uint16_t)(raw + 1U);
        }
        g_mock_bsp.enc_abz_cnt = raw;
        ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    }
    ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false));
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 1);

    /* 4. 窗内先 +8 格、末拍 -1 格反向冲突：当拍立刻撤信，且窗尾绝不能凭净 +7 格恢复 */
    for (uint32_t k = 1U; k <= 19U; k++)
    {
        if (k <= 8U)
        {
            raw = (uint16_t)(raw + 1U);
        }
        else if ((k % 4U) == 0U)
        {
            raw = (uint16_t)(raw + 1U);
        }
        g_mock_bsp.enc_abz_cnt = raw;
        ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    }
    raw = (uint16_t)(raw - 1U); /* 第 20 拍反向 -1 格 */
    g_mock_bsp.enc_abz_cnt = raw;
    ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);
    ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false));
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);

    /* 5. MarkDirectionDirty 与 dt_ticks > 4 拒收封波 */
    for (uint32_t w = 0U; w < 2U; w++)
    {
        for (uint32_t k = 1U; k <= 20U; k++)
        {
            if ((k % 2U) == 0U)
            {
                raw = (uint16_t)(raw + 1U);
            }
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false));
    }
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 1);
    Servo_Enc_MarkDirectionDirty();
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);
    ASSERT_TRUE(!Servo_Enc_StepFastDt(BOARD_ENC_MT_MAX_DT_TICKS + 1U));
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_ENC_ERR);
}

/* M4.3 Stage C T2 反例 2（S1）：固定 4000 拍净位移堵转免疫 ±1 抖动与 0<->273 往返、漏桶去抖与再生撤窗 */
static void test_enc_m43_freeze_4000ticks_oscillation_and_overspeed(void)
{
    /* 1. ±1 格抖动（第 19 拍 +1、第 26 拍 -1 报 20.93 rpm）：满 4000 拍（立锚 + 200 慢窗）必须锁 ENC_ERR */
    MockBsp_Reset();
    g_mock_bsp.enc_cycles_step_on_read = BOARD_ENC_CYCLES_PER_MS;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100 */
    Servo_Fault_Init();
    ASSERT_TRUE(Servo_Enc_Init());
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    ASSERT_TRUE(Servo_Enc_ColdStartSeed());
    g_mock_bsp.enc_cycles_step_on_read = 0U;
    Servo_Enc_SyncSpeedBaseline();

    uint16_t raw = 100U;
    uint32_t tick_idx = 0U;
    bool faulted = false;
    for (uint32_t w = 0U; w < 210U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            const uint32_t phase = tick_idx % 40U;
            if (phase == 19U)
            {
                raw = (uint16_t)(raw + 1U);
            }
            else if (phase == 26U)
            {
                raw = (uint16_t)(raw - 1U);
            }
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
            tick_idx++;
        }
        /* SPEED 限幅 1.5 A -> 堵转阈值 0.9 A，给 1.1 A 高转矩 */
        if (!Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, 1.1f, 1.5f, false))
        {
            faulted = true;
            ASSERT_TRUE(w == 200U); /* 第 0 窗立锚不计时，第 200 窗满 4000 拍精准触发 */
            break;
        }
    }
    ASSERT_TRUE(faulted);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_ENC_ERR);

    /* 2. 0 <-> 273 每 100 ms 往返摆动：不能因中途越过 273 格而提前重锚，满 4000 拍净位移 0 须锁故障 */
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
    faulted = false;
    /* 第 0 窗立锚在 100 */
    for (uint32_t k = 0U; k < 20U; k++)
    {
        g_mock_bsp.enc_abz_cnt = raw;
        ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    }
    ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, 1.1f, 1.5f, false));

    /* 前 100 窗走 +280 格（到达 380），后 100 窗走 -280 格（回到 100），第 200 窗满 4000 拍净位移 = 0 */
    for (uint32_t w = 1U; w <= 200U; w++)
    {
        int16_t step_sum = (w <= 100U) ? ((w <= 70U) ? 4 : 0) : ((w <= 170U) ? -4 : 0);
        for (uint32_t k = 0U; k < 20U; k++)
        {
            if (k == 0U)
            {
                raw = (uint16_t)((int32_t)raw + (int32_t)step_sum);
            }
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        if (!Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, 1.1f, 1.5f, false))
        {
            faulted = true;
            ASSERT_TRUE(w == 200U);
            break;
        }
    }
    ASSERT_TRUE(faulted);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_ENC_ERR);

    /* 3. 再生强制零立即撤窗 + 实测电流“9 低 1 高”超 10 窗漏桶撤窗（不误报）+ 正常 30 rpm 持续跑不误报 */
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
    for (uint32_t w = 0U; w < 191U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, 1.1f, 1.5f, false));
    }
    ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.0f, 1.1f, 1.5f, true));
    for (uint32_t w = 0U; w < 190U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, 1.1f, 1.5f, false));
    }

    /* “9 低 1 高”循环不得被误判为持续高转矩 */
    Servo_Enc_ResetProtections();
    for (uint32_t w = 0U; w < 250U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        const float iq_m = ((w % 10U) == 0U) ? 1.1f : 0.2f;
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, iq_m, 1.5f, false));
    }

    /* 4. SPEED 模式超速门槛 3000 rpm（1800 rpm 不触发，3100+ rpm 连续 3 滤波窗触发） */
    Servo_Enc_ResetProtections();
    for (uint32_t w = 0U; w < 30U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + 6U);
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false));
    }
    ASSERT_TRUE(Servo_Enc_GetSpeedRadS() > 150.0f);

    bool overspeed_hit = false;
    for (uint32_t w = 0U; w < 30U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + 15U);
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        if (!Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false))
        {
            overspeed_hit = true;
            break;
        }
    }
    ASSERT_TRUE(overspeed_hit);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OVERSPEED);
}

static void test_raw_speed_lifetime(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(isnan(Servo_Enc_GetRawSpeedRadS()));
    ASSERT_TRUE(Servo_Enc_ColdStartSeed());
    Servo_Enc_SyncSpeedBaseline();
    ASSERT_TRUE(isnan(Servo_Enc_GetRawSpeedRadS()));
    for (unsigned i = 0; i < 20U; ++i)
    {
        if (i == 0U || i == 2U) ++g_mock_bsp.enc_abz_cnt;
        ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    }
    ASSERT_TRUE(Servo_Enc_StepCal1kHz(20U));
    /* 两格边沿只隔 2 拍，末沿后已静默 17 拍，原始值仍受 1/T 上界约束。 */
    const float raw = 6.28318530718f / (4096.0f * (17.0f * BOARD_PWM_TS_S));
    ASSERT_FLOAT_NEAR(Servo_Enc_GetRawSpeedRadS(), raw, 1e-6f);
    ASSERT_FLOAT_NEAR(Servo_Enc_GetSpeedRadS(), raw * 0.20f, 1e-6f);
    for (unsigned i = 0; i < BOARD_ENC_MT_TIMEOUT_TICKS; ++i) ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    ASSERT_TRUE(Servo_Enc_StepCal1kHz(20U));
    ASSERT_FLOAT_NEAR(Servo_Enc_GetRawSpeedRadS(), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(Servo_Enc_GetSpeedRadS(), 0.0f, 0.0f);
    Servo_Enc_MarkDirectionDirty();
    ASSERT_TRUE(isnan(Servo_Enc_GetRawSpeedRadS()));
}

int main(void)
{
    RUN_TEST(test_raw_speed_lifetime);
    RUN_TEST(test_app_m41_encoder_telemetry_and_moe_spi_gate);
    RUN_TEST(test_app_m41_encoder_failure_paths_and_fault_spi_gate);
    RUN_TEST(test_app_m42_zero_valid_and_cold_start_seed_gates);
    RUN_TEST(test_app_m42_curr_rot_park_iq_and_hot_mode_switch_blocked);
    RUN_TEST(test_app_m42_jump_overspeed_freeze_and_dt_comp);
    RUN_TEST(test_app_m42_p1_cold_start_highres_window_and_non_burst_spacing);
    RUN_TEST(test_app_m42_p1_moving_idle_to_running_first_speed_accurate);
    RUN_TEST(test_app_m42_p1_step_rejected_during_fra_stays_zero_after_done);
    RUN_TEST(test_enc_m43_direction_clean_window_and_stale_revoke);
    RUN_TEST(test_enc_m43_freeze_4000ticks_oscillation_and_overspeed);

    TEST_SUMMARY();
}
