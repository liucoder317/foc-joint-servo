#include "test_servo_fixture.h"

static void test_zero_cal_calc_offset_pure(void)
{
    uint16_t spi[BOARD_ZCAL_SAMPLES];
    uint16_t abz[BOARD_ZCAL_SAMPLES];
    uint16_t spi_lock = 0U;
    int32_t offset = -1;
    uint32_t span = 99U;

    /* 1. 封波后转子回弹 +3 格：8005 - 3*16 = 7957 -> 7957/16 = 497 */
    for (uint32_t i = 0U; i < BOARD_ZCAL_SAMPLES; i++)
    {
        spi[i] = 8005U;
        abz[i] = 1003U;
    }
    ASSERT_TRUE(Servo_ZeroCal_CalcOffset(spi, abz, BOARD_ZCAL_SAMPLES, 1000U, &spi_lock, &offset, &span));
    ASSERT_TRUE(spi_lock == 7957U);
    ASSERT_TRUE(offset == 497);
    ASSERT_TRUE(span == 0U);

    /* 2. ABZ 16 位回绕 + SPI 跨零：lock=65535、abz=2 -> dABZ=-3 -> 16-48 = -32 -> 65504 -> 4094 */
    for (uint32_t i = 0U; i < BOARD_ZCAL_SAMPLES; i++)
    {
        spi[i] = 16U;
        abz[i] = 2U;
    }
    ASSERT_TRUE(Servo_ZeroCal_CalcOffset(spi, abz, BOARD_ZCAL_SAMPLES, 65535U, &spi_lock, &offset, &span));
    ASSERT_TRUE(spi_lock == 65504U);
    ASSERT_TRUE(offset == 4094);

    /* 3. 快照不一致时如实给出极差，由调用方按门槛拒收 */
    for (uint32_t i = 0U; i < BOARD_ZCAL_SAMPLES; i++)
    {
        spi[i] = ((i & 1U) != 0U) ? 8105U : 8005U;
        abz[i] = 1000U;
    }
    ASSERT_TRUE(Servo_ZeroCal_CalcOffset(spi, abz, BOARD_ZCAL_SAMPLES, 1000U, &spi_lock, &offset, &span));
    ASSERT_TRUE(span == 100U);
    ASSERT_TRUE(span > BOARD_ZCAL_MAX_SAMPLE_SPAN_SPI);

    /* 4. 非法入参 */
    ASSERT_TRUE(!Servo_ZeroCal_CalcOffset(spi, abz, 0U, 1000U, &spi_lock, &offset, &span));
    ASSERT_TRUE(!Servo_ZeroCal_CalcOffset(spi, abz, BOARD_ZCAL_SAMPLES + 1U, 1000U, &spi_lock, &offset, &span));
    ASSERT_TRUE(!Servo_ZeroCal_CalcOffset(NULL, abz, 1U, 1000U, &spi_lock, &offset, &span));
}

/* 驱动标定：每进入一个新阶段按表设置模拟转子 ABZ 位置（0 表示保持不变），返回终态 */
static uint8_t run_zero_cal(const uint16_t abz_by_state[ZCAL_ST_FAIL + 1], uint32_t max_ms)
{
    uint8_t last = 0xFFU;
    for (uint32_t ms = 0U; ms < max_ms; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if (st != last)
        {
            if ((st <= (uint8_t)ZCAL_ST_FAIL) && (abz_by_state[st] != 0U))
            {
                g_mock_bsp.enc_abz_cnt = abz_by_state[st];
            }
            last = st;
        }
        if ((st == (uint8_t)ZCAL_ST_DONE) || (st == (uint8_t)ZCAL_ST_FAIL))
        {
            return st;
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    return g_servo.zero_cal_state;
}

static void test_app_zero_cal_two_sided_success_enables_curr_rot(void)
{
    zero_cal_fixture();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(false, 0));
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;

    /* 负侧 915 -> 998（+83），正侧 1085 -> 1002（-83），两侧差 4，中点 1000；封波后回弹到 1003 */
    uint16_t abz_tab[ZCAL_ST_FAIL + 1];
    memset(abz_tab, 0, sizeof(abz_tab));
    abz_tab[ZCAL_ST_PREPOS_NEG] = 915U;
    abz_tab[ZCAL_ST_HOLD_NEG] = 998U;
    abz_tab[ZCAL_ST_PREPOS_POS] = 1085U;
    abz_tab[ZCAL_ST_HOLD_POS] = 1002U;
    abz_tab[ZCAL_ST_RELEASE] = 1003U;

    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_START);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_STATIC_VEC);
    ASSERT_FLOAT_NEAR(g_servo.static_theta_cmd, -BOARD_ZCAL_SIDE_RAD, 1e-6f);

    ASSERT_TRUE(!Servo_App_SetMode(SERVO_MODE_POSITION) && !Servo_App_EnablePosition());
    ASSERT_TRUE(run_zero_cal(abz_tab, 6000U) == (uint8_t)ZCAL_ST_DONE);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NONE);
    ASSERT_TRUE(g_servo.zero_cal_travel_neg == 83);
    ASSERT_TRUE(g_servo.zero_cal_travel_pos == -83);
    ASSERT_TRUE(g_servo.zero_cal_spread_abz == 4);
    ASSERT_TRUE(g_servo.zero_cal_spi_raw == 7957U);
    ASSERT_TRUE(g_servo.zero_cal_offset == 497U);
    ASSERT_TRUE(g_servo.zero_cal_span_spi == 0U);
    ASSERT_TRUE(Servo_Enc_IsZeroValid());
    ASSERT_TRUE(g_servo.enc_zero_valid == 1U);

    /* 结束后封波 IDLE、恢复原模式、SPI 从未在 MOE=1 时读取 */
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);
    ASSERT_TRUE(g_servo.drive_mode == (uint8_t)SERVO_MODE_CURR_LOCK);
    ASSERT_FLOAT_NEAR(g_servo.static_vd_cmd, 0.0f, 1e-6f);
    ASSERT_TRUE(!g_mock_bsp.enc_spi_called_while_moe);

    /* 运行期零位立即生效：SPI 8005 -> 种子 500，偏移 497 -> 机械 3 格 -> 电角 3*4/4096*2pi */
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.enc_seed_abz == 500U);
    ASSERT_FLOAT_NEAR(g_servo.enc_elec_angle_rad, 3.0f * 4.0f / 4096.0f * 6.2831853f, 1e-4f);

    /* 运行中再次请求标定被拒，CURR_ROT 不受影响 */
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_START_GATE);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_ROT);
}

static void test_app_zero_cal_rejects_bad_motion_and_interrupts(void)
{
    uint16_t abz_tab[ZCAL_ST_FAIL + 1];

    /* 1. 两侧位移都反向 -> ERR_DIR，零位保持无效 */
    zero_cal_fixture();
    memset(abz_tab, 0, sizeof(abz_tab));
    abz_tab[ZCAL_ST_PREPOS_NEG] = 1085U;
    abz_tab[ZCAL_ST_HOLD_NEG] = 1002U;
    abz_tab[ZCAL_ST_PREPOS_POS] = 915U;
    abz_tab[ZCAL_ST_HOLD_POS] = 998U;
    g_servo.zero_cal_cmd = 1U;
    ASSERT_TRUE(run_zero_cal(abz_tab, 6000U) == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_DIR);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);

    /* 2. 转子卡死（位移 0）-> ERR_TRAVEL */
    zero_cal_fixture();
    memset(abz_tab, 0, sizeof(abz_tab));
    g_servo.zero_cal_cmd = 1U;
    ASSERT_TRUE(run_zero_cal(abz_tab, 6000U) == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_TRAVEL);

    /* 3. 两侧锁定差 40 格 > 32 -> ERR_SPREAD */
    zero_cal_fixture();
    memset(abz_tab, 0, sizeof(abz_tab));
    abz_tab[ZCAL_ST_PREPOS_NEG] = 900U;
    abz_tab[ZCAL_ST_HOLD_NEG] = 980U;
    abz_tab[ZCAL_ST_PREPOS_POS] = 1100U;
    abz_tab[ZCAL_ST_HOLD_POS] = 1020U;
    g_servo.zero_cal_cmd = 1U;
    ASSERT_TRUE(run_zero_cal(abz_tab, 6000U) == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_SPREAD);
    ASSERT_TRUE(g_servo.zero_cal_spread_abz == 40);

    /* 3b. 实板 0.6 V 摩擦滞后形态（+70 / -49 / 差 28）在新门槛下通过，中点 1000 */
    zero_cal_fixture();
    memset(abz_tab, 0, sizeof(abz_tab));
    abz_tab[ZCAL_ST_PREPOS_NEG] = 916U;
    abz_tab[ZCAL_ST_HOLD_NEG] = 986U;
    abz_tab[ZCAL_ST_PREPOS_POS] = 1063U;
    abz_tab[ZCAL_ST_HOLD_POS] = 1014U;
    g_servo.zero_cal_cmd = 1U;
    ASSERT_TRUE(run_zero_cal(abz_tab, 6000U) == (uint8_t)ZCAL_ST_DONE);
    ASSERT_TRUE(g_servo.zero_cal_travel_neg == 70);
    ASSERT_TRUE(g_servo.zero_cal_travel_pos == -49);
    ASSERT_TRUE(g_servo.zero_cal_spread_abz == 28);

    /* 4. 已置 pwm_enable_cmd 时拒绝启动 */
    zero_cal_fixture();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_START_GATE);
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_LOCK);

    /* 5. 预置段写 zero_cal_cmd = 2 中止 -> 当拍封波 */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    for (uint32_t ms = 0U; ms < 100U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_PREPOS_NEG);
    g_servo.zero_cal_cmd = 2U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_ABORTED);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 6. 斜坡段用户手动写 pwm_enable_cmd = 0 -> ERR_NOT_RUNNING，不会被标定重新开波 */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    for (uint32_t ms = 0U; ms < 500U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_RAMP_NEG);
    g_servo.pwm_enable_cmd = 0U;
    for (uint32_t ms = 0U; ms < 3U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NOT_RUNNING);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 7. 标定中故障锁存 -> ERR_FAULT */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    for (uint32_t ms = 0U; ms < 100U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    Servo_Fault_Latch(SERVO_FAULT_OCP_SW);
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_FAULT);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
}

static void test_app_zero_cal_p0_settle_range_and_wraparound(void)
{
    /* 1. 负侧 100 ms 静止窗内 0 -> +10 -> 0（首尾差 0、全窗极差 10 > 2）必须判 NOT_SETTLED */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    uint32_t hold_neg_ms = 0U;
    for (uint32_t ms = 0U; ms < 2500U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if (st == (uint8_t)ZCAL_ST_PREPOS_NEG)
        {
            g_mock_bsp.enc_abz_cnt = 915U;
        }
        else if (st == (uint8_t)ZCAL_ST_HOLD_NEG)
        {
            hold_neg_ms++;
            if (hold_neg_ms == 450U)
            {
                g_mock_bsp.enc_abz_cnt = 1008U; /* 静止窗中段晃出 +10 格 */
            }
            else
            {
                g_mock_bsp.enc_abz_cnt = 998U; /* 起点与终点均回到 998 */
            }
        }
        if ((st == (uint8_t)ZCAL_ST_DONE) || (st == (uint8_t)ZCAL_ST_FAIL))
        {
            break;
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NOT_SETTLED);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());

    /* 2. 正侧静止窗跨 16 位回绕 65535 -> 0 -> 1（全窗极差恰好 2 <= 2）通过并标定成功 */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    uint32_t hold_pos_ms = 0U;
    for (uint32_t ms = 0U; ms < 4000U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if (st == (uint8_t)ZCAL_ST_PREPOS_NEG)
        {
            g_mock_bsp.enc_abz_cnt = 65450U;
        }
        else if (st == (uint8_t)ZCAL_ST_HOLD_NEG)
        {
            g_mock_bsp.enc_abz_cnt = 65533U; /* +83 格 */
        }
        else if (st == (uint8_t)ZCAL_ST_PREPOS_POS)
        {
            g_mock_bsp.enc_abz_cnt = 82U;
        }
        else if (st == (uint8_t)ZCAL_ST_HOLD_POS)
        {
            hold_pos_ms++;
            if (hold_pos_ms < 420U)
            {
                g_mock_bsp.enc_abz_cnt = 65535U; /* -83 格，跨 0 回绕 */
            }
            else if (hold_pos_ms < 460U)
            {
                g_mock_bsp.enc_abz_cnt = 0U; /* +1 格 */
            }
            else
            {
                g_mock_bsp.enc_abz_cnt = 1U; /* +2 格，全窗极差 = 2 */
            }
        }
        if ((st == (uint8_t)ZCAL_ST_DONE) || (st == (uint8_t)ZCAL_ST_FAIL))
        {
            break;
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_DONE);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NONE);
    ASSERT_TRUE(Servo_Enc_IsZeroValid());

    /* 3. 正侧静止窗跨 16 位回绕 65535 -> 0 -> 2（全窗极差 3 > 2）必须判 NOT_SETTLED（且不沿用旧零位） */
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_START);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    hold_pos_ms = 0U;
    for (uint32_t ms = 0U; ms < 4000U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if (st == (uint8_t)ZCAL_ST_PREPOS_NEG)
        {
            g_mock_bsp.enc_abz_cnt = 65450U;
        }
        else if (st == (uint8_t)ZCAL_ST_HOLD_NEG)
        {
            g_mock_bsp.enc_abz_cnt = 65533U;
        }
        else if (st == (uint8_t)ZCAL_ST_PREPOS_POS)
        {
            g_mock_bsp.enc_abz_cnt = 82U;
        }
        else if (st == (uint8_t)ZCAL_ST_HOLD_POS)
        {
            hold_pos_ms++;
            if (hold_pos_ms < 420U)
            {
                g_mock_bsp.enc_abz_cnt = 65535U;
            }
            else if (hold_pos_ms < 460U)
            {
                g_mock_bsp.enc_abz_cnt = 0U;
            }
            else
            {
                g_mock_bsp.enc_abz_cnt = 2U; /* 全窗极差 = 3 > 2 */
            }
        }
        if ((st == (uint8_t)ZCAL_ST_DONE) || (st == (uint8_t)ZCAL_ST_FAIL))
        {
            break;
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NOT_SETTLED);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    ASSERT_TRUE(g_servo.enc_zero_valid == 0U);
}

static void test_app_zero_cal_p0_recal_revoke_ownership_and_last_frame_break(void)
{
    uint16_t ok_tab[ZCAL_ST_FAIL + 1];
    memset(ok_tab, 0, sizeof(ok_tab));
    ok_tab[ZCAL_ST_PREPOS_NEG] = 915U;
    ok_tab[ZCAL_ST_HOLD_NEG] = 998U;
    ok_tab[ZCAL_ST_PREPOS_POS] = 1085U;
    ok_tab[ZCAL_ST_HOLD_POS] = 1002U;
    ok_tab[ZCAL_ST_RELEASE] = 1000U;

    /* 1. 首次标定成功 -> 重标定失败/中止后旧零位必须失效，拒开 CURR_ROT */
    zero_cal_fixture();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.zero_cal_cmd = 1U;
    ASSERT_TRUE(run_zero_cal(ok_tab, 6000U) == (uint8_t)ZCAL_ST_DONE);
    ASSERT_TRUE(Servo_Enc_IsZeroValid());
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();

    /* 重标定卡死失败：旧零位不得回退生效 */
    uint16_t stall_tab[ZCAL_ST_FAIL + 1];
    memset(stall_tab, 0, sizeof(stall_tab));
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(!Servo_Enc_IsZeroValid()); /* 启动即撤销旧零位 */
    ASSERT_TRUE(run_zero_cal(stall_tab, 6000U) == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_TRAVEL);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 再次标定成功后重标定中途写 2 中止：同样不沿用旧零位 */
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_START);
    ASSERT_TRUE(run_zero_cal(ok_tab, 6000U) == (uint8_t)ZCAL_ST_DONE);
    ASSERT_TRUE(Servo_Enc_IsZeroValid());
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    g_servo.zero_cal_cmd = 1U;
    for (uint32_t ms = 0U; ms < 50U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    g_servo.zero_cal_cmd = 2U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_ABORTED);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());

    /* 2. 独占 Vd/角度/模式（子毫秒篡改无效）+ 释放/采样期排他开波 + 退出同轮吞掉残留开波请求 */
    zero_cal_fixture();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.zero_cal_cmd = 1U;
    bool checked_subms_tamper = false;
    bool checked_release_block = false;
    bool injected_exit_enable = false;
    uint32_t sample_ms = 0U;
    for (uint32_t ms = 0U; ms < 6000U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if ((st <= (uint8_t)ZCAL_ST_FAIL) && (ok_tab[st] != 0U))
        {
            g_mock_bsp.enc_abz_cnt = ok_tab[st];
        }

        if ((st == (uint8_t)ZCAL_ST_PREPOS_NEG) && !checked_subms_tamper)
        {
            /* 两次 1 ms 之间外部篡改 Live Watch Vd=0、theta=3.0、mode=CURR_ROT */
            g_servo.static_vd_cmd = 0.0f;
            g_servo.static_theta_cmd = 3.0f;
            g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
            Servo_App_Poll();      /* 子毫秒轮询：不走 zero_cal_step_1ms，直接 publish_cmd_snapshot */
            Servo_App_OnAdcIrq();  /* ISR 消费快照：仍应是标定自身的 -30° 与非零 Vd */
            ASSERT_FLOAT_NEAR(g_servo.vf_theta_e, -BOARD_ZCAL_SIDE_RAD, 1e-5f);
            ASSERT_TRUE(fabsf(g_servo.duty[0] - 0.5f) > 0.005f);
            checked_subms_tamper = true;
        }

        if ((st == (uint8_t)ZCAL_ST_RELEASE) && !checked_release_block)
        {
            g_servo.pwm_enable_cmd = 1U;
            Servo_App_Poll(); /* 子毫秒外部开波请求应被立即压回 0 */
            ASSERT_TRUE(!g_mock_bsp.moe_enabled);
            ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
            ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);
            checked_release_block = true;
        }

        if (st == (uint8_t)ZCAL_ST_SAMPLE)
        {
            sample_ms++;
            if (sample_ms == (BOARD_ZCAL_SAMPLES * BOARD_ZCAL_SAMPLE_GAP_MS))
            {
                /* 末帧进入标定退出同轮前写入外部开波请求，退出同轮必须吞掉该旧请求 */
                g_servo.pwm_enable_cmd = 1U;
                injected_exit_enable = true;
            }
        }

        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();

        if ((g_servo.zero_cal_state == (uint8_t)ZCAL_ST_DONE) ||
            (g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL))
        {
            break;
        }
    }
    ASSERT_TRUE(checked_subms_tamper);
    ASSERT_TRUE(checked_release_block);
    ASSERT_TRUE(injected_exit_enable);
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_DONE);
    ASSERT_TRUE(g_servo.drive_mode == (uint8_t)SERVO_MODE_CURR_ROT);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE); /* 退出同轮绝不自动开波 */
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);

    /* 退出后需要新的外部使能请求才能进入 CURR_ROT */
    g_servo.pwm_enable_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_ROT);
    ASSERT_TRUE(g_mock_bsp.moe_enabled);

    /* 3. 末帧 SPI 读帧期间触发 Break：严禁提交新零位或报 DONE */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    sample_ms = 0U;
    bool armed_last_break = false;
    for (uint32_t ms = 0U; ms < 6000U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if ((st <= (uint8_t)ZCAL_ST_FAIL) && (ok_tab[st] != 0U))
        {
            g_mock_bsp.enc_abz_cnt = ok_tab[st];
        }
        if (st == (uint8_t)ZCAL_ST_SAMPLE)
        {
            sample_ms++;
            if (sample_ms == (BOARD_ZCAL_SAMPLES * BOARD_ZCAL_SAMPLE_GAP_MS))
            {
                g_mock_bsp.inject_break_on_next_spi_read = true;
                armed_last_break = true;
            }
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        if ((g_servo.zero_cal_state == (uint8_t)ZCAL_ST_DONE) ||
            (g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL))
        {
            break;
        }
    }
    ASSERT_TRUE(armed_last_break);
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_FAULT);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    ASSERT_TRUE(g_servo.enc_zero_valid == 0U);

    /* 4. 提交点 PRIMASK 前触发 Break：Servo_Enc_SetZeroValid 必须拒收并不写 s_zero_valid */
    zero_cal_fixture();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(false, 0));
    g_mock_bsp.inject_break_before_fault_critical = true;
    ASSERT_TRUE(!Servo_Enc_SetZeroValid(true, 497));
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    ASSERT_TRUE(Servo_Fault_HasAny());
}

static void test_app_zero_cal_gate2_counterexamples(void)
{
    uint16_t ok_tab[ZCAL_ST_FAIL + 1];
    memset(ok_tab, 0, sizeof(ok_tab));
    ok_tab[ZCAL_ST_PREPOS_NEG] = 915U;
    ok_tab[ZCAL_ST_HOLD_NEG] = 998U;
    ok_tab[ZCAL_ST_PREPOS_POS] = 1085U;
    ok_tab[ZCAL_ST_HOLD_POS] = 1002U;
    ok_tab[ZCAL_ST_RELEASE] = 1000U;

    /* 1. 显式非法标定电压（0 / 负值 / NaN）必须直接拒开，绝不回退为最大 0.90 V 请求开波 */
    const float bad_vds[3] = {0.0f, -0.5f, NAN};
    for (uint32_t i = 0U; i < 3U; i++)
    {
        zero_cal_fixture();
        g_servo.zero_cal_vd_cmd = bad_vds[i];
        g_servo.zero_cal_cmd = 1U;
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
        ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_START_GATE);
        ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
        ASSERT_TRUE(!g_mock_bsp.moe_enabled);
        ASSERT_TRUE(g_mock_bsp.request_moe_cnt == 0U);
    }

    /* 2. 静止窗 0 -> -1 -> +2 -> 0：相对起点最大绝对偏差仅 2，但全窗极差 = 3 > 2 必须拒收 */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    uint32_t hold_neg_ms = 0U;
    for (uint32_t ms = 0U; ms < 2500U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if (st == (uint8_t)ZCAL_ST_PREPOS_NEG)
        {
            g_mock_bsp.enc_abz_cnt = 915U;
        }
        else if (st == (uint8_t)ZCAL_ST_HOLD_NEG)
        {
            hold_neg_ms++;
            if (hold_neg_ms < 420U)
            {
                g_mock_bsp.enc_abz_cnt = 1000U;
            }
            else if (hold_neg_ms < 450U)
            {
                g_mock_bsp.enc_abz_cnt = 999U; /* -1 */
            }
            else if (hold_neg_ms < 480U)
            {
                g_mock_bsp.enc_abz_cnt = 1002U; /* +2，全窗极差 = 3 > 2 */
            }
            else
            {
                g_mock_bsp.enc_abz_cnt = 1000U; /* 回到 0 */
            }
        }
        if ((st == (uint8_t)ZCAL_ST_DONE) || (st == (uint8_t)ZCAL_ST_FAIL))
        {
            break;
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NOT_SETTLED);

    /* 3. 同 tick 手动封波后再写 1：绝不重开同一轮标定，断言 request_moe_cnt 不增加 */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    for (uint32_t ms = 0U; ms < 500U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_RAMP_NEG);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    const uint32_t moe_req_before = g_mock_bsp.request_moe_cnt;
    const uint32_t tick_locked = BSP_Power_GetTickMs();
    /* 固定同一个 tick：写 0 -> Poll -> 写 1 -> Poll */
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(BSP_Power_GetTickMs() == tick_locked);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(BSP_Power_GetTickMs() == tick_locked);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_mock_bsp.request_moe_cnt == moe_req_before);
    /* 下一毫秒状态机必然以 NOT_RUNNING 终止 */
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NOT_RUNNING);
    ASSERT_TRUE(g_mock_bsp.request_moe_cnt == moe_req_before);

    /* 4. SPI 整窗全 0x0000 / 全 0xFFFF 坏轨拒收（纯函数 + 首次标定 + 已 ready 重标），同时保留合法单帧 0 跨零 */
    {
        uint16_t spi_zero[BOARD_ZCAL_SAMPLES];
        uint16_t spi_ffff[BOARD_ZCAL_SAMPLES];
        uint16_t spi_cross[BOARD_ZCAL_SAMPLES];
        uint16_t abz_flat[BOARD_ZCAL_SAMPLES];
        uint16_t spi_lock = 0U;
        int32_t offset = 0;
        uint32_t span = 0U;
        for (uint32_t i = 0U; i < BOARD_ZCAL_SAMPLES; i++)
        {
            spi_zero[i] = 0x0000U;
            spi_ffff[i] = 0xFFFFU;
            spi_cross[i] = ((i & 1U) == 0U) ? 0x0000U : 0xFFFFU; /* 跨零合法单帧 0/FFFF */
            abz_flat[i] = 1003U;
        }
        ASSERT_TRUE(!Servo_ZeroCal_CalcOffset(spi_zero, abz_flat, BOARD_ZCAL_SAMPLES, 1000U, &spi_lock, &offset, &span));
        ASSERT_TRUE(!Servo_ZeroCal_CalcOffset(spi_ffff, abz_flat, BOARD_ZCAL_SAMPLES, 1000U, &spi_lock, &offset, &span));
        ASSERT_TRUE(Servo_ZeroCal_CalcOffset(spi_cross, abz_flat, BOARD_ZCAL_SAMPLES, 1000U, &spi_lock, &offset, &span));

        /* 4a. 首次标定：SPI 卡死全 0 必须报 ZCAL_ERR_SPI 且不置零位有效 */
        zero_cal_fixture();
        g_mock_bsp.enc_spi_raw = 0x0000U;
        g_servo.zero_cal_cmd = 1U;
        ASSERT_TRUE(run_zero_cal(ok_tab, 6000U) == (uint8_t)ZCAL_ST_FAIL);
        ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_SPI);
        ASSERT_TRUE(!Servo_Enc_IsZeroValid());

        /* 4b. 已 enc_ready 后重标定：先正常标定并跑过冷启动种子，再以全 0xFFFF 重标定 -> 拒收且旧零位不沿用 */
        zero_cal_fixture();
        g_mock_bsp.enc_spi_raw = 8005U;
        g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
        g_servo.zero_cal_cmd = 1U;
        ASSERT_TRUE(run_zero_cal(ok_tab, 6000U) == (uint8_t)ZCAL_ST_DONE);
        ASSERT_TRUE(Servo_Enc_IsZeroValid());
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        g_servo.pwm_enable_cmd = 1U;
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
        ASSERT_TRUE(Servo_Enc_IsReady());
        g_servo.pwm_enable_cmd = 0U;
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);

        /* 已 ready 态回滚检验：提交前 Break 抢占必须回滚 s_enc 电角度且 s_zero_valid 保持无效 */
        const float elec_before = Servo_Enc_GetElecAngle();
        ASSERT_TRUE(Servo_Enc_SetZeroValid(false, 0));
        g_mock_bsp.inject_break_before_fault_critical = true;
        ASSERT_TRUE(!Servo_Enc_SetZeroValid(true, 1234));
        ASSERT_TRUE(!Servo_Enc_IsZeroValid());
        ASSERT_FLOAT_NEAR(Servo_Enc_GetElecAngle(), elec_before, 1e-6f);

        /* 重新初始化到已 ready 态（seed_abz = 8005/16 = 500），再以平滑运动 + 全 0xFFFF 坏轨重标定 */
        zero_cal_fixture();
        g_mock_bsp.enc_spi_raw = 8005U;
        g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
        g_servo.zero_cal_cmd = 1U;
        ASSERT_TRUE(run_zero_cal(ok_tab, 6000U) == (uint8_t)ZCAL_ST_DONE);
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        g_servo.pwm_enable_cmd = 1U;
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        ASSERT_TRUE(Servo_Enc_IsReady());
        g_servo.pwm_enable_cmd = 0U;
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();

        uint16_t smooth_tab[ZCAL_ST_FAIL + 1];
        memset(smooth_tab, 0, sizeof(smooth_tab));
        smooth_tab[ZCAL_ST_PREPOS_NEG] = 415U;
        smooth_tab[ZCAL_ST_RAMP_NEG] = 498U;
        smooth_tab[ZCAL_ST_HOLD_NEG] = 498U;
        smooth_tab[ZCAL_ST_PREPOS_POS] = 585U;
        smooth_tab[ZCAL_ST_RAMP_POS] = 502U;
        smooth_tab[ZCAL_ST_HOLD_POS] = 502U;
        smooth_tab[ZCAL_ST_RELEASE] = 500U;

        g_mock_bsp.enc_spi_raw = 0xFFFFU;
        g_servo.zero_cal_cmd = 1U;
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_START);
        for (uint32_t ms = 0U; ms < 6000U; ms++)
        {
            const uint8_t st = g_servo.zero_cal_state;
            if ((st == (uint8_t)ZCAL_ST_DONE) || (st == (uint8_t)ZCAL_ST_FAIL))
            {
                break;
            }
            if ((st <= (uint8_t)ZCAL_ST_FAIL) && (smooth_tab[st] != 0U))
            {
                const int16_t diff = (int16_t)(uint16_t)(smooth_tab[st] - g_mock_bsp.enc_abz_cnt);
                if (diff > 0)
                {
                    g_mock_bsp.enc_abz_cnt = (uint16_t)(g_mock_bsp.enc_abz_cnt + 1U);
                }
                else if (diff < 0)
                {
                    g_mock_bsp.enc_abz_cnt = (uint16_t)(g_mock_bsp.enc_abz_cnt - 1U);
                }
            }
            MockBsp_AdvanceMs(1U);
            Servo_App_Poll();
        }
        ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
        ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_SPI);
        ASSERT_TRUE(!Servo_Enc_IsZeroValid());
        ASSERT_TRUE(!Servo_Fault_HasAny());
    }

    /* 5. 置 valid 解锁 IRQ -> 写 DONE 之间触发挂起 Break：撤销 valid 并报 FAIL/FAULT，绝不同时呈 FAULT+DONE */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    uint32_t sample_ms = 0U;
    bool reached_last_sample = false;
    for (uint32_t ms = 0U; ms < 6000U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if ((st <= (uint8_t)ZCAL_ST_FAIL) && (ok_tab[st] != 0U))
        {
            g_mock_bsp.enc_abz_cnt = ok_tab[st];
        }
        if (st == (uint8_t)ZCAL_ST_SAMPLE)
        {
            sample_ms++;
            if (sample_ms == (BOARD_ZCAL_SAMPLES * BOARD_ZCAL_SAMPLE_GAP_MS))
            {
                /* 已完成 15 帧采样，第 32 ms 步进将读第 16 帧并走提交点；在 SetZeroValid 解锁 PRIMASK 瞬间注入 Break */
                g_mock_bsp.inject_break_on_exit_fault_critical = true;
                const ServoZeroCalIn_t zin = {false, false};
                ServoZeroCalOut_t zout;
                Servo_ZeroCal_Step1ms(&zin, &zout);
                reached_last_sample = true;
                break;
            }
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(reached_last_sample);
    ServoZeroCalResult_t zres;
    Servo_ZeroCal_GetResult(&zres);
    ASSERT_TRUE(zres.state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(zres.err == (uint8_t)ZCAL_ERR_FAULT);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    ASSERT_TRUE(Servo_Fault_HasAny());

    /* 6. 第二段 PRIMASK 提交边界前硬件 BIF 已置位但软件 Break ISR 尚未执行：必须撤销 valid 并报 FAIL/FAULT */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    sample_ms = 0U;
    reached_last_sample = false;
    for (uint32_t ms = 0U; ms < 6000U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if ((st <= (uint8_t)ZCAL_ST_FAIL) && (ok_tab[st] != 0U))
        {
            g_mock_bsp.enc_abz_cnt = ok_tab[st];
        }
        if (st == (uint8_t)ZCAL_ST_SAMPLE)
        {
            sample_ms++;
            if (sample_ms == (BOARD_ZCAL_SAMPLES * BOARD_ZCAL_SAMPLE_GAP_MS))
            {
                /* 第一次置 valid 解锁后仅置位硬件 BIF 挂起，不运行软件 Break ISR */
                g_mock_bsp.inject_hw_break_pending_on_exit_fault_critical = true;
                const ServoZeroCalIn_t zin = {false, false};
                ServoZeroCalOut_t zout;
                Servo_ZeroCal_Step1ms(&zin, &zout);
                reached_last_sample = true;
                break;
            }
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(reached_last_sample);
    ASSERT_TRUE(!Servo_Fault_HasAny()); /* 证明此时软件故障掩码仍未锁存 */
    ASSERT_TRUE(BSP_Power_IsHwBreakPending());
    Servo_ZeroCal_GetResult(&zres);
    ASSERT_TRUE(zres.state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(zres.err == (uint8_t)ZCAL_ERR_FAULT);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
}

int main(void)
{
    RUN_TEST(test_zero_cal_calc_offset_pure);
    RUN_TEST(test_app_zero_cal_two_sided_success_enables_curr_rot);
    RUN_TEST(test_app_zero_cal_rejects_bad_motion_and_interrupts);
    RUN_TEST(test_app_zero_cal_p0_settle_range_and_wraparound);
    RUN_TEST(test_app_zero_cal_p0_recal_revoke_ownership_and_last_frame_break);
    RUN_TEST(test_app_zero_cal_gate2_counterexamples);

    TEST_SUMMARY();
}
