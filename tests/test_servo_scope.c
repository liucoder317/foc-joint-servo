#include "test_servo_fixture.h"
#include "bsp_power.h"
#include <stdio.h>

static const ServoScopeFrame_t frame = {.seq = 17U, .iq_meas = 0.25f, .vbus = 24.0f};

static const ServoCalScopeCfg_t full_cfg = {
    .zero_counts = -5000000001LL, .zero_mech_abz = 17U, .run_id = 42U,
    .map_kind = CAL_BIN_MAP_FULL_360, .dir_sign = 1, .speed_rad_s = 2.0f,
    .iq_limit_a = 1.0f, .cycles = 3U, .deadtime_v = 0.22f};

static void scope_fixture(void)
{
    MockBsp_Reset();
    Servo_Fault_Init();
    Servo_Scope_Init();
}

static uint32_t sample_count(void)
{
    uint32_t count = UINT32_MAX;
    Servo_Scope_GetSnapshot(NULL, &count);
    return count;
}

/* 预留后、清零前模拟 ADC 与 Break。主机钩子只在两级中断屏蔽均解除后执行。 */
static bool saw_preparing;
static void interrupt_preparation(void)
{
    saw_preparing = true;
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_CAL_BINS);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_PREPARING);
    ASSERT_TRUE(!Servo_Scope_CanCapture(SCOPE_OWNER_WAVEFORM));
    ASSERT_TRUE(!Servo_Scope_CanCapture(SCOPE_OWNER_CAL_BINS));
    ASSERT_TRUE(!Servo_Scope_Arm() && !Servo_Scope_ArmCalBins(&full_cfg));
    Servo_Scope_CaptureSampleFromIsr(&frame, false);
    ASSERT_TRUE(sample_count() == 0U);
    Servo_App_OnBreakIrq();
}

static void test_prepare_break_rolls_back(void)
{
    scope_fixture();
    saw_preparing = false;
    g_mock_bsp.exit_critical_hook = interrupt_preparation;
    ASSERT_TRUE(!Servo_Scope_ArmCalBins(&full_cfg));
    ASSERT_TRUE(saw_preparing && Servo_Fault_HasAny());
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE);
    ASSERT_TRUE(!Servo_Scope_ArmCalBins(&full_cfg));
}

static void test_prepare_rechecks_fault_on_publish(void)
{
    scope_fixture();
    g_mock_bsp.inject_break_before_fault_critical = true;
    ASSERT_TRUE(!Servo_Scope_ArmCalBins(&full_cfg));
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE);
    scope_fixture();
    g_mock_bsp.hw_break_pending = true;
    ASSERT_TRUE(!Servo_Scope_ArmCalBins(&full_cfg));
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
}

/* 注入同一预留周期内置位又清除的软故障，隔离验证代次检查。 */
static void latch_and_clear_ovp(void)
{
    Servo_Fault_Latch(SERVO_FAULT_OVP);
    const uint32_t saved = BSP_Power_EnterFaultCritical();
    const bool cleared = Servo_Fault_TryClearLocked(SERVO_FAULT_OVP, Servo_Fault_GetGeneration());
    BSP_Power_ExitFaultCritical(saved);
    ASSERT_TRUE(cleared);
}

static void test_prepare_rejects_changed_generation(void)
{
    scope_fixture();
    g_mock_bsp.exit_critical_hook = latch_and_clear_ovp;
    ASSERT_TRUE(!Servo_Scope_ArmCalBins(&full_cfg));
    ASSERT_TRUE(!Servo_Fault_HasAny() && Servo_Fault_GetGeneration() == 1U);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE && Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&full_cfg));
}

static void test_cal_arm_cancel_before_first_sample(void)
{
    scope_fixture();
    ASSERT_TRUE(!Servo_Scope_CanCapture(SCOPE_OWNER_NONE));
    ASSERT_TRUE(!Servo_Scope_CanCapture(SCOPE_OWNER_WAVEFORM));
    ASSERT_TRUE(!Servo_Scope_CanCapture(SCOPE_OWNER_CAL_BINS));
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&full_cfg));
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_RECORDING);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_CAL_BINS);
    ASSERT_TRUE(Servo_Scope_CanCapture(SCOPE_OWNER_CAL_BINS));
    ASSERT_TRUE(!Servo_Scope_Arm() && !Servo_Scope_ArmCalBins(&full_cfg));
    ASSERT_TRUE(!Servo_Scope_StartExport());
    ASSERT_TRUE(Servo_Scope_CancelCalArm());
    ASSERT_TRUE(!Servo_Scope_CancelCalArm());
    ASSERT_TRUE(Servo_Scope_Arm());
    ASSERT_TRUE(!Servo_Scope_CancelCalArm());
}

static void test_cal_blocks_waveform_and_gap_writes(void)
{
    scope_fixture();
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&full_cfg));
    Servo_Scope_CaptureFromIsr(&frame);
    Servo_Scope_CaptureSampleFromIsr(&frame, true);
    Servo_Scope_CaptureSampleFromIsr(&frame, false);
    ASSERT_TRUE(sample_count() == 0U);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_RECORDING);
    ASSERT_TRUE(!Servo_Scope_CanCapture(SCOPE_OWNER_WAVEFORM));
    ASSERT_TRUE(!Servo_Scope_CanCapture(SCOPE_OWNER_NONE));
    ASSERT_TRUE(!Servo_Scope_CanCapture((ServoScopeOwner_t)99));
}

static void test_waveform_rejects_cal_writer_before_and_after_first_frame(void)
{
    scope_fixture();
    ASSERT_TRUE(Servo_Scope_ArmWithDecim(20U, true));
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_WAVEFORM);
    ASSERT_TRUE(Servo_Scope_CanCapture(SCOPE_OWNER_WAVEFORM));
    ASSERT_TRUE(!Servo_Scope_CanCapture(SCOPE_OWNER_CAL_BINS));
    Servo_Scope_CaptureFromIsr(&frame);
    ASSERT_TRUE(sample_count() == 1U && Servo_Scope_GetState() == SCOPE_RECORDING);
    ASSERT_TRUE(Servo_Scope_CanCapture(SCOPE_OWNER_WAVEFORM));
    ASSERT_TRUE(!Servo_Scope_CanCapture(SCOPE_OWNER_CAL_BINS));
    ASSERT_TRUE(!Servo_Scope_ArmCalBins(&full_cfg));
}

static void test_waveform_failed_export_retains_owner(void)
{
    scope_fixture();
    ASSERT_TRUE(Servo_Scope_Arm());
    for (unsigned i = 0; i < BOARD_SCOPE_FRAMES; ++i)
    {
        Servo_Scope_CaptureFromIsr(&frame);
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    ASSERT_TRUE(!Servo_Scope_ArmCalBins(&full_cfg));
    ASSERT_TRUE(!Servo_Scope_CanCapture(SCOPE_OWNER_WAVEFORM));
    ASSERT_TRUE(Servo_Scope_StartExport());
    ASSERT_TRUE(!Servo_Scope_CanCapture(SCOPE_OWNER_WAVEFORM));
    ASSERT_TRUE(!Servo_Scope_ArmCalBins(&full_cfg));
    g_mock_bsp.uart_ok = false;
    bool finished = false;
    ASSERT_TRUE(!Servo_Scope_PollExport(&finished) && finished);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_WAVEFORM);
    ASSERT_TRUE(!Servo_Scope_ArmCalBins(&full_cfg));
    g_mock_bsp.uart_ok = true;
    ASSERT_TRUE(Servo_Scope_StartExport());
    for (unsigned i = 0; i < BOARD_SCOPE_FRAMES; ++i)
    {
        ASSERT_TRUE(Servo_Scope_PollExport(&finished));
        ASSERT_TRUE(finished == (i + 1U == BOARD_SCOPE_FRAMES));
    }
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "17,0.0000,0.0000,0.2500,") != NULL);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&full_cfg));
}

/* 标定导出为四行元数据、一行列名和固定的 256 行数据。 */
#define CAL_CSV_LINES (5U + BOARD_SCOPE_FRAMES)

static bool freeze_cal(uint32_t reason, uint32_t mask)
{
    const uint32_t saved = BSP_Power_EnterFaultCritical();
    const bool frozen = Servo_Scope_FreezeCalBinsLocked(reason, mask);
    BSP_Power_ExitFaultCritical(saved);
    return frozen;
}

static bool export_cal(void)
{
    if (!Servo_Scope_StartCalExport())
    {
        return false;
    }
    for (unsigned i = 0; i < CAL_CSV_LINES; ++i)
    {
        bool done = false;
        const uint32_t before = g_mock_bsp.uart_lines;
        if (!Servo_Scope_PollCalExport(&done) || (done != (i + 1U == CAL_CSV_LINES)) ||
            (g_mock_bsp.uart_lines != before + 1U))
        {
            return false;
        }
    }
    return Servo_Scope_CalExportOk() && (Servo_Scope_GetState() == SCOPE_IDLE) &&
           (Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
}

typedef struct
{
    unsigned count;
    float iq, std, vq, speed, vbus, id;
    unsigned flags;
} CalCsvRow_t;

static bool read_bin(unsigned index, CalCsvRow_t *row)
{
    const char *line = g_mock_bsp.uart_buf;
    for (unsigned i = 0; i < index + 5U; i++)
    {
        line = strchr(line, '\n');
        if (line == NULL)
        {
            return false;
        }
        ++line;
    }
    unsigned bin = 0;
    return (sscanf(line, "%u,%u,%f,%f,%f,%f,%f,%f,%u", &bin, &row->count, &row->iq, &row->std,
                   &row->vq, &row->speed, &row->vbus, &row->id, &row->flags) == 9) && (bin == index);
}

static void test_cal_cfg_and_wrong_owner(void)
{
    scope_fixture();
    ServoCalScopeCfg_t bad = full_cfg;
    bad.speed_rad_s = NAN;
    ASSERT_TRUE(!Servo_Scope_ArmCalBins(NULL) && !Servo_Scope_ArmCalBins(&bad));
    bad = full_cfg;
    bad.map_kind = CAL_BIN_MAP_SWING_BIDIR;
    bad.dir_sign = 0;
    ASSERT_TRUE(!Servo_Scope_ArmCalBins(&bad));
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    ASSERT_TRUE(Servo_Scope_Arm());
    Servo_Scope_CaptureFromIsr(&frame);
    const ServoCalSample_t sample = {.iq_a = 0.5f};
    Servo_Scope_AccumCalBinFromIsr(&sample);
    ASSERT_TRUE(!freeze_cal(0U, 0U));
    ASSERT_TRUE(!Servo_Scope_StartCalExport());
    ASSERT_TRUE(!Servo_Scope_PollCalExport(NULL));
    ASSERT_TRUE(sample_count() == 1U && Servo_Scope_GetOwner() == SCOPE_OWNER_WAVEFORM);
}

/* 模拟冻结前运行代际失效。 */
static bool stale_speed_session(void)
{
    return g_mock_bsp.primask_depth == 0U;
}

static void test_cal_last_window_rechecks_fault_and_generation(void)
{
    ServoCalScopeCfg_t cfg = full_cfg;
    cfg.target_ticks = 1U;
    cfg.cycles = 0U;
    cfg.speed_valid = stale_speed_session;
    for (unsigned fault = 0; fault < 2U; ++fault)
    {
        scope_fixture();
        ASSERT_TRUE(Servo_Scope_ArmCalBins(&cfg));
        g_mock_bsp.inject_break_before_fault_critical = fault != 0U;
        Servo_Scope_AccumCalBinFromIsr(NULL);
        ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
        ASSERT_TRUE(Servo_Scope_CalFinishReason() == (fault ? 2U : 1U));
        ASSERT_TRUE(Servo_Fault_HasAny() == (fault != 0U));
    }
}

static void test_cal_pi_ripple(void)
{
    scope_fixture();
    ServoCalScopeCfg_t cfg = full_cfg;
    cfg.target_ticks = 2U;
    cfg.cycles = 0U;
    ServoCalSample_t s = {.position_counts = 4, .pi_feedback_a = 0.25f, .vbus_v = 24.0f};
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&cfg));
    Servo_Scope_AccumCalBinFromIsr(&s);
    s.pi_feedback_a = 0.75f;
    Servo_Scope_AccumCalBinFromIsr(&s);
    ASSERT_TRUE(export_cal());
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "pi_pp_a=0.5\r\n"));
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "pi_rms_a=0.25\r\n"));
}

static void test_cal_fixed_time_counts_gaps_and_latches_metadata(void)
{
    scope_fixture();
    ServoCalScopeCfg_t cfg = full_cfg;
    cfg.target_ticks = SERVO_SCOPE_CAL_SPEED_TICKS;
    g_mock_bsp.moe_enabled = true;
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&cfg));
    cfg.run_id = 99U;
    cfg.target_ticks = 1U;
    for (unsigned i = 1; i < 2000U; ++i)
    {
        Servo_Scope_AccumCalBinFromIsr(NULL);
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_RECORDING && !Servo_Scope_CancelCalArm());
    Servo_Scope_AccumCalBinFromIsr(NULL);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL && g_mock_bsp.moe_enabled);
    Servo_Scope_AccumCalBinFromIsr(NULL);
    ASSERT_TRUE(sample_count() == 2000U);
    ASSERT_TRUE(!Servo_Scope_StartCalExport());
    g_mock_bsp.moe_enabled = false;
    ASSERT_TRUE(!Servo_Scope_StartExport() && !Servo_Scope_Arm());
    ASSERT_TRUE(export_cal());
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "# run_id=42,map_kind=0,zero_counts=-5000000001,zero_mech_abz=17") != NULL);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "sample_ticks=2000\r\n") != NULL);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "valid_samples=0,fault_mask=0,flags_summary=64\r\n") != NULL);
    CalCsvRow_t row;
    ASSERT_TRUE(read_bin(255U, &row) && row.count == 0U && isnan(row.iq) && isnan(row.std));
}

static void test_cal_export_retry_and_cross_poll(void)
{
    scope_fixture();
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&full_cfg));
    ASSERT_TRUE(freeze_cal(7U, SERVO_FAULT_OVP));
    ASSERT_TRUE(!freeze_cal(0U, 0U));
    ASSERT_TRUE(Servo_Scope_StartCalExport());
    bool done = true;
    ASSERT_TRUE(!Servo_Scope_PollExport(&done) && !done && g_mock_bsp.uart_lines == 0U);
    ASSERT_TRUE(Servo_Scope_PollCalExport(&done) && !done);
    g_mock_bsp.uart_ok = false;
    ASSERT_TRUE(!Servo_Scope_PollCalExport(&done) && done);
    ASSERT_TRUE(!Servo_Scope_CalExportOk() && Servo_Scope_GetState() == SCOPE_FULL);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_CAL_BINS && !Servo_Scope_Arm());
    g_mock_bsp.uart_ok = true;
    g_mock_bsp.uart_len = 0U;
    g_mock_bsp.uart_lines = 0U;
    ASSERT_TRUE(export_cal());
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "# run_id=42,") == g_mock_bsp.uart_buf);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "finish_reason=7,valid_samples=0,fault_mask=2,flags_summary=4") != NULL);
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&full_cfg) && !Servo_Scope_CalExportOk());
}

static void test_cal_export_last_line_break_keeps_data(void)
{
    scope_fixture();
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&full_cfg));
    ASSERT_TRUE(freeze_cal(0U, 0U));
    g_mock_bsp.inject_break_on_uart_line = CAL_CSV_LINES;
    ASSERT_TRUE(!export_cal());
    ASSERT_TRUE(g_mock_bsp.uart_lines == CAL_CSV_LINES && Servo_Fault_HasAny());
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL && !Servo_Scope_CalExportOk());
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_CAL_BINS);
    ASSERT_TRUE(!Servo_Scope_Arm() && !Servo_Scope_StartCalExport());
}

/* 用标志位追踪样本去向。即使尚未实现均值计算，也能独立验证角度映射。 */
static void test_full_bin_boundaries(void)
{
    scope_fixture();
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&full_cfg));
    ServoCalSample_t sample = {.dir_sign = 1};
    for (int32_t pos = 0; pos < BOARD_ENC_CPR; ++pos)
    {
        sample.position_counts = pos;
        sample.flags = (pos == 0) ? SERVO_SCOPE_FLAG_PI_SAT :
                       (pos == 15) ? SERVO_SCOPE_FLAG_REGEN_CLAMP :
                       (pos == 16) ? SERVO_SCOPE_FLAG_DUTY_SAT :
                       (pos == 4095) ? SERVO_SCOPE_FLAG_MOE_DROP : 0U;
        Servo_Scope_AccumCalBinFromIsr(&sample);
    }
    ASSERT_TRUE(freeze_cal(0U, 0U) && export_cal());
    CalCsvRow_t row;
    ASSERT_TRUE(read_bin(0U, &row) && row.flags == (SERVO_SCOPE_FLAG_PI_SAT | SERVO_SCOPE_FLAG_REGEN_CLAMP));
    ASSERT_TRUE(read_bin(1U, &row) && row.flags == SERVO_SCOPE_FLAG_DUTY_SAT);
    ASSERT_TRUE(read_bin(255U, &row) && row.flags == SERVO_SCOPE_FLAG_MOE_DROP);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "valid_samples=4096,") != NULL);
}

static void test_swing_bins_follow_command_and_keep_endpoints(void)
{
    scope_fixture();
    ServoCalScopeCfg_t cfg = full_cfg;
    cfg.map_kind = CAL_BIN_MAP_SWING_BIDIR;
    cfg.fit_limit_counts = 796;
    cfg.dir_sign = 0;
    cfg.speed_rad_s = 0.5f;
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&cfg));
    const int32_t positions[] = {-796, -1, 0, 796};
    const unsigned bins[] = {0U, 63U, 64U, 127U};
    const uint16_t marks[] = {SERVO_SCOPE_FLAG_PI_SAT, SERVO_SCOPE_FLAG_REGEN_CLAMP,
                              SERVO_SCOPE_FLAG_MOE_DROP, SERVO_SCOPE_FLAG_FAULT_ANY};
    for (int dir = 1; dir >= -1; dir -= 2)
    {
        /* 实测速度反向，仍应按参考方向区分正反两趟。 */
        ServoCalSample_t s = {.dir_sign = (int8_t)dir, .speed_rad_s = -0.5f * (float)dir};
        for (unsigned j = 0; j < 4U; ++j)
        {
            s.position_counts = positions[j];
            s.flags = (uint16_t)(marks[j] | ((dir < 0) ? SERVO_SCOPE_FLAG_DUTY_SAT : 0U));
            Servo_Scope_AccumCalBinFromIsr(&s);
        }
    }
    ServoCalSample_t outside = {.position_counts = 797, .dir_sign = 1, .flags = SERVO_SCOPE_FLAG_DUTY_SAT};
    Servo_Scope_AccumCalBinFromIsr(&outside);
    outside.position_counts = -797;
    Servo_Scope_AccumCalBinFromIsr(&outside);
    outside.position_counts = INT32_MIN;
    Servo_Scope_AccumCalBinFromIsr(&outside);
    outside.position_counts = INT32_MAX;
    Servo_Scope_AccumCalBinFromIsr(&outside);
    outside.position_counts = 0;
    outside.dir_sign = 0;
    Servo_Scope_AccumCalBinFromIsr(&outside);
    ASSERT_TRUE(freeze_cal(0U, 0U) && export_cal());
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "valid_samples=8,") != NULL);
    CalCsvRow_t row;
    for (unsigned j = 0; j < 4U; ++j)
    {
        ASSERT_TRUE(read_bin(bins[j], &row) && row.flags == marks[j]);
        ASSERT_TRUE(read_bin(bins[j] + 128U, &row) && row.flags == (marks[j] | SERVO_SCOPE_FLAG_DUTY_SAT));
    }
}

static void test_cal_statistics_and_invalid_samples(void)
{
    scope_fixture();
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&full_cfg));
    ServoCalSample_t s = {.position_counts = 32, .dir_sign = 1};
    for (int i = -1; i <= 1; ++i)
    {
        s.iq_a = (float)i * 0.5f;
        s.vq_v = 2.0f + (float)i;
        s.speed_rad_s = 3.0f + (float)i;
        s.vbus_v = 24.0f + (float)i;
        s.id_a = 0.25f + (float)i;
        Servo_Scope_AccumCalBinFromIsr(&s);
    }
    s.flags = SERVO_SCOPE_FLAG_GAP;
    Servo_Scope_AccumCalBinFromIsr(&s);
    s.flags = 0U;
    s.position_counts = 48;
    Servo_Scope_AccumCalBinFromIsr(&s);
    float *fields[] = {&s.iq_a, &s.vq_v, &s.speed_rad_s, &s.vbus_v, &s.id_a};
    for (unsigned i = 0; i < 5U; ++i)
    {
        const float saved = *fields[i];
        *fields[i] = (i % 2U == 0U) ? NAN : INFINITY;
        Servo_Scope_AccumCalBinFromIsr(&s);
        *fields[i] = saved;
    }
    ASSERT_TRUE(freeze_cal(0U, 0U) && export_cal());
    CalCsvRow_t row;
    ASSERT_TRUE(read_bin(2U, &row) && row.count == 3U && row.flags == SERVO_SCOPE_FLAG_GAP);
    ASSERT_FLOAT_NEAR(row.iq, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(row.std, 0.5f, 1e-6f);
    ASSERT_FLOAT_NEAR(row.vq, 2.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(row.speed, 3.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(row.vbus, 24.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(row.id, 0.25f, 1e-6f);
    ASSERT_TRUE(read_bin(3U, &row) && row.count == 1U && isnan(row.std));
    ASSERT_TRUE(row.flags == SERVO_SCOPE_FLAG_GAP);
    ASSERT_FLOAT_NEAR(row.iq, 0.5f, 1e-6f);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "valid_samples=4,") != NULL);
}

/* 直流分量远大于波动量时，单精度平方和相减可能丢失全部方差。 */
static void test_cal_small_ripple_on_dc_current(void)
{
    scope_fixture();
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&full_cfg));
    ServoCalSample_t s = {.position_counts = 32, .dir_sign = 1};
    const float low = 0.9999f;
    const float high = 1.0001f;
    for (unsigned i = 0; i < 32U; ++i)
    {
        s.iq_a = (i % 2U == 0U) ? low : high;
        Servo_Scope_AccumCalBinFromIsr(&s);
    }
    ASSERT_TRUE(freeze_cal(0U, 0U) && export_cal());
    CalCsvRow_t row;
    ASSERT_TRUE(read_bin(2U, &row) && row.count == 32U);
    /* 两端各 16 点，直接按半峰峰值和样本自由度计算参考值。 */
    const float expected_std = 0.5f * (high - low) * sqrtf(32.0f / 31.0f);
    ASSERT_FLOAT_NEAR(row.iq, 1.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(row.std, expected_std, 1e-7f);
}

static void test_full_all_bins_and_rearm(void)
{
    scope_fixture();
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&full_cfg));
    ServoCalSample_t s = {.dir_sign = 1};
    for (int32_t pos = 0; pos < BOARD_ENC_CPR; pos++)
    {
        s.position_counts = pos;
        s.iq_a = (float)pos / 4096.0f;
        Servo_Scope_AccumCalBinFromIsr(&s);
    }
    ASSERT_TRUE(freeze_cal(0U, 0U) && export_cal());
    for (unsigned i = 0; i < BOARD_SCOPE_FRAMES; i++)
    {
        CalCsvRow_t row;
        ASSERT_TRUE(read_bin(i, &row) && row.count == 16U);
        ASSERT_FLOAT_NEAR(row.iq, ((float)i * 16.0f + 7.5f) / 4096.0f, 1e-6f);
    }
    g_mock_bsp.uart_len = 0U;
    g_mock_bsp.uart_lines = 0U;
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&full_cfg));
    ASSERT_TRUE(freeze_cal(0U, 0U) && export_cal());
    CalCsvRow_t row;
    ASSERT_TRUE(read_bin(255U, &row) && row.count == 0U && isnan(row.std));
}

/* 遍历拟合区全部整数位置。按旧映射和双精度两阶矩独立复算每箱统计。 */
static void test_swing_all_bins(void)
{
    scope_fixture();
    ServoCalScopeCfg_t cfg = full_cfg;
    cfg.map_kind = CAL_BIN_MAP_SWING_BIDIR;
    cfg.fit_limit_counts = 796;
    cfg.dir_sign = 0;
    cfg.speed_rad_s = 0.5f;
    ASSERT_TRUE(Servo_Scope_ArmCalBins(&cfg));
    unsigned n[256] = {0}, flags[256] = {0}, valid = 0U;
    double sum[256] = {0}, squares[256] = {0};
    for (int dir = 1; dir >= -1; dir -= 2)
    {
        for (int x = -796; x <= 796; ++x)
        {
            const int b = (x == 796 ? 127 : (x + 796) * 128 / 1592) + (dir < 0 ? 128 : 0);
            const float iq = (float)((x * 7) % 31) / 32.0f;
            ServoCalSample_t s = {.dir_sign = (int8_t)dir, .position_counts = x, .iq_a = iq,
                                  .id_a = -iq, .vq_v = iq * 2.0f, .speed_rad_s = 0.5f * (float)dir,
                                  .vbus_v = 24.0f, .pi_feedback_a = iq};
            if (x % 37 == 0) s.flags = SERVO_SCOPE_FLAG_GAP;
            if (x % 53 == 0) s.pi_feedback_a = NAN;
            if (x % 29 == 0) s.flags |= SERVO_SCOPE_FLAG_PI_SAT;
            Servo_Scope_AccumCalBinFromIsr(&s);
            flags[b] |= s.flags;
            if ((s.flags & SERVO_SCOPE_FLAG_GAP) || !isfinite(s.pi_feedback_a))
            {
                flags[b] |= SERVO_SCOPE_FLAG_GAP;
                continue;
            }
            ++n[b];
            ++valid;
            sum[b] += (double)iq;
            squares[b] += (double)iq * (double)iq;
        }
    }
    ASSERT_TRUE(sample_count() == 3186U && freeze_cal(0U, 0U));
    Servo_Scope_AccumCalBinFromIsr(NULL);
    ASSERT_TRUE(sample_count() == 3186U && export_cal());
    unsigned exported = 0;
    const char *header = strstr(g_mock_bsp.uart_buf, "valid_samples=");
    ASSERT_TRUE(header && sscanf(header, "valid_samples=%u", &exported) == 1 && exported == valid);
    for (unsigned i = 0; i < 256U; ++i)
    {
        CalCsvRow_t row;
        ASSERT_TRUE(read_bin(i, &row) && row.count == n[i] && row.flags == flags[i] && n[i] >= 2U);
        const double mean = sum[i] / n[i];
        ASSERT_FLOAT_NEAR(row.iq, (float)mean, 1e-6f);
        ASSERT_FLOAT_NEAR(row.std, (float)sqrt((squares[i] - mean * sum[i]) / (n[i] - 1U)), 1e-6f);
        ASSERT_FLOAT_NEAR(row.id, (float)-mean, 1e-6f);
        ASSERT_FLOAT_NEAR(row.vq, (float)(2.0 * mean), 1e-6f);
        ASSERT_FLOAT_NEAR(row.vbus, 24.0f, 0.0f);
        ASSERT_FLOAT_NEAR(row.speed, i < 128U ? 0.5f : -0.5f, 0.0f);
    }
}

int main(void)
{
    RUN_TEST(test_swing_all_bins);
    RUN_TEST(test_prepare_break_rolls_back);
    RUN_TEST(test_prepare_rechecks_fault_on_publish);
    RUN_TEST(test_prepare_rejects_changed_generation);
    RUN_TEST(test_cal_arm_cancel_before_first_sample);
    RUN_TEST(test_cal_blocks_waveform_and_gap_writes);
    RUN_TEST(test_waveform_rejects_cal_writer_before_and_after_first_frame);
    RUN_TEST(test_waveform_failed_export_retains_owner);
    RUN_TEST(test_cal_cfg_and_wrong_owner);
    RUN_TEST(test_cal_last_window_rechecks_fault_and_generation);
    RUN_TEST(test_cal_pi_ripple);
    RUN_TEST(test_cal_fixed_time_counts_gaps_and_latches_metadata);
    RUN_TEST(test_cal_export_retry_and_cross_poll);
    RUN_TEST(test_cal_export_last_line_break_keeps_data);
    RUN_TEST(test_full_bin_boundaries);
    RUN_TEST(test_swing_bins_follow_command_and_keep_endpoints);
    RUN_TEST(test_cal_statistics_and_invalid_samples);
    RUN_TEST(test_cal_small_ripple_on_dc_current);
    RUN_TEST(test_full_all_bins_and_rearm);
    TEST_SUMMARY();
}
