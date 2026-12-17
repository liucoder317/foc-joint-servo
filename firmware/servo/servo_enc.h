#ifndef SERVO_ENC_H
#define SERVO_ENC_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint8_t init_ok;
    uint8_t ready;
    uint8_t zero_valid;
    uint16_t abz_cnt;
    uint8_t z_pin;
    uint16_t spi_raw;
    uint8_t spi_ok;
    uint32_t spi_err_cnt;
    uint16_t seed_abz;
    uint32_t seed_span_spi;
    float mech_angle_rad;
    float elec_angle_rad;
    float speed_raw_rpm;
    float speed_rpm;
    int64_t total_counts;     /* 多圈实测位置，格 */
    bool pos_continuity_lost; /* 长断档锁存，重启前不可用于位置控制 */
} ServoEncTelemetry_t;

/* 仅初始化编码器外设与模块状态（不跑 15 ms 种子，不阻断 VF/STATIC_VEC/CURR_LOCK） */
bool Servo_Enc_Init(void);

/* 设置/查询电零位是否有效（默认由 BOARD_ENC_ZERO_VALID 决定，台架标定或单测可显式注入） */
bool Servo_Enc_SetZeroValid(bool valid, int32_t zero_offset_counts);
bool Servo_Enc_IsZeroValid(void);
bool Servo_Enc_IsReady(void);

/* 按需冷启动 15 ms 静止窗 SPI 种子（仅在 MOE==0 且请求 CURR_ROT 时由主循环调用） */
bool Servo_Enc_ColdStartSeed(void);

/* 1 ms 慢环观测：刷新 ABZ/Z；仅在 allow_spi_poll 且 MOE==0 无故障时每 10 ms 采 1 帧 SPI */
void Servo_Enc_PollSlow(bool allow_spi_poll);

/* IDLE -> RUNNING 边沿调用：显式清零超速与冻结保护计数器 */
void Servo_Enc_ResetProtections(void);

/* 冷启动就绪首拍由 20 kHz ISR 调用：同步测速位置基准 last_speed_counts = total_counts */
void Servo_Enc_SyncSpeedBaseline(void);

/* 在 ADC 中断或屏蔽快环的临界区读多圈位置（格）与测速有效性。 */
int64_t Servo_Enc_GetTotalCounts(void);
bool Servo_Enc_IsSpeedValid(void);
bool Servo_Enc_IsContinuityLost(void);

/* 长断档后标记多圈不连续，仅恢复相位与测速供非位置模式使用。 */
void Servo_Enc_ResyncAfterIdleGap(void);

/* M4.3 20 kHz 软 M/T 热路径：带真实跨拍 dt_ticks、方向 6 拍过期撤信与反向冲突锁存 */
bool Servo_Enc_StepFastDt(uint32_t dt_ticks);

/* M4.3 1 kHz 软 M/T 测速、干净窗方向重获、固定 4000 拍净位移堵转与双模式超速保护 */
bool Servo_Enc_Step1kHzMt(uint32_t win_ticks,
                          bool is_running,
                          bool rot_mode_active,
                          float overspeed_rpm,
                          float iq_ref_applied,
                          float iq_meas,
                          float iq_limit_a,
                          bool regen_zero_forced);

/* 20 kHz 再生方向可信度查询（仅同上下文调用）：+1/-1 表示方向可信，0 表示不可信须显式双封 [0,0] */
int8_t Servo_Enc_GetRegenDirection(void);

/* 20 kHz 漏采/异常路径调用：立即撤信并标脏当前 1 kHz 窗，禁止凭旧速度复活方向 */
void Servo_Enc_MarkDirectionDirty(void);

/* 20 kHz/1 kHz 读取滤波后机械角速度 (rad/s) */
float Servo_Enc_GetSpeedRadS(void);

/* 20 kHz 快环读取实时电角度 [0, 2*pi) (rad) */
float Servo_Enc_GetElecAngle(void);

/* 主循环读取最近一次刷新的 TIM4 原始 ABZ 计数（1 ms 慢环 / 20 kHz 快环刷新） */
uint16_t Servo_Enc_GetAbzCnt(void);

/* 电零位标定用：仅在 MOE==0 且无故障时读 1 帧 SPI 绝对角，并紧接读同一时刻的原始 ABZ 计数 */
bool Servo_Enc_ReadAbsSnapshot(uint16_t *out_spi_raw, uint16_t *out_abz_cnt);

/* 导出遥测快照供 servo_app 镜像到 g_servo */
void Servo_Enc_GetTelemetry(ServoEncTelemetry_t *out);

#endif /* SERVO_ENC_H */
