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

/* 20 kHz 热路径（纳入 CCMRAM）：单拍跳变校验与角度更新，超限拒收并立即封波锁故障 */
bool Servo_Enc_StepFast(void);

/* 1 kHz 测速与保护路径（20 kHz ISR 尾部调用）：测速 + 超速连 3 拍 + 冻结累计 dt_s >= 200 ms */
bool Servo_Enc_Step1kHz(float dt_s,
                        bool is_running,
                        bool curr_rot_active,
                        float iq_ref_used,
                        float iq_meas,
                        float iq_limit_a);

/* 20 kHz 快环读取实时电角度 [0, 2*pi) (rad) */
float Servo_Enc_GetElecAngle(void);

/* 主循环读取最近一次刷新的 TIM4 原始 ABZ 计数（1 ms 慢环 / 20 kHz 快环刷新） */
uint16_t Servo_Enc_GetAbzCnt(void);

/* 电零位标定用：仅在 MOE==0 且无故障时读 1 帧 SPI 绝对角，并紧接读同一时刻的原始 ABZ 计数 */
bool Servo_Enc_ReadAbsSnapshot(uint16_t *out_spi_raw, uint16_t *out_abz_cnt);

/* 导出遥测快照供 servo_app 镜像到 g_servo */
void Servo_Enc_GetTelemetry(ServoEncTelemetry_t *out);

#endif /* SERVO_ENC_H */
