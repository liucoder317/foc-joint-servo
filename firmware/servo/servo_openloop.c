#include "servo_openloop.h"
#include "foc_transform.h"

#include <math.h>
#include <string.h>

/* 电角度一整圈 = 2 * pi 弧度（360 度） */
#define SERVO_OPENLOOP_TWO_PI (6.28318530717958647692f)

/**
 * @brief  限制开环 q 轴电压幅值，防止误给过高电压导致过流
 * @param  vq_v      期望电压 (V)
 * @param  vq_max_v  允许的安全上限 (V)
 * @return 限幅后的安全电压 [0, vq_max_v]；参数非法（NaN/Inf/负数）时退回 0 V
 */
static float clamp_vq(float vq_v, float vq_max_v)
{
    /* 非有限值（NaN/Inf）或负数一律按 0 V 处理，保证不出异常力矩 */
    if (!isfinite(vq_v) || !isfinite(vq_max_v) || (vq_v < 0.0f) || (vq_max_v < 0.0f))
    {
        return 0.0f;
    }
    /* 超过上限时卡死在上限，防止低阻绕组堵转过流 */
    if (vq_v > vq_max_v)
    {
        return vq_max_v;
    }
    return vq_v;
}

/**
 * @brief 初始化 VF 开环控制状态
 * @param ctx            开环状态结构体指针
 * @param vq_v           初始 q 轴电压幅值 (V)
 * @param omega_e_rad_s  初始电角速度 (rad/s)，正值正转、负值反转
 * @param vq_max_v       允许的最大电压上限 (V)
 */
void Servo_OpenLoop_Init(ServoOpenLoop_t *ctx, float vq_v, float omega_e_rad_s, float vq_max_v)
{
    if (ctx == NULL)
    {
        return;
    }

    /* 整块清零（含 theta_e = 0），防止软复位或重复初始化残留旧状态 */
    memset(ctx, 0, sizeof(*ctx));

    /* 保存合法的电压上限；非法或负上限强制归零（禁止出力） */
    if (isfinite(vq_max_v) && (vq_max_v >= 0.0f))
    {
        ctx->vq_max_v = vq_max_v;
    }
    else
    {
        ctx->vq_max_v = 0.0f;
    }

    /* 复用目标更新函数写入初始电压与转速 */
    Servo_OpenLoop_SetTarget(ctx, vq_v, omega_e_rad_s);
}

/**
 * @brief 运行中安全更新开环电压与电角速度（支持调试窗口在线调参和换向）
 */
void Servo_OpenLoop_SetTarget(ServoOpenLoop_t *ctx, float vq_v, float omega_e_rad_s)
{
    if (ctx == NULL)
    {
        return;
    }

    /* 再次校验上限，防止结构体字段在调试时被意外改坏 */
    if (!isfinite(ctx->vq_max_v) || (ctx->vq_max_v < 0.0f))
    {
        ctx->vq_max_v = 0.0f;
    }
    /* 电压经过限幅后写入 */
    ctx->vq_v = clamp_vq(vq_v, ctx->vq_max_v);

    /* 转速有效则更新；若为 NaN/Inf 则置 0 停止角度推进 */
    if (isfinite(omega_e_rad_s))
    {
        ctx->omega_e_rad_s = omega_e_rad_s;
    }
    else
    {
        ctx->omega_e_rad_s = 0.0f;
    }
}

/**
 * @brief  单步推进 VF 开环电角度并计算三相 SVPWM 占空比（在 20 kHz 中断调用）
 * @param  ctx     开环状态结构体指针
 * @param  dt_s    控制周期 (s)，20 kHz 时为 50e-6 s
 * @param  vbus_v  当前母线电压 (V)
 * @return 三相 PWM 占空比 [0, 1]；入参非法时返回 50% 零矢量
 */
FocDuty_t Servo_OpenLoop_Step(ServoOpenLoop_t *ctx, float dt_s, float vbus_v)
{
    /* 安全零矢量：三相均为 50% 占空比，相间压差为 0 V，电机零力矩 */
    const FocDuty_t safe_zero = {0.5f, 0.5f, 0.5f};

    /* 1. 入口参数保护：空指针、非法/负步长、非法母线电压直接返回零矢量 */
    if ((ctx == NULL) || !isfinite(dt_s) || (dt_s < 0.0f) || !isfinite(vbus_v))
    {
        return safe_zero;
    }

    /* 2. 推进电角度并折回 [0, 2*pi)，防止长期累加导致浮点精度丢失 */
    if (!isfinite(ctx->theta_e))
    {
        ctx->theta_e = 0.0f;
    }
    float omega_e_rad_s = isfinite(ctx->omega_e_rad_s) ? ctx->omega_e_rad_s : 0.0f;
    float theta = ctx->theta_e + omega_e_rad_s * dt_s;

    /* 取余折叠到一圈以内 */
    theta = fmodf(theta, SERVO_OPENLOOP_TWO_PI);
    /* 反转（omega < 0）时余数可能为负，加一整圈 2*pi 折回正区间 */
    if (theta < 0.0f)
    {
        theta += SERVO_OPENLOOP_TWO_PI;
    }
    /* 兜底浮点舍入边界（例如极小负数加 2*pi 后刚好等于 2*pi）及非有限结果 */
    if (!isfinite(theta) || (theta >= SERVO_OPENLOOP_TWO_PI))
    {
        theta = 0.0f;
    }
    ctx->theta_e = theta;

    /* 3. 合成旋转电压矢量（vd = 0，仅给 q 轴拉动转子），再做一次电压限幅兜底 */
    FocDQ_t v_dq = {0.0f, clamp_vq(ctx->vq_v, ctx->vq_max_v)};
    /* 同一电角度只算一次 sin/cos，经反 Park 转到 alpha-beta 静止坐标系 */
    FocSinCos_t sc = FOC_SinCos(ctx->theta_e);
    FocAlphaBeta_t v_ab = FOC_InvPark(v_dq, sc);
    /* 经 SVPWM 调制输出三相马鞍波占空比 */
    return FOC_Svpwm(v_ab, vbus_v);
}
