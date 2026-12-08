#ifndef FOC_ENCODER_H
#define FOC_ENCODER_H

#include <stdint.h>
#include <stdbool.h>

typedef struct
{
    uint32_t cpr;          // 编码器转一圈的总格数（Counts Per Revolution，单位：格/圈）
    uint8_t pole_pairs;    // 电机极对数（42EM64为4 无量纲）
    int8_t dir;            // 方向符号：+1 正向，-1 反向（用于编码器正方向和电角度正方向相反时取反）
    float speed_lpf_alpha; // 速度一阶低通滤波系数（范围 (0,1]，无量纲：1.0f 表示不滤波）
} FocEncoderCfg_t;

typedef struct
{
    // 自带配置与状态标志
    FocEncoderCfg_t cfg; // 内部保存一份配置副本，后续每次计算不用重复传参
    bool initialized;    // 是否已通过合法初始化
    /* 数格子的账本 */
    uint16_t last_raw_cnt;      /* 上一拍读到的 16 位原始计数值（范围 0~65535，单位：格） */
    int64_t total_counts;       /* 上电以来带方向的累计总格数（多圈不溢出，单位：格） */
    int64_t last_speed_counts;  /* 上一次测速时记下的总格数，用于计算测速周期增量（单位：格） */
    int32_t zero_offset_counts; /* 零点偏移格数，上电对齐电角度零点时记录（单位：格） */

    /* 对外输出的实时结果 */
    float mech_angle_rad;  /* 当前机械角度（归一化到 [0, 2π)，单位：rad） */
    float elec_angle_rad;  /* 当前电角度（给 Park/反 Park 用，归一化到 [0, 2π)，单位：rad） */
    float speed_raw_rad_s; /* 滤波前的原始机械角速度（调试对比用，单位：rad/s） */
    float speed_rad_s;     /* 一阶低通滤波后的机械角速度（喂给速度环 PI 用，单位：rad/s） */
} FocEncoder_t;

/**
 * @brief  校验编码器配置并初始化状态（上电初始化时调用）
 * @param  enc           编码器运行状态结构体指针
 * @param  cfg           编码器固定硬件配置参数指针
 * @param  init_raw_cnt  上电初始 16 位原始计数值（范围 0~65535，单位：格）
 * @return true 表示配置合法且初始化成功，false 表示参数非法
 */
bool FOC_Encoder_Init(FocEncoder_t *enc, const FocEncoderCfg_t *cfg, uint16_t init_raw_cnt);

/**
 * @brief  软复位编码器转速与计数基线（故障复位或重启时调用，保留配置与零点偏移）
 * @param  enc      编码器运行状态结构体指针
 * @param  raw_cnt  当前 16 位原始计数值（范围 0~65535，单位：格）
 */
void FOC_Encoder_Reset(FocEncoder_t *enc, uint16_t raw_cnt);

/**
 * @brief  将当前位置标定为电角度零点（d 轴强拖对齐停稳后调用）
 * @param  enc  编码器运行状态结构体指针
 */
void FOC_Encoder_SetZero(FocEncoder_t *enc);

/**
 * @brief  更新机械角度与电角度（20 kHz 快环每拍调用，自动处理 16 位回绕）
 * @param  enc      编码器运行状态结构体指针
 * @param  raw_cnt  当前 16 位原始计数值（范围 0~65535，单位：格）
 * @return true 表示更新成功，false 表示未初始化或指针非法
 */
bool FOC_Encoder_UpdateAngle(FocEncoder_t *enc, uint16_t raw_cnt);

/**
 * @brief  M 法计算机械角速度并执行一阶低通滤波（1 kHz 慢环每拍调用）
 * @param  enc   编码器运行状态结构体指针
 * @param  dt_s  测速采样周期（单位：s，1 kHz 下为 1e-3 s）
 * @return true 表示更新成功，false 表示未初始化或 dt_s 非法
 */
bool FOC_Encoder_UpdateSpeed(FocEncoder_t *enc, float dt_s);
#endif /* FOC_ENCODER_H */
