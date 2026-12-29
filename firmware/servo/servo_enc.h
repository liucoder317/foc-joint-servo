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

/**
 * @brief  初始化编码器底层外设与模块运行态（不执行 15 ms 冷启动种子，不阻断开环与锁轴模式）
 * @return true 表示底层编码器外设初始化成功；false 表示初始化失败
 */
bool Servo_Enc_Init(void);

/**
 * @brief  在安全封波态设置或撤销运行期电零位有效标志与零偏值（主循环调用）
 * @note   严禁在 MOE=1 开波运行期热改零偏；置有效时还要求无故障、无硬件 Break 挂起且偏移在 [0, BOARD_ENC_CPR)。
 * @param  valid               true 写入有效零偏，false 撤销运行期零位有效标志
 * @param  zero_offset_counts  乘方向后的电零位偏移量，单位：格（仅 valid=true 时校验）
 * @return true 表示状态原子更新成功；false 表示开波中、有故障或偏移越界
 */
bool Servo_Enc_SetZeroValid(bool valid, int32_t zero_offset_counts);

/**
 * @brief  查询当前运行期电零位偏移是否有效
 * @return true 表示电零位已有效；false 表示未标定或已撤销
 */
bool Servo_Enc_IsZeroValid(void);

/**
 * @brief  查询编码器是否已完成冷启动种子并可提供连续角度与测速
 * @return true 表示编码器就绪；false 表示尚未完成冷启动种子
 */
bool Servo_Enc_IsReady(void);

/**
 * @brief  执行 15 ms 静止窗 SPI 绝对角采样并向硬件 ABZ 计数器播种（仅主循环 MOE=0 无故障态调用）
 * @note   校验 16 帧 DWT 时间跨度、非全 0/0xFFFF 坏轨、展开极差与末帧偏差，通过后临界区内初始化 FOC_Encoder 与软 M/T。
 * @return true 表示种子校验通过且编码器进入就绪态；false 表示条件不符、SPI 失败或转子未静止
 */
bool Servo_Enc_ColdStartSeed(void);

/**
 * @brief  1 ms 慢环刷新 ABZ/Z 遥测，并按需在封波无故障态每 10 ms 轮询一帧 SPI 绝对角
 * @param  allow_spi_poll  true 允许在 MOE=0 无故障态分频读取 SPI；false 仅刷新 ABZ/Z 观测
 */
void Servo_Enc_PollSlow(bool allow_spi_poll);

/**
 * @brief  清零超速消抖与净位移堵转固定窗状态（IDLE -> RUNNING 边沿或复位时调用）
 */
void Servo_Enc_ResetProtections(void);

/**
 * @brief  同步测速位置基准并清空软 M/T 运行期状态与方向信任（20 kHz ISR 就绪首拍或重同步后调用）
 */
void Servo_Enc_SyncSpeedBaseline(void);

/**
 * @brief  读取当前多圈累计机械位置（须在 20 kHz ADC 中断或屏蔽快环的临界区内调用）
 * @return 带方向的多圈累计机械计数，单位：格
 */
int64_t Servo_Enc_GetTotalCounts(void);

/** @brief 读取当前机械位置，返回相对零位的单圈格数 [0,4095]。 */
uint16_t Servo_Enc_GetMechCounts(void);

/** @brief 读取已接受的编码器零位，返回原始 ABZ 格数。 */
int32_t Servo_Enc_GetZeroOffsetCounts(void);

/**
 * @brief 标定扫描专用测速，停滞保护由扫描器负责，超速门限固定为 120 rpm。
 * @param win_ticks 本次测速窗包含的快环拍数。
 * @return 测速及超速判据通过时为真，否则已封波。
 * @note 仅供扫描运行态 1 kHz 慢环调用。
 */
bool Servo_Enc_StepCal1kHz(uint32_t win_ticks);

/**
 * @brief  查询当前软 M/T 测速是否已产出有效结果且无硬故障锁存
 * @return true 表示测速有效；false 表示尚未完成有效结算或存在硬故障
 */
bool Servo_Enc_IsSpeedValid(void);

/**
 * @brief  查询本次上电以来是否因长断档丢失多圈绝对位置连续性
 * @return true 表示连续性已丢失（重启前禁止位置控制）；false 表示多圈连续性完好
 */
bool Servo_Enc_IsContinuityLost(void);

/**
 * @brief  封波/非旋转态长断档后重锚当前 ABZ 相位与测速基准，并永久标记多圈不连续
 * @note   仅恢复电角度与测速供非位置模式使用，不将 16 位原始计数伪造为多圈绝对位置。
 */
void Servo_Enc_ResyncAfterIdleGap(void);

/**
 * @brief  20 kHz 快环执行带跳变校验的编码器角度更新、软 M/T 边沿记账与方向过期/反向撤信
 * @note   跳变或断档超限时立即硬件封波并锁存 SERVO_FAULT_ENC_ERR。
 * @param  dt_ticks  距上次成功采样的真实 20 kHz 快环拍数（正常 1，须满足 1 <= dt_ticks <= max_dt）
 * @return true 表示本拍更新正常（或编码器未就绪直通）；false 表示校验失败并已锁存故障
 */
bool Servo_Enc_StepFastDt(uint32_t dt_ticks);

/**
 * @brief  1 kHz 慢环执行软 M/T 测速、干净窗方向重获、超速保护与固定 4000 拍净位移堵转保护
 * @note   触发超速或堵转时立即硬件封波并锁存对应故障位（SERVO_FAULT_OVERSPEED / SERVO_FAULT_ENC_ERR）。
 * @param  win_ticks          本慢环窗累计经过的 20 kHz 快环拍数，单位：拍
 * @param  is_running         当前是否处于开波运行态（RUNNING / QUICK_STOP）
 * @param  rot_mode_active    当前是否处于有感旋转闭环模式（电流旋转/速度/位置）
 * @param  overspeed_rpm      本模式生效的超速保护阈值，单位：rpm（<=0 或非有限时回退默认低阈值）
 * @param  iq_ref_applied     本窗送入电流环的实际生效 q 轴电流指令，单位：A
 * @param  iq_meas            本窗实测 q 轴电流反馈，单位：A
 * @param  iq_limit_a         本模式生效的电流幅值上限，单位：A（用于按比例折算堵转门限）
 * @param  regen_zero_forced  本窗是否因再生安全围栏强制双封 [0, 0]（为 true 时按主动撤扭重置堵转窗）
 * @return true 表示无保护触发；false 表示已触发测速故障、超速或堵转并完成封波锁存
 */
bool Servo_Enc_Step1kHzMt(uint32_t win_ticks,
                          bool is_running,
                          bool rot_mode_active,
                          float overspeed_rpm,
                          float iq_ref_applied,
                          float iq_meas,
                          float iq_limit_a,
                          bool regen_zero_forced);

/**
 * @brief  查询供 20 kHz 再生安全围栏使用的转向可信状态（须在快环同上下文调用）
 * @return +1 表示正向可信，-1 表示反向可信，0 表示方向不可信（高压时调用方须双封 [0, 0]）
 */
int8_t Servo_Enc_GetRegenDirection(void);

/**
 * @brief  在 20 kHz 漏采或异常路径立即撤除方向信任、标脏当前 1 kHz 窗并置测速无效
 */
void Servo_Enc_MarkDirectionDirty(void);

/**
 * @brief  读取一阶低通滤波后的机械角速度（20 kHz / 1 kHz 调用）
 * @return 滤波后机械角速度，单位：rad/s（编码器未就绪时返回 0）
 */
float Servo_Enc_GetSpeedRadS(void);

/** @brief 读取最近一次有效软 M/T 原始速度（含静默上界），rad/s。未就绪或失效返回 NAN。 */
float Servo_Enc_GetRawSpeedRadS(void);

/**
 * @brief  读取当前归一化电角度（20 kHz 快环调用）
 * @return 实时电角度，范围 [0, 2*pi)，单位：rad（编码器未就绪时返回 0）
 */
float Servo_Enc_GetElecAngle(void);

/**
 * @brief  读取最近一次缓存的硬件 TIM4 原始 16 位 ABZ 计数值（主循环或标定状态机调用）
 * @return 最近刷新的 16 位原始 ABZ 计数，范围 [0, 65535]，单位：格
 */
uint16_t Servo_Enc_GetAbzCnt(void);

/**
 * @brief  在封波无故障态连续读取同一时刻的 1 帧 SPI 绝对角与硬件 ABZ 计数（供零位标定调用）
 * @note   读帧前后均复核 MOE=0、无软件故障且无硬件 Break 挂起，防 PWM 共地噪声污染。
 * @param  out_spi_raw  输出 16 位 SPI 原始绝对角指针，单位：SPI 计数
 * @param  out_abz_cnt  输出紧接读到的 16 位原始 ABZ 计数指针，单位：格
 * @return true 表示快照读取成功且全程处于安全封波态；false 表示指针非法、SPI 失败或状态失效
 */
bool Servo_Enc_ReadAbsSnapshot(uint16_t *out_spi_raw, uint16_t *out_abz_cnt);

/**
 * @brief  在短临界区内原子导出编码器遥测快照供应用层镜像（主循环 1 ms 调用）
 * @param  out  输出编码器遥测结构体指针（NULL 时直接忽略）
 */
void Servo_Enc_GetTelemetry(ServoEncTelemetry_t *out);

#endif /* SERVO_ENC_H */
