#ifndef BSP_POWER_H
#define BSP_POWER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    BSP_HW_OCP_OK = 0,
    BSP_HW_OCP_INIT_ERR,
    BSP_HW_OCP_TRIPPED
} BspHwOcpStatus_t;

/**
 * @brief  启动模拟前端与 20 kHz 注入采样链（3 路 OPAMP、双 ADC 校准/注入启动、TIM1 计数与故障镜像测点）
 * @note   全程保持 TIM1 MOE=0 安全封波，仅以 OC4REF -> TRGO2 持续触发 20 kHz 双 ADC 采样。
 * @return true 表示全部模拟与定时外设启动成功；false 表示任一 HAL 启动或校准失败
 */
bool BSP_Power_InitAnalog(void);

/**
 * @brief  配置并使能 W 相硬件过流保护链（DAC3 阈值 -> COMP1 -> 清除启动毛刺 BIF -> 复核静态电平 -> 开 Break 中断）
 * @param  w_offset_lsb  上电零偏校准得到的 W 相 ADC 零点，单位：LSB
 * @param  ocp_a         目标硬件过流保护电流幅值，单位：A（须 > 0）
 * @param  out_dac_code  可选输出写入 DAC3 的 12 位阈值码指针（范围 0..4095，可传 NULL）
 * @return BSP_HW_OCP_OK 表示使能成功；BSP_HW_OCP_INIT_ERR 表示参数/外设错；BSP_HW_OCP_TRIPPED 表示静态已触发
 */
BspHwOcpStatus_t BSP_Power_EnableHwOcp(float w_offset_lsb, float ocp_a, uint16_t *out_dac_code);

/**
 * @brief  关闭 TIM1 Break 中断使能（在优先级 0 Break 中断入口调用，防持续电平重复进中断）
 */
void BSP_Power_DisableBreakIT(void);

typedef enum
{
    BSP_MOE_OK = 0,
    BSP_MOE_TRIPPED,
    BSP_MOE_TIMEOUT
} BspEnableMoeStatus_t;

typedef enum
{
    BSP_WAIT_UEV_OK = 0,
    BSP_WAIT_UEV_BREAK,
    BSP_WAIT_UEV_TIMEOUT
} BspWaitUevStatus_t;

/**
 * @brief  将三相归一化占空比直接写入 TIM1 CCR1..CCR3 影子寄存器（20 kHz 快环调用，零 HAL 开销）
 * @param  du  U 相归一化占空比，范围 [0.0, 1.0]（越界或非有限值钳位至 [0, BOARD_PWM_ARR]）
 * @param  dv  V 相归一化占空比，范围 [0.0, 1.0]
 * @param  dw  W 相归一化占空比，范围 [0.0, 1.0]
 */
void BSP_Power_SetDuty(float du, float dv, float dw);

/**
 * @brief  在 MOE=0 封波前提下开启 TIM1 三对互补输出通道（CC1..3 与 CC1N..3N）并同步写屏障
 */
void BSP_Power_PreparePwm(void);

/**
 * @brief  复核无 Break/COMP 挂起后单次置位 TIM1 BDTR.MOE 并即时复检（须在极短 PRIMASK 临界区内调用）
 * @note   函数内零循环；若置位前后检测到 BIF 或 COMP 高电平立即拉低 MOE 并返回 BSP_MOE_TRIPPED。
 * @return BSP_MOE_OK 表示置位请求成功；BSP_MOE_TRIPPED 表示检测到硬件过流触发
 */
BspEnableMoeStatus_t BSP_Power_RequestMoe(void);

/**
 * @brief  有限次同步回读 TIM1 BDTR.MOE 确认硬件生效且无 Break/COMP 挂起（在 BASEPRI 临界区内调用）
 * @note   回读期间放行优先级 0 TIM1 Break，且绝不二次置位 MOE；超时或触发均强制拉低 MOE。
 * @return BSP_MOE_OK 表示 MOE 已生效；BSP_MOE_TRIPPED 表示触发过流；BSP_MOE_TIMEOUT 表示回读超时
 */
BspEnableMoeStatus_t BSP_Power_WaitMoeReady(void);

/**
 * @brief  立即硬件紧急封波：在 TIM1 时钟已开时清除 BDTR.MOE 并执行 DSB（主循环与任意 ISR 均可调用）
 */
void BSP_Power_EmergencyDisablePwm(void);

/**
 * @brief  在 20 kHz ADC2 注入中断中核验并清除 ADC1 JEOS 后一次性读取三相电流与母线电压原始码
 * @param  i_raw     输出三相电流 12 位原始码数组 [U, V, W]，单位：LSB
 * @param  vbus_raw  可选输出母线电压 12 位原始码指针，单位：LSB（可传 NULL）
 * @return true 表示 ADC1/ADC2 成对就绪且读取成功；false 表示缺 ADC1 JEOS（未更新输出）
 */
bool BSP_Power_ReadInjectedRaw(uint16_t i_raw[3], uint16_t *vbus_raw);

/**
 * @brief  同步控制板载故障指示灯（PC6）与排针故障镜像测点（PA15，低有效）
 * @param  on  true 点亮故障灯并拉低测点；false 熄灭故障灯并拉高测点
 */
void BSP_Power_SetFaultLed(bool on);

/**
 * @brief  翻转主循环心跳指示灯（LED1）电平
 */
void BSP_Power_ToggleHeartbeatLed(void);

/**
 * @brief  通过单周期 BSRR 原子控制 20 kHz 快环示波器测时调试引脚电平
 * @param  high  true 置高电平（中断入口）；false 置低电平（中断出口）
 */
void BSP_Power_SetDebugPin(bool high);

/**
 * @brief  读取系统 1 ms 毫秒滴答计数（封装 HAL_GetTick 供上层保持零 HAL 依赖）
 * @return 当前系统运行时间，单位：ms（32 位自然回绕）
 */
uint32_t BSP_Power_GetTickMs(void);

/**
 * @brief  进入常规 BASEPRI 临界区：屏蔽优先级 >= BOARD_IRQ_PRIO_FAST 的中断，永不屏蔽优先级 0 Break
 * @return 进入前保存的 BASEPRI 值，须配对传给 BSP_Power_ExitCritical 恢复
 */
uint32_t BSP_Power_EnterCritical(void);

/**
 * @brief  退出常规 BASEPRI 临界区并恢复先前的优先级屏蔽门槛
 * @param  saved_basepri  由配对 BSP_Power_EnterCritical 返回的原 BASEPRI 值
 */
void BSP_Power_ExitCritical(uint32_t saved_basepri);

/**
 * @brief  进入极短 PRIMASK 全中断原子区（仅用于与优先级 0 Break 共享的故障锁存与状态终检，禁含循环/延时）
 * @return 进入前保存的 PRIMASK 值，须配对传给 BSP_Power_ExitFaultCritical 恢复
 */
uint32_t BSP_Power_EnterFaultCritical(void);

/**
 * @brief  退出极短 PRIMASK 全中断原子区并按原状态恢复全局中断使能
 * @param  saved_primask  由配对 BSP_Power_EnterFaultCritical 返回的原 PRIMASK 值
 */
void BSP_Power_ExitFaultCritical(uint32_t saved_primask);

/**
 * @brief  仅清除 TIM1 UIF（不动 BIF）并等待下一次硬件更新事件加载影子 CCR（开波首拍对齐用）
 * @param  timeout_ms  最大等待时长，单位：ms（建议 >= 2 以覆盖 1 ms SysTick 相位抖动）
 * @return BSP_WAIT_UEV_OK 表示等待成功；BSP_WAIT_UEV_BREAK 表示期间出现 Break；BSP_WAIT_UEV_TIMEOUT 表示超时
 */
BspWaitUevStatus_t BSP_Power_WaitUpdateEvent(uint32_t timeout_ms);

/**
 * @brief  查询 TIM1 主输出使能位（BDTR.MOE）当前是否处于开启态
 * @return true 表示 TIM1 时钟已开且 MOE=1；false 表示已封波或外设未开时钟
 */
bool BSP_Power_IsMoeEnabled(void);

/**
 * @brief  联合查询 TIM1 Break 标志（BIF）或 COMP1 输出是否处于硬件过流挂起态
 * @return true 表示存在硬件 Break 或比较器高电平挂起；false 表示无硬件过流挂起
 */
bool BSP_Power_IsHwBreakPending(void);

/**
 * @brief  在 20 kHz ISR 写完三路 CCR 后通过 DIR-CNT-DIR 双检测量从 TRGO2 触发到此刻的耗时拍数
 * @param  out_ticks  可选输出耗时拍数指针，单位：TIM1 170 MHz 拍（仅返回 true 时写入，可传 NULL）
 * @return true 表示仍在下降段有效窗内且测时可靠；false 表示已跨波谷翻转或超时无效
 */
bool BSP_Power_ReadTimingFromTrigger(uint32_t *out_ticks);

/**
 * @brief  执行数据内存屏障（__DMB），用于双缓冲快照与状态发布/消费端访存定序
 */
void BSP_Power_MemoryBarrier(void);

/**
 * @brief  查询链接脚本导出的主栈总容量
 * @return 主栈总字节数，单位：B
 */
uint32_t BSP_Power_GetStackSizeBytes(void);

/**
 * @brief  从栈底向上扫描启动染色字（BOARD_STACK_PAINT_PATTERN）统计运行期历史最大已用栈深
 * @return 历史峰值已用主栈深度，单位：B
 */
uint32_t BSP_Power_GetStackUsedPeakBytes(void);
#endif /* BSP_POWER_H */
