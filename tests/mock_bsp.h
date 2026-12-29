#ifndef MOCK_BSP_H
#define MOCK_BSP_H

#include "bsp_can.h"
#include "bsp_encoder.h"
#include "bsp_power.h"
#include "bsp_uart.h"
#include <stdbool.h>
#include <stdint.h>

#define MOCK_UART_BUF_SIZE (32768U)

typedef struct
{
    bool init_analog_ok;
    BspHwOcpStatus_t hw_ocp_status;
    BspWaitUevStatus_t uev_status;
    BspEnableMoeStatus_t moe_status;
    bool read_injected_ok;
    bool timing_valid;
    uint32_t timing_ticks;
    bool uart_ok;
    void (*uart_write_hook)(void); /* 阻塞发送中、返回成功或失败前的一次性注入 */

    uint16_t adc_raw[3];
    uint16_t vbus_raw;

    bool auto_adc_on_tick;
    uint32_t tick_ms;
    uint32_t tick_step_on_get;

    bool moe_enabled;
    bool fault_led;
    bool debug_pin;
    float last_duty[3];

    uint32_t emergency_disable_cnt;
    uint32_t prepare_pwm_cnt;
    uint32_t request_moe_cnt;
    uint32_t wait_moe_ready_cnt;
    uint32_t wait_uev_cnt;
    uint32_t set_duty_cnt;
    void (*set_duty_hook)(void); /* 写入后、返回前的一次性抢占钩子 */
    uint32_t disable_break_it_cnt;
    uint32_t barrier_cnt;
    uint32_t heartbeat_toggle_cnt;
    uint32_t critical_enter_cnt;
    uint32_t critical_exit_cnt;
    uint32_t fault_critical_enter_cnt;
    uint32_t fault_critical_exit_cnt;
    uint32_t primask_depth;
    bool request_moe_under_primask;
    bool moe_ever_enabled;
    bool inject_break_on_enter_critical;
    void (*exit_critical_hook)(void); /* 最外层 BASEPRI 解锁后的一次性抢占 */
    bool inject_break_on_wait_moe_ready;
    uint32_t inject_fault_before_primask; /* 进入复位原子区前再次锁存的故障位 */
    bool break_checked_under_primask;     /* 是否在全关中断时复核硬件挂起 */
    bool inject_break_before_fault_critical;
    bool inject_break_on_exit_fault_critical;
    void (*fault_unlock_hook)(void);
    void (*barrier_hook)(void);
    bool inject_hw_break_pending_on_exit_fault_critical;
    bool hw_break_pending;
    bool inject_break_on_next_spi_read;
    uint32_t inject_break_on_uart_line;
    uint32_t stack_size_bytes;
    uint32_t stack_used_peak_bytes;

    bool enc_init_ok;
    uint16_t enc_abz_cnt;
    int16_t enc_abz_step_per_adc;
    bool enc_z_pin;
    bool enc_spi_ok;
    uint16_t enc_spi_raw;
    const uint16_t *enc_spi_seq;
    uint32_t enc_spi_seq_len;
    uint32_t enc_spi_seq_idx;
    uint32_t enc_spi_read_cnt;
    bool enc_spi_called_while_moe;
    uint32_t enc_cycles;
    uint32_t enc_cycles_step_on_read;
    bool enc_cycles_frozen;
    uint32_t enc_freeze_after_spi_reads;
    uint32_t enc_spi_delay_after_idx;
    uint32_t enc_spi_delay_cycles;
    uint32_t enc_spi_timestamps[32];
    uint32_t enc_spi_ts_cnt;

    bool can_init_ok;
    bool can_rx_fifo_pending; /* 尚未由中断分类的硬件 FIFO */
    bool can_rx_irq_pending;
    bool can_rf0l_pending;          /* 硬件 RF0L 已置位，尚未由 CAN ISR 搬运 */
    uint32_t can_init_count;       /* 控制器启动次数 */
    BspCan_Frame_t can_rx[BSP_CAN_RX_CAPACITY]; /* 普通帧环形队列 */
    uint32_t can_order;             /* 最近分配的接收顺序戳 */
    uint32_t can_head;              /* 出队下标 */
    uint32_t can_count;             /* 待处理帧数 */
    uint32_t can_drops;             /* 软件队列满丢帧数 */
    BspCan_Events_t can_events;     /* 独立安全事件 */
    bool can_estop_active;          /* 外部急停条件 */
    bool can_bus_off;               /* 当前链路离线 */
    bool can_tx_busy;               /* 发送邮箱忙 */
    uint32_t can_recoveries;        /* 恢复请求次数 */
    BspCan_Frame_t can_feedback;    /* 最近成功发送的反馈 */
    BspCan_Frame_t can_emcy;        /* 最近成功发送的故障 */
    uint32_t can_feedback_count;    /* 已发反馈帧数 */
    uint32_t can_emcy_count;        /* 已发故障帧数 */
    void (*can_pending_hook)(void); /* 查询待处理事件时模拟调试写入 */
    void (*can_take_hook)(void);    /* 安全事件取走后、调用者处理前模拟 ADC 抢占 */
    void (*can_pop_hook)(void);     /* 出队后模拟安全事件抢占 */

    char uart_buf[MOCK_UART_BUF_SIZE];
    uint32_t uart_len;
    uint32_t uart_lines;
} MockBspState_t;

extern MockBspState_t g_mock_bsp;

void MockBsp_Reset(void);
bool MockBsp_CanRx(BspCan_Frame_t frame); /* 注入标准数据帧，自动分配顺序戳 */
void MockBsp_SetVbusVolts(float vbus_v);
void MockBsp_SetPhaseCurrentRaw(uint16_t u_raw, uint16_t v_raw, uint16_t w_raw);
void MockBsp_SetTickMs(uint32_t tick_ms);
void MockBsp_AdvanceMs(uint32_t delta_ms);

#endif /* MOCK_BSP_H */
