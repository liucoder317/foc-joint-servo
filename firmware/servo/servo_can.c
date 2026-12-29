#include "servo_can.h"
#include "board_cfg.h"
#include "bsp_can.h"
#include "bsp_power.h"
#include "motion_can_proto.h"
#include "servo_app.h"
#include "servo_fault.h"
#include "servo_zero_cal.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define SERVO_CAN_FEEDBACK_MS (5U)     /* 200 Hz 周期，ms */
#define SERVO_CAN_RECOVERY_MS (201U)   /* 毫秒时基预留一拍，实际退避至少 200 ms */
#define SERVO_CAN_MRAD_PER_REV (6283.185307179586f) /* 每机械圈毫弧度数 */

_Static_assert((SERVO_FAULT_CAN_RF0L & (SERVO_FAULT_HARD_MASK | SERVO_FAULT_RESETTABLE_MASK |
                                       SERVO_FAULT_QUICK_STOP_TIMEOUT | SERVO_FAULT_CAL_GUARD)) == 0U,
               "CAN fault bit collision");
_Static_assert((SERVO_FAULT_CAL_GUARD & (SERVO_FAULT_HARD_MASK | SERVO_FAULT_RESETTABLE_MASK |
                                        SERVO_FAULT_QUICK_STOP_TIMEOUT | SERVO_FAULT_CAN_RF0L)) == 0U,
               "Calibration fault bit collision");

/* 仅主循环读写。运行状态和位置滚码以本机为准，通信层不再维护第二套运动状态。 */
typedef struct
{
    uint32_t first_allowed_order; /* 普通帧最早允许的接收顺序戳 */
    uint32_t pos_allowed_order;   /* 本次使能提交后首个可用的位置帧顺序戳 */
    bool enforce_pos_order;       /* 仅过滤使能前积压的位置帧 */
    bool discard_older;           /* 队列中可能仍有被作废的旧帧 */
    bool bus_off;                 /* 正在等待链路恢复 */
    uint32_t recovery_ms;         /* 离线起点或上次请求恢复时间，ms */
    uint32_t feedback_ms;         /* 上次成功发送反馈时间，ms */
    uint8_t feedback_seq;         /* 下一帧反馈滚码，0..15 */
    uint32_t observed_faults;     /* 上次已捕获的本机故障位 */
    uint32_t active_fault;        /* 最近新增的活动故障位，独立于本机首故障 */
    uint32_t pending_emcy;        /* 尚未成功上报的故障位 */
    uint8_t estop_src;            /* 急停源节点号 */
} ServoCanContext_t;

static ServoCanContext_t s_can;

void Servo_Can_Init(uint32_t now_ms)
{
    s_can = (ServoCanContext_t){.feedback_ms = now_ms};
}

MotionCan_State_t Servo_Can_GetState(void)
{
    if (Servo_Fault_HasAny() || (g_servo.state == SERVO_STATE_FAULT))
    {
        return MOTION_CAN_STATE_FAULT_LATCHED;
    }
    if (Servo_ZeroCal_IsActive())
    {
        return MOTION_CAN_STATE_HOMING;
    }
    switch (g_servo.state)
    {
        case SERVO_STATE_IDLE: return MOTION_CAN_STATE_IDLE;
        case SERVO_STATE_RUNNING: return MOTION_CAN_STATE_OP_ENABLED;
        case SERVO_STATE_QUICK_STOP: return MOTION_CAN_STATE_QUICK_STOP;
        case SERVO_STATE_INIT:
        case SERVO_STATE_CALIBRATING: return MOTION_CAN_STATE_INIT;
        default: return MOTION_CAN_STATE_FAULT_LATCHED;
    }
}

/* 将本机单个故障位映射为共享 CAN 协议故障码 */
static MotionCan_FaultCode_t fault_code(uint32_t bit)
{
    switch (bit)
    {
        case SERVO_FAULT_NONE: return MOTION_CAN_FAULT_NONE;
        case SERVO_FAULT_OCP_HW: return MOTION_CAN_FAULT_OCP_HW;
        case SERVO_FAULT_OCP_SW: return MOTION_CAN_FAULT_OCP_SW;
        case SERVO_FAULT_OVP: return MOTION_CAN_FAULT_VBUS_OVP;
        case SERVO_FAULT_UVP: return MOTION_CAN_FAULT_VBUS_UVP;
        case SERVO_FAULT_ADC_ERR: return MOTION_CAN_FAULT_ADC_STALL;
        case SERVO_FAULT_CALIB_FAIL:
        case SERVO_FAULT_INIT_FAIL: return MOTION_CAN_FAULT_CALIB_INIT;
        case SERVO_FAULT_ENC_ERR: return MOTION_CAN_FAULT_ENCODER_ERR;
        case SERVO_FAULT_OVERSPEED: return MOTION_CAN_FAULT_OVERSPEED;
        case SERVO_FAULT_CAN_WDG: return MOTION_CAN_FAULT_CAN_WDG_TIMEOUT;
        case SERVO_FAULT_ESTOP: return MOTION_CAN_FAULT_ESTOP_BROADCAST;
        case SERVO_FAULT_CAN_BUS_OFF: return MOTION_CAN_FAULT_CAN_BUS_OFF;
        default: return MOTION_CAN_FAULT_INTERNAL;
    }
}

/* 推进普通帧接收顺序门限，作废当前接收队列中尚未消费的历史积压帧 */
static void discard_backlog(void)
{
    s_can.first_allowed_order = BSP_Can_GetRxOrder() + 1U;
    s_can.discard_older = true;
}

/* 提取非零位掩码中的最低置位比特（mask == 0 时返回 0） */
static uint32_t lowest_bit(uint32_t mask)
{
    return mask & (0U - mask);
}

/* 捕获本机新增故障位，更新活动故障显示、挂起 EMCY 上报并作废故障前积压队列 */
static void observe_faults(void)
{
    const uint32_t mask = Servo_Fault_GetMask();
    const uint32_t added = mask & ~s_can.observed_faults;
    if (mask == 0U)
    {
        s_can.active_fault = 0U;
    }
    else if (added != 0U)
    {
        /* 同拍叠加优先显示硬故障，全量故障仍分别上报。 */
        const uint32_t hard = mask & SERVO_FAULT_HARD_MASK;
        s_can.active_fault = lowest_bit((hard != 0U) ? hard : added);
        s_can.pending_emcy |= added;
        /* 故障发生前收到的复位、使能与运动帧均不得跨故障生效。 */
        discard_backlog();
    }
    s_can.observed_faults = mask;
}

void Servo_Can_PollSafety(void)
{
    /* 先记住监视状态，避免事件取走后 ADC 抢占发布 FAULT 导致丢失归属。 */
    const bool monitored = g_servo.can_session_active || (g_servo.state == SERVO_STATE_RUNNING) ||
                           (g_servo.state == SERVO_STATE_QUICK_STOP);
    const BspCan_Events_t events = BSP_Can_TakeEvents();
    if (events.estop.pending || (BSP_Can_IsEstopActive() && ((Servo_Fault_GetMask() & SERVO_FAULT_ESTOP) == 0U)))
    {
        s_can.estop_src = events.estop.src_node;
        s_can.first_allowed_order = events.estop.rx_order_seq;
        s_can.discard_older = true;
        Servo_App_LatchFault(SERVO_FAULT_ESTOP);
    }
    else if (events.safe_disable.pending)
    {
        s_can.first_allowed_order = events.safe_disable.rx_order_seq;
        s_can.discard_older = true;
        Servo_App_Disable();
    }
    /* 以消费前的联机状态判定，不能让同拍 SAFE_DISABLE 掩盖硬件丢帧。 */
    if (events.rf0l)
    {
        if (monitored)
        {
            /* 故障封波时可能已经同时锁存同一事件。 */
            if ((Servo_Fault_GetMask() & SERVO_FAULT_CAN_RF0L) == 0U)
            {
                Servo_App_LatchFault(SERVO_FAULT_CAN_RF0L);
            }
        }
        else if (g_servo.state == SERVO_STATE_IDLE)
        {
            /* 未联机丢帧不锁存。事件出队后不可再见，须同步撤销本地使能与积压帧。 */
            Servo_App_Disable();
            discard_backlog();
        }
    }

    const bool offline = BSP_Can_IsBusOff();
    if ((offline || events.bus_off) && !s_can.bus_off)
    {
        Servo_App_LatchFault(SERVO_FAULT_CAN_BUS_OFF);
        s_can.recovery_ms = BSP_Power_GetTickMs();
    }
    if (offline)
    {
        const uint32_t now_ms = BSP_Power_GetTickMs();
        if ((now_ms - s_can.recovery_ms) >= SERVO_CAN_RECOVERY_MS)
        {
            s_can.recovery_ms = now_ms;
            BSP_Can_RequestRecovery();
        }
    }
    else if (s_can.bus_off || events.bus_off)
    {
        /* 恢复只开放后续的新帧，锁存保持至合法的显式复位。 */
        discard_backlog();
    }
    s_can.bus_off = offline;
    observe_faults();
    if (g_servo.state != SERVO_STATE_RUNNING)
    {
        s_can.enforce_pos_order = false;
    }
}

/**
 * @brief  解码并执行主站控制字帧（切模式、位置使能、禁能、快停、故障复位）
 * @note   先用共享状态机预检跃迁合法性，最终由 servo_app 本机保护与互斥门禁裁决。
 * @param  frame  已出队的 CAN 控制帧只读指针
 */
static void handle_control(const BspCan_Frame_t *frame)
{
    MotionCan_CtrlFrame_t cmd;
    if ((MotionCan_DecodeCtrl(frame->data, frame->dlc, &cmd) != MOTION_CAN_OK) ||
        (frame->data[6] != 0U) || (frame->data[7] != 0U))
    {
        return;
    }
    /* 共享状态机只预检跃迁，最终提交由本机保护、互斥与复位入口裁决。 */
    const bool offline = BSP_Can_IsBusOff();
    const bool estop = BSP_Can_IsEstopActive();
    MotionCan_StateMachine_t candidate = {.state = Servo_Can_GetState(), .fault_condition_present = offline || estop};
    if (MotionCan_SmOnCtrlCmd(&candidate, cmd.ctrl_cmd, cmd.sub_mode) != MOTION_CAN_OK)
    {
        return;
    }
    switch (cmd.ctrl_cmd)
    {
        case MOTION_CAN_CTRL_SET_MODE:
            if ((cmd.sub_mode == MOTION_CAN_FOC_MODE_POSITION) && Servo_App_SetMode(SERVO_MODE_POSITION))
            {
                Servo_App_OnBusRx();
            }
            break;
        case MOTION_CAN_CTRL_ENABLE:
            if (Servo_App_EnablePosition())
            {
                s_can.pos_allowed_order = BSP_Can_GetRxOrder() + 1U;
                s_can.enforce_pos_order = true;
            }
            break;
        case MOTION_CAN_CTRL_DISABLE:
            Servo_App_Disable();
            break;
        case MOTION_CAN_CTRL_QUICK_STOP:
            Servo_App_OnBusRx();
            Servo_App_QuickStop();
            break;
        case MOTION_CAN_CTRL_FAULT_RESET:
            if (Servo_App_ResetFault(offline, estop))
            {
                discard_backlog();
                s_can.observed_faults = 0U;
            }
            break;
        default: /* 电零位标定仅由本地启动 */
            break;
    }
}

/* 有界消费 CAN 接收队列（控制字、位置目标与心跳帧），每帧前先核查安全事件 */
static void poll_rx(void)
{
    /* 每轮最多消费一队，持续入站也不能饿死本机慢环。 */
    for (uint32_t i = 0U; i < BSP_CAN_RX_CAPACITY; i++)
    {
        BspCan_Frame_t frame;
        if (!BSP_Can_TryPopRx(&frame))
        {
            s_can.discard_older = false;
            break;
        }
        /* 普通帧出队或冷启动种子期间也可能有安全帧到达。 */
        Servo_Can_PollSafety();
        if (s_can.bus_off || (s_can.discard_older && ((int32_t)(frame.rx_order_seq - s_can.first_allowed_order) < 0)))
        {
            continue;
        }
        s_can.discard_older = false;
        if (frame.id == MOTION_CAN_ID_CTRL_FOC)
        {
            handle_control(&frame);
        }
        else if (frame.id == MOTION_CAN_ID_RPDO2_POS_FOC)
        {
            if (s_can.enforce_pos_order && ((int32_t)(frame.rx_order_seq - s_can.pos_allowed_order) < 0))
            {
                continue;
            }
            /* 普通队列按接收顺序出队，越过门限后不再比较旧顺序戳。 */
            s_can.enforce_pos_order = false;
            MotionCan_PosCmdFrame_t cmd;
            if (MotionCan_DecodePosCmd(frame.data, frame.dlc, &cmd) == MOTION_CAN_OK)
            {
                const float counts = (float)cmd.target_pos_mrad * ((float)BOARD_ENC_CPR / SERVO_CAN_MRAD_PER_REV);
                (void)Servo_App_SetPositionTarget(cmd.seq, (int64_t)roundf(counts), (float)cmd.max_vel_crad_s * 0.01f);
            }
        }
        else if (frame.id == MOTION_CAN_ID_HEARTBEAT)
        {
            MotionCan_HeartbeatFrame_t hb;
            if (MotionCan_DecodeHeartbeat(frame.data, frame.dlc, &hb) == MOTION_CAN_OK)
            {
                Servo_App_OnBusRx();
            }
        }
    }
    Servo_Can_PollSafety();
}

/**
 * @brief  按根因优先顺序发送一条待上报 EMCY 紧急故障帧，发送成功才清除对应挂起位
 * @param  first  本机首故障位掩码（若仍在 pending_emcy 中则优先上报）
 */
static void send_emcy(uint32_t first)
{
    /* 先报告根因，叠加故障逐位发送，邮箱忙时保留至下轮。 */
    const uint32_t pending = s_can.pending_emcy;
    const uint32_t bit = ((pending & first) != 0U) ? first : lowest_bit(pending);
    const MotionCan_FaultCode_t code = fault_code(bit);
    const MotionCan_EmcyFrame_t emcy = {
        .fault_code = code,
        .severity = MotionCan_GetFaultSeverity(code),
        /* 内部故障用本机原始位区分快停超时与 FIFO0 丢帧。 */
        .aux_value = (bit == SERVO_FAULT_ESTOP) ? s_can.estop_src : (uint16_t)bit
    };
    BspCan_Frame_t frame = {.id = MOTION_CAN_ID_EMCY_FOC};
    if ((MotionCan_EncodeEmcy(&emcy, frame.data, &frame.dlc) == MOTION_CAN_OK) && BSP_Can_TrySend(&frame))
    {
        s_can.pending_emcy &= ~bit;
    }
}

void Servo_Can_Poll(uint32_t now_ms)
{
    poll_rx();
    if (s_can.bus_off)
    {
        return;
    }
    const uint32_t first = Servo_Fault_GetFirst();
    if (s_can.pending_emcy != 0U)
    {
        send_emcy(first);
    }
    if ((now_ms - s_can.feedback_ms) < SERVO_CAN_FEEDBACK_MS)
    {
        return;
    }
    const MotionCan_FocFeedbackFrame_t feedback = {
        .seq = s_can.feedback_seq,
        .state = Servo_Can_GetState(),
        .fault_code = fault_code(s_can.active_fault),
        .pos_mrad = MotionCan_SaturateI16((float)g_servo.enc_total_counts * (SERVO_CAN_MRAD_PER_REV / (float)BOARD_ENC_CPR)),
        .vel_crad_s = MotionCan_SaturateI16(g_servo.enc_speed_rpm * (SERVO_CAN_MRAD_PER_REV / 600.0f)),
        .iq_ma = MotionCan_SaturateI16(g_servo.iq_meas * 1000.0f)
    };
    BspCan_Frame_t frame = {.id = MOTION_CAN_ID_TPDO1_FOC};
    if ((MotionCan_EncodeFocFeedback(&feedback, frame.data, &frame.dlc) == MOTION_CAN_OK) && BSP_Can_TrySend(&frame))
    {
        /* 首次选模式可能执行静止种子，以实际入邮箱时间计下一周期。 */
        s_can.feedback_ms = BSP_Power_GetTickMs();
        s_can.feedback_seq = (uint8_t)((s_can.feedback_seq + 1U) & MOTION_CAN_SEQ_MAX);
    }
}
