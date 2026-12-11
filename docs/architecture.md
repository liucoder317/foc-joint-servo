# 软件架构与实时调度设计

![单关节 FOC 伺服驱动系统架构](images/foc_system_architecture.png)

> 矢量源文件：[images/foc_system_architecture.svg](images/foc_system_architecture.svg)

本项目采用**五层单向依赖解耦架构**，核心目标是将 ST HAL / 寄存器细节隔离在板级层内，使通信协议层、安全状态机与纯 C FOC 算法层均保持**零 HAL 依赖**，既便于代码审查，也为 PC 端 `gcc` 主机单元测试提供直接前提。

---

## 1. 五层模块与依赖边界

| 层级 | 路径 | 依赖规则 | 核心职责 |
| :--- | :--- | :--- | :--- |
| **启动与胶水层** | `firmware/Core/` | HAL / CMSIS + `servo/`（异常向量直调 `bsp/` 为明确例外） | CubeMX 生成的时钟与外设初始化、中断向量分发；`NMI/HardFault/...` 异常向量薄胶水直调 `BSP_Power_EmergencyDisablePwm()` 硬封波；`main.c` 只做初始化和轮询调用 |
| **板级抽象层（BSP）** | `firmware/bsp/` | **唯一允许直接访问 HAL/寄存器的业务层** | `board_cfg.h` 集中管理硬件参数与阈值；`bsp_power.h/.c` 封装 OPAMP、双 ADC、TIM1 PWM、COMP1+DAC3 Break、LED/调试脚、临界区、计时与屏障；`bsp_uart.h/.c` 封装 `USART3` 安全态发送（后续补 CAN 收发） |
| **通信协议层** | `common/can_proto/`（已完成主机单测，M5 上板） | **零 HAL 依赖**（纯字节帧编解码） | Classic CAN（500 kbps，`PDO ≤ 8 B` / CiA 402 指令帧，后续按需扩展最小 CANopen 子集或 MIT 阻抗），与底层驱动解耦，支持主机端单测 |
| **应用与安全层** | `firmware/servo/` | **零 HAL 依赖**（通过 `bsp/`、`common/can_proto/`、`foc/` 交互） | `servo_app.h/.c` 管理五态状态机与 `g_servo` 遥测；`servo_fault.h/.c` 管理故障位掩码、首故障锁存、软过流与母线过欠压判定；`servo_openloop.h/.c` 负责 M2 VF 开环；`servo_scope.h/.c` 负责 256 帧 × 32 B 单缓冲录波与安全态分片 CSV 导出 |
| **纯 C 算法层** | `firmware/foc/`（M2–M3 已落地） | **零 HAL / 零 BSP 依赖**（纯 C11 + `<math.h>`） | Clarke / Park / 反 Park、零序中点法 SVPWM + `FOC_Svpwm_MaxVoltage`、d/q 双轴电流环 PI（含防溢出电压圆等比限幅与条件抗饱和），直接由 `tests/` 在主机端编跑单元测试 |

### 关键板级抽象接口（`firmware/bsp/bsp_power.h`）

- **模拟前端与功率输出**：`BSP_Power_InitAnalog()`、`BSP_Power_PreparePwm()`、`BSP_Power_TryEnableMoe()`、`BSP_Power_WaitUpdateEvent(timeout_ms)`、`BSP_Power_IsMoeEnabled()`、`BSP_Power_SetDuty(du, dv, dw)`、`BSP_Power_EmergencyDisablePwm()`
- **硬件过流配置**：`BSP_Power_EnableHwOcp(w_offset_lsb, ocp_a, &dac_code)`、`BSP_Power_DisableBreakIT()`
- **同步注入读值与计时**：`BSP_Power_ReadInjectedRaw(i_raw[3], &vbus_raw)`、`BSP_Power_ReadTimingFromTrigger(&out_ticks)`
- **平台无关原语与串口**：`BSP_Power_GetTickMs()`、`BSP_Power_EnterCritical()` / `BSP_Power_ExitCritical()`、`BSP_Power_MemoryBarrier()`、`BSP_Power_SetFaultLed()`、`BSP_Power_ToggleHeartbeatLed()`、`BSP_Power_SetDebugPin()`、`BSP_Uart_WriteBlocking()`（`bsp_uart.h`）

---

## 2. 三级执行上下文与数据流

```text
[异步硬件级] COMP1_OUT -> TIM1_BKIN -> 硬件直接清 MOE=0 -> Servo_App_OnBreakIrq()
[20 kHz 快环] TIM1_TRGO2 (OC4REF) -> ADC1(U/W) + ADC2(V/Vbus) -> ADC2 JEOS -> Servo_App_OnAdcIrq()
[ 1 ms 慢环 ] main() while(1) -> Servo_App_Poll()（状态推进、母线 UVP/OVP 判定、500 ms 心跳灯）
```

### 2.1 20 kHz 快环（`50 µs` 周期）

1. `TIM1` 工作在**中心对齐模式 1**（`170 MHz`，`ARR = 4250`，硬件死区 `DTG = 85 ≈ 500 ns`）。
2. 使用 `TIM1_TRGO2 (OC4REF)` 作为双 ADC 注入组外部触发源，在当前已验证的低压开环占空比范围内采样落于三相下桥共同导通窗口内；注意 `ADC1`（Rank1=U、Rank2=W）与 `ADC2`（Rank1=V、Rank2=Vbus）按 Rank 顺序转换，M3 闭环前须按最晚完成的 W 相采样孔径确定调制上限 `D_max`。
3. `ADC1` 注入组采样 U/W 两相电流（`6.5 Cycles`），`ADC2` 注入组 Rank 1 采样 V 相电流（`6.5 Cycles`）、Rank 2 采样 `PA0` 母线电压（`47.5 Cycles`），两次转换耗时合计约 `(6.5+12.5+47.5+12.5)/42.5 MHz ≈ 1.86 µs`。
4. 仅由 `ADC2 JEOS` 触发 20 kHz 中断进入 `Servo_App_OnAdcIrq()`；读值前由 `BSP_Power_ReadInjectedRaw()` 先核验并清除 `ADC1 JEOS`，一次完成四路原始码读取，消除主循环阻塞轮询。
5. 耗时与实时截止期：M1.2 空载实测应用回调内 `PB9` 脉宽 `542 ns`；M2.4 `RUNNING` 态（`Vq=0` 静止待命工况）实测 `PB9 = 12.75 µs`。因 `TIM1` 中心对齐 `ARR = 4250`、`RCR = 0` 且 `CH4 (Pulse = 4249)` 在上升段波峰前 1 拍触发，下一拍影子 `CCR` 在波谷 `UEV` 重载（总半周期 `4251 / 170 MHz ≈ 25.0 µs`），扣除 `ADC2` 转换 `1.86 µs` 后从序列完成到谷底约剩 `23.14 µs`。`BSP_Power_ReadTimingFromTrigger()` 直接从 `TRGO2` 触发点计拍至写完第 3 路 `CCR`（已含 `1.86 µs` ADC 转换，直接对标 `25.0 µs` 半周期）：M3.0 基线峰值 `18.12 µs`；M3.1 锁轴电流闭环三组实测峰值均为 **`17.21 µs`**（`2925 ticks`），距 `23.2 µs` 硬预算留有近 `6.0 µs` 余量。

> **为什么选 `TIM1_TRGO2 (OC4REF)` 而不是 `TIM1_CC4`？**  
> M1.5 重构中专门改用 `OC4REF` 触发双 ADC，确保当故障触发硬件/软件清 `MOE = 0` 封波后，ADC 注入采样与 20 kHz 中断依然持续运行，从而在故障锁存状态下仍可实时观测母线电压与停摆监测。

### 2.2 状态机与全局遥测（`firmware/servo/servo_app.h`）

主状态机 `ServoState_t` 分为五个状态（M3.0 起默认上电进入封波待机态 `IDLE`）：

1. `SERVO_STATE_INIT`：初始化模拟前端、双 ADC 校准、启动 `TIM1` 触发（此时 `MOE = 0`）。
2. `SERVO_STATE_CALIBRATING`：零功率状态下采集 `1024` 帧静态电流计算三相零偏（超时 `200 ms`，合法范围 `[1800, 2300] LSB`）。
3. `SERVO_STATE_IDLE`：校准、硬件过流静态检查及母线预检通过后默认进入的安全封波待机态（`MOE = 0`，`pwm_enable_cmd = 0`，20 kHz 采样在线），等待显式使能命令；仅可在 `IDLE` 安全态执行 `USART3` 录波 CSV 分片导出。
4. `SERVO_STATE_RUNNING`：收到开波请求且不在导出态时，重新执行新鲜采样帧与母线 `[18, 32] V` 预检 → 预置 `50%` 占空比并等待硬件 `UEV` 生效 → 使能 6 路输出 → 短临界区内复核命令与无故障、清零旧电压指令后调用 `BSP_Power_TryEnableMoe()`（写 `MOE = 1` 后有界同步回读并联合复核 `MOE==1 && BIF==0 && COMP1==LOW`）打开功率输出。
5. `SERVO_STATE_FAULT`：任一故障立即清 `MOE = 0`、清电压指令、点亮故障灯并保持锁存，所有观测字段（`adc_raw`、`i_abc`、`vbus_v`、`fault_mask`、`first_fault`、`timing_ticks_max`、`adc_pair_miss_cnt` 等）均通过 `g_servo` 供调试器实时核验。

---

## 3. 异常兜底与已知边界

- **CPU 异常安全兜底**：`NMI`、`HardFault`、`MemManage`、`BusFault`、`UsageFault` 及 `Error_Handler` 均已补入 `BSP_Power_EmergencyDisablePwm()` 硬关 `MOE`，避免软件跑飞时桥臂直通或失控输出。
- **双 ADC 并行勘误（ST ES0431 §2.5.11）**：当前 `ADC1`/`ADC2` 独立并行转换窗口存在重叠，M1.5 空载实测静态电流误差在 `±0.04 A` 内；待 M3 带载闭环时评估是否需要错相触发或调整分频。
- **主机端单测与静态门禁**：`firmware/foc/` 与 `firmware/servo/` 均保持零 HAL 依赖，配合 `tests/mock_bsp.c` 已在 PC 端完成 **31/31** 纯 C 回归测试（`test_foc` 16/16 + `test_servo` 15/15），覆盖坐标变换、SVPWM、电压圆防溢出限幅、条件抗饱和、故障锁存与跨中断原子清零，并由 `tools/check_repo.py`（含 Cppcheck）自动守门。
