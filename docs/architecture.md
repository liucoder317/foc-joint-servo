# 软件架构与实时调度设计

![单关节 FOC 伺服驱动系统架构](images/foc_system_architecture.png)

> 矢量源文件：[images/foc_system_architecture.svg](images/foc_system_architecture.svg)

本项目采用**五层单向依赖解耦架构**，核心目标是将 ST HAL / 寄存器细节隔离在板级层内，使通信协议层、安全状态机与纯 C FOC 算法层均保持**零 HAL 依赖**，既便于代码审查，也为 PC 端 `gcc` 主机单元测试提供直接前提。

---

## 1. 五层模块与依赖边界

| 层级 | 路径 | 依赖规则 | 核心职责 |
| :--- | :--- | :--- | :--- |
| **启动与胶水层** | `firmware/Core/` | HAL / CMSIS + `servo/` | CubeMX 生成的时钟与外设初始化、中断向量分发；M1.5 重构后 `main.c` 精简至约 224 行，只做初始化和轮询调用 |
| **板级抽象层（BSP）** | `firmware/bsp/` | **唯一允许直接访问 HAL/寄存器的业务层** | `board_cfg.h` 集中管理硬件参数与阈值；`bsp_power.h/.c` 封装 OPAMP、双 ADC、TIM1 PWM、COMP1+DAC3 Break、LED/调试脚、临界区与滴答时钟（后续补 CAN/UART 底层收发） |
| **通信协议层** | `firmware/comm/`（M5 计划） | **零 HAL 依赖**（纯字节帧编解码） | Classic CAN（500 kbps，`PDO ≤ 8 B` / CiA 402 指令帧，后续按需扩展最小 CANopen 子集或 MIT 阻抗）与 UART 录波导出，与底层驱动解耦，支持主机端单测 |
| **应用与安全层** | `firmware/servo/` | **零 HAL 依赖**（通过 `bsp/`、`comm/`、`foc/` 交互） | `servo_app.h/.c` 管理状态机与 `g_servo` 遥测；`servo_fault.h/.c` 管理故障位掩码、首故障锁存、软过流与母线过欠压判定；`servo_openloop.h/.c` 负责 M2 VF 开环 |
| **纯 C 算法层** | `firmware/foc/`（M2 已落地） | **零 HAL / 零 BSP 依赖**（纯 C99 + `<math.h>`） | Clarke / Park / 反 Park / 7 段式 SVPWM（已落地），后续补电流/速度/位置三环控制，直接由 `tests/` 在主机端编跑单元测试 |

### 关键板级抽象接口（`firmware/bsp/bsp_power.h`）

- **模拟前端与功率输出**：`BSP_Power_InitAnalog()`、`BSP_Power_PreparePwm()`、`BSP_Power_TryEnableMoe()`、`BSP_Power_SetDuty(du, dv, dw)`、`BSP_Power_EmergencyDisablePwm()`
- **硬件过流配置**：`BSP_Power_EnableHwOcp(w_offset_lsb, ocp_a, &dac_code)`、`BSP_Power_DisableBreakIT()`
- **同步注入读值**：`BSP_Power_ReadInjectedRaw(i_raw[3], &vbus_raw)`
- **平台无关原语**：`BSP_Power_GetTickMs()`、`BSP_Power_EnterCritical()` / `BSP_Power_ExitCritical()`、`BSP_Power_SetFaultLed()`、`BSP_Power_ToggleHeartbeatLed()`、`BSP_Power_SetDebugPin()`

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
5. 耗时与实时截止期：M1.2 空载实测应用回调内 `PB9` 脉宽 `542 ns`；M2.4 `RUNNING` 态（`Vq=0` 静止待命工况）实测 `PB9 = 12.75 µs`（从回调入口至遥测写入结束，不含 ADC 转换与压栈出栈）。因 `TIM1` 中心对齐 `ARR = 4250`、`RCR = 0` 且 `CH4 (Pulse = 4249)` 在波峰触发，下一拍影子 `CCR` 在波谷 `UEV` 重载（总半周期 `25.0 µs`），扣除 `ADC2` 转换 `1.86 µs` 后**留给中断入口到最后一次 `CCR` 写入的可用预算 `< 23.2 µs`**；M3 将以“触发→写完 CCR”最大实测耗时与漏更新计数作为硬验收指标，并按实测余量决定是否引入硬件 CORDIC。

> **为什么选 `TIM1_TRGO2 (OC4REF)` 而不是 `TIM1_CC4`？**  
> M1.5 重构中专门改用 `OC4REF` 触发双 ADC，确保当故障触发硬件/软件清 `MOE = 0` 封波后，ADC 注入采样与 20 kHz 中断依然持续运行，从而在故障锁存状态下仍可实时观测母线电压与停摆监测。

### 2.2 状态机与全局遥测（`firmware/servo/servo_app.h`）

主状态机 `ServoState_t` 分为四个状态：

1. `SERVO_STATE_INIT`：初始化模拟前端、双 ADC 校准、启动 `TIM1` 触发（此时 `MOE = 0`）。
2. `SERVO_STATE_CALIBRATING`：零功率状态下采集 `1024` 帧静态电流计算三相零偏（超时 `200 ms`，合法范围 `[1800, 2300] LSB`）。
3. `SERVO_STATE_RUNNING`：在 `MOE = 0` 下先完成 6 路输出准备、硬件过流使能与母线预检，确认无故障后在临界区内单次调用 `BSP_Power_TryEnableMoe()` 打开功率输出。
4. `SERVO_STATE_FAULT`：任一故障立即清 `MOE = 0`、点亮故障灯并保持锁存，所有观测字段（`adc_raw`、`i_abc`、`vbus_v`、`fault_mask`、`first_fault` 等）均通过 `g_servo` 供调试器实时核验。

---

## 3. 异常兜底与已知边界

- **CPU 异常安全兜底**：`NMI`、`HardFault`、`MemManage`、`BusFault`、`UsageFault` 及 `Error_Handler` 均已补入 `BSP_Power_EmergencyDisablePwm()` 硬关 `MOE`，避免软件跑飞时桥臂直通或失控输出。
- **双 ADC 并行勘误（ST ES0431 §2.5.11）**：当前 `ADC1`/`ADC2` 独立并行转换窗口存在重叠，M1.5 空载实测静态电流误差在 `±0.04 A` 内；待 M3 带载闭环时评估是否需要错相触发或调整分频。
- **主机端单测（M2 已落地）**：`firmware/foc/` 完全独立于 MCU 头文件，配合 `tests/test_foc.c` 已在 PC 端完成 `11/11` 纯 C 单测（Clarke / Park / SVPWM 数值边界与马鞍波对称性回归）。
