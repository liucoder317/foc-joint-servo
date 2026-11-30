# foc-joint-servo：单关节 FOC 伺服驱动器

> 开发中：已完成 M0、M1（PWM、同步采样、零偏校准、过欠压与两级过流保护、`bsp/`/`servo/` 分层重构），下一步进入 M2（手写 FOC 数学库与主机单元测试）。

在 STM32G431 三相驱动板上用纯 C 手写 FOC，目标实现电流环、速度环、位置环、故障保护和经典 CAN 指令接口，驱动一台 24 V 永磁同步电机（PMSM）作为单个关节。不使用 MCSDK 或代码生成工具生成的控制代码。

## 演示

（待补：开环/闭环电流波形、阶跃响应与实机转动演示 GIF。）

## 进度

| 里程碑 | 内容 | 状态 |
| :--- | :--- | :--- |
| M0 | 仓库骨架、CubeMX/Keil 工程、时钟与心跳灯验证 | 已完成 |
| M1 | 20 kHz 中心对齐 PWM、500 ns 死区、双 ADC 同步采样、零偏校准、过欠压与两级过流保护、`bsp/`/`servo/` 重构 | 已完成 |
| M2 | Clarke、Park、反 Park、SVPWM，开环 VF 运行，PC 端单元测试 | 进行中 |
| M3 | d/q 轴 PI 电流环、IF 启动、抗积分饱和 | 未开始 |
| M4 | 编码器（SPI / ABZ）、零位/方向/极对数自动检测、速度环 | 未开始 |
| M5 | 位置环、完整故障状态机与故障码（发布 v0.1） | 未开始 |
| M6 | 经典 CAN 协议（含 MIT 阻抗模式）、Python 上位机 | 未开始 |
| M7 | 拖动示教与复现、虚拟档位旋钮 | 未开始 |

## 硬件与框图

```text
Python 上位机 ──UART──┐
                      ├── STM32G431 驱动板 ── 42EM64 PMSM + 编码器
PC（PCAN-USB）──CAN───┘   （FOC、三环、故障保护、CAN 接口）
```

- **驱动板**：STM32G431CBU6、FD6288T 栅极驱动、BSC0702LS（60 V MOSFET）、3 路 5 mΩ 下桥采样电阻 + 片内运放（增益 7.33）、SIT1050T CAN 收发器，母线输入 18～38 V。
- **电机**：42EM64 PMSM（24 V / 4 A / 0.15 N·m / 4000 rpm / 4 对极，Rs = 0.23 Ω，Ls = 0.08 mH），带 SPI（KTH7823）和 ABZ（1024 线）双接口编码器。
- **测试工具**：24 V 可调限流电源、Keil MDK 调试器、24 MHz 逻辑分析仪、PCAN-USB 兼容模块。

## 目录结构

| 路径 | 说明 | 状态 |
| :--- | :--- | :--- |
| `firmware/Core/` | CubeMX 生成的底层初始化与中断入口（`main.c` 仅作胶水调用） | M1 |
| `firmware/bsp/` | 板级抽象：`board_cfg.h`（板级参数与阈值）、`bsp_power.h/.c`（PWM/ADC/COMP/DAC） | M1 |
| `firmware/servo/` | 应用与安全层（零 HAL 依赖）：`servo_fault.h/.c`、`servo_app.h/.c` | M1 |
| `firmware/foc/` | 纯 C 控制算法（零 HAL 依赖，支持 PC 端 `gcc` 单元测试） | M2 计划 |
| `tests/` | 主机端单元测试 | M2 计划 |
| `tools/` | Python 上位机 | M6 计划 |
| `docs/` | 设计说明与详细测试记录（[docs/test-log.md](docs/test-log.md)） | M1 |

## 编译和烧录

环境：Keil MDK 5.38（Arm Compiler 6 V6.19）、STM32CubeMX 6.18.1、STM32Cube FW_G4 V1.6.3。

1. 用 Keil 打开 `firmware/MDK-ARM/firmware.uvprojx`。
2. 按 `F7` 编译（当前 `0 Error, 0 Warning`）。
3. 连接 ST-Link，按 `F8` 下载。

## 实测摘要（M1）

> 完整测试条件、排障记录和 Keil Watch 故障注入截图见 **[docs/test-log.md](docs/test-log.md)**。

| 指标 | 设计值 | 实测结果 |
| :--- | :--- | :--- |
| PWM 与硬件死区（MCU 侧 3.3 V） | `20 kHz` 中心对齐，`500 ns` 死区（`DTG=85`） | `20 kHz / 50 µs`，死区 `500 ns` |
| 双 ADC 同步采样 | `TIM1_TRGO2` 触发，对齐三相下桥导通中点 | 精确对齐下桥中点；M1.2 调试脚脉宽 `542 ns`（1.08%） |
| 上电 1024 帧零偏校准 | 校准后空载静态 `\|i_abc\| < 0.1 A` | 静态 `i_abc` 在 `±0.04 A` 内 |
| 24 V 母线采样与过欠压保护 | `UVP < 18 V`、`OVP > 32 V`，锁存清 `MOE = 0` | 24 V 读数 `23.96～23.99 V`；过欠压均立即断波锁存，断波后仍持续采样 |
| 两级过流保护 | W 相 `COMP1+DAC3 → TIM1 Break`（`+6 A`，`BKF=15`）+ 三相软过流（`±5 A`） | 硬件/软件注入均立即清 `MOE = 0` 锁存；叠加故障时首故障码保持不变 |

**6 路中心对齐互补 PWM 与 `DBG_ADC (PB9)` 同步相位：**

![6 路中心对齐互补 PWM 与 ADC 同步采样相位](docs/images/m1_pwm_6ch_adc_sync.png)

**`g_servo` 状态机与四态故障注入实测（Keil Watch 核验）：**

![M1.5 架构重构四态回归实测](docs/images/m1_5_refactor_regression.png)

## 已知问题与边界

- **双 ADC 并行勘误（ES0431 §2.5.11）**：当前 `ADC1`/`ADC2` 独立并行转换窗口存在重叠，空载静态误差在 `±0.04 A` 内，待 M3 带载闭环时评估是否需要错相或调整分频。
- **待补测量**：功率级 `FD6288T` 后端栅极死区（待示波器复测）、M1.5 重构后的完整中断耗时、万用表二次校准母线分压比。

## 许可证

本项目手写代码采用 [MIT](LICENSE) 许可证；`firmware/Drivers/` 下的 ST HAL 和 CMSIS 文件保留各自原许可证。
