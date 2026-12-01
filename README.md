# foc-joint-servo：单关节 FOC 伺服驱动器

> 开发中：已完成 M0、M1（PWM、同步采样、零偏校准、过欠压与两级过流保护、`bsp/`/`servo/` 分层重构），下一步开始 M2（手写 FOC 数学库与主机单元测试）。

在 STM32G431 三相驱动板上用纯 C 手写 FOC，目标实现电流环、速度环、位置环、故障保护和经典 CAN 指令接口，驱动一台 24 V 永磁同步电机（PMSM）作为单个关节。不使用 MCSDK 或代码生成工具生成的控制代码。

## 演示

（待补：开环/闭环电流波形、阶跃响应与实机转动演示 GIF。）

## 进度

- [x] **M0**：仓库骨架、CubeMX/Keil 工程、时钟与心跳灯验证
- [x] **M1**：20 kHz 中心对齐 PWM、500 ns 死区、双 ADC 同步采样、零偏校准、过欠压与两级过流、`bsp/`/`servo/` 重构
- [ ] **M2**：Clarke / Park / 反 Park / SVPWM、开环 VF 运行、PC 端单元测试
- [ ] **M3**：d/q 轴 PI 电流环、IF 启动、抗积分饱和
- [ ] **M4**：编码器（SPI / ABZ）、零位/方向/极对数自动检测、速度环
- [ ] **M5**：位置环、完整故障状态机与故障码（发布 v0.1）
- [ ] **M6**：经典 CAN 协议（含 MIT 阻抗模式）、Python 上位机
- [ ] **M7**：拖动示教与复现、虚拟档位旋钮

## 硬件与系统架构

![单关节 FOC 伺服驱动系统架构](docs/images/foc_system_architecture.png)

> 矢量源文件：[docs/images/foc_system_architecture.svg](docs/images/foc_system_architecture.svg)

- **驱动板**：STM32G431CBU6（170 MHz）、FD6288T 栅极驱动、BSC0702LS（60 V MOSFET）、3 路 5 mΩ 下桥采样电阻 + 片内运放（增益 7.33）、SIT1050T CAN 收发器，母线输入 18～38 V。
- **电机**：42EM64 PMSM（24 V / 4 A / 0.15 N·m / 4000 rpm / 4 对极，Rs = 0.23 Ω，Ls = 0.08 mH），带 SPI（KTH7823）和 ABZ（1024 线）双接口编码器。
- **测试工具**：24 V 可调限流电源、Keil MDK 调试器、24 MHz 逻辑分析仪、PCAN-USB 兼容模块。

## 设计文档与实测索引

主 README 保持精简，详细设计与实测证据拆分在 `docs/` 下：

| 文档 | 内容说明 |
| :--- | :--- |
| [docs/architecture.md](docs/architecture.md) | 软件分层解耦（`Core/`、`bsp/`、`servo/`、`foc/`、`comm/`）、零 HAL 依赖边界、20 kHz 快环与 1 ms 慢环时序 |
| [docs/safety.md](docs/safety.md) | 安全启动顺序、两级过流保护（硬件 Break + 软件兜底）、母线 UVP/OVP 阈值与故障码位掩码 |
| [docs/test-log.md](docs/test-log.md) | M1.1–M1.5 完整实测条件、排障记录（含 `BKF=15` 开关尖峰分析）与全部逻辑分析仪 / Keil 截图 |

## 目录结构

| 路径 | 说明 |
| :--- | :--- |
| `firmware/Core/` | CubeMX 生成的底层初始化与中断入口，`main.c` 仅作胶水调用 |
| `firmware/bsp/` | 板级抽象：`board_cfg.h`（板级参数与阈值）、`bsp_power.h/.c`（PWM/ADC/COMP/DAC） |
| `firmware/comm/` | 通信协议层（零 HAL 依赖）：Classic CAN / MIT 阻抗与 UART 遥测帧编解码（M6 计划） |
| `firmware/servo/` | 应用与安全层（零 HAL 依赖）：`servo_fault.h/.c`、`servo_app.h/.c` |
| `firmware/foc/` | 纯 C 控制算法，零 HAL 依赖，支持 PC 端 `gcc` 单测（M2 计划） |
| `firmware/comm/` | CAN / MIT 协议编解码，零 HAL 依赖，支持 PC 端 `gcc` 单测（M6 计划） |
| `tests/` | 主机端单元测试（M2 开发中） |
| `tools/` | Python 上位机（M6 计划） |
| `docs/` | 架构设计、安全保护规范与实测日志（见上方索引） |

## 编译和烧录

环境：Keil MDK 5.38（Arm Compiler 6 V6.19）、STM32CubeMX 6.18.1、STM32Cube FW_G4 V1.6.3。

1. 用 Keil 打开 `firmware/MDK-ARM/firmware.uvprojx`。
2. 按 `F7` 编译（当前 `0 Error, 0 Warning`）。
3. 连接 ST-Link，按 `F8` 下载。

## 实测摘要（M1）

> 完整测试条件、排障记录和全部截图见 **[docs/test-log.md](docs/test-log.md)**。

| 项目 | 目标 | 实测结果 |
| :--- | :--- | :--- |
| PWM 与死区 | `20 kHz` 中心对齐，`500 ns` 死区（`DTG=85`） | `20 kHz / 50 µs`，MCU 侧 3.3 V 实测死区 `500 ns` |
| 同步采样 | `TIM1_TRGO2` 触发，对齐下桥中点 | 精确落于下桥共同导通中点；M1.2 调试脚脉宽 `542 ns`（1.08%） |
| 零偏校准 | 上电 1024 帧校准，空载 `\|i_abc\| < 0.1 A` | 校准后静态 `i_abc` 在 `±0.04 A` 内 |
| 母线保护 | `UVP < 18 V`、`OVP > 32 V`，锁存清 `MOE = 0` | 24 V 读数 `23.96～23.99 V`；过欠压均立即断波锁存，断波后采样不断 |
| 过流保护 | W 相硬件 Break（`+6 A`，`BKF=15`）+ 三相软过流（`±5 A`） | 硬件/软件注入均立即清 `MOE = 0` 锁存；叠加故障时首故障码保持不变 |

**6 路中心对齐互补 PWM 与 `DBG_ADC (PB9)` 同步相位：**

![6 路中心对齐互补 PWM 与 ADC 同步采样相位](docs/images/m1_pwm_6ch_adc_sync.png)

**`g_servo` 状态机与四态故障注入实测（Keil Watch 核验）：**

![M1.5 架构重构四态回归实测](docs/images/m1_5_refactor_regression.png)

## 已知问题与边界

- **双 ADC 并行勘误（ES0431 §2.5.11）**：当前 `ADC1`/`ADC2` 独立并行转换窗口存在重叠，空载静态误差在 `±0.04 A` 内，待 M3 带载闭环时评估是否需要错相或调整分频。
- **待补测量**：功率级 `FD6288T` 后端栅极死区（待示波器复测）、M3 电流环合入后的完整 20 kHz ISR 耗时（待逻辑分析仪复测）。

## 许可证

本项目手写代码采用 [MIT](LICENSE) 许可证；`firmware/Drivers/` 下的 ST HAL 和 CMSIS 文件保留各自原许可证。
