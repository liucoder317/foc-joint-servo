# foc-joint-servo：单关节 FOC 伺服驱动器

> 开发中：已完成 M0、M1、M2、M3.0 与 **M3.1 锁轴电流闭环实测对标**（纯 C `d/q` 双轴 PI + 电压圆等比限幅与条件抗饱和、PC 端主机单测 **31/31 通过**、24 V 双向 `±1.0 A` 阶跃稳态误差 `< 0.004 A`、`0.35 V` 深度饱和实证冻结、实测快环峰值 **`17.21 µs < 23.2 µs`**），下一步进入 **M4 有感速度环（KTH7823 SPI + TIM4 ABZ 编码器）**。

在 STM32G431 三相驱动板上用纯 C 手写 FOC，目标实现电流环、速度环、位置环、故障保护和经典 CAN 指令接口，驱动一台 24 V 永磁同步电机（PMSM）作为单个关节。不使用 MCSDK 或代码生成工具生成的控制代码。

## 演示

（待补：开环/闭环电流波形、阶跃响应与实机转动演示 GIF。）

## 进度

- [x] **M0**：仓库骨架、CubeMX/Keil 工程、时钟与心跳灯验证
- [x] **M1**：20 kHz 中心对齐 PWM、500 ns 死区、双 ADC 同步采样、零偏校准、过欠压与两级过流、`bsp/`/`servo/` 重构
- [x] **M2**：Clarke / Park / 反 Park / SVPWM、开环 VF 运行、PC 端单元测试（11/11 通过 + 24 V 真机正反转验收）
- [x] **M3.0**：三道前置门禁实测（`BOARD_I_SIGN = -1.0f` 极性/相序拉正、默认 `IDLE` 封波与首拍 `UEV`/`MOE` 同步、`256 帧 × 32 B` UART3 录波与 `18.12 µs` 时序基线）
- [x] **M3.1**：`foc_pi` 双轴 PI 与调制前 `D_max` 等比电压圆抗饱和、24 V 锁轴双向 `±1.0 A` 阶跃跟踪与 `0.35 V` 抗饱和实测、`plot_m3_step.py --strict` 模型叠图验收（`31/31` PC 单测通过，实测峰值 `17.21 µs`）
- [ ] **M4**：单反馈有感速度环（`KTH7823` 上电绝对角对齐 + `TIM4` ABZ 模计数展开），随后补双接口诊断
- [ ] **M5**：单位置模式、CiA 402 状态机与安全再使能、经典 CAN（500 kbps，`PDO ≤ 8 B`）与命令超时（发布 v1.0；随后补 MIT 阻抗）
- [ ] **M6**：按需二选一扩展（可复现最小 CANopen 子集 或 双板 500 kbps 经典 CAN 失联/拥塞测试）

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
| [docs/test-log.md](docs/test-log.md) | M1.1–M3.1 完整实测条件、排障记录（含 `BKF=15` 开关尖峰、死区压降与仿真偏差分析）与全部实测截图/叠图 |

## 目录结构

| 路径 | 说明 |
| :--- | :--- |
| `firmware/Core/` | CubeMX 生成的底层初始化与中断入口，`main.c` 仅作胶水调用 |
| `firmware/bsp/` | 板级抽象：`board_cfg.h`（板级参数与阈值）、`bsp_power.h/.c`（PWM/ADC/COMP/DAC/计时/屏障）、`bsp_uart.h/.c`（`USART3` 安全态导出） |
| `firmware/comm/` | 通信协议层（零 HAL 依赖）：Classic CAN / CiA 402 帧编解码（M5 计划） |
| `firmware/servo/` | 应用与安全层（零 HAL 依赖）：`servo_fault.h/.c`、`servo_openloop.h/.c`、`servo_scope.h/.c`、`servo_app.h/.c` |
| `firmware/foc/` | 纯 C 控制算法（零 HAL 依赖）：`foc_transform.h/.c`、`foc_pi.h/.c`、`foc_svpwm.h/.c`，支持 PC 端 `gcc` 单测 |
| `tests/` | 主机端单元测试：`test_foc.c`（16 项）、`test_servo.c`（15 项）、`mock_bsp.c`、`run_tests.ps1`（当前 **31/31 通过**） |
| `tools/` | `check_repo.py`（分层/安全/Cppcheck 自动门禁）、`plot_m3_step.py`（CSV 严格验收与理论叠图） |
| `docs/` | 架构设计、安全保护规范与实测日志（见上方索引） |

## 编译、烧录与主机单测

环境：Keil MDK 5.38（Arm Compiler 6 V6.19）、STM32CubeMX 6.18.1、STM32Cube FW_G4 V1.6.3。

1. 用 Keil 打开 `firmware/MDK-ARM/firmware.uvprojx`。
2. 按 `F7` 编译（当前 `0 Error, 0 Warning`）。
3. 连接 ST-Link，按 `F8` 下载。

**主机端单元测试（PC 端 `gcc`，不依赖 MCU 与 HAL）：**

```powershell
powershell -ExecutionPolicy Bypass -File tests/run_tests.ps1
# test_foc: Tests run: 16, Passed: 16, Failed: 0
# test_servo: Tests run: 15, Passed: 15, Failed: 0
# [CHECK_REPO] PASSED (layers, fault hard-disable, policy, CubeMX markers, hygiene, cppcheck)
```

## 实测摘要（M1–M3.1）

> 完整测试条件、排障记录和全部截图见 **[docs/test-log.md](docs/test-log.md)**。

| 项目 | 目标 | 实测结果 |
| :--- | :--- | :--- |
| PWM 与死区 | `20 kHz` 中心对齐，`500 ns` 死区（`DTG=85`） | `20 kHz / 50 µs`，MCU 侧 3.3 V 实测死区 `500 ns` |
| 同步采样与中断耗时 | `TIM1_TRGO2` 对齐下桥中点，`20 kHz` 周期 `50 µs` | 精确落于下桥中点；`DBG_ADC (PB9)` 耗时：M1.2 纯采样 `542 ns`（1.08%）→ M2.4 VF 开环 `12.75 µs`（25.5%，不含压栈出栈） |
| 零偏校准 | 上电 1024 帧校准，空载 `\|i_abc\| < 0.1 A` | 校准后静态 `i_abc` 在 `±0.04 A` 内 |
| 母线保护 | `UVP < 18 V`、`OVP > 32 V`，锁存清 `MOE = 0` | 24 V 读数 `23.96～23.99 V`；过欠压均立即断波锁存，断波后采样不断 |
| 过流保护 | W 相硬件 Break（`+6 A`，`BKF=15`）+ 三相软过流（M1 `±5 A` / M2 `±3 A`） | 硬件/软件注入均立即清 `MOE = 0` 锁存；叠加故障时首故障码保持不变 |
| FOC 算法单测 | 纯 C Clarke/Park/SVPWM/开环模块零警告通过 | `gcc -Wall -Wextra -Wdouble-promotion -Werror`，`11/11` 全部通过 |
| VF 开环真机 | 24 V 带 42EM64 PMSM 安全起转、正反转与调速 | `0.6 V / ±25.13 rad/s` 正反转均丝滑，KCL 误差 `+0.045 A`，保护零误触发 |
| M3.0 录波与时序基线 | 无电机 24 V 封波保活、首拍 `50%`、`TRGO2→CCR < 25 µs` 与 `921600` CSV | 封波全低且 `PB9` 保活；`50%` 脉宽 `24.5 µs`；峰值 **`18.12 µs`**（余量 `6.88 µs`）；256 帧 CSV 连号零乱码 |
| M3.0 极性与相序门禁 | `Vd = 0.5 V` 静态矢量（`0°/120°/240°`）实锤极性与相序 | 改号前主相依次为 `-0.612/-0.594/-0.596 A`；设 `BOARD_I_SIGN = -1.0f` 复测 `0°` 得 `+0.617/-0.336/-0.317 A`（KCL `-0.036 A`） |
| M3.1 双向电流阶跃 | 24 V 锁轴 `±1.0 A` 阶跃，`Kp=0.251, Ki=723`，`--strict` 验收 | `+1.0 A`：上升 `1.55 ms`、超调 `12.58%`、静差 `+0.0039 A`；`-1.0 A`：上升 `1.65 ms`、超调 `13.74%`、静差 `-0.0007 A`；双向稳态电压 `+0.605 / -0.604 V` |
| M3.1 电压圆抗饱和与耗时 | 调试上限压至 `0.35 V` 打 `+1.4 A` 逼出饱和；峰值 `< 23.2 µs` | 连续 **223 拍**深度饱和下 `vd_eff` 严格钳在 `0.3500 V`、`vd_req` 冻结稳在 `0.3750 V`（0 超调）；三组实测快环峰值均为 **`17.21 µs`**（余量 `6.0 µs`） |

**6 路中心对齐互补 PWM 与 `DBG_ADC (PB9)` 同步相位：**

![6 路中心对齐互补 PWM 与 ADC 同步采样相位](docs/images/m1_pwm_6ch_adc_sync.png)

**`g_servo` 状态机与四态故障注入实测（Keil Watch 核验）：**

![M1.5 架构重构四态回归实测](docs/images/m1_5_refactor_regression.png)

**M2.4 VF 开环 24 V 带电机运行实测（`0.6 V / 25.13 rad/s`，Keil Watch 核验）：**

![M2.4 VF 开环实测 Watch 核验](docs/images/m2_4_vf_openloop_watch.png)

**M3.1 锁轴 `+1.0 A` 电流阶跃实测与离散 RL+PI 理论模型叠图：**

![M3.1 锁轴 +1.0 A 电流阶跃实测与模型对标](docs/images/m3_step_pos1a.svg)

**M3.1 锁轴 `+1.4 A @ 0.35 V` 电压圆限幅与条件抗饱和实测（连续 223 拍饱和冻结）：**

![M3.1 锁轴 +1.4 A @ 0.35 V 电压圆抗饱和实测](docs/images/m3_step_sat035v.svg)

## 已知问题与边界

- **电流采样极性已收口（M3.0 实测）**：已通过低桥正增益原理图及 `0°/120°/240°` 静态矢量实测实锤反号，并在 `board_cfg.h` 统一设为 `BOARD_I_SIGN = -1.0f`（复测 `0°` 为 `+0.617 A`）；W 相 `COMP1` 硬件 Break 对应 FOC 口径下 **`Iw ≈ -6.0 A`**（流回下桥 GND 方向），双向全覆盖由 20 kHz `±3.0 A` 软过流兜底。
- **台架等效压降与仿真偏差（M3.1 实测）**：`±1.0 A` 稳态实际压降约 `0.60 V`（高于标称相电阻 `0.23 Ω` 对应的 `0.23 V`，包含线损、MOS 压降与 `500 ns` 死区效应），导致实测上升略慢于标称模型并伴随 `~13%` 轻微超调，详见 [docs/test-log.md](docs/test-log.md)。
- **双 ADC 并行勘误（ES0431 §2.5.11）**：当前 `ADC1`/`ADC2` 独立并行转换窗口存在重叠，空载噪声约 `±0.05 A`；功率级 `FD6288T` 后端栅极死区待示波器复测。
- **串口高速导出偶发丢字节**：`USART3 921600 bps` 经调试器虚拟串口连续导出 256 行时偶发单字节错位（已由 `plot_m3_step.py --strict` 严格检出拦截），后续可按需加行校验或微调导出节奏。

## 许可证

本项目手写代码采用 [MIT](LICENSE) 许可证；`firmware/Drivers/` 下的 ST HAL 和 CMSIS 文件保留各自原许可证。
