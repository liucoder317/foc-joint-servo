# foc-joint-servo：单关节 FOC 伺服驱动器

> 开发中。M0～M3 锁轴电流环已在 24 V 台架上验收：闭环带宽 **604.2 Hz**（离散模型 640.9 Hz）、相位裕度 **83.9°**；死区补偿和重新整定后 1 A 阶跃上升 **0.550 ms**、超调 **3.47%**；20 kHz 快环峰值 **7.95～9.92 µs**，主栈峰值 808 B / 2048 B。M4 有感速度环进行中：编码器接线和方向已实测（M4.0/M4.1），编码器模块和旋转电流环代码已完成，待上板（M4.2）。

在 STM32G431 三相驱动板上用纯 C 手写 FOC，目标实现电流环、速度环、位置环、故障保护和经典 CAN 指令接口，驱动一台 24 V 永磁同步电机（PMSM）作为单个关节。不使用 MCSDK 或代码生成工具生成的控制代码。

## 演示

（待补：有感旋转速度闭环与实机演示 GIF；当前完整实测曲线与伯德图见下方「实测摘要」与 [docs/test-log.md](docs/test-log.md)。）

## 进度

- [x] **M0**：仓库骨架、CubeMX/Keil 工程、时钟与心跳灯验证
- [x] **M1**：20 kHz 中心对齐 PWM、500 ns 死区、双 ADC 同步采样、零偏校准、过欠压与两级过流、`bsp/`/`servo/` 分层重构
- [x] **M2**：Clarke / Park / 反 Park / SVPWM、开环 VF 运行、PC 端单元测试与 24 V 真机正反转验收
- [x] **M3.0**：三道前置门禁实测（`BOARD_I_SIGN = -1.0f` 极性/相序拉正、默认 `IDLE` 封波与首拍 `UEV`/`MOE` 同步、`256 帧 × 32 B` UART3 录波与 `18.12 µs` 时序基线）
- [x] **M3.1**：`foc_pi` 双轴 PI 与调制前 `D_max` 等比电压圆抗饱和、24 V 锁轴双向 `±1.0 A` 阶跃跟踪与 `0.35 V` 深度饱和冻结实测、`plot_m3_step.py --strict` 模型叠图验收
- [x] **M3 阶段 1 深化验收**：20 kHz 快环直驱寄存器 + CCMRAM（峰值 `7.89～9.92 µs`）、`BASEPRI` 分级临界区与 `UNINIT` 栈底染色高水位（`808 B / 39.45%`）、8 点双极性 I-V + 积分电感辨识与指令电流死区前馈补偿（`0.550 ms / 3.47%`）、片内 14 频点 FRA 伯德图实测（`604.2 Hz / PM 83.9°`）、Classic CAN 500 kbps 统一协议与 CiA 402 纯 C 库、M4 编码器和速度 PI 纯 C 模块（主机单测 53/53 通过）
- [x] **M4.0 / M4.1**：编码器接入前的电气门禁（`PB8-BOOT0`、`PA4`）；`bsp_encoder` 驱动 `TIM4` ABZ 和 `SPI1` KTH7823，手转实测 SPI / ABZ 计数比 `15.997`（理论 16），方向常数确定；主机单测 54/54 通过
- [ ] **M4.2**：旋转电流环和编码器角度接入（代码已完成，待上板）
- [ ] **M4.3 之后**：有感速度环闭环（`KTH7823` 上电绝对角对齐 + `TIM4` ABZ 模计数展开），随后补双接口诊断
- [ ] **M5**：单位置模式、CiA 402 状态机与安全再使能、经典 CAN（500 kbps，`PDO ≤ 8 B`）与命令超时（发布 v1.0；随后补 MIT 阻抗）
- [ ] **M6**：按需二选一扩展（可复现最小 CANopen 子集 或 双板 500 kbps 经典 CAN 失联/拥塞测试）

## 硬件与系统架构

![单关节 FOC 伺服驱动系统架构](docs/images/foc_system_architecture.png)

> 矢量源文件：[docs/images/foc_system_architecture.svg](docs/images/foc_system_architecture.svg)

- **驱动板**：STM32G431CBU6（170 MHz）、FD6288T 栅极驱动、BSC0702LS（60 V MOSFET）、3 路 5 mΩ 下桥采样电阻 + 片内运放（增益 7.33）、SIT1050T CAN 收发器，主母线电容 63 V 100 µF，母线输入 18～38 V。
- **电机**：42EM64 PMSM（24 V / 4 A / 0.15 N·m / 4000 rpm / 4 对极；台架实测 `R_eff = 0.3171 Ω`、`L_eff ≈ 343～353 µH`、`V_leg ≈ 0.22 V`），带 SPI（KTH7823）和 ABZ（1024 线）双接口编码器。
- **测试工具**：24 V 可调限流电源、Keil MDK 调试器、24 MHz 逻辑分析仪、PCAN-USB 兼容模块。

## 设计文档与实测索引

主 README 保持精简，详细设计与实测证据拆分在 `docs/` 下：

| 文档 | 内容说明 |
| :--- | :--- |
| [docs/architecture.md](docs/architecture.md) | 软件分层解耦（`Core/`、`bsp/`、`servo/`、`foc/`、`common/can_proto/`）、零 HAL 依赖边界、20 kHz 快环（CCMRAM）与 1 ms 慢环时序 |
| [docs/safety.md](docs/safety.md) | 安全启动顺序、`BASEPRI` 分级临界区、两级过流保护（硬件 Break + 软件兜底）、主栈高水位与故障码位掩码 |
| [docs/can_bus_protocol_v1.md](docs/can_bus_protocol_v1.md) | Classic CAN 500 kbps 统一帧协议规范（MIT/位置/心跳/EMCY/故障码与 CiA 402 状态迁移） |
| [docs/test-log.md](docs/test-log.md) | M1.1～M4.1 实测条件、排障记录（死区过零自激、电感积分辨识、FRA 扫频、编码器接入）和全部截图、叠图 |

## 目录结构

| 路径 | 说明 |
| :--- | :--- |
| `firmware/Core/` | CubeMX 生成的底层初始化与中断入口，`main.c` 仅作胶水调用 |
| `firmware/bsp/` | 板级抽象：`board_cfg.h`（板级参数与阈值）、`bsp_power.h/.c`（PWM/ADC/COMP/DAC/计时/`BASEPRI`/栈染色）、`bsp_uart.h/.c`（`USART3` 安全态导出） |
| `common/can_proto/` | 纯 C11 Classic CAN 500 kbps 统一协议与 CiA 402 状态机编解码库（零 HAL，主机/MCU 共享） |
| `firmware/servo/` | 应用与安全层（零 HAL 依赖）：`servo_fault.h/.c`、`servo_openloop.h/.c`、`servo_scope.h/.c`、`servo_app.h/.c` |
| `firmware/foc/` | 纯 C 控制算法（零 HAL 依赖）：`foc_transform`、`foc_pi`、`foc_svpwm`（含死区前馈）、`foc_fra`（片内扫频）、`foc_encoder`、`foc_speed_pi` |
| `tests/` | 主机端单元测试：`test_foc.c`、`test_servo.c`、`test_can_proto.c`、`mock_bsp.c`、`run_tests.ps1`（M4.1 时 54/54 通过） |
| `tools/` | `check_repo.py`（分层/安全/Cppcheck 自动门禁）、`plot_m3_step.py`（阶跃验收与叠图）、`fit_iv_deadtime.py`（I-V 拟合）、`plot_bode.py`（FRA 伯德图与相位裕度严格验收） |
| `docs/` | 架构设计、安全保护规范、CAN 协议与实测日志（见上方索引） |

## 编译、烧录与主机单测

环境：Keil MDK 5.38（Arm Compiler 6 V6.19）、STM32CubeMX 6.18.1、STM32Cube FW_G4 V1.6.3。

1. 用 Keil 打开 `firmware/MDK-ARM/firmware.uvprojx`。
2. 按 `F7` 编译（`0 Error, 0 Warning`）。
3. 连接 ST-Link，按 `F8` 下载。

**主机端单元测试（PC 端 `gcc`，不依赖 MCU 与 HAL）：**

```powershell
powershell -ExecutionPolicy Bypass -File tests/run_tests.ps1
# test_foc:       Tests run: 24, Passed: 24, Failed: 0
# test_servo:     Tests run: 22, Passed: 22, Failed: 0
# test_can_proto: Tests run: 8,  Passed: 8,  Failed: 0
# [CHECK_REPO] PASSED (layers, fault hard-disable, policy, CubeMX markers, hygiene, cppcheck)
```

## 实测摘要（M1～M3）

> 完整测试条件、排障记录和全部截图见 **[docs/test-log.md](docs/test-log.md)**。

| 项目 | 目标 | 实测结果 |
| :--- | :--- | :--- |
| PWM 与死区 | `20 kHz` 中心对齐，`500 ns` 死区（`DTG=85`） | `20 kHz / 50 µs`，MCU 侧 3.3 V 实测死区 `500 ns` |
| 同步采样与过流/母线保护 | `TIM1_TRGO2` 下桥中点同步、UVP `18 V` / OVP `32 V`、W 相 Break `+6 A` + 软过流 `±3 A` | 24 V 读数 `23.96～23.99 V`；硬件/软件故障注入立即清 `MOE = 0` 锁存且断波保活采样 |
| VF 开环真机（M2） | 24 V 带 42EM64 PMSM 正反转与调速 | `0.6 V / ±25.13 rad/s` 正反转平稳，KCL 误差 `+0.045 A`，保护零误触发 |
| M3.0 极性与首拍门禁 | 静态矢量确认极性/相序、封波保活、首拍 `50%` 与 256 帧 CSV | 确认 `BOARD_I_SIGN = -1.0f`（`0°` 主相 `+0.617 A`）；首拍 `50%` 脉宽 `24.5 µs`；256 帧连号导出 |
| 电压圆抗饱和（M3.1） | `0.35 V` 上限打 `+1.4 A` 逼出深度饱和 | 连续 **223 拍**深度饱和下 `vd_eff` 钳在 `0.3500 V`、`vd_req` 冻结稳在 `0.3750 V`（0 超调） |
| 快环 CCMRAM 优化与 `BASEPRI`/栈水位 | 20 kHz 快环 `≤ 10.0 µs`、主栈高水位 `< 60%`、Break(0) 永不被常规临界区屏蔽 | 阶跃快环峰值 **`7.95 µs`**（稳态连续 177 万拍 `7.89 µs`，比优化前降 **54%**）；死区补偿后 **`9.02 µs`**；FRA 扫频期 **`9.92 µs`**；主栈峰值 **`808 B / 2048 B (39.45%)`**；软件注入 `TIM1_BRK` 立即锁存 |
| 8 点 I-V 辨识 + 死区前馈补偿 | 分离 `R_eff / V_dead / L_eff`，`+1.0 A` 阶跃上升 `≤ 0.80 ms`、超调 `≤ 5%` | 拟合 `R² = 0.99972`（`R_eff = 0.3171 Ω`、`V_leg ≈ 0.22 V`、`L_eff ≈ 343～353 µH`）；校准后 `+1.0 A` 上升 **`0.550 ms`**、超调 **`3.47%`**、静差 `-0.0023 A`、模型 RMSE `0.0214 A` |
| 片内 FRA 电流环伯德图 | 14 频点 `50～2000 Hz` 单极性小信号扫频，`-3 dB ≥ 500 Hz`、`PM ≥ 45°` | `plot_bode.py --strict` PASS：闭环 `-3 dB` 带宽 **`604.2 Hz`**（离散模型 `640.9 Hz`，偏差 `-5.7%`）、谐振峰 `-0.10 dB`、开环穿越 **`533.5 Hz`**、最坏相位裕度 **`83.9°`** |

**8 点双极性锁轴 I-V 线性拟合（分离 `R_eff` 与死区压降 `V_dead`）：**

![8 点双极性锁轴 I-V 线性拟合](docs/images/iv_deadtime_fit.svg)

**死区前馈补偿 + 实板 RL 校准后 24 V 锁轴 `+1.0 A` 阶跃实测与离散模型对标（上升 `0.550 ms` / 超调 `3.47%`）：**

![死区电压前馈补偿与实板 RL 校准后 +1.0 A 阶跃对标](docs/images/m3_step_dt_comp.svg)

**24 V 锁轴电流环 50–2000 Hz 片内 FRA 实测与离散模型伯德图对标（`-3 dB = 604.2 Hz` / `PM = 83.9°`）：**

![24 V 锁轴电流环 50–2000 Hz 片内 FRA 实测与离散模型伯德图对标](docs/images/m3_current_bode.svg)

**M3.1 锁轴 `+1.4 A @ 0.35 V` 电压圆限幅与条件抗饱和实测（连续 223 拍饱和冻结）：**

![M3.1 锁轴 +1.4 A @ 0.35 V 电压圆抗饱和实测](docs/images/m3_step_sat035v.svg)

## 已知问题与边界

- **电流采样极性与死区非线性**：M3.0 已确认 `BOARD_I_SIGN = -1.0f`，W 相 `COMP1` 硬件 Break 覆盖 FOC 口径下 `Iw ≈ -6.0 A`（双向由 20 kHz `±3.0 A` 软过流兜底）；M3 阶段 1 已通过 8 点双极性 I-V + 积分电感辨识与基于指令电流 `i_ref_abc` 的纯前馈死区补偿消除了过零负阻自激，并将 `+1.0 A` 上升时间从 `1.55 ms` 压至 `0.550 ms`、超调从 `12.58%` 压至 `3.47%`。
- **双 ADC 并行勘误（ES0431 §2.5.11）**：当前 `ADC1`/`ADC2` 独立并行转换窗口存在重叠，空载噪声约 `±0.05 A`；功率级 `FD6288T` 后端栅极死区待示波器复测。
- **串口高速导出偶发丢字节**：`USART3 921600 bps` 经调试器虚拟串口连续导出 256 行时偶发单字节错位（已由 `plot_m3_step.py --strict` 严格检出拦截），后续可按需加行校验或微调导出节奏。

## 许可证

本项目手写代码采用 [MIT](LICENSE) 许可证；`firmware/Drivers/` 下的 ST HAL 和 CMSIS 文件保留各自原许可证。
