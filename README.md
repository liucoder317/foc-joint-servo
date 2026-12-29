# foc-joint-servo · 具身机器人单关节 FOC 伺服驱动器

面向具身机器人单关节执行器原型，在 `STM32G431CBU6` 上以纯 C 手写（不依赖 ST MCSDK）实现永磁同步电机有感三环矢量控制、参数辨识与齿槽前馈、经典 CAN 500 kbps 通信及分级安全保护。**20 kHz 裸机电流环、1 kHz 速度/位置串级闭环、齿槽谐波前馈、双法 Kt 标定与经典 CAN 定位/安全锁存**均已在 24 V 台架完成实测。

> 配套多轴主站与跨节点联调仓：[can-motion-hub](https://github.com/liucoder317/can-motion-hub)（共用 `common/can_proto/`） · [在线 FOC 时序实验台](https://liucoder317.github.io/demos/foc-svpwm-timing-lab.html) · [在线 3D 装机评审](https://liucoder317.github.io/demos/foc-joint-review.html) · [完整台架日志](docs/test-log.md)

## 电流环片内扫频与核心台架实测

![电流环 14 点片内 FRA 扫频实测伯德图（-3 dB 带宽 604.2 Hz，相位裕度 83.9°）](docs/images/m3_current_bode.svg)

| 验证维度 | 核心实测结果 | 测试工况与口径 | 证据 |
| --- | --- | --- | --- |
| 电流环频响 | 带宽 **604.2 Hz** · 相位裕度 **83.9°** | 24 V 锁轴 14 点片内 FRA 扫频，分段 ZOH 模型幅值 RMSE 0.17 dB | [伯德图](docs/images/m3_current_bode.svg) · [CSV](docs/assets/m3_fra_50_2000hz.csv) |
| 电流阶跃 | 超调 **3.47%**（原 12.58%）· 上升 **0.550 ms** | +1 A 阶跃，死区前馈 + 实测 R/L 整定，模型 RMSE 0.0184 A | [阶跃图](docs/images/m3_step_dt_comp.svg) · [CSV](docs/assets/m3_step_dt022_kp115_ki996.csv) |
| 齿槽与摩擦前馈 | 速度周期 RMS 降 **71.55% / 74.67%** | ±2.0 rad/s 整圈辨识 256 点谐波表回填 Flash，峰峰值降 64.19% / 61.91% | [日志](docs/test-log.md) |
| Kt 双法标定 | BEMF **0.028368 N·m/A**（R² = 0.9999992） | 36 趟反电动势法；摆臂作差法 0.026656～0.027101（跨法差 -4.47%～-6.03%） | [日志](docs/test-log.md) |
| 速度与再生 | 0→500 rpm 超调 **7.33%** · 稳定 **146 ms** | 24 V 裸轴空载；1000→0 rpm 减速母线峰值 26.79 V | [波形](docs/images/m4_3_speed_step_500rpm.svg) · [CSV](docs/assets/m4_speed_step_500rpm.csv) |
| CAN 位置闭环 | 20 轮误差 **≤ 0.010 rad** · 极差 **≤ 0.008 rad** | CAN 500 kbps / 200 Hz，24 V 裸轴自持编码器，0 丢帧 | [误差图](docs/images/m5_pos_repeat_20cycles.svg) |
| 急停与拔线保护 | 三板高负载急停 **max 400.2 µs**（≤ 1 ms） | 75～80% 负载 100 轮；单轴超时 54.90 ms 快停，拔线锁存 2 s 不自启 | [日志](docs/test-log.md) · [三板](https://github.com/liucoder317/can-motion-hub/blob/main/docs/test-log.md) |
| 实时预算与主栈 | 快环 **≤ 14.51 µs** · 全 ISR **max 28.08 µs** | 399 万拍 0 超时（< 50 µs）；摆臂慢拍 ≤ 32.08 µs；主栈 ≤ 41.88% | [日志](docs/test-log.md) · [三板](https://github.com/liucoder317/can-motion-hub/blob/main/docs/test-log.md) |

## 核心工程亮点

- **零 HAL 分层与 PC 端可测性**：控制算法（`firmware/foc/`）与通信状态机（`common/can_proto/`）完全脱离芯片外设，硬件访问收口于 `firmware/bsp/`；主机端 **325/325 项 GCC 单测全通、Cppcheck 零告警、Keil AC6 0 Error / 0 Warning**。
- **参数辨识、死区前馈与谐波抑振**：用指令电流死区前馈消除过零负阻自激，基于实测 R/L 与分段 ZOH 离散模型重整定 PI，将 +1 A 超调压至 **3.47%**；整圈辨识库仑摩擦与 256 点 1～48 阶齿槽谐波表回填 Flash，低速速度周期 RMS 下降超 **71%**。
- **20 kHz 硬实时优化与确定性调度**：通过 `.map` 与反汇编剔除 64 位软除法及 Flash 跨区跳转，核心快环与硬件故障中断迁入零等待 **CCMRAM**；三环 + CAN 峰值控制在 **14.51 µs**（`< 23.2 µs` 硬件时限），399 万拍全 ISR 峰值 **28.08 µs** 零超时。
- **总线安全与分级故障锁存**：`FDCAN1` 启用 TX Queue 为故障帧预留发送槽；接收端采用 SPSC 队列、独立 `0x000` 急停槽与单调顺序戳，防止断线重连或并发场景下滞留的旧使能指令覆盖安全锁存态。

## 经典 CAN 500 kbps 20 轮往返定位实测

![M5 经典 CAN 500 kbps 0 ↔ +12.566 rad 连续 20 轮往返定位实测误差](docs/images/m5_pos_repeat_20cycles.svg)

以 **500 kbps / 200 Hz** 连续执行两遍 `0 ↔ +12.566 rad`（15 rad/s）共 20 轮往返：两遍最大稳态误差分别为 **0.010 rad** 与 **0.008 rad**（24 V 裸轴自持编码器读数），两端极差均 **≤ 0.008 rad**，全程 0 丢帧、0 振荡复发。详细整定过程见 [docs/test-log.md](docs/test-log.md)。

## 系统架构与文档导航

![foc-joint-servo 单关节 PMSM 伺服驱动架构](docs/images/foc_system_architecture.svg)

[实时架构与调度](docs/architecture.md) · [保护阈值与故障定义](docs/safety.md) · [经典 CAN 通信协议 v1](docs/can_bus_protocol_v1.md) · [完整台架实测日志](docs/test-log.md)

## 在线交互实验台与 3D 装机评审

> 以下交互页面用于评审 FOC/SVPWM 采样窗口与硬件结构装机，不替代台架实测结论。

- **FOC + SVPWM + 波峰采样时序实验台**（可调载波、死区、采样时刻与相电流重建）：[在线打开](https://liucoder317.github.io/demos/foc-svpwm-timing-lab.html)
- **3D 关节与手轮装机模型**（支持裸轴/手轮切换、编码器剖视与轴向分解）：[在线打开](https://liucoder317.github.io/demos/foc-joint-review.html)

[![单关节 FOC 伺服驱动器三维装配预览](docs/images/foc_joint_review_preview.webp)](https://liucoder317.github.io/demos/foc-joint-review.html)

## 硬件配置、目录结构与本地复现

<details>
<summary>硬件平台与五层代码目录（点击展开）</summary>

- **功率级与传感**：`STM32G431CBU6`（170 MHz，10 KB CCMRAM）+ `FD6288T` + `BSC0702LS` + 三路 5 mΩ 下桥采样 + `SIT1050T` 经典 CAN（板载 `R15 = 120 Ω`），驱动 `42EM64` PMSM（实测 `R_eff = 0.317 Ω`、`L_eff ≈ 350 µH`）与 `KTH7823`（SPI 绝对角 + 4096 CPR ABZ）。

| 路径 | 职责边界 |
| --- | --- |
| `firmware/Core/` | CubeMX 初始化、时钟/外设配置与异常中断入口 |
| `firmware/bsp/` | 功率级 PWM/ADC/COMP、SPI/ABZ 编码器、FDCAN 队列驱动与主栈统计 |
| `firmware/servo/` | 状态机、分级故障锁存、两层超时、`servo_can` 适配与 256 帧录波（仅调 `bsp/`，支持 PC 桩单测） |
| `firmware/foc/` | 纯 C 控制算法（坐标变换 / SVPWM / 死区前馈 / PI / 位置规划 / 片内扫频） |
| `common/can_proto/` | 经典 CAN 编解码与精简六态机（与 `can-motion-hub` 逐字节共用） |
| `tests/`、`tools/` | 325 项 GCC 单测、Cppcheck 静态检查、标定分析 `m3_cal.py` 与 PCAN 台架脚本 `bench_can_m5.py` |

</details>

<details>
<summary>编译、主机单测与标定复算命令（325/325 PASS，点击展开）</summary>

工具链：Keil MDK 5.38（Arm Compiler 6.19）、STM32CubeMX 6.18.1（`STM32Cube FW_G4 V1.6.3`）、MinGW GCC、Cppcheck 与 Python 3。

| 任务 | 仓库根目录命令 |
| --- | --- |
| 全量主机回归、静态检查与离线验证 | `powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_tests.ps1` |
| Keil 全量构建（0 Error / 0 Warning） | `powershell -NoProfile -ExecutionPolicy Bypass -File tools/build_keil.ps1 -Rebuild` |
| 电流环模型与图表复现（标准库） | `python tools/verify_m3_repro.py` |
| 标定工具正反例自检（NumPy） | `python tools/verify_m3_cal_scripts.py` |
| 标定分析（`bemf` / `swing` / `cogging`） | `python tools/m3_cal.py --help` |
| CAN 台架监听 | `python tools/bench_can_m5.py monitor` |

日常局部调试支持 `tests/run_tests.ps1 -List`、`-Suite <名称>` 或 `-Module foc|servo|can`（结果记为 `PARTIAL`）；修改安全联锁、共享协议或交付前请执行无参数全量回归。构建与下载分离，烧录及上电须人工核对限流电源与配对电零位。

</details>

## 测试边界与下一阶段（v2.0）

- **实测工况与边界**：位置、速度与 CAN 全项在 **24 V 裸轴空载**下测得，定位误差取自驱动器自身 KTH7823 编码器（反映闭环重复性）；摆臂法与反电动势法 Kt 间存在 `-4.47%～-6.03%` 跨方法系统差（其中 99.6 g 组 `-4.47%` 落在 ±5% 内），待独立校准表计复核三相电流采样增益后再作绝对归因；`COMP1` 硬件过流覆盖 W 相单向，软件过流覆盖三相双向；双 ADC 并行采样存在重叠窗口（ST ES0431 §2.5.11）。
- **v2.0 演进计划**：
  1. 用独立计量表复核三相电流采样链路增益，收口 Kt 跨方法误差预算；
  2. 扩展力矩域 MIT 阻抗控制、ABZ-PLL 速度观测器、I²t 热模型与大惯量带载/再生制动验证；
  3. 配合 [can-motion-hub](https://github.com/liucoder317/can-motion-hub) 在具备限能夹具后补测受控 Bus-Off 物理短接与 ≥ 1000 轮长尾压测。

## 许可证

手写代码采用 [MIT](LICENSE) 许可证；`firmware/Drivers/` 下的 ST HAL 与 CMSIS 文件保留各自原许可证。
