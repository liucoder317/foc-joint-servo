# foc-joint-servo · 单关节 FOC 伺服驱动器

在 `STM32G431CBU6` 上手写纯 C（没用 ST MCSDK）实现永磁同步电机的有感矢量控制与经典 CAN 500 kbps 运动控制。**20 kHz 电流环、1 kHz 速度/位置串级闭环、经典 CAN 500 kbps 通信及急停/拔线锁存**均已在 **24 V 裸轴**条件下完成台架实测。

配套多轴主站与跨节点联调仓库见 [can-motion-hub](https://github.com/liucoder317/can-motion-hub)（共用 `common/can_proto/` 协议代码）。

## 电流环片内扫频与核心台架实测

![电流环 14 点片内 FRA 扫频实测伯德图（-3 dB 带宽 604.2 Hz，相位裕度 83.9°）](docs/images/m3_current_bode.svg)

| 验证项目 | 已记录实测结果 | 记录 |
| --- | --- | --- |
| **电⁠流⁠频⁠响** | 14 点片内 FRA 扫频，闭环带宽 **604.2 Hz**（分段 ZOH 模型 636.0 Hz，幅值 RMSE **0.17 dB**，相位 RMSE 2.04°），反推相位裕度 **83.9°**（[CSV](docs/assets/m3_fra_50_2000hz.csv)） | [伯⁠德⁠图](docs/images/m3_current_bode.svg) |
| **电⁠流⁠阶⁠跃** | 8 点 I-V 死区前馈（[CSV](docs/assets/m3_iv_deadtime_8pts.csv)）+ 实测 R/L，+1 A 上升 **0.550 ms**，超调 **3.47%**（原 12.58%），模型 RMSE **0.0184 A**（[CSV](docs/assets/m3_step_dt022_kp115_ki996.csv)） | [阶⁠跃⁠图](docs/images/m3_step_dt_comp.svg) |
| **速⁠度⁠再⁠生** | 0→500 rpm 超调 **7.33%**（稳定 146 ms）；1000→0 rpm 母线峰值 **26.79 V**（[CSV](docs/assets/m4_speed_step_500rpm.csv)） | [波⁠形](docs/images/m4_3_speed_step_500rpm.svg) |
| **总⁠线⁠定⁠位** | CAN 500 kbps / 200 Hz，20 轮误差 **≤ 0.010 rad**（第 2 遍 **0.008 rad**），极差 **≤ 0.008 rad**，0 丢帧 | [误⁠差⁠图](docs/images/m5_pos_repeat_20cycles.svg) |
| **急⁠停⁠拔⁠线** | 超时 **54.90 ms** 进 `QUICK_STOP`、**104.67 ms** 回 `IDLE`；拔线锁存 `0x0C` 观察 2 s 未自动重启；双板高负载 30 轮急停 **max 383.7 µs** | [日⁠志](docs/test-log.md) |
| **实⁠时⁠主⁠栈** | 三环 + CAN 快环峰值 **14.06～14.51 µs**（`< 23.2 µs`）；PB9 含慢环全 ISR 884,757 拍 **max 28.00 µs**（`< 50 µs`，0 超时）；主栈 **824 / 2560 B（32.19%）** | [日⁠志](docs/test-log.md) |

## 经典 CAN 500 kbps 20 轮往返定位实测

![M5 经典 CAN 500 kbps 0 ↔ +12.566 rad 连续 20 轮往返定位实测误差](docs/images/m5_pos_repeat_20cycles.svg)

通过 PCAN-USB 以 **500 kbps / 200 Hz** 下发 `0x401` 单位置指令并接收 `0x181` 反馈，在 **24 V 裸轴**下连续执行两遍 `0 ↔ +12.566 rad`（`15 rad/s`）10 轮往返：两遍最大稳态绝对误差分别为 **0.010 rad** 与 **0.008 rad**（门限 `≤ 0.015 rad`），目标端与零端极差均 **≤ 0.008 rad**（门限 `≤ 0.010 rad`），全程滚码不连续 **0 次**。详细工况与四轮齿槽/40 Hz 振荡整定见 [docs/test-log.md](docs/test-log.md)。

## 硬件与软件分层

![foc-joint-servo 单关节 PMSM 伺服驱动架构](docs/images/foc_system_architecture.svg)

[实时架构与调度](docs/architecture.md) · [保护阈值与故障定义](docs/safety.md) · [经典 CAN 通信协议 v1](docs/can_bus_protocol_v1.md)

- **硬件配置**：`STM32G431CBU6`（170 MHz，10 KB CCMRAM）、`FD6288T`、`BSC0702LS`、三路 5 mΩ 下桥采样与片内运放、`SIT1050T` 经典 CAN（板载 `R15 = 120 Ω`）；驱动 `42EM64` PMSM（24 V / 4 A / 0.15 N·m / 4 对极，实测 `R_eff = 0.317 Ω`、`L_eff ≈ 350 µH`），`KTH7823` 同芯片 SPI 启动绝对角 + 1024 线 ABZ（4096 CPR）增量反馈。
- **分层与实时处理**：控制算法（`firmware/foc/`）与协议状态机（`common/can_proto/`）不碰单片机外设，电脑上直接跑 GCC 单测；快环核心函数和硬件故障中断迁入零等待 CCMRAM；`FDCAN1_IT0` 有界接收，发送端采用 TX Queue 为故障帧留槽，接收端用 SPSC 队列 + 独立 `0x000` 急停槽 + 单调顺序戳（`rx_order_seq`）防止急停前积压的旧使能或旧位置指令盖掉安全状态。

| 路径 | 用途 |
| --- | --- |
| `firmware/Core/` | CubeMX 初始化、时钟/外设配置与异常中断入口 |
| `firmware/bsp/` | 功率级 PWM/ADC/COMP、SPI/ABZ 编码器、FDCAN 队列驱动与主栈水位统计 |
| `firmware/servo/` | 状态机、分级故障锁存、两层超时、`servo_can` 适配与 256 帧录波（只调 `bsp/` 接口，电脑端用模拟桩单测） |
| `firmware/foc/` | 纯 C 控制算法（坐标变换 / SVPWM / 死区前馈 / PI / 位置规划 / 片内扫频，电脑端直接单测） |
| `common/can_proto/` | 经典 CAN 编解码与精简六态机（与 `can-motion-hub` 共用） |
| `tests/`、`tools/` | 138 项 GCC 电脑端单测、Cppcheck 静态检查与 PCAN 台架脚本 `bench_can_m5.py` |

## 编译与电脑端单测

工具链为 Keil MDK 5.38（Arm Compiler 6.19）、STM32CubeMX 6.18.1（`STM32Cube FW_G4 V1.6.3`）、MinGW GCC 与 Cppcheck。电脑端单测当前为 **138/138 PASS**，Keil 编译 **0 Error / 0 Warning**。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_tests.ps1
```

```powershell
python tools/verify_m3_repro.py
```

```powershell
python tools/bench_can_m5.py monitor
```

构建与下载分开，烧录与上电由人工核对 ST-Link、限流电源与配对电零位后执行；更换电机或挪动编码器后须重新标定电零位。

## 已知边界与下一阶段（v2.0）

- **已知边界**：当前位置、速度与 CAN 全项均为 **24 V 裸轴空载**实测，定位误差为驱动器自身 KTH7823 编码器读数（反映闭环重复性，不是外部光学仪器绝对精度）；带载惯量与再生制动吸能待下一阶段补测；`COMP1` 硬件过流只覆盖 W 相单向，软件过流覆盖三相双向；双 ADC 并行采样存在重叠窗口（ST ES0431 §2.5.11）。
- **下一阶段（v2.0 路线）**：
  1. 实机物理参数标定：双向匀速扫描作差法 + 反电动势法交叉验证 Kt（目标偏差 `≤ 5%`），建立误差预算表与 Flash 齿槽/摩擦前馈补偿表；
  2. 力矩域 MIT 阻抗控制 + ABZ-PLL 速度观测器 + I²t 热模型与重力补偿；
  3. 已与 [can-motion-hub](https://github.com/liucoder317/can-motion-hub) 完成 `G0B1 ↔ G431` 双板 75～80% 负载 30 轮急停延迟实测（`max 383.7 µs ≤ 1 ms`，详见 [双板实测日志](https://github.com/liucoder317/can-motion-hub/blob/main/docs/test-log.md)），下一步推进三板通电联调、100～1000 轮双轴压测与限能夹具受控 Bus-Off。

### 3D 装机与摆臂台架示意（v2.0 方案模型）

> 以下页面为**结构装机与 v2.0 力矩/阻抗台架方案示意**，用于评审硬件布局与力学标定模型，不代表 v2.0 已完成实机标定验收。

- **3D 关节与手轮装机模型**（支持裸轴 / 加装手轮切换、编码器剖视与轴向分解）：[在线打开 3D 模型](https://liucoder317.github.io/demos/foc-joint-review.html)
- **v2.0 摆臂力矩标定台架示意**（42EM64 摆臂负载与 Kt 标定力学交互示意）：[在线打开交互台架](https://liucoder317.github.io/demos/foc-swing-arm.html)

[![单关节 FOC 伺服驱动器三维装配预览](docs/images/foc_joint_review_preview.webp)](https://liucoder317.github.io/demos/foc-joint-review.html)

## 许可证

本项目手写代码采用 [MIT](LICENSE) 许可证。`firmware/Drivers/` 下的 ST HAL 和 CMSIS 文件保留各自原许可证。
