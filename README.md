# foc-joint-servo · 具身机器人单关节 FOC 伺服驱动器

面向具身机器人单关节执行器原型，在 `STM32G431CBU6` 上手写纯 C（不依赖 ST MCSDK）实现永磁同步电机有感矢量控制、经典 CAN 500 kbps 通信与分级安全保护。**20 kHz 电流环、1 kHz 速度/位置串级闭环、经典 CAN 500 kbps 定位及急停/拔线锁存**均已在 **24 V 裸轴**条件下完成台架实测。

配套多轴主站与跨节点联调仓库见 [can-motion-hub](https://github.com/liucoder317/can-motion-hub)（共用 `common/can_proto/` 协议代码）。

## 电流环片内扫频与核心台架实测

![电流环 14 点片内 FRA 扫频实测伯德图（-3 dB 带宽 604.2 Hz，相位裕度 83.9°）](docs/images/m3_current_bode.svg)

| 验证项目 | 已记录实测结果 | 记录 |
| --- | --- | --- |
| **电流频响** | 14 点片内 FRA 扫频，闭环带宽 **604.2 Hz**（分段 ZOH 模型 636.0 Hz，幅值 RMSE **0.17 dB**，相位 RMSE 2.04°），反推相位裕度 **83.9°**（[CSV](docs/assets/m3_fra_50_2000hz.csv)） | [伯德图](docs/images/m3_current_bode.svg) |
| **电流阶跃** | 8 点 I-V 死区前馈（[CSV](docs/assets/m3_iv_deadtime_8pts.csv)）+ 实测 R/L，+1 A 上升 **0.550 ms**，超调 **3.47%**（原 12.58%），模型 RMSE **0.0184 A**（[CSV](docs/assets/m3_step_dt022_kp115_ki996.csv)） | [阶跃图](docs/images/m3_step_dt_comp.svg) |
| **速度再生** | 0→500 rpm 超调 **7.33%**（稳定 146 ms）；1000→0 rpm 母线峰值 **26.79 V**（[CSV](docs/assets/m4_speed_step_500rpm.csv)） | [波形](docs/images/m4_3_speed_step_500rpm.svg) |
| **总线定位** | CAN 500 kbps / 200 Hz，20 轮误差 **≤ 0.010 rad**（第 2 遍 **0.008 rad**），极差 **≤ 0.008 rad**，0 丢帧 | [误差图](docs/images/m5_pos_repeat_20cycles.svg) |
| **急停拔线** | 超时 **54.90 ms** 进 `QUICK_STOP`、**104.67 ms** 回 `IDLE`；拔线锁存 `0x0C` 观察 2 s 不自启；三板 75～80% 负载 100 轮双轴急停 G431 **max 400.2 µs** | [日志](docs/test-log.md) · [三板](https://github.com/liucoder317/can-motion-hub/blob/main/docs/test-log.md) |
| **齿槽前馈** | `±2.0 rad/s` 整圈辨识库仑摩擦 `0.1315 A` + 256 点 1～48 阶谐波表回填 Flash；A/B 实测速度周期 RMS 降 **`71.55%`**（正）/ **`74.67%`**（反），峰峰值降 **`64.19%`** / **`61.91%`** | [日志](docs/test-log.md) |
| **Kt 双法标定** | 裸轴反电动势法 **`0.028368 N·m/A`**（36 趟，$R^2=0.9999992$）；双挂销摆臂低速作差法（12 趟 0-GAP）`0.026656～0.027101 N·m/A`（两臂均值差 **`0.22%`**，重复性 SD `0.24%～0.36%`，与 BEMF 差 **`-4.47%～-6.03%`**，待独立表计核校电流增益） | [日志](docs/test-log.md) |
| **实时主栈** | 三环 + CAN 快环峰值 **14.06～14.51 µs**（`< 23.2 µs`）；摆臂扫描 `TRGO2→CCR` **14.56～14.64 µs**、PB9 有效慢拍 **max 32.08 µs**（`< 35 µs`）；三板高负载 PB9 全 ISR **3,994,415 拍 max 28.08 µs**（0 超时）；动态主栈 **32.19%～41.88%**（`< 60%`） | [日志](docs/test-log.md) · [三板](https://github.com/liucoder317/can-motion-hub/blob/main/docs/test-log.md) |

## 经典 CAN 500 kbps 20 轮往返定位实测

![M5 经典 CAN 500 kbps 0 ↔ +12.566 rad 连续 20 轮往返定位实测误差](docs/images/m5_pos_repeat_20cycles.svg)

通过 PCAN-USB 以 **500 kbps / 200 Hz** 下发 `0x401` 单位置指令并接收 `0x181` 反馈，在 **24 V 裸轴**下连续执行两遍 `0 ↔ +12.566 rad`（`15 rad/s`）10 轮往返：两遍最大稳态绝对误差分别为 **0.010 rad** 与 **0.008 rad**（门限 `≤ 0.015 rad`），目标端与零端极差均 **≤ 0.008 rad**（门限 `≤ 0.010 rad`），全程滚码不连续 **0 次**。详细工况与四轮齿槽/40 Hz 振荡整定见 [docs/test-log.md](docs/test-log.md)。

## 架构规划与风险收敛

![foc-joint-servo 单关节 PMSM 伺服驱动架构](docs/images/foc_system_architecture.svg)

[实时架构与调度](docs/architecture.md) · [保护阈值与故障定义](docs/safety.md) · [经典 CAN 通信协议 v1](docs/can_bus_protocol_v1.md)

- **硬件与五层解耦**：`STM32G431CBU6`（170 MHz，10 KB CCMRAM）+ `FD6288T` + `BSC0702LS` + 三路 5 mΩ 下桥采样 + `SIT1050T` 经典 CAN（板载 `R15 = 120 Ω`），驱动 `42EM64`（实测 `R_eff = 0.317 Ω`、`L_eff ≈ 350 µH`）与 `KTH7823`（SPI 绝对角 + 4096 CPR ABZ）；算法（`firmware/foc/`）和协议状态机（`common/can_proto/`）不碰硬件外设，可在电脑端直接跑 GCC 单测。
- **实时与控制风险收敛**：用指令电流死区前馈消除过零负阻自激，配合实测 R/L 重算 PI 将 +1 A 超调压至 3.47%；通过 `.map` 与反汇编清理 64 位软除法与跨区跳转，核心快环与故障中断迁入零等待 CCMRAM，399 万拍全 ISR 最大 28.08 µs 零超时。
- **总线与安全风险收敛**：`FDCAN1_IT0` 有界接收，发送端采用 TX Queue 为故障帧留槽；接收端用 SPSC 队列 + 独立 `0x000` 急停槽 + 单调顺序戳（`rx_order_seq`），防止急停前积压的旧使能或旧位置指令覆盖安全锁存状态。

| 路径 | 用途 |
| --- | --- |
| `firmware/Core/` | CubeMX 初始化、时钟/外设配置与异常中断入口 |
| `firmware/bsp/` | 功率级 PWM/ADC/COMP、SPI/ABZ 编码器、FDCAN 队列驱动与主栈水位统计 |
| `firmware/servo/` | 状态机、分级故障锁存、两层超时、`servo_can` 适配与 256 帧录波（只调 `bsp/` 接口，电脑端用模拟桩单测） |
| `firmware/foc/` | 纯 C 控制算法（坐标变换 / SVPWM / 死区前馈 / PI / 位置规划 / 片内扫频，电脑端直接单测） |
| `common/can_proto/` | 经典 CAN 编解码与精简六态机（与 `can-motion-hub` 共用） |
| `tests/`、`tools/` | 325 项 GCC 电脑端单测、Cppcheck 静态检查、标定分析工具 `m3_cal.py` 与 PCAN 台架脚本 `bench_can_m5.py` |

## 编译与电脑端单测

工具链为 Keil MDK 5.38（Arm Compiler 6.19）、STM32CubeMX 6.18.1（`STM32Cube FW_G4 V1.6.3`）、MinGW GCC 与 Cppcheck。电脑端单测当前为 **325/325 PASS**，Keil 编译 **0 Error / 0 Warning**。

| 任务 | 仓库根目录下的命令 |
| --- | --- |
| 主机回归、静态检查与离线验证 | `powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_tests.ps1` |
| Keil 全量构建 | `powershell -NoProfile -ExecutionPolicy Bypass -File tools/build_keil.ps1 -Rebuild` |
| 电流环模型与图表复现（标准库） | `python tools/verify_m3_repro.py` |
| 标定正反例自检（NumPy） | `python tools/verify_m3_cal_scripts.py` |
| 标定分析（NumPy） | `python tools/m3_cal.py --help` |
| CAN 台架监听 | `python tools/bench_can_m5.py monitor` |

日常调试可在 `tests/run_tests.ps1` 后加参数：`-List` 查看分组，`-Suite test_servo_position` 只跑指定套件（多个名称用英文逗号连接），`-Module servo` 跑模块测试与对应静态检查（foc / servo / can）。只检查模块可用 `python -B tools/check_repo.py --module servo`。局部结果标记为 `PARTIAL`，分组不自动推断全部依赖。涉及安全联锁、共享协议、跨模块接口、影响范围不明或交付前，运行无参数完整主机回归；目标编译和实机验收另计。

标定工具有三个子命令：`bemf` 接收两档死区补偿下的 36 份独立测速导出，`swing` 读取摆臂配对清单，`cogging` 拟合齿槽表或用 `--compare` 比较前馈开关前后的纹波。各子命令均支持 `--help` 和 `--svg`，结果以 JSON 写到标准输出。退出码 `0` 表示分析成功，`1` 表示交叉核验或纹波指标未达标，`2` 表示参数、输入或文件读写错误。

构建与下载分开，烧录与上电由人工核对 ST-Link、限流电源与配对电零位后执行；更换电机或挪动编码器后须重新标定电零位。

## 已知边界与下一阶段（v2.0）

- **已知边界**：当前位置、速度与 CAN 全项均为 **24 V 裸轴空载**实测，定位误差为驱动器自身 KTH7823 编码器读数（反映闭环重复性，不是外部光学仪器绝对精度）；摆臂法与反电动势法 $K_t$ 间存在 `-4.47%～-6.03%` 跨方法系统差（其中 `99.6 g` 组 `-4.47%` 落在 `±5%` 内，`20.1 g` 两组 `-5.45% / -6.03%`），在独立校准表计复核相电流采样链路前暂不作绝对归因；大惯量带载与再生制动吸能待下一阶段补测；`COMP1` 硬件过流只覆盖 W 相单向，软件过流覆盖三相双向；双 ADC 并行采样存在重叠窗口（ST ES0431 §2.5.11）。
- **下一阶段（v2.0 路线，待实机验证）**：
  1. 独立表计复核三相电流采样增益，收口 $K_t$ 跨方法绝对精度误差预算；
  2. 力矩域 MIT 阻抗控制 + ABZ-PLL 速度观测器 + I²t 热模型与重力补偿；
  3. 跨节点联调方面，已与 [can-motion-hub](https://github.com/liucoder317/can-motion-hub/blob/main/docs/test-log.md) 完成 `G0B1 + G431 + F405` 三板 75～80% 负载 100 轮双轴急停实测（G431 `max 400.2 µs ≤ 1 ms`）；限能夹具受控 Bus-Off 与 `≥ 1000` 轮长尾压测列为后续深化项。

### 在线交互实验台与 3D 装机评审

> 以下页面为**控制时序原理仿真与结构装机方案示意**，用于评审 FOC/SVPWM 采样窗口与硬件装配，不替代台架实测结论。

- **FOC + SVPWM + 波峰采样时序交互实验台**（可调载波/死区/采样时刻与相电流重建）：[在线打开实验台](https://liucoder317.github.io/demos/foc-svpwm-timing-lab.html)
- **3D 关节与手轮装机模型**（支持裸轴 / 加装手轮切换、编码器剖视与轴向分解）：[在线打开 3D 模型](https://liucoder317.github.io/demos/foc-joint-review.html)

[![单关节 FOC 伺服驱动器三维装配预览](docs/images/foc_joint_review_preview.webp)](https://liucoder317.github.io/demos/foc-joint-review.html)

## 许可证

本项目手写代码采用 [MIT](LICENSE) 许可证。`firmware/Drivers/` 下的 ST HAL 和 CMSIS 文件保留各自原许可证。
