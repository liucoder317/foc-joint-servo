# foc-joint-servo · 具身机器人单关节 FOC 伺服驱动器

[![Host CI](https://github.com/liucoder317/foc-joint-servo/actions/workflows/ci.yml/badge.svg)](https://github.com/liucoder317/foc-joint-servo/actions/workflows/ci.yml)

> [!IMPORTANT]
> **产品定位**：面向具身机器人单关节执行器原型，脱离 ST MCSDK 在 `STM32G431` 上从零手写可移植 **`有感三环 FOC`** 固件（20 kHz 裸机电流环 / 1 kHz 速度与位置环 / Classic CAN 500 kbps），打通零 HAL 分层、参数辨识建模、齿槽抑振、功率保护与 PC 端自动化测试。
>
> 🔗 **配套多轴主站**：[can-motion-hub](https://github.com/liucoder317/can-motion-hub)（共用 `common/can_proto/`） · **在线交互**：[FOC 时序实验台](https://liucoder317.github.io/demos/foc-svpwm-timing-lab.html) · [3D 装机评审](https://liucoder317.github.io/demos/foc-joint-review.html) · **原始取证**：[完整台架日志](docs/test-log.md)

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/images/foc_kpi_v2_dark.svg">
    <img alt="foc-joint-servo 核心台架实测指标" src="docs/images/foc_kpi_v2_light.svg" width="100%">
  </picture>
</p>

![电流环 14 点片内 FRA 扫频实测伯德图（-3 dB 带宽 604.2 Hz，相位裕度 83.9°）](docs/images/m3_current_bode.svg)

---

## 核心工程能力与方案决策

### 1. 零 HAL 五层解耦与 20 kHz 裸机快环实时优化

<img src="docs/images/badge-arch.svg" alt="架构规划" height="19" valign="middle"> 刻意将 `20 kHz 电流环` 留在**裸机快环中断**（避免 RTOS 上下文切换抖动），同时把 `FOC 算法（Clarke / Park / SVPWM）`、`故障保护状态机` 与 `CAN 协议编解码` 抽离为**零 HAL 纯 C 核心**，所有硬件访问收口于 `firmware/bsp/`，兼顾硬实时性能与跨板可移植性。

<img src="docs/images/badge-risk.svg" alt="风险收敛" height="19" valign="middle"> 接入速度环后快环耗时一度逼近预算上限；通过 `.map` 链接映射与反汇编定位到 64 位软件除法与标准库三角函数的 Flash 跨区跳转开销，改为多项式同算正余弦并将快环热路径及故障中断迁入零等待 **`CCMRAM`**。

<img src="docs/images/badge-res.svg" alt="量化验收" height="19" valign="middle"> 24 V 裸轴 CAN 200 Hz 运行下写 PWM 峰值压至 **14.51 µs**（距 23.2 µs 硬件时限留出 **8.69 µs** 余量）；逻辑分析仪连续实采近 **400 万拍**，含 1 kHz 慢环的**完整控制中断峰值仅 28.08 / 50 µs（0 超时）**，动态主栈峰值 **≤ 41.88%**。

---

### 2. 电机参数辨识、死区前馈补偿与齿槽谐波抑振

<img src="docs/images/badge-arch.svg" alt="架构规划" height="19" valign="middle"> 拒绝按手册标称值盲调 PI，建立 **`R/L/死区参数辨识` → `离散频域建模` → `片内 FRA 扫频验证` → `齿槽/摩擦前馈`** 的量化整定闭环，并配套独立 Python 复算脚本自动校核模型与实测一致性。

<img src="docs/images/badge-risk.svg" alt="风险收敛" height="19" valign="middle"> 排查并消除初版“按实测电流判向做死区补偿”在过零区引入负阻导致的零点自激，改为 **`指令电流死区前馈`** + **`电压圆抗积分饱和`**，按实测等效电阻/电感重整定 PI；针对低速脉动，整圈辨识库仑摩擦与 256 点 1～48 阶齿槽谐波表回填 Flash 做在线前馈抵消。

<img src="docs/images/badge-res.svg" alt="量化验收" height="19" valign="middle"> 24 V 锁轴 +1 A 阶跃**超调由 12.58% 降至 3.47%**（上升 **0.550 ms**，模型 RMSE 0.0184 A）；14 点片内扫频实测 **`-3 dB` 带宽 604.2 Hz**、相位裕度 **83.9°**（与分段 ZOH 离散模型幅值 RMSE **0.17 dB**）；低速 A/B 实测**速度周期 RMS 下降 71.55%（正）/ 74.67%（反）**；完成反电动势法（**0.028368 N·m/A**，R² = 0.9999992）与固定双挂销摆臂作差法双法 Kt 标定。

<table>
<tr>
<td width="50%" align="center"><img src="docs/images/m3_cogging_ab_pos.svg" alt="256 点齿槽与库仑摩擦前馈低速 A/B 抑振对比（速度周期 RMS 降 71.55% / 74.67%）" width="100%"><br><sub>256 点齿槽/摩擦前馈 A/B 抑振（速度周期 RMS 降 71.55% / 74.67%）</sub></td>
<td width="50%" align="center"><img src="docs/images/m3_kt_swing_fit.svg" alt="固定双挂销摆臂作差法 12 趟 0-GAP Kt 拟合曲线" width="100%"><br><sub>双挂销摆臂作差法 Kt 拟合（12 趟 0-GAP，两臂差 0.22%）</sub></td>
</tr>
</table>

---

### 3. 互补 PWM 波峰同步采样与功率级分级保护

<img src="docs/images/badge-arch.svg" alt="架构规划" height="19" valign="middle"> 配置 **`20 kHz 中心对齐互补 PWM`** 与 **`波峰双 ADC 注入同步采样`**，触发源独立于输出使能门控，确保故障封波后仍能持续监测母线电压与相电流，彻底消除封波态观测盲区。

<img src="docs/images/badge-risk.svg" alt="风险收敛" height="19" valign="middle"> 真机定位并修复 170 MHz 高主频下写寄存器同步延迟导致的开波误报及启动竞态；通过调优硬件比较器数字滤波窗口抑制 24 V 开波开关毛刺，构建“硬件比较器瞬时封波 + 软件三相双向过流 + 母线过欠压锁存”三级防线。

<img src="docs/images/badge-res.svg" alt="量化验收" height="19" valign="middle"> 逻辑分析仪与台架故障注入验证 **MCU 侧 500 ns 死区**、**W 相硬件过流瞬时封波**、**三相软件过流**与 **18～32 V 母线过欠压锁存**，异常触发后首故障保留且断波态绝不误自启。

![24 MHz 逻辑分析仪实测 6 路中心对齐互补 PWM、500 ns 死区与波峰 ADC 触发对齐](docs/images/m1_pwm_6ch_adc_sync.png)

---

### 4. 单芯片磁编三环控制与 Classic CAN 急停安全

<img src="docs/images/badge-arch.svg" alt="架构规划" height="19" valign="middle"> 单颗磁编码器兼顾 **`SPI 上电绝对角`** 与 **`ABZ 硬件四倍频实时反馈`**，构建 1 kHz 速度/位置外环；通信侧采用 **`Classic CAN 500 kbps`**，以硬件发送队列为故障帧预留通道，接收端设独立 `0x000` 急停槽与单调顺序戳。

<img src="docs/images/badge-risk.svg" alt="风险收敛" height="19" valign="middle"> 解决高刚度位置环两端 40 Hz 振荡并加入 27/26 V 滞回母线再生限流；接收端按顺序戳丢弃急停前积压的旧使能与旧目标帧，阻断物理拔线重连或并发场景下的误启动风险。

<img src="docs/images/badge-res.svg" alt="量化验收" height="19" valign="middle"> 24 V 裸轴速度阶跃**超调 7.33%**（稳定 **146 ms**，减速母线峰值 **26.79 V**）；CAN 200 Hz 连续 20 轮往返**自持编码器最大误差 ≤ 0.010 rad**（极差 ≤ 0.008 rad，**0 丢帧**）；拔线精准锁存且重连 2 s 不自启，三板高负载 100 轮急停 **max 400.2 µs**。

![M5 经典 CAN 500 kbps 0 ↔ +12.566 rad 连续 20 轮往返定位实测误差](docs/images/m5_pos_repeat_20cycles.svg)

---

### 5. PC 端 Mock 单元测试、静态分析与离线复算门禁

<img src="docs/images/badge-arch.svg" alt="架构规划" height="19" valign="middle"> 依托零 HAL 分层在电脑端搭建 **`GCC Mock 单元测试`**、**`Cppcheck 静态分析`**、架构分层/CubeMX 保护区检查与 **`Python 算法复算/标定脚本`**，把逻辑缺陷前置到上板前拦截。

<img src="docs/images/badge-res.svg" alt="量化验收" height="19" valign="middle"> 主机端 **325/325 项单测全绿**、**Cppcheck 零告警**、**Keil AC6 0 Error / 0 Warning**；I-V 辨识、阶跃、频响与标定正反例离线自检全通过。

---

## 台架实测总览表

| 验证维度 | 核心实测结果 | 测试工况与口径 | 证据 |
| --- | --- | --- | --- |
| 电流环频响 | 带宽 **604.2 Hz** · 相位裕度 **83.9°** | 24 V 锁轴 14 点片内扫频，分段 ZOH 模型幅值 RMSE 0.17 dB | [伯德图](docs/images/m3_current_bode.svg) · [CSV](docs/assets/m3_fra_50_2000hz.csv) |
| 电流阶跃 | 超调 **3.47%**（原 12.58%）· 上升 **0.550 ms** | +1 A 阶跃，指令死区前馈 + 实测 R/L 整定，模型 RMSE 0.0184 A | [阶跃图](docs/images/m3_step_dt_comp.svg) · [CSV](docs/assets/m3_step_dt022_kp115_ki996.csv) |
| 齿槽与摩擦前馈 | 速度周期 RMS 降 **71.55% / 74.67%** | ±2.0 rad/s 整圈辨识 256 点谐波表回填 Flash，峰峰值降 64.19% / 61.91% | [A/B 抑振图](docs/images/m3_cogging_ab_pos.svg) · [日志](docs/test-log.md) |
| Kt 双法标定 | BEMF **0.028368 N·m/A**（R² = 0.9999992） | 36 趟反电动势法；摆臂作差法 0.026656～0.027101（跨法差 -4.47%～-6.03%） | [BEMF 图](docs/images/m3_kt_bemf_fit.svg) · [摆臂拟合图](docs/images/m3_kt_swing_fit.svg) |
| 速度与再生 | 0→500 rpm 超调 **7.33%** · 稳定 **146 ms** | 24 V 裸轴空载；1000→0 rpm 减速母线峰值 26.79 V | [波形](docs/images/m4_3_speed_step_500rpm.svg) · [CSV](docs/assets/m4_speed_step_500rpm.csv) |
| CAN 位置闭环 | 20 轮误差 **≤ 0.010 rad** · 极差 **≤ 0.008 rad** | CAN 500 kbps / 200 Hz，24 V 裸轴自持编码器，0 丢帧 | [误差图](docs/images/m5_pos_repeat_20cycles.svg) |
| 急停与实时预算 | 急停 **max 400.2 µs** · 全 ISR **max 28.08 µs** | 三板 75～80% 负载 100 轮 / 399 万拍 0 超时；快环 ≤ 14.51 µs；主栈 ≤ 41.88% | [日志](docs/test-log.md) · [三板](https://github.com/liucoder317/can-motion-hub/blob/main/docs/test-log.md) |

---

## 系统架构与在线交互评审

![foc-joint-servo 单关节 PMSM 伺服驱动架构](docs/images/foc_system_architecture.svg)

[实时架构与调度](docs/architecture.md) · [保护阈值与故障定义](docs/safety.md) · [经典 CAN 通信协议 v1](docs/can_bus_protocol_v1.md) · [完整台架日志](docs/test-log.md)

> [!TIP]
> **在线交互评审页**（控制时序仿真与 3D 结构装机方案示意，不替代台架实测结论）：
> - [FOC + SVPWM + 波峰采样时序实验台](https://liucoder317.github.io/demos/foc-svpwm-timing-lab.html)（可调载波、死区、采样时刻与相电流重建）
> - [3D 关节与手轮装机模型](https://liucoder317.github.io/demos/foc-joint-review.html)（支持裸轴/手轮切换、编码器剖视与轴向分解）

[![单关节 FOC 伺服驱动器三维装配预览](docs/images/foc_joint_review_preview.webp)](https://liucoder317.github.io/demos/foc-joint-review.html)

---

## 硬件配置、目录结构与本地复现

<details>
<summary>硬件平台与五层代码目录（点击展开）</summary>

- **功率级与传感**：`STM32G431CBU6`（170 MHz，10 KB CCMRAM）+ `FD6288T` + `BSC0702LS` + 三路 5 mΩ 下桥采样 + `SIT1050T` 经典 CAN，驱动 `42EM64` PMSM（实测 `R_eff = 0.317 Ω`、`L_eff ≈ 350 µH`）与 `KTH7823`（SPI 绝对角 + 4096 CPR ABZ）。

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

日常局部调试支持 `-List`、`-Suite <名称>` 或 `-Module foc|servo|can`（结果标 `PARTIAL`）；涉及安全联锁、共享协议或交付前请执行无参数全量回归。构建与下载分离，烧录及上电由人工核对限流电源与电零位。

</details>

## 测试口径边界与 v2.0 演进

> [!NOTE]
> - **实测口径**：运动与 CAN 闭环全项在 **24 V 裸轴空载**下完成，定位误差取自驱动器自持 KTH7823 编码器读数；摆臂法与反电动势法 Kt 间存在 `-4.47%～-6.03%` 跨法系统差（99.6 g 组 `-4.47%` 在 ±5% 内），待独立校准表计复核三相电流采样增益后再作归因；硬件过流覆盖 W 相单向，软件过流覆盖三相双向；双 ADC 并行采样存在重叠窗口（ST ES0431 §2.5.11）。
> - **v2.0 演进路线**：① 独立计量表复核相电流采样增益并收口 Kt 误差预算；② 扩展力矩域 MIT 阻抗控制、ABZ-PLL 速度观测器、I²t 热模型与大惯量带载/再生制动验证；③ 具备限能夹具后联合 [can-motion-hub](https://github.com/liucoder317/can-motion-hub) 补测受控 Bus-Off 物理短接与 ≥ 1000 轮长尾压测。

## 许可证

手写代码采用 [MIT](LICENSE) 许可证；`firmware/Drivers/` 下的 ST HAL 与 CMSIS 文件保留各自原许可证。
