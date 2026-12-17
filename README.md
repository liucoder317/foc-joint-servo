# foc-joint-servo · 单关节 FOC 伺服驱动器

在 `STM32G431CBU6` 上用纯 C（零 MCSDK）实现永磁同步电机的有感矢量控制与经典 CAN 500 kbps 运动控制。**20 kHz 电流环、1 kHz 速度/位置串级闭环、经典 CAN 500 kbps 通信及急停/拔线安全锁存**均已在 **24 V 裸轴**条件下完成台架验收。

配套多轴主站与跨异构节点联调仓库见 [can-motion-hub](https://github.com/liucoder317/can-motion-hub)（共享 `common/can_proto/` 协议库）。

## 经典 CAN 位置闭环与速度闭环实测

![M5 经典 CAN 500 kbps 0 ↔ +12.566 rad 连续 20 轮往返定位实测误差](docs/images/m5_pos_repeat_20cycles.svg)

通过 PCAN-USB 以 **500 kbps / 200 Hz** 下发 `0x401` 单位置指令并接收 `0x181` 反馈，在 **24 V 裸轴**下连续执行两遍 `0 ↔ +12.566 rad`（`15 rad/s`）10 轮往返：两遍最大稳态绝对误差分别为 **0.010 rad** 与 **0.008 rad**（门限 `≤ 0.015 rad`），目标端与零端极差均 **≤ 0.008 rad**（门限 `≤ 0.010 rad`），全程滚码不连续 **0 次**。详细工况、四轮齿槽/极限环整定与完整日志见 [docs/test-log.md](docs/test-log.md)。

| 验证项目 | 已记录实测结果 | 适用范围与原始记录 |
| --- | --- | --- |
| **电流环频响** | 闭环带宽 **604.2 Hz**，最坏相位裕度 **83.9°** | [锁轴 d 轴 14 点片内扫频](docs/images/m3_current_bode.svg) |
| **电流阶跃与死区补偿** | 上升时间 **0.550 ms**，超调 **3.47%**（死区前馈前 12.58%） | [锁轴 +1 A 阶跃与离散模型叠图](docs/images/m3_step_dt_comp.svg) |
| **速度阶跃与再生限流** | 0 → 500 rpm 超调 **7.33%**；1000 → 0 rpm 减速母线峰值 **26.79 V** | [速度阶跃波形](docs/images/m4_3_speed_step_500rpm.svg) · [原始 CSV](docs/assets/m4_speed_step_500rpm.csv) |
| **经典 CAN 位置闭环** | 20 轮往返稳态误差 **≤ 0.010 rad**（第 2 遍 **0.008 rad**），极差 **≤ 0.008 rad** | 500 kbps / 200 Hz（`0x401` / `0x181`），[20 轮误差图](docs/images/m5_pos_repeat_20cycles.svg) |
| **急停、超时与拔线锁存** | 运动超时 **54.90 ms** 进 `QUICK_STOP`、**104.67 ms** 回 `IDLE`；拔线锁存 `0x0C`，插回 2 s 零自动重启 | `0x000` 独立原子槽 + 硬件 TX FIFO 滞留帧验收，见 [test-log.md](docs/test-log.md) |
| **实时耗时与主栈高水位** | 三环 + CAN 负载下 `TRGO2 → CCR` 峰值 **14.06～14.51 µs**（硬线 `< 23.2 µs`），超时 **0 次**；运行期主栈峰值 **824 / 2560 B（32.19%）** | 24 V 裸轴 + 双线 SWD Live Watch 实测；静态嵌套栈估算 `1400 / 2560 B (54.69%)` |

![24 V 裸轴从 0 到 500 rpm 的速度响应、电流与母线电压](docs/images/m4_3_speed_step_500rpm.svg)

## 硬件与软件分层

[实时架构与调度](docs/architecture.md) · [保护阈值与故障定义](docs/safety.md) · [经典 CAN 通信协议 v1](docs/can_bus_protocol_v1.md)

- **硬件基线**：`STM32G431CBU6`（170 MHz，10 KB CCMRAM）、`FD6288T`、`BSC0702LS`、三路 5 mΩ 下桥采样与片内运放、`SIT1050T` 经典 CAN（板载 `R15 = 120 Ω`）；驱动 `42EM64` PMSM（24 V / 4 A / 0.15 N·m / 4 对极，实测 `R_eff = 0.317 Ω`、`L_eff ≈ 350 µH`），`KTH7823` 同芯片 SPI 启动绝对角 + 1024 线 ABZ（4096 CPR）增量反馈。
- **分层解耦与硬实时**：控制算法（`firmware/foc/`）与协议状态机（`common/can_proto/`）零 HAL / 零 BSP，可在主机端用 GCC 独立单测；快环关键函数与 Break ISR 落位零等待 CCMRAM；`FDCAN1_IT0` 有界接收，采用 SPSC 队列 + 独立 `0x000` 急停槽 + 接收顺序戳（`rx_order_seq`）防止旧使能/旧位置帧跨安全事件逆序生效。

| 路径 | 用途 |
| --- | --- |
| `firmware/Core/`、`firmware/bsp/` | CubeMX 初始化、功率级 PWM/ADC/COMP、SPI/ABZ 编码器、FDCAN 驱动与主栈高水位染色 |
| `firmware/servo/` | 状态机、分级故障锁存、两层超时、`servo_can` 适配与 256 帧录波 |
| `firmware/foc/`、`common/can_proto/` | 零 HAL 纯 C 控制算法（坐标变换/SVPWM/PI/位置梯形规划）与共享 CAN 协议库 |
| `tests/`、`tools/` | 121 项 GCC 主机单测、模拟板级接口、Cppcheck 静态检查、PCAN 台架脚本 `bench_can_m5.py` |

## 离线校验与构建

工具链为 Keil MDK 5.38（Arm Compiler 6.19）、STM32CubeMX 6.18.1（`STM32Cube FW_G4 V1.6.3`）、MinGW GCC 与 Cppcheck。主机单测当前为 **121/121 PASS**，Keil 全编 **0 Error / 0 Warning**。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_tests.ps1
```

```powershell
python tools/bench_can_m5.py monitor
```

构建与下载分开，烧录与上电由人工核对 ST-Link、限流电源与配对电零位后执行；更换电机或挪动编码器后须重新标定电零位。

## 验证边界与下一阶段（v2.0）

- **已明确边界**：当前位置/速度/CAN 全项均为 **24 V 裸轴** 实测，且定位误差为驱动器自持 KTH7823 编码器读数（反映传感器意义下的闭环重复性）；含 1 kHz 慢环同拍的 `PB9` 逻辑分析仪最大脉宽及带载制动吸能待下一阶段补测；`COMP1` 硬件过流覆盖 W 相单向，软件覆盖三相双向；双 ADC 并行采样存在重叠窗口（ST ES0431 §2.5.11）。
- **下一阶段（v2.0 升级路线）**：
  1. 实机物理参数标定：双向匀速扫描作差法 + 反电动势法独立交叉验证 $K_t$（目标偏差 `≤ 5%`），构建误差预算表与 Flash 齿槽/摩擦前馈补偿表；
  2. 20 kHz MIT 力矩域阻抗控制（`0x201` v1.1）+ 200 Hz 带宽 ABZ-PLL 速度观测器 + $I^2 t$ 热模型与重力补偿柔顺交互；
  3. 与 [can-motion-hub](https://github.com/liucoder317/can-motion-hub) 组成三板 CAN 总线，完成 70～80% 真实负载下 `N ≥ 1000` 次急停延迟分布（目标 `≤ 1 ms`）与物理故障注入矩阵。

## 许可证

本项目手写代码采用 [MIT](LICENSE) 许可证。`firmware/Drivers/` 下的 ST HAL 和 CMSIS 文件保留各自原许可证。
