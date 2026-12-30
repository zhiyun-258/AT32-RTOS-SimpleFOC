# AT32-RTOS-SimpleFOC

**AT32F426CBT7 · FreeRTOS · 自研有感 FOC｜三相 PMSM / BLDC 单轴低压关节伺服驱动板**

![MCU](https://img.shields.io/badge/MCU-AT32F426CBT7-1D448F?style=flat-square)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS%2010.4.3-16A34A?style=flat-square)
![FOC](https://img.shields.io/badge/FOC-Current%20%C2%B7%20Velocity%20%C2%B7%20Position%20%C2%B7%20I--F-7C3AED?style=flat-square)
![PCB](https://img.shields.io/badge/PCB-4--Layer-E11D48?style=flat-square)
![EDA](https://img.shields.io/badge/EDA-JLCEDA-EAB308?style=flat-square)
![Stage](https://img.shields.io/badge/Stage-Sample%20Validated%20%2F%20Tuning-0EA5E9?style=flat-square)

<p align="center">
  <img src="4.Docs/1.Images/img4.png" alt="AT32-RTOS-SimpleFOC 圆形四层驱动板与配套无刷电机样机" width="86%">
</p>

面向 **4310 级扁平无刷电机**的一体化驱动开发板。项目从 **4 层圆形 PCB、电源与三相集成驱动、双相在线电流采样、板载磁编码器**，一直做到 **AT32 外设初始化、FreeRTOS 任务框架、有感 FOC 电流/速度/位置闭环、参数辨识与串口调试协议**，可用于电机控制学习、算法验证与中小功率无刷驱动二次开发。

> **当前阶段：硬件样板已验证，固件完成底层与基础闭环联调，处于样板验证和工程优化阶段。**
>
> 已产出可制造的 Gerber / BOM / 贴片坐标与实物样机；固件已跑通 PWM、ADC、串口遥测和 FOC 控制链路。**新增 SPI1/MT6701 SSI 编码器驱动已编译通过、待上电实机验证。** 量化波形、保护状态机与 CAN 应用层按文末 Roadmap 推进。

> **命名说明：**仓库名沿用 `AT32-RTOS-SimpleFOC`。当前 Keil 工程**没有链接上游 SimpleFOC 库**；FOC 核心位于 `Motor/`，是对 Clarke/Park、SVPWM、PID 与参数辨识的工程内实现。`sugan/` 是未参与当前构建的第三方 FOC 参考库，版权与许可信息见 [third_party/NOTICE.md](third_party/NOTICE.md)。

---

## 1. 核心亮点

- **完整可制造的 4 层硬件。** 不是只停留在原理图：Gerber 含 Top / Inner1 / Inner2 / Bottom 四层、阻焊、钢网、丝印、外形与钻孔文件，配套 BOM 与 Pick-and-Place 坐标，可走标准打样/SMT 流程。
- **高集成度驱动链路。** 输入经 `AO4485` 防反接后送入 `DRV8313PWPR` 集成三相半桥驱动；`TPS54302` 产生 5 V，`XC6210B332MR` 再产生 3.3 V，母线配 6×22 µF/35 V 电容与多级去耦。
- **双相在线电流采样。** `R15/R16 = 0.01 Ω` 分流电阻位于相线，两只 `INA240A2PWR`（增强 PWM 抑制、双向电流检测）分别采样 U/V 相，第三相由 `Ic = −(Ia + Ib)` 重构。
- **板载磁编码器直接闭环。** `MT6701CT-STD-R` 的 `MODE` 上拉为高，按 SSI（只读、SPI 兼容）模式接线：`CSN→PA15`、`CLK→PB3`、`DO→PB4`。新增 `SPI1` 模式下 2、5.625 MHz 的 24-bit 读取，校验 6-bit CRC，解析 14-bit 绝对角度与 4-bit 磁状态；固件保留上电零偏对齐与 `ServoPLL` 转速估计。
- **真实时分层，而不是“RTOS 跑个闪灯”。** 20 kHz FOC 电流环由定时器触发 ADC 后在 `ADC1_CMP_IRQHandler` 内执行；速度环 1 kHz、位置环 100 Hz 在控制路径中分频；FreeRTOS 负责串口命令、VOFA 遥测、按键、看门狗等异步服务。
- **工程化调试能力。** 二进制串口命令表支持模式切换、目标给定、开环 I/F 与电机参数辨识；ADC ISR 用 PA4 输出调试脉冲，便于示波器量测执行时间；USART1 使用 DMA + 队列收发，当前配置为 2 Mbaud，可用于上传 VOFA JustFloat 波形。

---

## 2. 系统方案

### 2.1 硬件框图

<p align="center">
  <img src="4.Docs/2.Architecture/hardware-architecture.svg" alt="AT32F426CBT7 单轴关节伺服驱动板硬件架构图：功率树、控制核心、DRV8313 功率级、双相电流与 MT6701 SSI 位置反馈" width="100%">
</p>

<p align="center"><sub>图 2-1　硬件架构：+12 V 功率树 → DRV8313 三相功率级 → 4310 电机；U/V 双相在线采样与 MT6701 SSI 位置反馈回到 AT32。矢量原图：<a href="4.Docs/2.Architecture/hardware-architecture.svg">SVG</a>　/　<a href="4.Docs/2.Architecture/hardware-architecture.png">PNG</a></sub></p>

> 上图为硬件网络与信号流；当前固件读取的 ADC 通道与 INA240 换算系数有一个需要冻结的软硬件对账项，见 [§8 Roadmap](#8-roadmap-与工程化待办)。

### 2.2 软件执行路径

<p align="center">
  <img src="4.Docs/2.Architecture/software-architecture.svg" alt="AT32-RTOS-SimpleFOC 软件执行路径架构图：ADC 中断内 FOC 电流环、外环分频与 ServoPLL；FreeRTOS 命令、遥测、守护任务和跨域数据流" width="100%">
</p>

<p align="center"><sub>图 2-2　软件执行模型：深色区域为硬件中断域，浅色区域为 FreeRTOS 服务域；橙色表示跨域共享量或任务通知。矢量原图：<a href="4.Docs/2.Architecture/software-architecture.svg">SVG</a>　/　<a href="4.Docs/2.Architecture/software-architecture.png">PNG</a></sub></p>

**分层取舍：** 高频、强周期的 FOC 计算留在 ADC 中断，不让 RTOS 调度延迟进入电流环；较慢的串口解析、波形上传、按键与看门狗交给任务。相比“把 FOC 放进一个高优先级任务”，这种划分更直接地保证 50 µs 控制节拍；代价是 ISR 较重，需通过 PA4 脉冲与任务统计持续量测。

### 2.3 关键运行参数（当前源码默认值）

| 项目 | 当前设置 | 源码入口 |
| --- | --- | --- |
| 系统时钟 | 180 MHz，HICK → PLL ×45；AHB/APB1/APB2 = 180 MHz | `project/src/at32f422_426_wk_config.c` |
| PWM | TMR1 中心对齐，周期寄存器 4500，180 MHz/(2×4500) = **20 kHz** | `wk_tmr.c`、`Motor.c` |
| 电流环 | **20 kHz**，PID 周期 `Ts = 50 µs` | `Motor.c`、`my_adc.c` |
| 速度环 | **1 kHz**（20 个电流环周期执行一次） | `Motor.c` |
| 位置环 | **100 Hz**（200 个电流环周期执行一次） | `Motor.c` |
| FreeRTOS | Kernel V10.4.3；`configTICK_RATE_HZ = 1000`；16 个优先级；堆 8192 B | `FreeRTOSConfig.h` |
| 编码器 | MT6701 装在电机轴端；SSI over SPI1（CPOL=1/CPHA=0，5.625 MHz）；14-bit 角度，24-bit 帧，CRC-6 | `my_mt6701.c`、`my_spi.c`、`wk_spi.c` |
| 速度环输出 / 电流给定限幅 | `MAX_PHASE_CURRENT = 1.0 A`；速度指令限幅 `±30 rad/s` | `Motor.c` |
| 母线电压 | 固件常量 `Vdc = 12 V`；当前样机按 12 V 母线记录 | `Motor.c` |
| USART1 | **2,000,000 bps，8N1**，RX/TX DMA，空闲中断收帧 | `wk_usart.c` |
| 调试脉冲 | `ADC1_CMP_IRQHandler` 进入置高 PA4、退出置低，用于测 ISR 时长 | `at32f422_426_int.c` |

> USART1 波特率以当前源码为准；固件子目录中的早期 README 写的是 115200，已过时。

---

## 3. 硬件设计

| 4 层 PCB 预览 | 原理图总览 |
| :---: | :---: |
| ![四层 PCB 渲染](4.Docs/1.Images/img1.png) | ![模块化原理图](4.Docs/1.Images/img2.png) |

### 3.1 模块与关键器件

| 模块 | 关键器件 / 参数 | 设计作用 |
| --- | --- | --- |
| 主控 | `AT32F426CBT7`，Cortex-M4F，LQFP-48，8 MHz 晶振 | 20 kHz FOC、编码器、通信与任务调度；工作主频配置 180 MHz |
| 功率输入 | `XT30PW(2+2)-M.G.B`；+12 V 标称；6×22 µF/35 V 输入电容 + 多颗 22 µF/10 µF/100 nF 去耦 | 电池/限流电源输入，XT30 同时走 CAN 线；输入允许范围 `【待补充】` |
| 防反接 | P 沟道 `AO4485` + `BZT52C12` | 输入极性保护与门极钳位 |
| 辅助电源 | `TPS54302DDCR` 同步降压 → 5 V；`XC6210B332MR` LDO → 3.3 V | 驱动/CAN 5 V 与 MCU/编码器 3.3 V 供电 |
| 三相驱动 | `DRV8313PWPR`，3 路 PWM 输入，集成三个半桥与 N-MOSFET | 功率级核心；峰值/持续电流取决于芯片能力与板级散热，实际板载能力 `【待实测】` |
| 相电流采样 | `R15/R16 = 10 mΩ`（1206）+ `INA240A2PWR` ×2 + 输出 RC 滤波 | 在线采 U/V 两相；第三相通过基尔霍夫电流定律重构 |
| 母线监测 | `R18 = 100 kΩ`、`R19 = 10 kΩ` 分压至 `ADC1_IN3`，`C35 = 100 nF` | 硬件分压已设计；当前固件尚未读取，使用 `Vdc=12` 常量 |
| 位置反馈 | `MT6701CT-STD-R`，3.3 V 供电；`MODE` 接高电平选择 SSI，`Z/CSN→PA15`、`B/CLK→PB3`、`A/DO→PB4` | 与电机同轴径向磁铁构成闭环；上电自动求角度零偏；第三脚 `OUT` 与 `PUSH` 悬空 |
| CAN | `TJA1050T-JSM` + `R17 = 120 Ω` 终端 + C24/C25 30 pF 滤波 | CAN 物理层；CAN1 已初始化，应用层协议待实现 |
| 调试/升级 | 4-pin SWD/AT-Link 接口（ESD 保护）；USART1；BOOT、RESET、USR 按键 | 下载调试、2 Mbaud 串口控制与 VOFA 波形 |
| 状态指示 | LED（PA7 用户 LED，另有电源/状态灯） | 固件心跳、电源与调试指示 |
| PCB | 嘉立创 EDA，圆形四层板，Top/Inner1/Inner2/Bottom | 一体化安装；板径、板厚、铜厚与叠层参数 `【待补充】` |

> 当前功率级为 `DRV8313` 集成半桥方案，无需外置六管和独立自举二极管；若后续做更大功率版本，再考虑 `DRV8302 + 外置大功率 MOSFET` 的分立方案。

### 3.2 生产文件与复现资料

| 文件 | 内容 |
| --- | --- |
| [ProPrj_4310无刷电机驱动板_2026-12-30.epro](1.Hardware/AT32-RTOS-SimpleFOC-Lite/ProPrj_4310无刷电机驱动板_2026-12-30.epro) | 嘉立创 EDA 可编辑工程（原理图、PCB、符号、封装、铺铜等）；可直接导入嘉立创 EDA 修改设计 |
| [Gerber_PCB1_2026-12-30.zip](1.Hardware/AT32-RTOS-SimpleFOC-Lite/Gerber_PCB1_2026-12-30.zip) | 四层 Gerber、阻焊/钢网/丝印、板框、钻孔、飞针测试 JSON |
| [BOM_Board1_PCB1_2026-12-30.xlsx](1.Hardware/AT32-RTOS-SimpleFOC-Lite/BOM_Board1_PCB1_2026-12-30.xlsx) | 50 项物料，含位号、封装、型号、制造商、LCSC 料号 |
| [PickAndPlace_PCB1_2026_12_30.xlsx](1.Hardware/AT32-RTOS-SimpleFOC-Lite/PickAndPlace_PCB1_2026_12_30.xlsx) | 贴片坐标、层、旋转角、封装 |
| [4.Docs/1.Images](4.Docs/1.Images) | PCB 渲染、原理图总览、WorkBench 配置、样机和测试照片 |
| [4.Docs/2.Architecture](4.Docs/2.Architecture) | 硬件架构图、软件执行路径图；同时提供 SVG 矢量图与 2× PNG |

- Gerber 内层文件 `Gerber_InnerLayer1.G1` / `Gerber_InnerLayer2.G2` 可确认四层结构；`FlyingProbeTesting.json` 可用于飞针测试。
- 嘉立创 EDA 源工程 `.epro` 已随仓库提供，可用于改板、重铺铜和重新导出生产文件；其他仍待补充的工程文件为可检索的原理图 PDF、板框尺寸/孔位/叠层说明、接线图与 DRC/DFM 报告。

### 3.3 硬件设计关注点

1. **双相在线采样，节省第三路成本。** U、V 两路各用一只 INA240A2 和 0.01 Ω 分流器，W 相不需要额外放大器；需注意重构相的延迟与两路采样同步性。
2. **高共模 PWM 环境下的电流检测。** INA240A2 的 −4 V～80 V 共模范围与增强 PWM 抑制能力，适合在线分流；最终精度仍要靠已知电流/示波器进行比例与零偏标定。
3. **功率与模拟域就近处理。** 12 V 母线电容与驱动紧邻，PWM 回路短；电流运放输出、母线分压和 ADC 走线单独布置。当前硬件为**非隔离低压板**，没有隔离电源/信号隔离器，不应宣传为隔离采样。
4. **单板集成度优先。** 电源变换、防反接、驱动、电流采样、编码器、CAN、SWD 与 UART 都在同一块圆形板上；适合 4310 电机后端安装与教学/评估，量产板级温升、EMC 与保护仍需测试。

---

## 4. 固件设计

### 4.1 软件模块清单

| 模块 / 路径 | 职责 | 当前构建 |
| --- | --- | --- |
| `project/src/main.c` | 时钟/外设/RTOS 初始化顺序；上电电机对齐；启动调度器 | 已编译 |
| `project/src/at32f422_426_int.c` | ADC / TMR4 / USART / DMA 等中断入口；FOC 调试脉冲 | 已编译 |
| `project/src/wk_*.c`、`BSP/Src/my_*.c` | AT32 WorkBench 生成初始化 + 应用外设驱动 | 已编译 |
| `BSP/Src/my_adc.c` | 两相 ADC 读取、上电 1000 样本零偏、电流换算、5 点滑动平均、20 kHz FOC 调用、VOFA 通知 | 已编译 |
| `BSP/Src/my_spi.c` | SPI1 阻塞收发封装、TDBE/RDBF/BF 状态等待与有界超时 | 新增，已编译通过 |
| `project/src/wk_spi.c` | WorkBench 风格 SPI1 初始化：主机、8-bit、MSB、软件 CS、模式 2、5.625 MHz | 已恢复并改写，已编译通过 |
| `BSP/Src/my_mt6701.c` | MT6701 SSI 24-bit 读取、CRC-6、状态/错误计数、14-bit 角度与零偏、RPM 兼容接口 | 新增，已编译通过、待实机验证 |
| `Motor/Src/FOC.c` | Clarke/Park、逆变换、SVPWM、dq 前馈解耦与统一电压矢量限幅 | 已编译 |
| `Motor/Src/Motor.c` | 电机初始化、角度对齐、三环调度、模式分发、PID 初始化、开环 I/F | 已编译 |
| `Motor/Src/pid.c` | 位置式/增量式 PID、输出/积分限幅、抗积分饱和、微分滤波 | 已编译 |
| `Motor/Src/motor_identify.c` | Rs、Ld/Lq、永磁磁链 ψf 自动辨识（阻塞 2～4 s） | 已编译 |
| `Motor/Src/vofa.c` | 9 个 float 的 JustFloat 帧，上传电流/速度/位置等观测 | 已编译 |
| `BSP/Src/my_usart.c` | USART1 DMA + 空闲中断、收发队列、`AA 55` 二进制协议解析 | 已编译 |
| `freertos/Src/motor_app.c` | 电机命令队列、模式/给定/辨识任务、VOFA 任务 | 已编译 |
| `project/src/freertos_app.c` | 任务创建、按键/LED、队列、任务通知 | 已编译 |
| `sugan/` | 第三方 FOC 参考库（LADRC、PLL、保护状态机等） | **未参与当前 Keil 构建**；仅参考，不把它算作本工程已实现能力 |

### 4.2 FOC 算法链路

- **实时主链：** ADC 采样 → Clarke/Park → `Id/Iq` 双电流 PI → dq 前馈解耦/统一电压矢量限幅 → 逆 Park → SVPWM → TMR1 比较值。
- **位置反馈链：** `GPIOA PA15` 拉低片选 → `SPI1` 发送 0xFF×3 读取 24-bit → `D[13:0]`、`Mg[3:0]`、`CRC[5:0]` → CRC-6 通过后更新 14-bit 原始角 → 减零偏换算为机械角。
- **电流调理：** ADC 任务启动后先累计 1000 个样本求零偏，再进入 FOC 闭环；之后用 5 点滑动平均抑制采样噪声。ADC 为 12-bit、右对齐、采样时间 7.5 周期。
- **dq 前馈：** `dq_feedforward_limit()` 加入交叉耦合与反电动势项，系数 `ff_gain = 1.0`；按 `0.95·Vdc/√3` 预留 5% 线性调制裕量并对 `vd/vq` 统一限幅。
- **速度观测：** `ServoPLL` 以 1 kHz 调用，自然频率 80 Hz、阻尼 0.707，对编码器角度求速度；`TMR4` 中断负责更新。
- **控制模式：** `MOTOR_MODE_TORQUE`（Iq 给定）、`MOTOR_MODE_VELOCITY`（速度+电流）、`MOTOR_MODE_POSITION`（位置+速度+电流）、`MOTOR_MODE_OPEN`（I/F 开环电角度斜坡 + 电流环）。
- **编码器健壮性：** `mt6701_update()` 只接受 CRC 正确的帧；SPI 超时与 CRC 错误分别累计在 `mt6701_diagnostics_t`。上电 `mt6701_init()` 连续尝试 5 帧仍无有效数据时，不进入 `motor_init()`，PA7 LED 以约 100 ms 翻转提示检查编码器。
- **状态机预留：** `Motor_State_t` 定义了 IDLE/ALIGN/READY/RUN/FAULT，但当前控制仍以 `enabled` 与模式分发为主，完整故障状态机仍属 Roadmap。

### 4.3 控制环默认参数

| 控制环 | 执行频率 | Kp | Ki | 输出 / 积分限幅 | 说明 |
| --- | ---: | ---: | ---: | --- | --- |
| d 轴电流 | 20 kHz | 5.0 | 7600 | ±0.5·Vdc（±6 V） | `PID_POSITION`，`Ts=50 µs` |
| q 轴电流 | 20 kHz | 5.0 | 7600 | ±0.5·Vdc（±6 V） | 同上；前馈后统一限幅更严格 |
| 速度环 | 1 kHz | 0.020 | 0.1 | ±1.0 A | 输出为 `Iq_ref`；零极点对消按 L/R 估算 |
| 位置环 | 100 Hz | 12.0 | 0.0 | ±30 rad/s | 输出为速度给定；属于基础 P 控制 |

> 这些是当前代码默认值，不是跨电机通用的“最佳参数”。更换电机、母线或采样增益后必须重新整定；PWM 死区/互补初始化中仍保留部分历史代码，实际功率级为 `DRV8313` 三路 PWM 输入，需在下一轮清理。

### 4.4 电机参数辨识结果（项目记录）

固件 `motor_identify.c` 依次执行：转子对齐 + 两电平直流法测 `Rs`；高频方波注入测 `Ld/Lq`；空载反电动势法测永磁磁链 `ψf`。仓库内固件 README 记录的结果为：

| 参数 | 辨识值 | 方法 |
| --- | ---: | --- |
| 相电阻 `Rs` | 2.42 Ω | 两电平闭环直流法 |
| d 轴电感 `Ld` | 1.6 mH | 高频方波注入 |
| q 轴电感 `Lq` | 1.73 mH | 高频方波注入 |
| 永磁体磁链 `ψf` | 5.35 mWb | 空转反电动势法 |
| 极对数 `p` | 7 | 电机硬件参数 |
| 母线电压 `Vdc` | 12 V | 当前样机条件 |

- 上述为**项目已有记录值**；原始串口日志、加载条件、转速/温度、标定不确定度尚未随仓库归档，建议随测试报告补全。
- 当前代码前馈常量取整为 `Ld = 1.6 mH`、`Lq = 1.7 mH`、`ψf = 5.3 mWb`。更换电机后应重新运行 `AA 55 00 34` 并更新 `Motor.c` 宏。
- 磁链辨识会让电机空转 2～4 s，必须空载、轴端无制动、周围无夹伤风险；辨识期间函数自行读 ADC、写 PWM 并喂看门狗。

---

## 5. 仓库结构

```text
AT32-RTOS-SimpleFOC/
├── 1.Hardware/
│   ├── LICENSE                                   # CERN-OHL-S-2.0：原创硬件设计
│   └── AT32-RTOS-SimpleFOC-Lite/
│       ├── ProPrj_4310无刷电机驱动板_2026-12-30.epro # 嘉立创 EDA 源工程
│       ├── Gerber_PCB1_2026-12-30.zip            # 四层 Gerber + 钻孔/飞针文件
│       ├── BOM_Board1_PCB1_2026-12-30.xlsx       # 物料清单
│       └── PickAndPlace_PCB1_2026_12_30.xlsx     # SMT 坐标
├── 2.Firmware/RTOS-SimpleFOC/
│   ├── BSP/                                      # ADC、PWM、MT6701、UART、KEY、LED、WDT
│   ├── Motor/                                    # FOC、Motor 三环、PID、PLL、VOFA、参数辨识
│   ├── freertos/                                 # 电机命令/遥测任务
│   ├── project/
│   │   ├── MDK_V5/AT32F426CBT7_WorkBench.uvprojx # Keil MDK 工程
│   │   ├── AT32_IDE/                             # AT32 IDE 工程文件
│   │   ├── inc/、src/                            # main、RTOS 启动、外设初始化、中断
│   │   └── inc/backup、src/backup                # WorkBench 备份
│   ├── libraries/                                # AT32 标准外设库 + CMSIS
│   ├── middlewares/freertos/                     # FreeRTOS 10.4.3
│   ├── sugan/                                    # 第三方 FOC 参考库（未编译）
│   ├── AT32F426CBT7_WorkBench.ATWP               # AT32 WorkBench 工程配置
│   └── README.md / README.en.md                  # 固件说明（英文版部分数据早于当前源码）
├── 4.Docs/
│   ├── LICENSE                                   # CC-BY-4.0：原创文档与架构图
│   ├── 1.Images/                                 # PCB、原理图、WorkBench、样机照片
│   └── 2.Architecture/                           # 硬件/软件架构图（SVG + PNG）
├── third_party/NOTICE.md                         # 第三方版权与许可说明
├── LICENSE                                       # Apache-2.0：原创固件与工具
├── NOTICE                                        # 项目版权与许可范围
├── README.md
└── .gitignore
```

- 硬件源工程已纳入 `1.Hardware`，固件与文档统一从根仓库获取；`README.en.md` 仍待同步到最新 SPI/参数。
- 许可已分层明确：原创固件/工具采用 Apache-2.0，硬件设计采用 CERN-OHL-S-2.0，文档与架构图采用 CC-BY-4.0；详见 [§10 许可证与第三方](#10-许可证与第三方)。
- 工程命名中的 `2.` 与 `4.` 是现有目录结构，`3.` 未使用；如后续整理目录，请同步本 README 和固件工程引用。

---

## 6. 快速开始：从生产文件到闭环

### 6.1 硬件与软件准备

| 项目 | 要求 |
| --- | --- |
| 制造 | 根据 `Gerber`、`BOM`、`PickAndPlace` 打样/贴片；BOM 多为 LCSC 料号，关键 IC 需确认正品来源与封装 |
| 样机检查 | 首次仅检查电源时先不接电机并保持复位/不运行固件，限流上电测 +12 V、5 V、3.3 V 均无短路；核对 DRV8313 焊接与散热焊盘 |
| 电机 | 4310 级三相 PMSM/BLDC，带同轴径向磁铁；电机与板卡连接线序 U/V/W 匹配，机械固定并留出对齐空间 |
| 调试器 | 支持 SWD 的调试器/AT-Link；USB-TTL（3.3 V 电平）用于 USART1；建议具备示波器/差分探头测 PWM/ADC |
| 编译环境 | Keil MDK V5；工程记录使用 Arm Compiler 5.06 update 5（ARMCC）。AT32F426 设备支持包 `【待补充：版本】` |
| 配置工具 | AT32 WorkBench V1.2.08；仅修改 BSP/Motor 时无需重新生成；若重新生成，先核对下方“引脚/WorkBench”说明 |

![AT32 WorkBench 引脚配置](4.Docs/1.Images/img3.png)

### 6.2 编译与烧录

1. 打开 `2.Firmware/RTOS-SimpleFOC/project/MDK_V5/AT32F426CBT7_WorkBench.uvprojx`。
2. 目标选择 `AT32F426CBT7`（LQFP48，IROM 0x08000000/0x20000，IRAM 0x20000000/0x5000）。
3. 确认 `BSP`、`Motor`、`freertos`、`libraries`、`middlewares/freertos` 源码组齐全；尤其确认新增的 `BSP/Src/my_spi.c`、`project/src/wk_spi.c`、`libraries/drivers/src/at32f422_426_spi.c` 已加入工程，执行 Rebuild。
4. SWD 连接目标，下载固件并复位。
5. **上电前先固定电机并接好三相线与编码器磁铁**。当前固件在 RTOS 启动前就执行 `motor_angle_offest()`，会主动向三相施加对齐脉宽；无电机时不要直接给功率电源。

> 当前驱动链使用 `DRV8313` 的 3×PWM 输入（PA8/PA9/PA10 → TMR1_CH1/2/3）。`wk_tmr.c` 仍保留 PB13/14/15 互补通道与死区初始化，ATWP 也仍把 TMR3 标为启用；这些是重构遗留。**当前源码已改用 SPI1 的 SSI 编码器路径，不再调用 `wk_tmr3_init()`**；不要直接用 WorkBench 重新生成覆盖 `wk_spi.c`、`wk_gpio.c` 和 `main.c`。重新生成前应先用逻辑分析仪/示波器确认 SPI 波形，并备份手工修改。

### 6.3 上电与串口连接

1. 先用可调限流电源提供 **+12 V**，建议先设 0.5～1 A 限流；电机、驱动板与 3.3 V USB-TTL 共地，避免非隔离探头/调试器接地造成短路。
2. 上电后电机短暂执行对齐，随后进入 `MOTOR_MODE_NULL`（使能但 Iq 给定 ≈0，等待命令）；**默认不是速度模式**，需要先发模式切换命令。
3. USB-TTL 接 USART1：`PB6=TX`、`PB7=RX`，设置 **2,000,000 bps、8 数据位、1 停止位、无校验**，流控关闭。
4. 用串口助手或 Python 发送下表命令；或打开 VOFA+ 观察上报数据。

### 6.4 串口命令协议

帧格式：`AA 55 | len | cmd | data[len]`。`len` 仅为数据字节数；多字节 float 为 **IEEE-754 小端 32 位**。

| 功能 | 帧格式（十六进制） | 数据/单位 | 当前固件说明 |
| --- | --- | --- | --- |
| LED 开关 | `AA 55 01 10 <1/0>` | 1 字节：1 开、0 关 | 控制测试 LED |
| 切换模式 | `AA 55 01 32 <mode>` | `0` NULL、`1` TORQUE、`2` VELOCITY、`3` POSITION、`4` OPEN | 先失能、切模式、再使能 |
| 设置速度 | `AA 55 04 30 <float>` | 机械角速度，rad/s | 仅在 VELOCITY 模式有效 |
| 停止 | `AA 55 00 31` | 无 | 调用 `set_motor_disable()`；再次启动需确认模式切换/复位路径 |
| 设置位置 | `AA 55 04 33 <float>` | 角度（°），固件转 rad | 仅在 POSITION 模式有效 |
| 参数辨识 | `AA 55 00 34` | 无 | 阻塞 2～4 s，完成后串口返回 `Rs=.. Ld=.. Lq=.. flux=.. ok=..` |
| 设置 Iq 电流 | `AA 55 04 35 <float>` | 目标力矩电流，A | 仅在 TORQUE 模式有效 |
| 设置开环 Iq | `AA 55 04 36 <float>` | 开环 q 轴电流，A（默认 0.3 A） | OPEN / I-F 模式使用，频率 0→10 Hz、1 s 斜坡 |

Python 最小示例（依赖 `pyserial`）：

```python
import struct
import serial

ser = serial.Serial("COMx", 2_000_000, timeout=0.1)  # 按实际端口修改

def frame(cmd: int, payload: bytes = b"") -> bytes:
    return bytes([0xAA, 0x55, len(payload), cmd]) + payload

ser.write(frame(0x32, b"\x02"))                         # 切到速度模式 VELOCITY
ser.write(frame(0x30, struct.pack("<f", 5.0)))          # 5 rad/s ≈ 47.7 rpm
# ser.write(frame(0x31))                                # 停止
```

### 6.5 VOFA+ 波形

`Motor_vofa_task` 由 ADC ISR 每 20 次（1 kHz）触发，USART1 以 JustFloat 帧上传 9 个 float：`ia_filt, ib_filt, Iq_ref, Iq, target_velocity, current_velocity, target_position, current_position, 0x7F800000(尾帧)`。在 VOFA+ 选 JustFloat、2,000,000 bps，观察电流阶跃、速度/位置跟踪。

> 需要看电流环纯阶跃时请把电机轴可靠堵转（反电动势≈0）；力矩模式空载会持续加速至电压饱和，属于物理必然，不是控制 bug。

---

## 7. 验证进展

| 验证阶段 | 状态 | 已完成 / 已有记录 | 待补齐证据 |
| --- | --- | --- | --- |
| 原理图与 4 层 PCB | 已完成 | 嘉立创 EDA `.epro` 源工程、模块化原理图截图、圆形四层 PCB 渲染、Gerber/BOM/CPL | 叠层/尺寸说明、DRC/DFM 报告 |
| 样板制造与上电 | 已完成 | 两块焊接样机与配套 4310 电机照片；通电测试台照片 | 单板编号、电源轨/温升原始记录 |
| MCU 与 RTOS 底层 | 已完成 | WorkBench 外设初始化、FreeRTOS 10.4.3、DMA 串口、按键、看门狗 | 任务栈/堆/时基统计报告 |
| 编码器与对齐 | SPI 驱动已接入 / 待实机验证 | 新增 SPI1 SSI 24-bit、CRC-6、状态/错误计数、启动有效性检查、上电零偏与 ServoPLL | 逻辑分析仪 SPI 波形、原始角/方向、CRC 错误计数、正反转/零偏重复性数据 |
| FOC 电流/速度/位置环 | 基础闭环已调试 | 电流环、速度环、位置环、I/F 开环、力矩模式、VOFA 观测代码与联调记录 | 电流阶跃/速度阶跃/位置跟踪原始波形与指标表 |
| 电机参数辨识 | 已实现并记录 | Rs/Ld/Lq/ψf 结果见 §4.4 | 原始串口日志、测试条件、误差分析 |
| CAN / 保护 / 量产化 | 部分基础 / 规划中 | CAN 收发器硬件与 CAN1 初始化；DRV8313 硬件保护依赖芯片内部 | 应用层协议、故障注入、EMC/热测试、Bootloader |

参考照片：[样机与 4310 电机](4.Docs/1.Images/img4.png)；[通电测试台照片](4.Docs/1.Images/img5.png)。当前仓库未附示波器截图/CSV，Roadmap 的第一优先级就是把定量结果转为可复现实验记录。

---

## 8. Roadmap 与工程化待办

### P0 · 软硬件对账与可复现发布

- [ ] **实机验证 MT6701 SSI（SPI1）驱动。** `my_spi.c` / `my_mt6701.c` / `wk_spi.c` 已加入 Keil 工程并通过交叉编译检查，但尚未上板：需用示波器/逻辑分析仪确认 `CSN` 低到首个时钟沿 ≥100 ns、SCK 空闲高且下降沿采样、5.625 MHz 下 24 bit 帧完整；再确认原始角方向、14-bit 分辨率、零偏重复性与 `mt6701_diagnostics_t` 中 CRC/传输错误为 0。若编码器读不到有效帧，启动逻辑会停在 LED 闪烁而不进入 FOC。
- [ ] **冻结电流采样通道和增益。** 原理图标注 `U_SENSE → ADC1_IN1`、`V_SENSE → ADC1_IN2`；当前 `my_adc.c` 注入序列读取 `ADC_CHANNEL_0/1`。同时 BOM 的 `INA240A2` 标称增益为 **50 V/V**，代码公式目前按 **25 V/V** 计算。请以最新 PCB 网络表为准，用已知直流/交流电流或采样电阻压降标定后统一代码、原理图和文档；在此之前不要把电流读数当作计量级结果。
- [ ] **把母线电压采样接入控制。** 已设计 `R18/R19 = 100 kΩ/10 kΩ` 分压到 `ADC1_IN3`；当前 `Vdc=12` 是常量。接入 ADC 后实现量程换算、滤波、欠压/过压检测，并把允许输入范围写入硬件规格。
- [ ] **完善保护与恢复。** 用上 `Motor_State_t` 的状态/故障框架，接入软件过流、母线异常、驱动故障等判据，明确 PWM 安全关断、故障锁存与手动复位；如要板级过温保护，下一版硬件补 NTC 采样。
- [ ] **整理发布工程。** 固件、许可证与嘉立创 EDA `.epro` 已纳入主仓库；仍需补原理图 PDF、板径/叠层/线宽/铜厚/接口定义，确保从干净 clone 到编译烧录可复现。

### P1 · 量化验证与产品级完善

- [ ] 建立 `docs/measurements.md` 与 `docs/test-report.md`：电流环阶跃（堵转）、速度/位置阶跃、负载扰动、参数辨识重复性、母线纹波、DRV8313/板温升；保存原始波形/CSV 和测试条件。
- [ ] 同步 `README.en.md` 与当前源码：英文版仍保留旧的前馈参数（Ld/Lq/ψf）和接口说明，需补上 SPI1/SSI 编码器、2 Mbaud 串口、当前默认模式与 PID 值。
- [ ] 同步 WorkBench 配置并清理遗留：ATWP 目前仍启用 TMR3，且 SPI1 的 CS/时钟设置与手写 `wk_spi.c` 不一致；应将 TMR3 停用、SPI1 设为 SSI 所需主机/模式 2/5.625 MHz/软件 CS，清理 PB13/14/15 互补通道与死区历史配置，再在备份后重新生成并回归验证，避免覆盖手工修改。
- [ ] 确认 PA0/PA1/PA2/PA3 与采样网络的最终映射，并同步更新相关接口/参数文档。
- [ ] 实现 CANopen/自定义 CAN 应用协议、参数掉电保存、诊断日志与 Bootloader；增加串口命令的长度/类型/范围校验与错误应答。
- [ ] 硬件 V1.1：结合热/EMC/装配测试优化功率回路、测试点、连接器标识与保护；给出板级持续/峰值电流与输入电压额定值。

### 可扩展方向

- **更多通道：** 其他 AT32 系列或同系列不同封装/资源，在定时器、ADC 与引脚允许时扩展到多路电机。
- **更大功率：** 将集成 DRV8313 的功率级替换为 `DRV8302` 或同级栅极驱动器 + 外置低 Rds(on) MOSFET、独立自举与电流采样，按目标母线/相电流重新计算散热与驱动。
- **控制算法：** LADRC、观测器、弱磁、MTPA、编码器校准补偿与拖动辨识；`sugan/` 中仅作参考，采用前需确认来源/许可证并逐项验证。

---

## 9. 安全须知

- 首次仅做电源检查时保持复位/不运行固件、先不接电机，使用**可调限流电源**检查 12 V、5 V、3.3 V 与驱动输出静态状态；接电机运行固件时按 §6.3 操作。当前硬件母线按 12 V 记录，其他电压输入范围未经确认，不要凭耐压器件直接上高压。
- 固件上电会执行电机对齐，电机必须固定、轴端无缠绕物，且先空载；不要在悬空、手持或带机械限位的情况下直接给功率电。
- 电流采样极性、零偏、比例和相序必须在限流条件下验证；在 P0 对账完成前，避免长时间大电流闭环或直接跑力矩模式。
- 力矩模式空载会持续加速；参数辨识阶段电机会空转。测电流环阶跃请用机械堵转并设电流/时间限值，注意堵转发热。
- 不要带电插拔电机或编码器；本板为非隔离低压板，调试器/示波器探头接地前确认共地与测量点安全；高温、冒烟或异常声音立即断电。
- 当前固件没有完整的软件过流/过压/过温保护闭环，DRV8313 的内部保护不能替代系统级保护设计。

---

## 10. 许可证与第三方

本项目按内容类型分层授权，完整法律文本已随仓库提供；各许可证只覆盖项目作者拥有的原创部分，不覆盖第三方作品。

| 内容 | 许可证 | 法律文本 |
| --- | --- | --- |
| 原创固件、脚本与工具 | **Apache License 2.0**（`Apache-2.0`） | [LICENSE](LICENSE) |
| 原创硬件设计：原理图、PCB、Gerber、BOM、结构文件 | **CERN-OHL-S-2.0**（强互惠开源硬件许可） | [1.Hardware/LICENSE](1.Hardware/LICENSE) |
| 原创文档、README、架构图与图片 | **Creative Commons Attribution 4.0 International**（`CC-BY-4.0`） | [4.Docs/LICENSE](4.Docs/LICENSE) |

- 版权与覆盖范围声明见 [NOTICE](NOTICE)。重新分发时请保留 `LICENSE`、`NOTICE`、`1.Hardware/LICENSE`、`4.Docs/LICENSE` 及源文件中的版权声明。
- **AT32 外设库 / CMSIS / FreeRTOS：** 保留各自原始版权与许可；FreeRTOS Kernel V10.4.3 为 MIT，Artery BSP 使用其文件头所列原厂条款。
- **SguanFOC 参考库：** `sugan/` 是第三方参考算法集合，**未参与 Keil 当前构建**，保留原作者版权声明；上游项目的许可信息和来源见 [third_party/NOTICE.md](third_party/NOTICE.md)。
- **硬件器件：** TI DRV8313、INA240、TPS54302，雅特力 AT32F426，纳芯微 MT6701 等仅作型号识别，数据手册、参考设计与商标归各自权利人所有。

## 11. 参考资料

- TI：[DRV8313 三相集成半桥驱动器](https://www.ti.com/product/DRV8313)（3×PWM、集成 N-MOSFET；峰值能力与保护见数据手册）
- TI：[INA240 双向电流检测放大器](https://www.ti.com/product/INA240)（A2 固定增益 50 V/V，增强 PWM 抑制）
- Artery：[AT32F426 官方产品资料](https://www.arterychip.com)（以官方最新的数据手册/固件库版本为准）
- [FreeRTOS 文档](https://www.freertos.org/Documentation/RTOS_book.html)
