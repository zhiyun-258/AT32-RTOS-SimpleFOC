# AT32F426 FOC 电机控制

基于 Artery AT32F426（Cortex-M4F）的 PMSM 磁场定向控制（FOC）项目，运行 FreeRTOS，支持力矩 / 速度 / 位置闭环控制、I/F 开环、以及电机参数辨识。当前硬件使用 **SPI1 + MT6701 SSI 磁编码器**（24-bit CRC 帧，14-bit 绝对角）。

## 目录结构

```
├── BSP/           # 底层驱动（ADC 电流采样、PWM、SPI1、MT6701 SSI、串口 DMA、按键/LED/看门狗）
├── Motor/         # FOC 核心（Motor.c 控制环、FOC.c 变换/SVPWM/前馈、pid、PLL、参数辨识）
├── freertos/      # FreeRTOS 应用（命令解析与任务分发 motor_app）
├── project/       # AT32 工程（main、外设初始化 wk_*、MDK 工程）
└── libraries/     # AT32 标准外设库 + CMSIS + FreeRTOS 内核
```

## 电机参数（参数辨识实测）

| 参数 | 值 | 说明 |
|---|---|---|
| 相电阻 Rs | 2.42 Ω | `motor_identify.c` 两电平闭环直流法 |
| d 轴电感 Ld | 1.6 mH | 高频方波注入 |
| q 轴电感 Lq | 1.73 mH | 高频方波注入 |
| 永磁体磁链 ψf | 5.35 mWb | 空转反电动势法 |
| 极对数 | 7 | 硬件参数 |
| 母线电压 Vdc | 12 V | 常量 |

> 参数辨识命令：`AA 55 00 34`（阻塞 2~4 秒，结束后串口返回 `Rs=.. Ld=.. Lq=.. flux=.. ok=..`）。

## 控制模式

| 模式 | 枚举 | 说明 |
|---|---|---|
| 力矩（电流） | `MOTOR_MODE_TORQUE` | Iq 闭环，目标电流可设 |
| 速度 | `MOTOR_MODE_VELOCITY` | 速度环 + 电流环，编码器反馈 |
| 位置 | `MOTOR_MODE_POSITION` | 位置环 + 速度环 + 电流环 |
| 开环 | `MOTOR_MODE_OPEN` | I/F 开环电流：电角度斜坡（不读编码器）+ 电流环，频率 0→目标斜坡软启动 |

## MT6701 SSI 编码器（SPI1）

- 板卡原理图中 MT6701 的 `MODE` 接高电平，处于 SSI（只读、SPI 兼容）模式：`CSN→PA15`、`CLK→PB3`、`DO→PB4`；`OUT`/`PUSH` 悬空。
- `main.c` 调用 `my_spi_init()` 配置 SPI1：主机、8-bit、MSB first、软件 CS、CPOL=1/CPHA=0（模式 2）、180 MHz/32 = **5.625 MHz**。`my_spi.c` 的轮询收发带超时，不会无限等待。
- `my_mt6701.c` 每次读取 24 bit：`D[13:0]` 角度、`Mg[3:0]` 状态、`CRC[5:0]` 校验（覆盖高 18 bit，多项式 x^6+x+1，初值 0）。只有 CRC 正确才更新原始角；错误计数通过 `mt6701_get_diagnostics()` 查询。
- 上电尝试 5 帧仍无有效数据时，`main.c` 保持功率级关闭并让 PA7 LED 闪烁，不启动 `motor_init()`。当前源码不再调用 `wk_tmr3_init()`；`PB4/PB5` 不能被 TMR3 复用。
- SPI1/SSI 驱动已加入 Keil 工程并通过交叉编译检查，仍需上板用逻辑分析仪/示波器确认波形、方向、零偏和 CRC 错误计数。

## 串口命令协议

帧格式：`AA 55 + 长度(len) + 命令(cmd) + 数据(data)`，float 均为小端 4 字节。

| 命令 | 含义 | 数据 |
|---|---|---|
| `AA 55 01 10 <x>` | LED | 1 字节（1=开 0=关） |
| `AA 55 01 32 <m>` | 切换模式 | 1 字节：0=NULL 1=TORQUE 2=VELOCITY 3=POSITION 4=OPEN |
| `AA 55 04 30 <f>` | 设置速度 | float，机械 rad/s |
| `AA 55 00 31` | 停止 | 无 |
| `AA 55 04 33 <f>` | 设置位置 | float，**度**（固件转弧度） |
| `AA 55 00 34` | 参数辨识 | 无 |
| `AA 55 04 35 <f>` | 设置力矩电流 | float，A（绝对值） |
| `AA 55 04 36 <f>` | 设置开环 Iq | float，A |

## 调试经验与注意事项

### 1. 参数辨识：磁链步失败（flux=0 / ok=0）
静止测 Rs/Ld/Lq 正常、磁链失败，根因是**电感方波测量结束时 PWM 还带残余电压**，重新使能 FOC 后 `adc_task` 的电流零点校准（前 1000 个样本）在**有电流**的情况下被污染，导致磁链步电流测量带直流偏置、电机转不稳。
**解决**：磁链步使能前先 `Set_PWM_CCR(4500,4500,4500)` 关 PWM 并等电流归零；且用"固定加速时间 + 采样平均"代替脆弱的"等速度不变"判断。

### 2. 电流环参数（零极点对消 + 带宽）
- 对象：`Id/Vd = 1/(L·s + R)`，一阶，极点 = R/L。
- 设计：`Kp = L·ωc`，`Ki = R·ωc`（自动满足 `Ki/Kp = R/L`，零点抵消极点）。
- 带宽上限受延迟限制：`ωc ≤ 0.785/τd`（τd≈1.5·Ts=75µs → 上限约 1.7kHz），经验取 PWM 的 1/10~1/20。
- 对低速电机，**电流环 ≥ 10× 速度环带宽就够**，本项目用 500Hz（`kp=5, ki=7600`）。

### 3. 力矩模式空载会"跑飞"
力矩模式 `Iq_ref` 恒定 → 恒定转矩 → 空载持续加速，直到反电动势 `ωe·ψf` 顶到 Vq 饱和。这是物理必然，不是 bug。测电流环阶跃必须**堵转**（反电动势=0），否则看不到纯电流环响应。

### 4. I/F 开环直接启动会失步抖动
固定频率直接启动，转子从静止跟不上会失步。**解决**：电频率从 0 斜坡软启动（`motor_open_loop` 里 `open_freq` 用 `OPEN_RAMP_TIME_S` 线性升到目标），让转子有加速过程。

### 5. 文件编码
工程老文件是 GBK、新增文件（`motor_identify.c/.h`、本 README）是 UTF-8。现已把常用文件统一为 UTF-8，**Keil 请设置 `Edit → Configuration → Editor → Encoding → UTF-8`**，否则中文注释会乱码（不影响编译）。

## 编译与使用

1. Keil MDK 打开 `project/MDK_V5/AT32F426CBT7_WorkBench.uvprojx`。
2. 确认 `Motor/Src/motor_identify.c`、`BSP/Src/my_spi.c`、`project/src/wk_spi.c` 与 `libraries/drivers/src/at32f422_426_spi.c` 已加入工程源码组，且 `at32f422_426_conf.h` 已定义 `SPI_MODULE_ENABLED`。
3. 上电后自动做编码器对齐（`motor_angle_offest`），随后 FreeRTOS 启动，默认进入 `MOTOR_MODE_NULL`（使能但 Iq 给定为 0），需先发送模式切换命令。
4. 通过 USART1（**2,000,000 bps，8N1**）发命令控制；用 VOFA（JustFloat 协议）观察 `Iq_ref / Iq / 速度 / 位置` 等波形。
