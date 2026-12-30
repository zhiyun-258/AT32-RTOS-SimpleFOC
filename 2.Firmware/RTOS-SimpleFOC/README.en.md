# AT32-FOC

A three-phase Permanent Magnet Synchronous Motor (PMSM) Field-Oriented Control (FOC) drive project based on the AT32F426, running on FreeRTOS.

## Project Overview

AT32-FOC is an open-source three-phase Permanent Magnet Synchronous Motor (PMSM) Field-Oriented Control (FOC) drive project designed for Artery AT32F426 series MCUs. It uses FreeRTOS as the task-scheduling framework and provides a complete FOC implementation including Clark/Park transforms, Space Vector Pulse Width Modulation (SVPWM), current / velocity / position loop PID control, magnetic encoder angle sensing, and UART DMA debug communication.

## Main Features

- **FOC Algorithm**: Clark transform, Park transform and their inverses, SVPWM
- **Three Control Modes**: Torque (current), velocity, and position modes
- **Cascaded PID**: Position-type and increment-type PID with derivative low-pass filtering, deadband, and output/integral limits
- **Current Sliding-Mean Filter**: 5-point sliding-mean filter to suppress phase-current sampling noise
- **dq-axis Feedforward Decoupling**: Cross-coupling and back-EMF feedforward compensation, with unified voltage-vector limiting in the SVPWM linear modulation region
- **Fast Trigonometric Functions**: Sine/Cosine via Look-Up Table (LUT)
- **MT6701 Magnetic Encoder**: Angle reading, zero-offset calibration, speed calculation
- **USART DMA Transmit/Receive**: Both directions use DMA + message queues with frame parsing
- **VOFA+ Protocol**: Upload PWM comparison values / debug data via UART
- **FreeRTOS Scheduling**: Static memory allocation, inter-task communication via queues and task notifications

## Hardware Requirements

- **MCU**: AT32F426CBT7 (or other AT32F422/426 series)
- **Driver Board**: Three-phase H-Bridge driver circuit
- **Motor**: Three-phase Permanent Magnet Synchronous Motor (PMSM)
- **Encoder**: MT6701 magnetic encoder
- **Current Sampling**: Dual-resistor current sampling (ia, ib)

## Project Structure

```
AT32F426CBT7_WorkBench/
├── BSP/                        # Board Support Package
│   ├── Inc/
│   │   ├── my_adc.h            # ADC current sampling
│   │   ├── my_key.h            # Key
│   │   ├── my_led.h            # LED
│   │   ├── my_mt6701.h         # MT6701 magnetic encoder
│   │   ├── my_tim.h            # Timer / PWM
│   │   └── my_usart.h          # UART DMA TX/RX
│   └── Src/                    # Corresponding implementation sources
├── Motor/                      # FOC Motor Control Core
│   ├── Inc/
│   │   ├── FOC.h               # Coordinate transforms and SVPWM
│   │   ├── Motor.h             # FOC controller struct and interfaces
│   │   ├── motor_config.h      # Motor parameter configuration
│   │   ├── pid.h               # PID controller
│   │   ├── sin_cos.h           # LUT-based trigonometric functions
│   │   ├── filer.h             # Filter / clamp / normalization
│   │   └── vofa.h              # VOFA+ debug upload
│   └── Src/                    # Corresponding implementation sources
├── freertos/                   # FreeRTOS application layer
│   ├── Inc/motor_app.h         # Motor command message definitions
│   └── Src/motor_app.c         # Motor control / upload tasks
├── middlewares/                # Middleware
│   └── freertos/               # FreeRTOS kernel source
├── libraries/                  # Low-level Libraries
│   ├── cmsis/                  # CMSIS Core Library
│   └── drivers/                # AT32F422/426 Driver Library
├── sugan/                      # Third-party FOC reference library (not compiled in current build)
├── project/                    # Project Files
│   ├── MDK_V5/                 # Keil MDK-V5 Project
│   ├── AT32_IDE/               # AT32 IDE Project
│   ├── inc/                    # Project header files
│   └── src/                    # Project source files (main.c / freertos_app.c, etc.)
└── README.md
```

## FOC Algorithm Core

### Coordinate Transforms

```c
void clark(FOC_Controller_t *ctrl);      // Clark transform: 3-phase -> 2-phase stationary
void park(FOC_Controller_t *ctrl);       // Park transform: 2-phase stationary -> rotating
void inv_clark(FOC_Controller_t *ctrl);  // Inverse Clark transform
void inv_park(FOC_Controller_t *ctrl);   // Inverse Park transform
void svpwm(FOC_Controller_t *ctrl);      // SVPWM -> three-phase compare values
```

### Current Filtering and Feedforward Decoupling

- **Current sliding-mean filter**: In the ADC sampling task, the three-phase currents `ia / ib / ic` are passed through a 5-point sliding-mean filter; the filtered `ia_filt / ib_filt / ic_filt` are then fed into the FOC current loop.
- **dq-axis feedforward decoupling**: Cross-coupling and back-EMF feedforward terms are added after the current-loop PID output, followed by unified voltage-vector limiting in the SVPWM linear modulation region (5% voltage margin reserved).

```c
void Current_Slide_Filter(float ia, float ib, float ic);   // Current sliding-mean filter

DQVoltage dq_feedforward_limit(
    float vd_pi, float vq_pi,
    float id, float iq,
    float omega_mech, int pole_pairs,
    float ld, float lq, float psi_f,
    float vdc, float ff_gain);   // dq-axis feedforward decoupling + voltage limiting
```

Motor electrical parameters (`Motor/Src/Motor.c` macros): `d-axis inductance ld = 0.0018 H`, `q-axis inductance lq = 0.0018 H`, `PM flux linkage ψf = 0.0035 Wb`, `feedforward gain ff_gain = 1.0`.

### Motor Control Interface

```c
void motor_foc(FOC_Controller_t *ctrl);          // FOC main control function
void motor_foc_control(FOC_Controller_t *ctrl);  // Control mode dispatcher
void set_motor_enable(FOC_Controller_t *ctrl);   // Enable motor
void set_motor_disable(FOC_Controller_t *ctrl);  // Disable motor (reset PID and cut PWM)
void set_motor_mode(FOC_Controller_t *ctrl, Motor_Mode_t mode);   // Set control mode
void set_motor_torque(FOC_Controller_t *ctrl, float torque);      // Torque target
void set_motor_speed(FOC_Controller_t *ctrl, float speed);        // Velocity target
void set_motor_posion(FOC_Controller_t *ctrl, float posion);      // Position target
```

Control modes (`Motor.h`):

```c
typedef enum
{
    MOTOR_MODE_TORQUE,   // Torque mode
    MOTOR_MODE_VELOCITY, // Velocity mode
    MOTOR_MODE_POSITION, // Position mode
} Motor_Mode_t;
```

### PID Controller

```c
void PID_Init(PID_t *pid, PID_Mode_t mode, float kp, float ki, float kd,
              float Ts, float output_min, float output_max,
              float integral_min, float integral_max);
float PID_Calculate(PID_t *pid, float ref, float feedback);
void PID_SetDerivativeFilter(PID_t *pid, float coeff);  // Derivative low-pass filter
void PID_SetDeadband(PID_t *pid, float deadband);       // Error deadband
```

## FreeRTOS Tasks

| Task | Description |
| --- | --- |
| `my_task01` | LED 500ms blink |
| `usart1_rx_task` | UART DMA receive + frame parsing |
| `usart1_tx_task` | UART DMA transmit |
| `Motor_control_task` | Consumes the motor command queue (mode / speed / position) |
| `Motor_vofa_task` | Uploads VOFA+ debug data after a task notification |

Motor commands are passed via a message queue (`motor_app.h`):

```c
typedef struct
{
    MOTOR_CMD_TYPR_T type; // Command type
    Motor_Mode_t mode;     // Target control mode
    float value;           // Speed or angle
} motor_cmd_msg_t;
```

## UART Command Protocol

The UART receiver uses a `0xAA 0x55` header with the following frame format:

```
Header(2B)   Length(1B)   Command(1B)   Data(Length B)
0xAA 0x55    LEN          CMD           DATA[LEN]
```

`LEN` is the number of data bytes (excluding the command byte). Supported commands:

| Command | Name | Data | Description |
| --- | --- | --- | --- |
| `0x10` | LED control | 1 byte | `0x01` on / `0x00` off |
| `0x30` | Set speed | 4-byte float | Enter velocity mode and set target speed |
| `0x31` | Stop | none | Disable motor (reset PID and cut PWM) |
| `0x32` | Switch control mode | 1 byte | `0` torque / `1` velocity / `2` position |
| `0x33` | Set angle | 4-byte float | Enter position mode and set target angle |

When switching modes, `Motor_control_task` first disables the motor, switches the mode, then re-enables it.

## Fast Trigonometric Functions

```c
float _sin(float a);                     // Sine function
float _cos(float a);                     // Cosine function
void _sincos(float a, float *s, float *c); // Calculate sine and cosine simultaneously
```

## Installation and Compilation

### Development Environment

- **Keil MDK-V5**: Open the project file in `project/MDK_V5/`
- **AT32 IDE**: Open the project file in `project/AT32_IDE/`

### Compilation Steps

1. Clone or download the project source code
2. Open the corresponding project with Keil MDK or AT32 IDE
3. Configure the chip model to AT32F426CBT7
4. Compile and download to the target board

## Driver Configuration

- **TMR1**: Three-phase PWM output
- **ADC1**: Current sampling (ia, ib)
- **USART1**: DMA TX/RX (DMA1 CH2 / CH3)
- **MT6701**: Magnetic encoder angle sensing
- **CAN1**: Reserved

## Contact Information

Project Address: https://gitee.com/li-yizhiCTH/at32-foc
