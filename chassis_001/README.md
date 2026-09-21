# 轮腿机器人底盘控制工程

本工程是基于 STM32H723VGTx 的 RoboMaster 轮腿机器人底盘控制固件。工程负责底盘轮毂电机和腿部关节电机控制，并集成 IMU 姿态解算、VMC 腿部控制、LQR/PID 控制、遥控器、裁判系统、超级电容和调试功能。

## 主要功能

- 轮腿底盘运动控制和左右底盘任务调度
- BMI088 IMU 数据采集、姿态解算和状态估计
- Mahony、四元数 EKF、Kalman 等滤波算法
- VMC 腿部运动学/动力学控制
- LQR 与 PID 控制器
- RM3508 轮毂电机和 DM8009 腿部关节电机控制
- 三路 FDCAN 通信及电机反馈处理
- DR16 遥控器输入、裁判系统和客户端 UI
- 超级电容、电压、蜂鸣器、LED、观察和调试任务
- `simulation/` 下的底盘建模、参数分析和控制仿真

## 硬件与软件环境

| 项目 | 配置 |
| --- | --- |
| 主控 | STM32H723VGTx，Cortex-M7 |
| 惯性传感器 | BMI088 |
| 轮毂电机 | RM3508（以工程当前配置为准） |
| 关节电机 | DM8009（以工程当前配置为准） |
| 通信接口 | FDCAN1、FDCAN2、FDCAN3，工程默认配置约为 1 Mbps |
| 实时系统 | FreeRTOS |
| 编译工具 | Keil MDK-ARM / µVision，工程使用 ARM Compiler 5 |
| 工程文件 | `MDK-ARM/CtrlBoard-H7_IMU.uvprojx` |
| 芯片配置 | `CtrlBoard-H7_IMU.ioc` |
| STM32Cube 固件 | STM32Cube FW_H7 V1.11.1 |

实际使用前必须根据控制板版本核对引脚、FDCAN 收发器、电机 ID、方向、减速比、IMU 安装方向和机械零位。工程默认参数不保证直接适用于其他硬件。

## 目录结构

```text
Core/                         CubeMX 生成代码、启动文件和 FreeRTOS 入口
Drivers/                      STM32H7 HAL、CMSIS 和设备支持文件
Middlewares/                  FreeRTOS 源码
User/APP/                     底盘、IMU、遥控器、裁判系统和调试任务
User/Bsp/                     FDCAN、PWM、DWT、蜂鸣器等板级驱动
User/Devices/                 BMI088、RM 电机、DM 电机等设备驱动
User/Algorithm/               VMC、PID、EKF、Mahony、Kalman 等算法
MDK-ARM/                      Keil 工程和构建配置
simulation/                   MATLAB/Python 建模、仿真和控制分析文件
build/                        当前或历史构建输出
CHASSIS_CONTROL_ADAPTATION.md 底盘控制适配和现场修改记录
```

## 编译与下载

1. 安装 Keil MDK-ARM，并安装 STM32H7 对应的 Device Pack。
2. 用 Keil 打开 `MDK-ARM/CtrlBoard-H7_IMU.uvprojx`。
3. 确认工程目标器件为 `STM32H723VGTx`，检查 Debug、Flash Download 和编译器设置。
4. 执行 **Rebuild** 编译全部源文件。
5. 编译成功后使用 **Download** 烧录程序，首次下载建议只连接调试器和主控板。

工程配置已启用 HEX 输出。当前目录中可见的构建结果通常位于：

```text
build/CtrlBoard-H7_IMU/CtrlBoard-H7_IMU.hex
MDK-ARM/CtrlBoard-H7_IMU/      （Keil 目标输出目录，具体名称以工程设置为准）
```

仓库中的 HEX、AXF、OBJ 等文件可能是历史构建产物。修改源码或参数后，应重新编译并确认文件生成时间。

## FreeRTOS 任务概览

任务创建入口位于 `Core/Src/freertos.c`，主要任务包括：

- `INS_TASK`：IMU 采集、姿态解算和状态更新
- `CHASSISR_TASK`、`CHASSISL_TASK`：右、左侧底盘运动控制
- `OBSERVE_TASK`：状态观察和反馈整理
- `PS2_TASK`：遥控器输入处理
- `DEBUG_TASK`：调试数据输出
- `VOLTAGE_TASK`、`SUPERCAP_TASK`：电压和超级电容管理
- `REFEREE_TASK`、`UI_BACKEND_TASK`、`UI_TASK`：裁判系统及客户端 UI
- `BUZZER_TASK`、`LED_TASK`：提示音和指示灯

## 控制链路

```text
BMI088
  -> INS / Mahony / EKF / Kalman
  -> 底盘状态与姿态反馈
  -> 左右底盘控制任务
  -> VMC / LQR / PID
  -> FDCAN 电机命令
  -> RM3508、DM8009
```

底盘控制任务主要位于 `User/APP/chassisR_task.c` 和 `User/APP/chassisL_task.c`。算法、参数和电机通信之间存在较强的硬件相关性，调整增益前应先确认反馈符号、坐标系和电机方向正确。

## 首次上电检查

1. 断开电机动力电源，只连接调试器和主控，确认程序能够启动。
2. 检查 BMI088 的 SPI 通信、安装方向和静止姿态反馈。
3. 检查三路 FDCAN 的总线连接、终端电阻、波特率和电机 ID。
4. 确认轮毂电机、腿部关节电机的方向和反馈符号；先使用很小的输出限制。
5. 将机器人架空或固定，确认各关节零位、腿长参数、轮径和减速比。
6. 依次测试单个执行器，再测试站立、收腿、轮腿切换和底盘运动。
7. 确认遥控器离线保护、失能逻辑和急停措施有效后，再进行整机测试。

## 参数与调试建议

- 控制适配记录见 [`CHASSIS_CONTROL_ADAPTATION.md`](CHASSIS_CONTROL_ADAPTATION.md)。
- 先记录 IMU 角度/角速度、电机反馈、目标值和输出，再修改控制参数。
- 每次只修改一类参数，并记录测试电压、负载、姿态和现象。
- 不要通过增大增益掩盖坐标系、方向、ID 或零位错误。
- `simulation/` 中的模型和参数仅用于辅助分析，实际控制周期和硬件延迟仍需现场验证。

## 常见问题

### 编译找不到头文件

请确认使用工程自带的 `.uvprojx` 打开项目，并检查 Include Paths 是否包含 `User`、STM32H7 HAL、CMSIS、FreeRTOS 及各应用子目录。

### 上电后电机抖动或方向相反

立即断开动力电源，检查 IMU 坐标系、电机方向、反馈符号、CAN/FDCAN ID、机械零位和输出限幅。不要直接提高 PID 或 LQR 增益。

### 底盘无法正常站立

优先检查腿部几何参数、编码器零位、关节反馈单位、VMC 力矩方向、重力补偿和 IMU 姿态反馈，再进行增益调整。

## 版本与使用说明

- 修改前保留可正常运行的 HEX 和参数记录。
- 现场调试必须准备急停或断电措施，人员不要处于腿部和轮组运动范围内。
- 工程中包含 STM32 HAL、CMSIS、FreeRTOS 等第三方组件，使用或发布前请确认相应许可要求。
- 部分自动生成或历史源文件可能存在编码差异，编辑时应避免无意转换整个工程的文件编码。

