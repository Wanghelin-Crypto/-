# 轮腿机器人云台控制工程

本工程为青岛城市学院青橙战队的基于 STM32F407IGHx 的轮腿机器人云台控制固件，为RoboMaster步兵 。工程集成 FreeRTOS、BMI088 惯性测量、CAN 电机通信、遥控器输入、云台姿态控制，以及发射机构和提示音等功能。

## 主要功能

- 云台 yaw/pitch 双轴姿态与角速度控制
- BMI088 IMU 数据采集、姿态解算和反馈
- 通过 CAN 总线控制 M6020、达妙等电机，并接收电机反馈
- 遥控器、键盘和自动云台输入处理
- FreeRTOS 多任务调度
- 发射机构摩擦轮、拨弹机构控制
- 蜂鸣器、激光和 LED 等板级外设支持
- 调试变量、CAN 调试报文和串口调试接口

## 硬件与软件环境

| 项目 | 配置 |
| --- | --- |
| 主控 | STM32F407IGHx，Cortex-M4F |
| 传感器 | BMI088 IMU，工程同时包含 IST8310 相关驱动 |
| 执行器 | M6020 云台电机及工程中配置的 CAN 电机 |
| 实时系统 | FreeRTOS（CMSIS-RTOS 适配层） |
| 编译工具 | Keil MDK-ARM / µVision |
| 工程文件 | `MDK-ARM/04_F407_BMI088+M6020.uvprojx` |
| 配置文件 | `04_F407_BMI088+M6020.ioc`（STM32CubeMX） |

实际使用时，请根据自己的控制板、CAN 收发器、电机 ID、IMU 安装方向和遥控器接收机修改引脚及参数。工程默认配置不保证适用于未经校准的硬件。

## 目录结构

```text
application/                  应用层：云台、CAN、遥控器、IMU 和任务
bsp/boards/                   板级支持：CAN、SPI、I2C、LED、蜂鸣器等
components/algorithm/         AHRS、滤波和数学算法
components/controller/        控制器实现
components/devices/           BMI088、IST8310、电机等设备驱动
components/support/           FIFO、CRC、内存管理等通用组件
Drivers/                      STM32 HAL、CMSIS 和设备支持包
Inc/                          主工程头文件
Src/                          STM32CubeMX 生成的底层初始化代码
Middlewares/Third_Party/      FreeRTOS 源码
shoot/                        发射机构任务和驱动
Music/                        蜂鸣器提示音资源与任务
MDK-ARM/                      Keil 工程、调试配置和构建产物
```

## 编译工程

1. 安装 Keil MDK-ARM，并安装 STM32F4 设备支持包。
2. 用 Keil 打开 `MDK-ARM/04_F407_BMI088+M6020.uvprojx`。
3. 确认工程目标器件为 `STM32F407IGHx`，检查下载器和调试接口设置。
4. 选择 **Rebuild** 编译全部源文件。
5. 编译成功后，使用 **Download** 将程序写入控制板。

默认输出文件位于 `MDK-ARM` 目录，例如：

- `04_F407_BMI088+M6020.hex`
- `04_F407_BMI088+M6020.axf`

仓库中已有的 `.hex` 文件是历史构建产物。修改源码或硬件配置后，应重新编译并确认生成时间，不要直接使用旧文件进行现场验证。

## 首次上电检查

1. 断开电机动力电源，仅连接调试器和主控，确认程序可以正常启动。
2. 检查 IMU 安装方向、SPI/I2C 通信和姿态角变化方向。
3. 检查 CAN 总线终端电阻、波特率、电机 ID 和反馈报文。
4. 将云台置于安全位置，低功率、低电流限制下确认 yaw/pitch 正负方向。
5. 校准机械零位、重力补偿和遥控器中位后，再逐步提高控制输出。
6. 确认急停、遥控器离线保护和电机失能逻辑有效，再进行整机测试。

## 控制参数与现场调试

云台主控制逻辑位于 `application/gimbal_behaviour.c` 和 `application/gimbal_behaviour.h`，云台任务位于 `application/gimbal_task.c`。CAN 收发和电机反馈处理主要位于：

- `application/CAN_receive.c`
- `application/CAN_cmd_damiao.c`
- `bsp/boards/bsp_can.c`

当前版本的控制适配记录见 [`CONTROL_ADAPTATION.md`](CONTROL_ADAPTATION.md)。其中涉及回水平判定、松杆锁定、制动和 pitch 零位等现场参数。修改参数后建议先记录 IMU 反馈角度、角速度、目标值和最终电机输出，再决定是否调整增益。

## 常见问题

### 编译找不到头文件

请确认使用仓库内的 `.uvprojx` 打开工程，并检查工程选项中的 Include Paths 是否包含 `Inc`、`application`、`bsp/boards`、`components`、FreeRTOS 和 STM32 HAL 目录。

### 云台方向相反或上电抖动

先断开动力电源，检查 IMU 坐标系、电机方向、反馈符号、CAN 电机 ID 以及机械零位。不要仅通过增大控制增益解决方向错误。

### 回水平后枪管仍有固定偏角

这通常是机械安装零位与软件零位不一致。先读取 `gimbal_direct.feedback_pos.pitch` 等反馈值，重新测量机械水平零点，再修改相应零位参数并重新编译。

## 版本与修改建议

- 修改前保留可正常运行的 HEX 和参数记录。
- 每次只修改一类参数，并记录测试条件、负载和现象。
- 现场测试必须安装急停或断电措施，调试人员不要处于云台和发射机构运动范围内。
- `MDK-ARM` 中的 `.o`、`.d`、`.crf` 等文件是编译中间产物，通常不需要手工修改。

## 许可证

本工程未在仓库中声明统一的开源许可证。使用、修改或发布前，请确认项目所属团队和所引用第三方组件（包括 STM32 HAL、CMSIS 和 FreeRTOS）的许可要求。
# 轮腿机器人云台控制工程

本工程是基于 STM32F407IGHx 的 RoboMaster 轮腿机器人云台控制固件。工程集成 FreeRTOS、BMI088 惯性测量、CAN 电机通信、遥控器/键盘/自动云台输入、yaw/pitch 双轴控制，以及摩擦轮、拨弹、蜂鸣器、激光和 LED 等功能。

## 主要功能

- yaw/pitch 双轴姿态与角速度控制
- BMI088 IMU 数据采集、姿态解算和反馈
- 通过 CAN 控制 M6020、DM4310 等工程配置的电机并接收反馈
- 遥控器、键盘和自动云台输入处理
- FreeRTOS 多任务调度
- 摩擦轮、拨弹机构和相关保护逻辑
- 蜂鸣器、激光、LED 等板级外设
- UART、CAN 和 VOFA 风格调试数据输出

## 硬件与软件环境

| 项目 | 配置 |
| --- | --- |
| 主控 | STM32F407IGHx，Cortex-M4F |
| 惯性传感器 | BMI088；工程同时包含 IST8310 相关支持 |
| 执行器 | M6020 云台电机及工程配置的达妙电机 |
| 实时系统 | FreeRTOS |
| 编译工具 | Keil MDK-ARM / µVision |
| 工程文件 | `MDK-ARM/04_F407_BMI088+M6020.uvprojx` |
| 芯片配置 | `04_F407_BMI088+M6020.ioc` |

请根据实际控制板核对引脚、CAN 总线、电机 ID、方向、IMU 安装方向、机械零位和遥控器接收机配置。默认参数不保证适用于未经适配的硬件。

## 目录结构

```text
application/                  云台、CAN、遥控器、IMU 和应用任务
bsp/boards/                   CAN、SPI、I2C、LED、蜂鸣器、激光等板级驱动
components/algorithm/         姿态、滤波和数学算法
components/controller/        控制器实现
components/devices/           BMI088、IST8310、电机等设备驱动
components/support/           FIFO、CRC、内存和链表等通用组件
Drivers/                      STM32F4 HAL、CMSIS 和设备支持文件
Inc/、Src/                    CubeMX 生成的头文件和底层初始化代码
Middlewares/Third_Party/      FreeRTOS 源码
shoot/                        发射机构任务和驱动
Music/                        蜂鸣器提示音资源与任务
MDK-ARM/                      Keil 工程和构建产物
CONTROL_ADAPTATION.md         云台控制适配和现场调试记录
```

## 编译与下载

1. 安装 Keil MDK-ARM，并安装 STM32F4 对应的 Device Pack。
2. 用 Keil 打开 `MDK-ARM/04_F407_BMI088+M6020.uvprojx`。
3. 确认工程目标器件为 `STM32F407IGHx`，检查下载器、调试接口和 Flash 设置。
4. 执行 **Rebuild** 编译全部源文件。
5. 编译成功后使用 **Download** 烧录程序。

HEX、AXF 和中间文件位于 Keil 工程配置的输出目录，通常为：

```text
MDK-ARM/04_F407_BMI088+M6020/
```

工程目录中已有的 `uart6_can_debug.hex`、`uart6_can_debug_v2.hex` 等文件属于历史或调试构建产物。修改源码后请重新编译，不要直接使用旧 HEX 判断当前代码状态。

## FreeRTOS 任务概览

任务创建入口位于 `Src/freertos.c`，主要任务包括：

- `imuTask`：IMU 数据采集和姿态更新
- `gimbalTask`：云台主控制循环
- `Remote_rec_task`：遥控器数据接收与解析
- `shootTask`：摩擦轮和拨弹机构控制
- `musicTask`：蜂鸣器和提示音
- `test`：测试与调试任务

`application/gimbal_task.c` 的主循环按以下阶段组织：

```text
ControlPortInit
  -> GimbalInit
  -> GimbalSetMode
  -> GimbalObserver
  -> GimbalReference
  -> GimbalConsole
  -> GimbalSendCmd
  -> GimbalDebugLoop
```

## 控制链路

```text
遥控器 / 键盘 / 自动云台输入
  -> control_port
  -> gimbal_behaviour
  -> 目标角度、角速度和模式
  -> 控制器
  -> CAN 电机命令
```

```text
BMI088 / CAN 电机反馈
  -> observer
  -> 角度、角速度和电机状态
  -> 云台控制器
```

关键源码入口：

- `application/gimbal_behaviour.c/.h`：模式、行为和控制目标
- `application/gimbal_task.c/.h`：云台任务主循环
- `application/CAN_receive.c/.h`：CAN 接收和反馈解析
- `application/CAN_cmd_damiao.c/.h`：达妙电机命令
- `bsp/boards/bsp_can.c/.h`：CAN 初始化和底层收发
- `application/IMU_task.c/.h`：IMU 任务
- `application/control_port.c/.h`：遥控器、键盘和自动控制输入
- `application/AutoGimbal.c/.h`：自动云台接口

## 调试接口

工程包含串口打印、UART6 视觉/自动云台调试路径、CAN 调试报文以及 VOFA 风格数据输出。使用前请确认串口号、波特率、DMA 配置和上位机协议与当前硬件一致。相关控制适配记录见 [`CONTROL_ADAPTATION.md`](CONTROL_ADAPTATION.md)。

## 首次上电检查

1. 断开电机和发射机构动力电源，只连接调试器和主控，确认程序可以启动。
2. 检查 BMI088 SPI 通信、安装方向和姿态角变化方向。
3. 检查 CAN1/CAN2 的总线连接、终端电阻、波特率、电机 ID 和反馈报文。
4. 将云台置于安全位置，以低电流、低输出限制确认 yaw/pitch 正负方向。
5. 校准机械零位、遥控器中位、重力补偿和角度限位。
6. 单独测试云台，再测试摩擦轮和拨弹机构；确认急停、失联保护和失能逻辑有效。

## 参数与现场调试

- 修改控制增益前，先确认 IMU 坐标系、电机方向、反馈符号和 CAN ID 正确。
- 回水平偏差通常与机械安装零位和软件零位不一致有关，应先测量并记录真实零位。
- 每次只修改一类参数，并记录电源电压、负载、目标值、反馈值和输出。
- 保留可正常运行的 HEX 和参数记录，便于现场回退和对比。

## 常见问题

### 编译找不到头文件

请确认通过工程自带的 `.uvprojx` 打开项目，并检查 Include Paths 是否包含 `Inc`、`application`、`bsp/boards`、`components`、FreeRTOS 和 STM32 HAL 目录。

### 云台方向相反或上电抖动

立即断开动力电源，检查 IMU 坐标系、电机方向、反馈符号、CAN 电机 ID、机械零位和输出限幅。不要仅通过增大控制增益处理方向错误。

### 回水平后仍有固定偏角

检查机械安装零位与软件零位是否一致，并读取对应的 pitch/yaw 反馈值重新标定。完成标定后再调整控制参数。

## 许可与使用说明

本工程未声明统一的开源许可证。使用、修改或发布前，请确认所属团队和 STM32 HAL、CMSIS、FreeRTOS 等第三方组件的许可要求。现场调试时必须准备急停或断电措施，人员不要处于云台和发射机构运动范围内。
