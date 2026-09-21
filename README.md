# 轮腿机器人整车控制工程

本仓库包含 RoboMaster 轮腿机器人控制系统的两个核心嵌入式工程：

- `chassis_001/`：基于 STM32H7 的轮腿底盘控制工程
- `gimbal/`：基于 STM32F4 的云台与发射机构控制工程

两个工程分别运行在独立控制板上，通过电机总线、遥控器、视觉/自动控制接口和整车电源系统协同工作。

## 系统组成

```text
遥控器 / 键盘 / 视觉自动控制
             |
       +-----+-----+
       |           |
       v           v
  底盘控制板     云台控制板
 STM32H723     STM32F407
       |           |
       |           +--> yaw / pitch 云台
       |           +--> 摩擦轮 / 拨弹机构
       |
       +--> RM3508 轮毂电机
       +--> DM8009 腿部关节电机
       +--> VMC / LQR / PID 轮腿控制
```

## 工程对照

| 工程 | 主控 | 主要职责 | Keil 工程 |
| --- | --- | --- | --- |
| [chassis_001](chassis_001/) | STM32H723VGTx | 轮腿底盘、腿部关节、姿态与运动控制 | [CtrlBoard-H7_IMU.uvprojx](chassis_001/MDK-ARM/CtrlBoard-H7_IMU.uvprojx) |
| [gimbal](gimbal/) | STM32F407IGHx | 云台、发射机构、IMU 与 CAN 电机控制 | [04_F407_BMI088+M6020.uvprojx](gimbal/MDK-ARM/04_F407_BMI088+M6020.uvprojx) |

详细说明请分别查看：

- [底盘工程 README](chassis_001/README.md)
- [云台工程 README](gimbal/README.md)

## 底盘工程

底盘工程主要负责：

- 轮腿底盘运动控制
- 腿部关节和轮毂电机控制
- BMI088 姿态解算
- VMC、LQR、PID 等控制算法
- DR16 遥控器输入
- FDCAN 电机通信
- 裁判系统、客户端 UI、超级电容和电源监测

主要源码目录：

```text
chassis_001/Core/             CubeMX 初始化和 FreeRTOS 入口
chassis_001/User/APP/         底盘、IMU、遥控器和系统任务
chassis_001/User/Algorithm/   VMC、EKF、Mahony、Kalman、PID 等算法
chassis_001/User/Devices/     BMI088、RM 电机、DM 电机驱动
chassis_001/simulation/       底盘建模和控制仿真
```

## 云台工程

云台工程主要负责：

- yaw/pitch 双轴云台控制
- BMI088 姿态反馈
- M6020、DM4310 等 CAN 电机控制
- 遥控器、键盘和自动云台输入
- 摩擦轮、拨弹机构
- 蜂鸣器、激光、LED 和调试接口

主要源码目录：

```text
gimbal/application/           云台任务、行为、CAN 和输入处理
gimbal/bsp/boards/            CAN、SPI、I2C 和板级驱动
gimbal/components/            算法、控制器、设备和通用组件
gimbal/shoot/                 发射机构任务
gimbal/Music/                 提示音任务和资源
```

## 开发环境

两个工程均使用 Keil MDK-ARM / µVision 和 FreeRTOS。

| 工程 | 芯片支持包 | 配置文件 |
| --- | --- | --- |
| 底盘 | STM32H7 Device Pack | `chassis_001/CtrlBoard-H7_IMU.ioc` |
| 云台 | STM32F4 Device Pack | `gimbal/04_F407_BMI088+M6020.ioc` |

建议安装与工程匹配的 STM32 Device Pack，并使用工程自带的 `.uvprojx` 文件打开项目。不要直接新建 Keil 工程替代原工程，否则可能丢失头文件路径、宏定义、启动文件和下载配置。

## 编译顺序

### 1. 编译底盘

1. 打开 `chassis_001/MDK-ARM/CtrlBoard-H7_IMU.uvprojx`。
2. 确认目标器件为 `STM32H723VGTx`。
3. 执行 **Rebuild**。
4. 检查 HEX、AXF 和编译日志。

常见输出位置：

```text
chassis_001/build/CtrlBoard-H7_IMU/CtrlBoard-H7_IMU.hex
chassis_001/MDK-ARM/CtrlBoard-H7_IMU/
```

### 2. 编译云台

1. 打开 `gimbal/MDK-ARM/04_F407_BMI088+M6020.uvprojx`。
2. 确认目标器件为 `STM32F407IGHx`。
3. 执行 **Rebuild**。
4. 检查 HEX、AXF 和编译日志。

常见输出位置：

```text
gimbal/MDK-ARM/04_F407_BMI088+M6020/
```

已有的 HEX 文件可能是历史构建或调试版本。修改代码后应重新编译，不要仅凭文件名判断程序是否为当前版本。

## 整车联调建议

1. 分别确认两块控制板能够独立启动和下载。
2. 不连接动力电源，先确认调试串口、IMU、遥控器和 CAN/FDCAN 通信。
3. 底盘板先测试单个腿部关节和轮毂电机，再测试站立与移动。
4. 云台板先测试 yaw/pitch 单轴方向、零位和反馈，再测试摩擦轮与拨弹机构。
5. 确认所有电机 ID、反馈符号、机械零位、坐标系和通信波特率。
6. 低电流、低输出限制下进行底盘和云台联合测试。
7. 最后测试自动云台、发射机构、裁判系统和完整遥控器流程。

首次上电时必须准备急停或断电措施。测试人员不要处于腿部、轮组、云台和发射机构的运动范围内。

## 关键配置检查项

### 电机与通信

- 电机 ID 是否与代码一致
- CAN/FDCAN 波特率和过滤器是否匹配
- 电机反馈方向和输出方向是否一致
- 总线终端电阻、供电和接地是否可靠
- 是否启用离线检测和电机失能保护

### 传感器与坐标系

- BMI088 安装方向是否与代码坐标系一致
- 加速度和角速度静止数据是否正常
- yaw/pitch、底盘姿态正负方向是否正确
- 机械零位与软件零位是否一致
- 腿部长度、轮径和减速比参数是否正确

### 控制与安全

- 遥控器中位和失联行为是否正确
- 输出限幅、电流限制和角度限位是否有效
- 急停、断电和电机失能逻辑是否可用
- 调参时是否保留了可回退的 HEX 和参数记录

## 调试资料

- [底盘控制适配记录](chassis_001/CHASSIS_CONTROL_ADAPTATION.md)
- [云台控制适配记录](gimbal/CONTROL_ADAPTATION.md)
- [底盘 README](chassis_001/README.md)
- [云台 README](gimbal/README.md)

## 使用说明

本仓库未声明统一的开源许可证。使用、修改或发布前，请确认项目所属团队以及 STM32 HAL、CMSIS、FreeRTOS 等第三方组件的许可证要求。

修改自动生成代码或硬件配置前，建议先保留可运行版本，并记录修改内容、编译版本、测试电压、负载和现场现象。

