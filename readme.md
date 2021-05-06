
## 概述

- 这份代码完全基于 “RoboMaster 竞赛机器人 2020自组版” ，你可以在：
- “ [Development-Board-C-Examples-20](https://github.com/RoboMaster/Development-Board-C-Examples/tree/master/20.standard_robot )”中找到它的原型。
- 可以说，笔者所做的事情就是如何把一辆 ”大疆步兵车“ 改造成 ”RoboCup中型组足球机器人“。
- 毫不夸张的说，没有大疆的开源步兵，就没有今天的中型组足球机器人。
- 你看到的这份文档基于 ”[RoboRTS-Firemare](https://github.com/RoboMaster/RoboRTS-Firmware)“
- 还有一部分文档来源于 ”[RoboMaster 竞赛机器人 2020自组装版A型](https://www.robomaster.com/zh-CN/products/components/detail/2711)“
- en doc   [readme](doc/en/readme.md)

### 软件环境

 - Toolchain/IDE : MDK-ARM V5 / arm-none-eabi
 - package version: STM32Cube FW_F4 V1.24.0
 - FreeRTOS version: 10.0.0
 - CMSIS-RTOS version: 1.02

### 编程规范

- 变量和函数命名方式遵循 Unix/Linux 风格
- chassis\_task与catch\_task是强实时控制任务，优先级最高，禁止被其他任务抢占或者阻塞
- 不需要精确计时的任务，采用自行实现的软件定时器实现，定时精度受任务调度影响

### 注意事项

1.如果你是第一次拿C板烧录这份代码，你的蜂鸣器可能会以一种无比令人烦躁的频率高频振动，你可以先烧录这份代码“ [Development-Board-C-Examples-17](https://github.com/RoboMaster/Development-Board-C-Examples/tree/master/17.chassis_task) ”，不得不说，这是一个无比奇怪的BUG，如果你的问题没有解决，记得reset一下或者重新上一下电。

2.车辆正前方是x轴，俯视图下，x轴逆时针旋转90°为y轴，左前，左后，右后，右前，左持球，右持球分别代表1~6号电机。

### 兼容2019年车体结构
打开 appcfg.h 文件的宏 ICRA2019 可以使用2019年车体结构参数，包括轮距轴距，云台轴向等。

### 车辆校准方法

- 使用遥控器进行开始校准

- 第一步:遥控器的两个开关都打到下

- 第二步:两个摇杆打成\../,保存两秒.\.代表左摇杆向右下打.

- 第三步:摇杆打成./\. 开始陀螺仪校准

- 或者摇杆打成'\/' 开始云台校准

- 或者摇杆打成/''\ 开始底盘校准

### 模块离线说明

当车辆的某个模块离线时，可以根据声光指示进行问题定位

蜂鸣器鸣叫次数按照离线模块的优先级进行错误指示，例如底盘电机优先级高于持球电机，如果同时发生离线，先指示当前离线设备是底盘电机

模块离线对应的状态如下，数字对应蜂鸣器每次鸣叫的次数，按照优先级排序：

#### 遥控器离线

此时红灯常亮，所有执行器失效

#### 底盘模块

1. 左前轮电机掉线
2. 左后轮电机掉线
3. 右后轮电机掉线
4. 右前轮电机掉线

#### 持球模块

5. 持球 LEFT 电机掉线
6. 持球 RIGHT 电机掉线

#### 妙算心跳离线

当右上角拨杆开关打下时，若没有收到妙算心跳，此时蓝灯常亮

### 文档

- 协议文档  [protocol](doc/ch/protocol.md)
- protocol [document](doc/en/protocol.md)

## 快速开始

### 硬件接口

主控板使用国际开发板 C 型，各个功能接口的位置如下：

![](doc/image/hardware.png)

**云台接口**
17: pwm pin
18: trigger pin

**底盘接口**
19: firmware config pin.

### 功能模块

#### 手动模式：

提供遥控器基础控制。

#### 全自动模式：

这种模式下底盘、云台、发射机构受到上层 PC 的完全控制，完全控制包含对这些执行机构以具体物理单位的控制。

#### 操作档位说明：

##### 手动档

遥控器控制（底盘跟随云台）：右拨杆上
遥控器控制（云台跟随地盘）：右拨杆中

- 开、关摩擦轮（左拨杆上拨）
- 单发、连发射击（左拨杆下拨）

##### 自动档

正常比赛时使用（拨杆右下）

左拨杆位置对应功能：

- 上：摩擦轮打开，其他全接管
- 中：摩擦轮关闭，其他全接管
- 下：只具有单发功能

## 程序说明

### 程序体系结构

#### 体系框架

1. 使用免费及开源的 freertos 操作系统，兼容其他开源协议 license；
2. 使用标准 CMSIS-RTOS 接口，方便不同操作系统或平台间程序移植；
3. 提供一套抽象步兵机器人bsp，简化上层逻辑；

**application**：上层应用任务，包括系统任务

**bsp**：C型开发板适配包

**components**：通用机器人模块，包括命令行，驱动模块和系统组件

**doc**：说明文档

**MDK-ARM**：armcc工具链，注意：未购买license最多只能编译20kb大小固件

**tools**: cmake gnu toolchain. You should install make, cmake, arm-none-eabi and set env value.

### 软件体系

固件提供统一的机器人软件栈，所有业务逻辑包含在application中，使用观察者模式分发信息，软件框架如下：

![](doc/image/software.png)

### 硬件体系

1. 主控 MCU：STM32F407IGHx，配置运行频率180MHz
2. 模块通信方式：CAN；CAN设备：电机电调、陀螺仪模块
3. 上下层通信方式：USB虚拟串口
4. 麦轮安装方式：O型

### 协议数据

#### 数据分类

协议数据按照通信方向可以分为两大类：

底层发送给上层的数据：

1. 反馈信息：包含各个机构传感器反馈信息、底层计算出来的一些反馈信息；
2. 底层状态信息：包含底层设备运行状态、底层对上层数据的一些响应等；
3. 转发数据：包含裁判系统的全部信息、服务器端的自定义信息；

底层接收的上层数据：

1. 控制信息：上层对底层 3 个执行机构的控制信息；

