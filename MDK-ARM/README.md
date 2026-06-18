# R2_H 工程接手 README

本文档用于后续 Codex/IDE 会话快速接手当前工程。当前工作目录通常在：

- 工程根目录：`C:\Users\随波\Downloads\R2_H\R2_H`
- Keil 工程目录：`C:\Users\随波\Downloads\R2_H\R2_H\MDK-ARM`
- Keil 工程文件：`MDK-ARM\R2_H.uvprojx`

当前目录下原有 `4305_continue_readme.md` 是 4305 移植过程记录；本文档是更完整的整机接手说明。

## 一句话概览

这是一个基于 STM32F407ZGTx 的 R2 机器人控制工程，使用 STM32 HAL、CMSIS-RTOS2/FreeRTOS、Keil MDK-ARM 构建。主要控制对象包括：

- DJI 3508/C620/C610 电机：底盘、ID5/ID6 小轮/升降相关、CAN2 上的部分机构电机。
- 达妙电机：CAN2 上 ID 0x01/0x02/0x03，当前已承担原部分 3508/脉塔机构职责。
- 4305 电机：通过 `comm_can.c/.h` 移植模块控制，当前主要保留手动零点接口。
- 脉塔 MYACTUATOR：仍保留 CAN2 协议封装和反馈读取接口。
- W5500 网口控制、ELRS/CRSF 遥控器、TinyF 激光测距、DM-IMU。

## 主要目录

- `Core/Src/main.c`：HAL 外设初始化、CAN 初始化、PID 初始化、ELRS/W5500 启动、FreeRTOS 启动。
- `Core/Src/freertos.c`：任务创建、模式切换、底盘/执行机构控制主循环、达妙/4305 零点任务、监控任务。
- `Core/Src/can.c`：CAN1/CAN2 初始化、滤波器、GPIO、NVIC、中断通知。
- `Core/Src/motor_3508_can.c`：CAN 接收回调、3508 反馈解析、3508 电流指令发送、达妙/脉塔/DM-IMU CAN 封装。
- `Core/Src/motor_3508_pid.c`：3508 PID 参数初始化、速度环、角度环、总编码器计算。
- `Core/Inc/motor_3508.h`：3508 逻辑 ID 到 CAN 总线/物理 ID 的映射，以及达妙/脉塔/IMU 接口声明。
- `Core/Src/rc.c`：ELRS/CRSF 流式解析，NET/RC/SAFE 输入源仲裁。
- `Core/Src/W5500_USER.c`：W5500 Socket 数据接收、上位机 NET 控制帧解析。
- `Core/Src/auto_control.c`：自动动作流程、达妙姿态下发、自动底盘速度接管。
- `Core/Src/comm_can.c`、`Core/Inc/comm_can.h`：4305 CAN 通信移植模块。

## 构建与当前状态

常用构建方式：

```powershell
E:\MDK\UV4\UV4.exe -b R2_H.uvprojx -j0 -o build_output.log
```

最近一次 `build_output.log` 显示：

- 0 Error
- 12 Warning
- Warning 主要是中文字符串在 ARMCC 里的 multibyte 编码警告，不是当前 3508 失效的直接原因。

查看工作区：

```powershell
git status --short
git diff --stat
```

当前看到的未提交改动只在：

- `MDK-ARM/.vscode/c_cpp_properties.json`
- `MDK-ARM/RTE/_R2_H/RTE_Components.h`

核心控制代码当前没有工作区脏改。

## 上电初始化顺序

`main.c` 的关键顺序：

1. `HAL_Init()`、`SystemClock_Config()`
2. GPIO、USART、DMA、CAN1、CAN2 初始化
3. `CommCan_Init()`
4. `Motor3508_PID_Init()`
5. `ELRS_UART2_Start()`
6. `RC_NetControl_Enable(1U)`
7. W5500 初始化
8. `osKernelInitialize()`
9. `MX_FREERTOS_Init()`
10. `osKernelStart()`

注意：`RC_NetControl_Enable(1U)` 会启用 NET/RC/SAFE 输入仲裁。NET 新鲜时优先 NET；NET 超时后回退 RC；两者都没有有效帧时进入 SAFE。

## FreeRTOS 任务

`MX_FREERTOS_Init()` 当前创建：

- `ModeChangeTaskFunction` / `CommTask`：W5500 socket 状态维护、接收数据处理。
- `MotorControlTaskFunction` / `ControlTask`：10 ms 周期主控制任务。
- `SystemMonitorTaskFunction` / `MonitorTask`：20 ms 周期，当前刷新并打印达妙 0x03 扭矩反馈。
- `PressureSensorTaskFunction` / `PressureTask`：气压/温度读取占位。
- `MyActDamiaoZeroTaskFunction`：ch8 上升/切换到 3 时，对达妙 0x01/0x02/0x03 写当前位置零点。

当前被显式关闭/未创建：

- `DMTaskHandle = NULL`
- `Motor4305ZeroTaskHandle = NULL`

## 输入源与模式

输入源定义在 `rc.h`：

- `RC_INPUT_SOURCE_SAFE`：NET/RC 都不可用，通道回安全默认值。
- `RC_INPUT_SOURCE_NET`：使用 W5500 上位机下发通道。
- `RC_INPUT_SOURCE_RC`：使用 ELRS/CRSF 遥控器通道。

SAFE 模式下 `rc.c` 会把摇杆通道 0~3 置 0，开关通道 4~9 置 1，同时 `remote_data_ready = 0`。

整机模式由 `freertos.c` 中 `MODE` 表示：

- `MODE_LIFT_CONTROL = 1`
- `MODE_CUBE = 2`
- `MODE_WEAPON = 3`

`MotorControl_UpdateMode()` 使用 ch5 切换模式：

- ch5 = 1：升降模式
- ch5 = 2：方块模式
- ch5 = 3：武器模式
- SAFE 下不切换模式

## 3508 电机映射

`motor_3508.h` 中 `motor_id_map` 定义 12 个逻辑电机：

| 逻辑 ID | 数组下标 | CAN | 物理 ID | 当前用途/备注 |
|---|---:|---|---:|---|
| MOTOR_LOGIC_1 | 0 | CAN1 | 1 | 底盘轮 |
| MOTOR_LOGIC_2 | 1 | CAN1 | 2 | 底盘轮 |
| MOTOR_LOGIC_3 | 2 | CAN1 | 3 | 底盘轮 |
| MOTOR_LOGIC_4 | 3 | CAN1 | 4 | 底盘轮 |
| MOTOR_LOGIC_5 | 4 | CAN1 | 5 | ID5 小轮/升降相关速度环 |
| MOTOR_LOGIC_6 | 5 | CAN1 | 6 | 当前跟随 ID5，速度取反 |
| MOTOR_LOGIC_7 | 6 | CAN2 | 1 | 当前在速度控制中强制零输出 |
| MOTOR_LOGIC_8 | 7 | CAN2 | 2 | 角度环 |
| MOTOR_LOGIC_9 | 8 | CAN2 | 3 | 角度环 |
| MOTOR_LOGIC_10 | 9 | CAN2 | 4 | 角度环 |
| MOTOR_LOGIC_11 | 10 | CAN2 | 5 | 角度环 |
| MOTOR_LOGIC_12 | 11 | CAN2 | 6 | 角度环 |

3508 反馈帧：

- 反馈标准 ID：`0x201` 到 `0x208`
- 解析入口：`HAL_CAN_RxFifo0MsgPendingCallback()` -> `Motor3508_ParseFeedback()`
- 逻辑 ID 由 `(CAN 句柄, 物理 ID)` 查表得到。

3508 控制帧：

- 物理 ID 1~4：标准 ID `0x200`
- 物理 ID 5~8：标准 ID `0x1FF`
- 发送入口：`Motor3508_Send_All_Cmd()`
- CAN1/CAN2 各自独立发送 `0x200`、`0x1FF`。

## 3508 控制链路

主链路在 `MotorControlTaskFunction()` 中，周期 10 ms：

1. `input_source = RC_GetInputSource()`
2. 根据输入源处理 SAFE/NET/RC 状态
3. 根据 ch5 更新模式
4. 执行当前模式的自动/气动动作
5. `Chassis_CalcVelocity()` 计算底盘 vx/vy/vw
6. `AutoControl_Process()` 更新自动流程
7. `Chassis_ApplyAutoOverride()` 应用自动流程对底盘的接管
8. `Chassis_CalcMotorTargetSpeed()` 计算底盘 ID1~ID4 目标转速
9. `Chassis_UpdateMotors()` 写入 ID1~ID4 目标
10. `MotorControl_UpdateID5()` 写入 ID5 目标
11. `MotorControl_UpdateID6AsID5()` 将 ID6 设为 ID5 反向目标
12. `MotorControl_UpdateAngleTargets()` 写入 ID8~ID12 角度目标
13. `MotorControl_Run3508Control()` 运行角度环、速度环并发送 CAN 指令

`MotorControl_Run3508Control()` 当前行为：

- 先把下标 6~11 的 `target_speed` 清零。
- 然后调用 `Motor3508_AngleControl()`，只为 ID8~ID12 根据 `target_angle` 再生成 `target_speed`。
- 最后调用 `Motor3508_SpeedControl()` 统一算 `can_cmd` 并发送。

`Motor3508_SpeedControl()` 当前行为：

- 遍历 12 个逻辑电机。
- 如果是 `MOTOR_LOGIC_7`，强制 `target_speed = 0` 且 `can_cmd = 0`。
- 其它电机使用速度 PID 输出 CAN 电流指令。
- 最后调用 `Motor3508_Send_All_Cmd()`。

## 当前最重要的 3508 注意点

1. 如果输入源是 SAFE，底盘摇杆量为 0，很多目标会自然变成 0，看起来像“电机驱不动”。
2. `MOTOR_LOGIC_7` 当前被软件强制零输出，无论目标怎么设都不会动。
3. ID8~ID12 当前不是直接速度环控制，而是角度环。只有 `target_angleID8`~`target_angleID12` 与反馈角度存在误差时，才会生成速度目标。
4. ID5 只有 `MODE_LIFT_CONTROL` 下由 ch1 映射速度；其它模式下会被置 0。
5. ID6 固定取 ID5 目标速度的相反数。
6. 最近一次提交 `218dd2a` 主要把监控任务改成了达妙 0x03 扭矩刷新/打印，并没有直接改 3508 主控制逻辑。
7. 监控任务现在每约 20 ms 会在 CAN2 上重发一次达妙 0x03 最近目标帧，用于触发达妙反馈；这会增加 CAN2 总线/邮箱占用，但不应影响 CAN1 上的底盘 ID1~ID6。
8. `printf` 走 USART1 的 `fputc()`，单字节阻塞发送；监控任务优先级低，不太像直接卡死高优先级电机任务，但会占用串口调试输出，并把原来 ID5/ID6 的调试打印替换掉。

## 3508 无法驱动时的排查顺序

优先按这个顺序查，能最快区分是“软件目标为 0”还是“CAN/硬件不通”：

1. 确认输入源不是 SAFE。
   - 观察 `RC_GetInputSource()`。
   - 打印 `RC_GetNetAgeMs()`、`RC_GetRcAgeMs()`。
   - 打印 `elrs_rx_event_cnt`、`elrs_frame_ok_cnt`、`elrs_frame_fail_cnt`。
   - 如果都没有新鲜帧，控制任务会正常把多数目标清零。

2. 打印目标值和反馈值。
   - 底盘：`motor3508_group.motors[0..3].target_speed` 和 `.speed`
   - ID5/ID6：`MOTOR_LOGIC_5`、`MOTOR_LOGIC_6` 的 target/actual
   - CAN2 角度环：`target_angleID8`~`target_angleID12`、对应 `total_ecd`

3. 打印 `can_cmd`。
   - 如果 `target_speed` 非 0 但 `can_cmd` 仍为 0，查 PID 初始化/反馈/限幅。
   - 如果 `can_cmd` 非 0 但电机不动，查 CAN 发送/电调/接线/电源。

4. 查 CAN 发送状态。
   - 使用 `Simple_CAN_Check()` 打印 CAN1/CAN2 state、error、free mailbox。
   - 注意 `Motor3508_Send_All_Cmd()` 只在 mailbox 空闲时发送；邮箱长期为 0 会跳过发送。

5. 查 CAN 反馈。
   - 如果 `.speed`、`.ecd` 完全不更新，说明没有收到 3508 反馈。
   - 查 3508 电调 ID、CANH/CANL、终端电阻、CAN 波特率、电调电源、STM32 CAN 引脚。

6. 单独判断 CAN1/CAN2。
   - CAN1：底盘 ID1~ID4、ID5/ID6。
   - CAN2：ID7~ID12，同时还共享达妙、脉塔、4305、IMU 相关通信。
   - 如果只有 CAN2 3508 不动，重点查 CAN2 总线负载、邮箱占用、物理接线和 ID 冲突。

## 针对“之前 3508 没问题，现在都没法驱动”的当前判断

从代码静态检查看，3508 底层发送、反馈解析、PID 初始化、CAN 初始化都还在，编译也通过。因此更像是以下几类问题之一：

1. 输入源处于 SAFE。
   - `main.c` 上电启用了 `RC_NetControl_Enable(1U)`。
   - 如果 W5500 没发有效帧且 ELRS/CRSF 没解析到有效帧，`RC_GetInputSource()` 会返回 SAFE。
   - SAFE 下摇杆通道为 0，底盘目标为 0；ID5 非升降模式也为 0；角度环目标默认 0。

2. 目标被当前业务逻辑清零。
   - ID7 被 `Motor3508_SpeedControl()` 强制零输出。
   - `MotorControl_Run3508Control()` 会先把 ID7~ID12 的速度目标清零，再只让 ID8~ID12 角度环重新生成速度。
   - ID5 只有升降模式下 ch1 才能驱动；ID6 只是 ID5 反向跟随。

3. CAN2 被新设备/新任务共享后更容易出现邮箱/总线问题。
   - 当前 CAN2 同时跑 3508、达妙、脉塔、4305、DM-IMU。
   - 最新监控任务会周期重发达妙 0x03 目标帧并打印扭矩。
   - 若问题只发生在 CAN2 上，建议临时关闭监控任务中的 `CAN2_Refresh_DAMIAO_PositionVelocityCmd()`，看 CAN2 3508 是否恢复。
   - 若需要观察 ID5/ID6，先恢复提交 `218dd2a` 前后被注释掉的 target/actual 打印，避免只看到达妙扭矩日志。

4. 如果所有 CAN1 3508 也完全不动，优先查输入源和 CAN1 反馈。
   - 若 `target_speed` 一直为 0，是软件输入/模式问题。
   - 若 `target_speed` 非 0、`can_cmd` 非 0、但 `.speed` 不更新，是 CAN/电调/硬件链路问题。

## 建议临时调试打印

在 `SystemMonitorTaskFunction()` 中可以临时恢复/增加这些打印。调完后再关掉，避免串口输出影响时序。

```c
printf("src:%d net:%lu rc:%lu ch:%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
       (int)RC_GetInputSource(),
       (unsigned long)RC_GetNetAgeMs(),
       (unsigned long)RC_GetRcAgeMs(),
       (int)RC_Receive_ch(0), (int)RC_Receive_ch(1),
       (int)RC_Receive_ch(2), (int)RC_Receive_ch(3),
       (int)RC_Receive_ch(4), (int)RC_Receive_ch(5),
       (int)RC_Receive_ch(6), (int)RC_Receive_ch(7),
       (int)RC_Receive_ch(8), (int)RC_Receive_ch(9));
```

```c
printf("m:%d,%d,%d,%d cmd:%d,%d,%d,%d fb:%d,%d,%d,%d\r\n",
       (int)motor3508_group.motors[0].target_speed,
       (int)motor3508_group.motors[1].target_speed,
       (int)motor3508_group.motors[2].target_speed,
       (int)motor3508_group.motors[3].target_speed,
       (int)motor3508_group.motors[0].can_cmd,
       (int)motor3508_group.motors[1].can_cmd,
       (int)motor3508_group.motors[2].can_cmd,
       (int)motor3508_group.motors[3].can_cmd,
       (int)motor3508_group.motors[0].speed,
       (int)motor3508_group.motors[1].speed,
       (int)motor3508_group.motors[2].speed,
       (int)motor3508_group.motors[3].speed);
```

## 常用搜索命令

```powershell
rg -n "Motor3508|motor3508_group|target_speed|target_angle|HAL_CAN|CAN2_Send" ..\Core\Src ..\Core\Inc
```

```powershell
rg -n "RC_GetInputSource|RC_NetControl|RC_Receive_ch|SAFE|NET|CRSF" ..\Core\Src ..\Core\Inc
```

```powershell
rg -n "DAMIAO|MYACTUATOR|4305|CommCan|DMIMU" ..\Core\Src ..\Core\Inc
```

```powershell
git log --oneline -n 20
git show --stat --oneline HEAD
```

## 接手优先级

如果下一次继续修 3508，建议先做最小闭环验证：

1. 在监控任务打印 `RC_GetInputSource()` 和 ch0~ch9，确认不是 SAFE。
2. 打印 ID1~ID4 的 `target_speed/can_cmd/speed`。
3. 若目标和电流命令正常，调用 `Simple_CAN_Check()` 看 CAN state/error/mailbox。
4. 若 CAN1 正常而 CAN2 异常，临时关闭达妙扭矩刷新打印，单独验证 CAN2 3508。
5. 若确认是业务逻辑导致不能动，再按实际需求恢复 ID7 或把 ID8~ID12 改回速度环/手动控制入口。
