# 4305 电机移植交接说明

本文档用于在另一个 Codex/IDE 会话中继续当前工程工作。

## 当前工程

- 工程路径：`C:\Users\随波\Downloads\R2_H\R2_H`
- Keil 工程目录：`C:\Users\随波\Downloads\R2_H\R2_H\MDK-ARM`
- 主要代码目录：
  - `Core/Src/freertos.c`
  - `Core/Src/motor_3508_can.c`
  - `Core/Src/comm_can.c`
  - `Core/Inc/comm_can.h`
  - `Core/Inc/motor_3508.h`

## 当前目标状态

4305 电机已经从原先误写的 `ZE300` 命名更正过来。

命名约定：

- 注释/文字里使用 `4305`
- C 标识符不能以数字开头，所以变量、宏、任务名使用：
  - `MOTOR4305_...`
  - `Motor4305...`

已确认：

- `Core/Src`、`Core/Inc`、`MDK-ARM/R2_H.uvprojx` 中已经搜不到 `ZE300` / `ze300`
- `comm_can.c` / `comm_can.h` 是新移植进来的 4305 CAN 通信模块
- `R2_H.uvprojx` 中已经加入 `comm_can.c`

## 4305 当前控制逻辑

4305 电机当前只保留“手动设置当前位置为零点”的 FreeRTOS 任务。

位置：

- `Core/Src/freertos.c`

关键定义：

```c
#define MOTOR4305_CAN_ID               0x04U     // 4305 标准帧 ID
```

当前任务：

```c
Motor4305ZeroTaskFunction
```

任务行为：

1. 上电后创建任务。
2. 任务内部调用 `CommCan_Init()` 初始化 4305 通信模块。
3. 持续检测遥控器 `ch8`。
4. 当 `ch8` 从非 `3` 上升/切换到 `3` 时：
   - 调用 `CommCan_SetZeroByCurrentRawAngle(MOTOR4305_CAN_ID);`
   - 设置当前机械位置为 4305 电机零点。

注意：

- 这个任务现在只负责“设置零点”。
- 不再自动转 30 度。
- 不再发送失能命令。
- 任务不再在设置零点后退出，会继续检测下一次 `ch8` 上升/切换到 `3`。

## 4305 CAN 模块

文件：

- `Core/Src/comm_can.c`
- `Core/Inc/comm_can.h`

主要接口：

```c
void CommCan_Init(void);
void CommCan_ParseRxFrame(CAN_HandleTypeDef *hcan, CAN_RxHeaderTypeDef *rxHeader, uint8_t *rxData);
void CommCan_SetZeroByCurrentRawAngle(uint16_t dev_id);
```

回包缓存变量：

```c
MOTOR4305_CANBACK_DATA
```

原先叫 `ZE300_CANBACK_DATA`，现在已经改名。

## CAN 接收入口

文件：

- `Core/Src/motor_3508_can.c`

在 `HAL_CAN_RxFifo0MsgPendingCallback()` 中已经加入：

```c
CommCan_ParseRxFrame(hcan, &rx_header, rx_data);
```

用途：

- 让 4305 的 comm_can 移植模块可以解析 CAN 回包。
- 该回调同时还处理 3508、脉塔、达妙 IMU 等 CAN 回包。

## CAN 总线和硬件结论

之前 4305 没有回包/不动，最后确认是 CANH/CANL 接反导致。

修正接线后：

- 4305 可以收到指令并达到预期效果。
- CAN2 总线本身已经通过 3508 电机验证过，不是总线坏。

当前 4305 使用：

- CAN 总线：CAN2
- 标准帧 ID：`0x04`

## 已清理内容

之前排查过程中加过大量打印，例如：

- `[ZE300 MON]`
- `[ZE300 TX]`
- `[ZE300 RX STATE]`
- `[CAN2 3508]`

这些中间调试打印已经按要求清理掉。

如果后续再次排查 4305，建议临时在以下位置加打印：

- `CommCan_SetZeroByCurrentRawAngle()`
- `_Transmit()`
- `CommCan_ParseRxFrame()`
- `Motor4305ZeroTaskFunction()`

## 重要历史记录

之前曾经实现过：

- 上电等待一会
- 设置当前为零点
- 自动转 30 度位置环

后来用户要求改成：

- 任务只负责设置零点
- 触发条件为 `ch8 == 3`
- 设置完成后不退出任务
- 不自动转 30 度

所以如果后续要恢复“转 30 度”，应重新在任务中添加 4305 位置环指令，而不是误以为当前代码还会自动转。

## 常用检查命令

在 `MDK-ARM` 目录执行：

```powershell
rg -n "ZE300|ze300" ..\Core\Src ..\Core\Inc ..\MDK-ARM\R2_H.uvprojx
```

期望：无输出。

```powershell
rg -n "4305|Motor4305|MOTOR4305" ..\Core\Src ..\Core\Inc
```

用于查看当前 4305 相关代码。

```powershell
git status --short
```

查看当前改动。

## 下一会话建议入口

如果要继续改 4305 零点/位置控制：

1. 先看 `Core/Src/freertos.c` 的 `Motor4305ZeroTaskFunction()`。
2. 再看 `Core/Src/comm_can.c` 中 `CommCan_SetZeroByCurrentRawAngle()` 和相关位置控制接口。
3. 如果没有回包，检查 `Core/Src/motor_3508_can.c` 的 `CommCan_ParseRxFrame()` 是否仍在 CAN 接收回调里。
4. 确认硬件 CANH/CANL 没有再次接反。
