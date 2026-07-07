# Robo Arm Control

## 当前固定放置版本

- UART 分工：UART2 只接相机坐标 `AA55`；UART4 接动作指令 `AA99` 并回传状态；UART1 只做 VOFA 文本自测。
- 抓取逻辑：如果已经收到过相机坐标，`grab/0x01` 后等待下一帧相机坐标再抓；如果从未收到相机坐标，则直接使用 `SELF_TEST_BOX_X/Y/Z_MM` 默认箱子坐标抓取。
- 抓取完成后：机械臂不回正前方，而是把箱子悬空停在抓取侧，悬空高度由 `CARRY_HOVER_Z_MM` 配置。
- 放置逻辑：不再接收外部放置坐标。`put 1` / `0x02 param=0x10` 使用 `FIXED_PLACE_LAYER1_X/Y/Z_MM`；`put 2` / `0x02 param=0x20` 使用 `FIXED_PLACE_LAYER2_X/Y/Z_MM`。
- 放置路径：收到 `put` 后，先移动到正前方过渡点 `FIXED_PLACE_FRONT_X/Y/Z_MM`，再前往固定放置点上方，最后下压到对应固定 Z 释放。

STM32G474 机械臂控制工程，用于机械狗平台上的箱子抓取、搬运和分层放置。工程基于 FreeRTOS、STM32 HAL、FDCAN、大然电机库和 Ruckig 关节空间轨迹生成。

调参和现场测试说明已单独整理到 [调参文档](调参文档/README.md)。根目录 README 只维护工程总览、模块结构和开发入口。

## 1. 当前能力

- 自动抓取流程：接收视觉坐标，等待抓取指令，移动到箱子，吸取，抬升，等待放置指令，再按层数移动并释放。
- UART1 调试：支持 VOFA/串口助手文本命令、单电机测试、气泵测试、自发自收流程测试。
- UART2 视觉：只接收相机坐标 `AA55`。
- UART4 指令/状态：接收小电脑动作指令 `AA99`，并回传抓到、放下、超限位状态。
- 分层放置：UART4 `AA 99 02 10/20 ...` 或 UART1 `put 1/put 2` 决定放第一层/第二层；二层放置有专门的底盘单独旋转避碰流程。
- Ruckig 平滑运动：关节空间 jerk-limited 轨迹，每 20ms 下发一次关节角。
- 抬升 IK 失败自动回收：抓取后抬升如果 IK failed，会把 XY 朝原点回收一段距离后重试。

## 2. 目录结构

```text
Core/
  Inc/                 STM32CubeMX 生成的 HAL 头文件
  Src/                 STM32CubeMX 生成代码和系统入口

User/
  Inc/                 用户模块头文件
  Src/                 用户模块实现

ruckig/               Ruckig 轨迹库
调参文档/             调参、VOFA、自发自收、视觉模拟、故障排查说明
```

关键用户模块：

| 模块 | 文件 | 作用 |
| --- | --- | --- |
| 全局类型 | `User/Inc/types.h` | 工作模式、状态机、坐标、系统上下文 |
| 配置参数 | `User/Inc/config.h` | 抓取、放置、运动、调试参数 |
| 状态机 | `User/Src/state_machine.c` | 自动抓取和放置流程 |
| 运动控制 | `User/Src/motion.c` | IK/FK 调用、Ruckig 运动封装、坐标转换 |
| Ruckig 封装 | `User/Src/ruckig_smooth.cpp` | 三轴关节空间轨迹生成 |
| 串口通信 | `User/Src/myuart.c` | UART1/2/4 协议解析和命令处理 |
| 气泵 | `User/Src/pump.c` | 气泵 GPIO 控制 |
| CAN | `User/Src/DrEmpower_can.c` | 大然电机 CAN 控制库 |

## 3. 核心流程

自动模式主流程：

```text
IDLE
  -> MOVE_TO_BOX1
  -> GRAB_BOX1
  -> LIFT_BOX1
  -> MOVE_TO_PLACE
  -> RELEASE_ALL
  -> IDLE
```

关键行为：

- 视觉坐标只更新箱子坐标缓存，不直接抓取。
- 抓取需要外部动作指令，UART1 自测时对应 `grab`。
- 抓取完成后会汇报已抓取，然后保持安全携带姿态等待狗到达放置区。
- 放置需要外部动作指令；UART4 使用 `AA 99 02 10/20 checksum 0D`，UART1 自测对应 `put 1` 或 `put 2`。
- `STATE_IDLE` 和放置悬停等待不会因为等待狗移动而误超时；实际运动函数仍保留内部超时和错误返回。

## 4. 构建

当前工程使用 CMake 构建。常用命令：

```powershell
cmake --build build\Debug
```

构建产物：

```text
build/Debug/Dr_try.elf
```

如果修改了 CubeMX 配置或工具链配置，以实际 CMake 配置和 STM32CubeCLT 环境为准。

## 5. 调参入口

所有现场调参、测试命令、故障排查集中在：

[调参文档/README.md](调参文档/README.md)

其中包括：

- UART1 文本命令
- VOFA/串口助手使用
- 自发自收测试
- 视觉坐标模拟
- `put 1` / `put 2` 分层放置
- 电机3角度取反说明
- 抓取 IK 失败自动回收重试
- 常见 `ret=-11`、Ruckig 超时、状态卡住排查

后续新增调参经验时，优先更新该文件，不要在根目录新增零散 Markdown。

## 6. 重要实现说明

### Ruckig 起点

`Motion_MoveToXYZ_RuckigSmooth()` 的轨迹起点使用软件记忆角：

```c
current_joint_0
current_joint_1
current_joint_2
```

不是每次通过大然 `get_angle()` 实时读取。这样可以避免 CAN 回读阻塞，但要求每次运动结束后软件记忆值与实际电机位置保持一致。

### 电机3取反

电机3安装方向与数学定义相反。FK/IK 仍使用数学角度，只有下发给电机时取反：

```c
set_angle(ID_SMALL, -theta2, ...);
```

### 二层放置

二层放置会先保持 Z 不变，只旋转底盘到放置方向，然后再移动到放置点上方，减少箱子横向扫到第一层的风险。

### IK 失败回收

抓取后抬升阶段如果返回 `-11`，会把箱子 XY 朝原点回收 `PICK_IK_RETRY_PULLBACK_MM`，最多重试 `PICK_IK_RETRY_MAX_COUNT` 次。

## 7. 开发注意事项

- 现场调参数优先改 `User/Inc/config.h`。
- 修改状态机前先确认是否会影响 `STATE_MOVE_TO_PLACE` 的悬停等待逻辑。
- 不要在 UART 接收中断里做重计算或大量 `printf`；重活应放到任务上下文。
- 调试 CAN 回读时谨慎使用 `get_angle()`，频繁查询可能增加总线压力。
- 运动相关改动必须至少跑一次构建，并通过 UART 日志确认状态转换路径。

## 8. 当前已知编译警告

工程当前可能仍有一些历史 warning，例如：

- `motion.c` 中未使用变量。
- `DrEmpower_can.c` 中部分 `printf` 格式与 `uint32_t` 类型不完全匹配。
- `stm32g4xx_it.c` 中 `printf` 声明相关 warning。

这些 warning 不属于本 README 整理范围。后续如果要清理，建议单独提交，避免和调参逻辑混在一起。
