# 机械臂调参和现场测试指南

本文档整合原来的 VOFA 测试、视觉模拟、测试模式、电机3取反和现场排查说明。后续调参相关内容统一维护在这里，避免多个文档内容互相过期。

小电脑端 UART2 升级和对接说明见：[UART2联调升级说明_给小电脑端.md](UART2联调升级说明_给小电脑端.md)。

## 1. 串口和工具

### UART 分工

| 串口 | 用途 | 波特率 | 说明 |
| --- | --- | --- | --- |
| UART1 | VOFA/串口助手调试 | 115200 8N1 | 文本命令、自发自收测试、单电机测试、气泵测试 |
| UART2 | 正式联调唯一外部入口 | 115200 8N1 | 同时接收视觉坐标 `AA55` 和动作指令 `AA99` |
| UART4 | 预留/其他模块 | 115200 8N1 | 当前不参与自动流程，不接收狗端动作指令 |

### 推荐工具

- VOFA++：用于查看串口日志和发送文本命令。
- 普通串口助手：用于快速输入 `help`、`vision`、`grab`、`put` 等命令。
- 烧录后先观察启动日志，确认系统进入 `System Ready` 和 `Work mode: AUTO`。

## 2. UART1 文本命令

连接 UART1 后发送 `help` 可以查看当前可用命令。常用命令如下：

```text
mode auto|test|follow
set <motor_id> <angle>
pump on|off
self 1|0
vision <x> <y> <z>
grab
retry
put 1
put 2
reset
```

### 工作模式

```text
mode auto      # 自动抓放流程
mode test      # 单电机测试
mode follow    # 跟随模式
```

比赛和完整流程测试通常使用 `mode auto`。

### 单电机测试

```text
mode test
set 1 0        # 底座
set 2 90       # 大臂
set 3 0        # 小臂
```

电机 ID：

| ID | 关节 | 说明 |
| --- | --- | --- |
| 1 | 底座 theta0 | 0 度为正前方 |
| 2 | 大臂 theta1 | 90 度接近竖直向上 |
| 3 | 小臂 theta2 | 代码中的数学角度，发送给电机时会取反 |

单电机测试建议从小角度开始，例如 `set 1 10`、`set 2 80`、`set 3 10`，确认方向后再扩大范围。

### 气泵测试

```text
pump on
pump off
```

观察气泵声音、吸附状态和串口日志，确认 `Pump_On()` / `Pump_Off()` 工作正常。

## 3. 自发自收完整流程测试

自发自收用于没有小电脑/狗端配合时，用 UART1 手动模拟“狗端动作指令”。

### 基本流程

```text
mode auto
self 1
vision -0.4 2.3 26.0
grab
vision -0.4 2.3 26.0
put 1
```

含义：

1. `mode auto`：进入自动模式。
2. `self 1`：开启 UART1 自发自收模式。
3. `vision x y z`：模拟一帧相机坐标，单位 cm。
4. `grab`：模拟收到抓取指令，只武装抓取，不立刻使用旧坐标移动。
5. 再发一帧 `vision x y z`：这一帧作为抓取指令之后的新坐标，触发抓取流程。
6. `put 1`：使用默认放置点 X/Y 和第一层 Z，触发移动到放置点并释放。

如果要测试第二层放置：

```text
put 2
```

### `grab` 和 `retry`

`grab` 和 `retry` 都只表示“允许抓取”，不会立刻使用旧缓存移动：

- 上电后初始值来自 `config.h` 中的 `SELF_TEST_BOX_X/Y/Z_MM`。
- 收到真实相机坐标后，会自动跟随真实相机转换结果。
- 手动发送 `vision x y z` 后，会自动跟随模拟相机转换结果。

收到 `grab` 或 `retry` 后，必须再收到下一帧真实 UART2 视觉坐标，或 UART1 自测的下一条 `vision x y z`，才会把这一帧写入抓取目标并进入 `MOVE_TO_BOX1`。

`retry` 当前用于手动重抓，坐标来源与 `grab` 相同。

### `put 1` 和 `put 2`

放置点默认 X/Y 在 `config.h`：

```c
#define PLACE_POINT_X_MM
#define PLACE_POINT_Y_MM
```

两层放置高度在 `config.h`：

```c
#define PLACE_LAYER1_Z_MM
#define PLACE_LAYER2_Z_MM
```

`put 1` 使用第一层 Z，`put 2` 使用第二层 Z。小电脑没有提供放置点 X/Y 时，使用默认 X/Y。当前时序是：抓取完成后机械臂先等待，收到 `put 1/2` 后才移动到放置点并释放。

## 4. USART2 联调协议要点

### 视觉坐标包

坐标包仍使用 19 字节格式：

```text
AA 55 00 00 00 <x float BE> <y float BE> <z float BE> checksum 0D
```

单位为 cm，float 使用大端序。机械臂收到后只缓存目标坐标，不立即抓取。

### 动作指令包

动作指令包固定 6 字节：

```text
AA 99 cmd param checksum 0D
```

校验和为 byte0 到 byte3 累加取低 8 位。

| 指令 | param | 示例帧 | 含义 |
| --- | --- | --- | --- |
| `0x01` | `0x00` | `AA 99 01 00 44 0D` | 狗到达抓取点，允许机械臂等待下一帧视觉后抓取 |
| `0x02` | `0x10` | `AA 99 02 10 55 0D` | 狗到达放置区，放第一层 |
| `0x02` | `0x20` | `AA 99 02 20 65 0D` | 狗到达放置区，放第二层 |
| `0x05` | `0x00` | `AA 99 05 00 48 0D` | 复位/重新尝试 |

注意：`0x02` 的层数参数决定机械臂后续放置路径。收到合法 `0x02` 前，机械臂不会提前移动到放置点。

## 5. 视觉坐标模拟

### 命令格式

```text
vision <cam_x> <cam_y> <cam_z>
```

单位为 cm，表示相机坐标系中的目标位置。

示例：

```text
vision -0.4 2.3 26.0
```

当前工程行为：

- `vision` 会模拟视觉坐标输入。
- 代码会调用 `Calculate_CameraToArm()` 转换到机械臂坐标。
- 自动模式下只缓存箱子坐标，不直接开始抓取。
- 需要先发送 `grab`，再发送下一帧 `vision`，才会进入 `MOVE_TO_BOX`。

预期日志类似：

```text
[Vision-SIM] 模拟视觉数据: Cam(...)
[Vision-SIM] 转换后目标: Arm(...)
[SelfLoopback] 自测箱子坐标已跟随模拟相机: (...)
Auto mode: Box coordinate cached. Waiting for START_GRAB, then next vision frame...
```

## 6. 放置流程调参

### 一层放置

一层使用常规流程：

1. 抓取后回到安全姿态。
2. 等待狗到达放置区并发送 `AA 99 02 10 55 0D` 或 UART1 自测 `put 1`。
3. 移动到放置点上方。
4. 自动进入释放流程，下压到 `PLACE_LAYER1_Z_MM`。
5. 关气泵并抬升。

### 二层放置

二层放置为了避免箱子横向扫到第一层，流程不同：

1. 先伸出到安全半径。
2. 等待狗到达放置区并发送 `AA 99 02 20 65 0D` 或 UART1 自测 `put 2`。
3. 保持当前 Z 和伸出半径，只旋转底盘到放置方向。
4. 再移动到放置点上方。
5. 自动进入释放流程，下压到 `PLACE_LAYER2_Z_MM`。

相关配置：

```c
#define PLACE_LAYER2_BASE_ROTATE_SPEED_DEG_S
#define PLACE_LAYER2_BASE_ROTATE_ACCEL_DEG_S2
#define PLACE_LAYER2_BASE_ROTATE_SETTLE_MS
```

如果二层旋转后还没完全到位，优先调大 `PLACE_LAYER2_BASE_ROTATE_SETTLE_MS`。

## 7. 抓取 IK 失败自动回收重试

有些坐标可以下压抓到，但后续抬升时 IK 无解。当前工程会在抬升阶段遇到 `ret == -11` 时，自动把箱子 XY 沿朝原点方向回收一段距离，然后重新抓取。

配置位置：

```c
#define PICK_IK_RETRY_PULLBACK_MM
#define PICK_IK_RETRY_MAX_COUNT
```

默认策略：

- 每次回收 `20mm`。
- 最多自动重试 `2` 次。
- Z 不变，只调整 XY。
- 超过次数后才上报 out-of-limit。

预期日志包含：

```text
[IK-Retry] 第1/2次自动回收重试
[IK-Retry] 原箱子坐标: (...)
[IK-Retry] 新箱子坐标: (...)
```

## 8. 电机3角度取反

电机3实际安装方向与数学定义相反。

代码中的数学定义：

- `theta2 > 0`：小臂向上。
- `theta2 < 0`：小臂向下。

硬件实际发送时：

- 发送正角度，小臂会向下。
- 发送负角度，小臂会向上。

因此控制层统一处理：

```c
set_angle(ID_SMALL, -theta2, ...);
```

注意：

- `current_joint_2` 保存数学角度，不保存取反后的电机角度。
- FK/IK 全部使用数学角度。
- 只有下发给电机3时取反。

验证：

```text
mode test
set 3 30
set 3 -30
set 3 0
```

日志里的角度应按数学定义理解。

## 9. 常见参数位置

### 抓取

```c
PICK_APPROACH_OFFSET_Z_MM
PICK_SAFE_LIFT_HEIGHT_MM
PICK_PITCH_DEG
PUMP_ON_DELAY_MS
PICK_IK_RETRY_PULLBACK_MM
PICK_IK_RETRY_MAX_COUNT
```

### 放置

```c
PLACE_POINT_X_MM
PLACE_POINT_Y_MM
PLACE_LAYER1_Z_MM
PLACE_LAYER2_Z_MM
PLACE_SAFE_LIFT_HEIGHT_MM
PUMP_OFF_DELAY_MS
```

### Ruckig 轨迹

在 `User/Src/ruckig_smooth.cpp` 中：

```cpp
V_MAX
A_MAX
J_MAX
```

这些分别控制关节空间轨迹的最大速度、最大加速度和最大加加速度。

## 10. 故障排查

### 系统一直 IDLE

检查：

- 是否收到视觉/模拟视觉坐标。
- 是否发送了 `grab`。
- 是否处于 `mode auto`。
- 日志中是否有 `camera_valid=1`。

### 收到视觉但不抓

当前设计就是等待动作指令。视觉只缓存坐标；收到 `grab` 后仍不会用旧坐标立刻抓，必须等下一帧视觉坐标到达后才触发抓取。

### `ret=-11`

含义：IK 无解。

处理：

- 如果发生在抓取下压阶段，通常说明目标点本身不可达。
- 如果发生在抬升阶段，会触发自动回收重试。
- 如果重试后仍失败，需要调整视觉坐标、抓取 Z、抬升路径或回收距离。

### 放置悬停很久不超时

这是设计行为。抓取完成后机械臂需要等待狗移动到放置区，收到 `put 1` / `put 2` 或 UART2 的 `0x02 + 层数参数` 后，才移动到放置点并释放。

### Ruckig 卡住或超时

查看日志：

```text
[Ruckig] IK failed
[Ruckig] timeout loop=...
[Ruckig] step failed st=...
```

运动保护仍在 `Motion_MoveToXYZ_RuckigSmooth()` 内部生效，等待状态不超时不等于运动不超时。

## 11. 推荐现场测试顺序

1. 烧录后观察启动日志。
2. `mode test`，分别测试 1、2、3 号电机方向。
3. `pump on/off` 测气泵。
4. `mode auto`、`self 1`。
5. `vision x y z`，确认转换坐标合理。
6. `grab`，观察抓取、抬升、自动回收重试日志。
7. 到放置悬停后，分别测试 `put 1` 和 `put 2`。
8. 根据结果调整 `config.h` 中抓取、放置、回收和二层底盘旋转参数。
