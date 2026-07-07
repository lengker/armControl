# Robo Arm Control

STM32G474 机械臂控制工程，用于机械狗平台上的箱子抓取、携带和分层放置。工程基于 FreeRTOS、STM32 HAL、FDCAN、大然电机库和 Ruckig 关节空间平滑轨迹。

## 当前联调版本

正式联调只使用 `UART4` 连接小电脑。小电脑+相机合一程序通过 `UART4` 同时发送坐标帧和动作指令帧，机械臂也通过 `UART4` 回传状态。

`UART1` 只保留 VOFA/串口助手文本自测，例如 `self`、`vision`、`grab`、`put 1`、`put 2`、`help`。

`UART2` 旧相机坐标接收代码暂时保留为备用/兼容，不再作为正式联调入口。旧 19 字节 `AA55` 坐标帧已废弃，正式新协议使用 UART4 的 16 字节 `AA55` 坐标帧。

## UART4 正式协议

### 小电脑发给机械臂

坐标帧，16 字节：

```text
AA 55 <x float BE> <y float BE> <z float BE> checksum 0D
```

含义：狗到抓取点后，小电脑发送一帧最新目标坐标。`x/y/z` 单位是 cm，float32 大端序。机械臂收到合法坐标帧后会直接转换坐标并进入抓取流程；如果机械臂正在忙，只缓存/打印 busy，不打断当前动作。

放置指令，6 字节：

```text
AA 99 02 param checksum 0D
```

- `param=0x10`：放第一层，示例 `AA 99 02 10 55 0D`
- `param=0x20`：放第二层，示例 `AA 99 02 20 65 0D`
- `param=0x00`：机械臂会拒绝释放，并打印“缺少层数参数”

外部 retry 已废弃。小电脑不要发送 `AA 99 05 00 48 0D`；如果坐标太远或抬升阶段 IK failed，机械臂会自己按 `PICK_IK_RETRY_PULLBACK_MM` 向原点回收，最多重试 `PICK_IK_RETRY_MAX_COUNT` 次。

### 机械臂回传给小电脑

机械臂通过 UART4 回传 6 字节 `AA99` 状态帧：

```text
AA 99 status 00 checksum 0D
```

- 抓到：`AA 99 03 00 46 0D`
- 放下：`AA 99 04 00 47 0D`
- 超限/最终失败：`AA 99 06 00 49 0D`

机械臂本地串口日志也会打印回传帧和发送成功/失败结果。

## 自动流程

```text
IDLE
  -> 收到 UART4 AA55 坐标帧
  -> MOVE_TO_BOX1
  -> GRAB_BOX1
  -> LIFT_BOX1
  -> 抓到后 UART4 回传 0x03
  -> MOVE_TO_PLACE 等待 AA99 02 10/20
  -> RELEASE_ALL
  -> 放下后 UART4 回传 0x04
  -> IDLE
```

抓取成功后，机械臂不回到原点正前方，而是把箱子悬空停在抓取侧。悬空高度由 `CARRY_HOVER_Z_MM` 配置。

放置仍保留一层/二层。小电脑必须在 `AA99 02` 的 `param` 中告诉机械臂放哪一层。

## 主要目录

```text
Core/                 STM32CubeMX 生成代码
User/Inc/config.h     现场调参入口
User/Src/myuart.c     UART1/2/4 协议解析和状态回传
User/Src/state_machine.c  抓取、携带、放置状态机
User/Src/motion.c     IK/FK 与 Ruckig 运动封装
User/Src/ruckig_smooth.cpp Ruckig 平滑轨迹
调参文档/             调参、联调和故障排查说明
```

调参细节、测试命令和视觉端对接说明见 [调参文档/README.md](调参文档/README.md)。

## 构建

```powershell
cmake --build build\Debug
```

常见产物：

```text
build/Debug/Dr_try.elf
```

## 现场常改参数

参数集中在 `User/Inc/config.h`：

- `SELF_TEST_BOX_X/Y/Z_MM`：无相机自测箱子初始坐标
- `CARRY_HOVER_Z_MM`：抓起后在抓取侧悬空等待的高度
- `FIXED_PLACE_LAYER1_X/Y/Z_MM`：第一层固定放置点
- `FIXED_PLACE_LAYER2_X/Y/Z_MM`：第二层固定放置点
- `PICK_IK_RETRY_PULLBACK_MM`：IK 失败时 XY 向原点回收距离
- `PICK_IK_RETRY_MAX_COUNT`：自动回收重试次数

## 开发注意

- 不要在 UART 接收中断里做坐标转换、大量打印或运动控制。
- 正式联调入口只有 UART4，UART1 只用于本地文本自测。
- 修改状态机前，先确认不会破坏 `STATE_MOVE_TO_PLACE` 等待放置指令的悬停逻辑。
- 运动相关改动至少跑一次构建，并通过串口日志确认状态路径。