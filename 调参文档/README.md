# 机械臂调参和现场测试指南

本文档记录当前工程的调参入口、串口协议、自测流程和常见故障排查。正式联调协议的详细说明见同目录的 [UART4小电脑相机合一对接说明.md](UART4小电脑相机合一对接说明.md)。

## 1. 串口分工

| 串口 | 当前用途 | 波特率 | 说明 |
| --- | --- | --- | --- |
| UART1 | VOFA/串口助手本地自测 | 115200 8N1 | 文本命令：`help`、`self`、`vision`、`grab`、`put 1/2`、`pump`、`set` |
| UART2 | 旧视觉备用入口 | 115200 8N1 | 旧 19 字节 `AA55` 坐标帧暂时保留，不作为正式联调入口 |
| UART4 | 正式小电脑联调入口 | 115200 8N1 | 接收新 16 字节 `AA55` 坐标帧和 6 字节 `AA99` 指令帧，并回传机械臂状态 |

## 2. UART4 正式联调协议

坐标帧：

```text
AA 55 <x float BE> <y float BE> <z float BE> checksum 0D
```

总长度 16 字节。`x/y/z` 单位 cm，float32 大端序。校验和为第 0 到第 13 字节累加后取低 8 位。收到合法坐标帧后，机械臂会在 `IDLE + AUTO` 状态下直接进入抓取流程。如果机械臂正忙，只打印 busy 并缓存相机坐标，不打断当前动作。

放置指令帧：

```text
AA 99 02 param checksum 0D
```

| param | 示例帧 | 含义 |
| --- | --- | --- |
| `0x10` | `AA 99 02 10 55 0D` | 放第一层 |
| `0x20` | `AA 99 02 20 65 0D` | 放第二层 |
| `0x00` | `AA 99 02 00 45 0D` | 缺少层数，机械臂拒绝释放 |

外部 retry 已废弃，不要让小电脑发送 `AA 99 05 00 48 0D`。机械臂收到后只打印提示，不会复位、不重抓。坐标过远或抬升阶段 IK failed 时，机械臂内部会自动把 XY 向原点回收，最多重试 `PICK_IK_RETRY_MAX_COUNT` 次。

状态回传：

| 状态 | 帧 | 含义 |
| --- | --- | --- |
| 抓到 | `AA 99 03 00 46 0D` | 箱子已吸住并抬到携带悬空位置，狗可以移动 |
| 放下 | `AA 99 04 00 47 0D` | 箱子已释放，狗可以移动 |
| 失败 | `AA 99 06 00 49 0D` | 超限或最终抓取失败 |

## 3. UART1 自发自收测试

```text
mode auto
self 1
vision -0.4 2.3 26.0
grab
vision -0.4 2.3 26.0
put 1
```

UART1 自测仍保留“`grab` 后等下一帧 `vision` 再开始抓”的旧测试方式，方便模拟狗移动后相机重新给最新坐标。正式 UART4 新协议不同：狗到抓取点后直接发送一帧 `AA55` 坐标，机械臂立即抓取。

放第二层：

```text
put 2
```

## 4. 常用调参入口

文件：`User/Inc/config.h`

```c
#define SELF_TEST_BOX_X_MM
#define SELF_TEST_BOX_Y_MM
#define SELF_TEST_BOX_Z_MM
#define CARRY_HOVER_Z_MM
#define FIXED_PLACE_LAYER1_X_MM
#define FIXED_PLACE_LAYER1_Y_MM
#define FIXED_PLACE_LAYER1_Z_MM
#define FIXED_PLACE_LAYER2_X_MM
#define FIXED_PLACE_LAYER2_Y_MM
#define FIXED_PLACE_LAYER2_Z_MM
#define PICK_IK_RETRY_PULLBACK_MM
#define PICK_IK_RETRY_MAX_COUNT
```

调参建议：

- 抓取点偏外导致抬升 IK failed：优先看自动回收打印，再调整 `PICK_IK_RETRY_PULLBACK_MM`。
- 抓起后箱子离地不够：调高 `CARRY_HOVER_Z_MM`。
- 放置高度不合适：分别调整 `FIXED_PLACE_LAYER1_Z_MM` 和 `FIXED_PLACE_LAYER2_Z_MM`。
- 放置点 XY 偏差：调整 `FIXED_PLACE_LAYER1_X/Y_MM` 或 `FIXED_PLACE_LAYER2_X/Y_MM`。

## 5. 测试 checklist

1. 烧录后确认出现 `System Ready` 和 `Work mode: AUTO`。
2. UART4 发送合法 16 字节 `AA55` 坐标帧，确认打印 `[Vision-UART4]` 并进入 `MOVE_TO_BOX`。
3. 抓取成功后确认机械臂回传 `AA 99 03 00 46 0D`。
4. 抓取后不发放置指令，确认机械臂悬空等待。
5. 发 `AA 99 02 10 55 0D`，确认走第一层放置并回传 `AA 99 04 00 47 0D`。
6. 发 `AA 99 02 20 65 0D`，确认走第二层放置。
7. 发 `AA 99 02 00 45 0D`，确认拒绝释放并打印缺少层数。
8. 发 `AA 99 05 00 48 0D`，确认只打印 retry 已废弃。
