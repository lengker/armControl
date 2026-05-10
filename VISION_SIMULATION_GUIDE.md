# 视觉坐标模拟调试指南

## 功能概述
为了方便在没有相机的情况下进行调试，我们添加了视觉坐标模拟功能。你可以通过串口终端发送命令来模拟视觉系统发送的坐标数据，从而触发完整的抓取流程。

## 使用方法

### 1. 连接串口终端
- 使用串口工具（如Putty、SecureCRT、MobaXterm等）连接到USART1
- 波特率：115200
- 数据位：8
- 停止位：1
- 无校验

### 2. 查看可用命令
连接后，输入 `help` 查看所有可用命令：
```
=== Available Commands ===
set <motor_id> <angle>  - Control single motor
                          1=base, 2=big_arm, 3=small_arm
mode <auto|test|follow> - Switch work mode
pump <on|off>           - Control pump
reset                   - Software reset
vision <x> <y> <z>      - Simulate vision coordinates (cm)
                         Example: vision 0.1 2.9 22.0
help                    - Show this help
==========================
```

### 3. 模拟视觉坐标
要模拟视觉坐标，使用 `vision` 命令：
```
vision 0.1 2.9 22.0
```

**参数说明：**
- `x`: 相机X坐标 (cm) - 水平方向
- `y`: 相机Y坐标 (cm) - 垂直方向  
- `z`: 相机Z坐标 (cm) - 深度方向

**示例坐标：**
- `vision 0.1 2.9 22.0` - 你提到的测试坐标
- `vision 1.0 3.0 25.0` - 其他测试坐标

### 4. 完整调试流程

#### 步骤1：切换到自动模式
```
mode auto
```
系统会显示：`[CMD] Switched to AUTO mode`

#### 步骤2：确保系统在IDLE状态
系统启动后默认在IDLE状态，等待视觉坐标

#### 步骤3：发送模拟视觉坐标
```
vision 0.1 2.9 22.0
```
系统会显示：
```
[CMD] Simulating vision coordinates: Cam(0.1, 2.9, 22.0)cm
[Vision-SIM] 模拟视觉数据: Cam(0.1, 2.9, 22.0)cm
[Vision-SIM] 转换后目标: Arm(XXX.X, XXX.X, XXX.X)mm
[I][UART] Auto mode: Box detected (simulated), starting mission
```

#### 步骤4：观察抓取流程
系统会自动开始完整的抓取流程：
1. 移动到箱子上方
2. 下压抓取箱子
3. 抬升箱子
4. 移动到放置点
5. 释放箱子
6. 返回初始位置

### 5. 注意事项

#### 工作模式要求
- 必须在 `AUTO` 模式下才能触发抓取流程
- 在 `TEST` 或 `FOLLOW` 模式下，视觉坐标只会更新目标位置，不会触发状态机

#### 状态机状态
- 只有在 `STATE_IDLE` 状态下，视觉坐标才会触发状态转换
- 如果系统正在执行其他任务，视觉坐标会被忽略（会显示"system busy"）

#### 坐标单位
- 输入坐标单位：**厘米 (cm)**
- 内部转换后单位：**毫米 (mm)**
- 相机坐标系：
  - X轴：水平向右
  - Y轴：垂直向下  
  - Z轴：水平向前

### 6. 故障排除

#### 问题1：命令不生效
- 检查是否在AUTO模式：输入 `mode auto`
- 检查系统状态：观察日志输出
- 检查串口连接：确保终端能正常接收系统输出

#### 问题2：坐标转换错误
- 检查 `Calculate_CameraToArm` 函数是否正确实现
- 验证相机到机械臂的坐标转换参数

#### 问题3：状态机不转换
- 检查当前状态：系统可能在错误状态或忙状态
- 检查状态机初始化：确保 `StateMachine_Init()` 被正确调用
- 使用 `reset` 命令重置系统

### 7. 高级用法

#### 批量测试
可以编写脚本批量发送不同坐标进行测试：
```
vision 0.1 2.9 22.0
# 等待任务完成
vision 0.5 3.0 23.0
vision 1.0 3.5 25.0
```

#### 与其他命令结合
```
# 切换到测试模式，手动控制
mode test
set 1 45.0
set 2 30.0
set 3 -20.0

# 切换回自动模式，测试视觉
mode auto
vision 0.1 2.9 22.0
```

### 8. 实现原理

#### 代码位置
- 主要函数：`Simulate_VisionCoordinates()` 在 `myuart.c` 中
- 命令解析：`parse_text_command()` 函数中的 `vision` 命令分支
- 函数声明：`myuart.h` 中添加了函数原型

#### 与真实视觉的区别
- 模拟函数跳过了协议解析和校验和验证
- 直接调用坐标转换函数 `Calculate_CameraToArm`
- 其他逻辑处理与真实视觉完全相同

### 9. 安全注意事项

1. **机械臂安全**：在调试时确保机械臂周围没有障碍物
2. **气泵安全**：注意气泵的开启和关闭时机
3. **紧急停止**：准备好紧急停止按钮或命令
4. **坐标验证**：首次测试时使用保守的坐标值

### 10. 性能影响
- 模拟功能对系统性能影响极小
- 不会干扰真实的视觉数据接收
- 可以随时启用或禁用（通过不发送vision命令）