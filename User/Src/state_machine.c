/**
 ******************************************************************************
 * @file    state_machine.c
 * @brief   自动抓取流程状态机实现 (极致丝滑、零延迟衔接、全注释版本)
 * @author  Your Team
 * @date    2026-05-03
 ******************************************************************************
 */

#include "state_machine.h"
#include "logger.h"
#include "config.h"
#include "motion.h"
#include "pump.h"
#include "cmsis_os2.h"
#include <math.h>
#include <stdio.h>
#include <stdbool.h>
#include "DrEmpower_can.h"
#include "calculate.h"

/* ========== 数学常数 ========== */
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* ========== 日志标签 ========== */
#define TAG "StateMachine"

/* ========== 外部全局变量 ========== */
extern SystemContext_t g_system;
// 来自 motion.c 的记忆坐标，用于更新状态
extern float current_arm_x, current_arm_y, current_arm_z;
extern float current_joint_0, current_joint_1, current_joint_2;

/* ========== 状态超时配置表 ========== */
static const uint32_t state_timeout_table[] = {
    [STATE_IDLE]          = SM_TIMEOUT_IDLE_MS,
    [STATE_MOVE_TO_BOX1]  = SM_TIMEOUT_MOVE_MS,
    [STATE_GRAB_BOX1]     = SM_TIMEOUT_GRAB_MS,
    [STATE_LIFT_BOX1]     = SM_TIMEOUT_LIFT_MS,
    [STATE_MOVE_TO_PLACE] = SM_TIMEOUT_PLACE_MS,
    [STATE_RELEASE_ALL]   = SM_TIMEOUT_RELEASE_MS,
    [STATE_ERROR]         = 0xFFFFFFFF,
};

/* ========== 状态名称字符串表 ========== */
static const char* state_name_table[] = {
    [STATE_IDLE]          = "IDLE",
    [STATE_MOVE_TO_BOX1]  = "MOVE_TO_BOX",
    [STATE_GRAB_BOX1]     = "GRAB_BOX",
    [STATE_LIFT_BOX1]     = "LIFT_BOX",
    [STATE_MOVE_TO_PLACE] = "MOVE_TO_PLACE",
    [STATE_RELEASE_ALL]   = "RELEASE_BOX",
    [STATE_ERROR]         = "ERROR",
};

//-----------------------------------------------------------------------------
// 辅助函数：非阻塞限制大然 CAN 总线查询频率
//-----------------------------------------------------------------------------
static bool Check_Motor_Arrived(uint8_t id, float target_angle, float tolerance) {
    // 调用大然库的获取角度函数
    float current_angle = get_angle(id);
    if (fabsf(current_angle - target_angle) <= tolerance) {
        return true;
    }
    return false;
}

/**
 * @brief 初始化状态机
 */
void StateMachine_Init(void) {
    g_system.sm.current_state = STATE_IDLE;
    g_system.sm.prev_state = STATE_IDLE;
    g_system.sm.state_enter_time = osKernelGetTickCount();
    g_system.sm.state_duration = 0;
    g_system.sm.retry_count = 0;
    g_system.sm.timeout_flag = false;

    LOG_I(TAG, "State machine initialized");
}

/**
 * @brief 状态机主循环
 */
void StateMachine_Run(void) {
    // 检查工作模式
    if (g_system.work_mode != WORK_MODE_AUTO) {
        if (g_system.sm.current_state != STATE_IDLE) {
            LOG_W(TAG, "Not in AUTO mode, resetting to IDLE");
            StateMachine_Reset(true);
        }
        osDelay(20);
        return;
    }

    // 检查紧急停止
    if (g_system.status.emergency_stop) {
        LOG_E(TAG, "Emergency stop activated!");
        StateMachine_Transition(STATE_ERROR);
        return;
    }

    // 更新状态持续时间
    g_system.sm.state_duration = osKernelGetTickCount() - g_system.sm.state_enter_time;

    // 检查超时
    if (StateMachine_CheckTimeout()) {
        LOG_E(TAG, "State timeout! State=%s Duration=%lums",
              StateMachine_GetStateName(g_system.sm.current_state),
              (unsigned long)g_system.sm.state_duration);

        if (StateMachine_IncrementRetry() >= SM_MAX_RETRY_COUNT) {
            LOG_E(TAG, "Max retry reached, entering ERROR state");
            StateMachine_Transition(STATE_ERROR);
            return;
        } else {
            LOG_W(TAG, "Retry %d/%d", g_system.sm.retry_count, SM_MAX_RETRY_COUNT);
            StateMachine_Reset(false);
            return;
        }
    }

    // 【零延迟引擎核心 1：状态间的无缝衔接】
    // 以前直接 switch(current_state)，切状态后会退出函数，白白浪费 20ms 等待下一次 RTOS 调度。
    // 现在用 do-while 循环包裹：只要发生状态切换（current_state 被改变），
    // 循环就会继续，立刻在同一个 CPU 周期内执行新状态的代码！彻底消除状态间的犹豫停顿！
    MissionState_t previous_state;
    do {
        previous_state = g_system.sm.current_state;

        // 执行当前状态
        switch (g_system.sm.current_state) {
            case STATE_IDLE:
                State_Idle();
                break;
            case STATE_MOVE_TO_BOX1:
                State_MoveToBox();
                break;
            case STATE_GRAB_BOX1:
                State_GrabBox();
                break;
            case STATE_LIFT_BOX1:
                State_LiftBox();
                break;
            case STATE_MOVE_TO_PLACE:
                State_MoveToPlace();
                break;
            case STATE_RELEASE_ALL:
                State_ReleaseBox();
                break;
            case STATE_ERROR:
                State_Error();
                break;
            default:
                LOG_E(TAG, "Unknown state: %d", g_system.sm.current_state);
                StateMachine_Transition(STATE_ERROR);
                break;
        }
    } while (g_system.sm.current_state != previous_state);
}

/**
 * @brief 重置状态机到待机状态
 */
void StateMachine_Reset(bool clear_retry) {
    LOG_I(TAG, "Resetting state machine");

    g_system.sm.current_state = STATE_IDLE;
    g_system.sm.state_enter_time = osKernelGetTickCount();
    g_system.sm.timeout_flag = false;

    if (clear_retry) {
        g_system.sm.retry_count = 0;
    }

    // 确保气泵关闭
    Pump_Off();
    g_system.status.pump_on = false;
}

/**
 * @brief 触发状态转换
 */
void StateMachine_Transition(MissionState_t new_state) {
    if (new_state == g_system.sm.current_state) {
        return; // 相同状态不转换
    }

    LOG_STATE(TAG, g_system.sm.current_state, new_state);

    g_system.sm.prev_state = g_system.sm.current_state;
    g_system.sm.current_state = new_state;
    g_system.sm.state_enter_time = osKernelGetTickCount();
    g_system.sm.state_duration = 0;
    g_system.sm.timeout_flag = false;

    // 成功转换到下一状态，清除重试计数
    if (new_state != STATE_ERROR && new_state != STATE_IDLE) {
        StateMachine_ClearRetry();
    }
}

/**
 * @brief 检查状态超时
 */
bool StateMachine_CheckTimeout(void) {
    uint32_t timeout = state_timeout_table[g_system.sm.current_state];

    if (timeout == 0xFFFFFFFF) {
        return false; // 无超时限制
    }

    if (g_system.sm.state_duration > timeout) {
        g_system.sm.timeout_flag = true;
        return true;
    }

    return false;
}

/**
 * @brief 获取状态名称字符串
 */
const char* StateMachine_GetStateName(MissionState_t state) {
    if (state < sizeof(state_name_table) / sizeof(state_name_table[0])) {
        return state_name_table[state];
    }
    return "UNKNOWN";
}

/**
 * @brief 获取当前状态持续时间
 */
uint32_t StateMachine_GetStateDuration(void) {
    return g_system.sm.state_duration;
}

/**
 * @brief 增加重试计数
 */
uint8_t StateMachine_IncrementRetry(void) {
    return ++g_system.sm.retry_count;
}

/**
 * @brief 清除重试计数
 */
void StateMachine_ClearRetry(void) {
    if (g_system.sm.retry_count > 0) {
        LOG_D(TAG, "Retry count cleared");
        g_system.sm.retry_count = 0;
    }
}

/**
 * @brief 检查是否达到最大重试次数
 */
bool StateMachine_IsMaxRetry(void) {
    return g_system.sm.retry_count >= SM_MAX_RETRY_COUNT;
}

/* ========================================================================== */
/*                           状态处理函数实现                                  */
/* ========================================================================== */

/**
 * @brief 待机状态处理
 * @note 等待视觉系统发送目标坐标
 */
void State_Idle(void) {
    // 在待机状态下，等待视觉数据触发状态转换
    // 状态转换由 Vision_Callback 触发
    osDelay(20);
}

/**
 * @brief 移动到箱子上方状态处理
 * @note 从当前位置移动到箱子上方预备点
 */
void State_MoveToBox(void) {
    static uint8_t step = 0;
    int ret;

    // 计算预备点坐标（箱子上方 + 偏移）
    float approach_x = g_system.mission.box.x;
    float approach_y = g_system.mission.box.y;
    float approach_z = g_system.mission.box.z + PICK_APPROACH_OFFSET_Z_MM;
    float safe_z = 100.0f;  // 安全高度，比如Z=100mm

    // 【零延迟引擎核心 2：步骤间的无缝衔接】
    // run_next 为 true 时，当前 while 循环不退出，立刻运行 switch 的下一个 case。
    bool run_next = true;

    while (run_next) {
        run_next = false; // 默认交出 CPU，除非子步骤完成要求瞬间接续

        switch (step) {
        case 0:
            printf("\r\n");
            printf("════════════════════阶段1: 移动到箱子上方════════════════════\r\n");
            printf("箱子位置: X=%.1f, Y=%.1f, Z=%.1f\r\n", g_system.mission.box.x, g_system.mission.box.y, g_system.mission.box.z);
            printf("预备点: X=%.1f, Y=%.1f, Z=%.1f\r\n", approach_x, approach_y, approach_z);

            // 先抬高到安全高度（避免碰撞）
            if (current_arm_z < safe_z && approach_z < safe_z) {
                printf("\n→ 先移动到安全高度 Z=%.1f\r\n", safe_z);
                // Ruckig自带阻塞，返回0即代表物理到达，无需osDelay
                ret = Motion_MoveToXYZ_RuckigSmooth(g_system.mission.box.x, g_system.mission.box.y, safe_z, PICK_PITCH_DEG, 5.0f);
                if (ret != 0) goto ERROR_HANDLER;
            }

            step++;
            run_next = true; // 【瞬间接续】轨迹走完，立马通知引擎执行下一步，不留停顿！
            g_system.sm.state_enter_time = osKernelGetTickCount(); // 【超时保护】刷新状态机计时，防止步数过多总时间超限
            break;

        case 1:
            printf("→ 移动到预备点\r\n");
            ret = Motion_MoveToXYZ_RuckigSmooth(approach_x, approach_y, approach_z, PICK_PITCH_DEG, MOTION_APPROACH_DURATION_S);
            if (ret == 0) {
                printf("✓ 到达预备点\r\n");
                step = 0;
                StateMachine_Transition(STATE_GRAB_BOX1); // 触发 Transition，外层 do-while 会立刻切入新状态
            } else {
                goto ERROR_HANDLER;
            }
            break;
        }
    }
    return;

ERROR_HANDLER:
    printf("[错误] 移动失败, ret=%d\r\n", ret);
    step = 0;
    Pump_Off();
    StateMachine_Reset(false);
}

/**
 * @brief 抓取箱子状态处理
 * @note 下压到目标点，开启气泵，然后抬升
 */
void State_GrabBox(void) {
    static uint8_t step = 0;
    static uint32_t timer = 0;
    int ret;

    // 读取抓取点坐标
    float grab_x = g_system.mission.box.x;
    float grab_y = g_system.mission.box.y;
    float grab_z = g_system.mission.box.z;

    bool run_next = true;

    while (run_next) {
        run_next = false;

        switch (step) {
        case 0: // 下降到抓取点
            printf("\r\n═══════════════════阶段2: 抓取箱子═════════════════════\r\n");
            printf("抓取点: X=%.1f, Y=%.1f, Z=%.1f\r\n", grab_x, grab_y, grab_z);
            printf("\n→ 下降到抓取点\r\n");

            ret = Motion_MoveToXYZ_RuckigSmooth(grab_x, grab_y, grab_z, PICK_PITCH_DEG, MOTION_GRAB_DURATION_S);
            if (ret != 0) goto ERROR_HANDLER;

            step++;
            run_next = true; // 【瞬间接续】下降到位瞬间开气泵
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break;

        case 1: // 开启气泵
            printf("\n→ 开启气泵\r\n");
            Pump_On();
            g_system.status.pump_on = true;
            timer = osKernelGetTickCount(); // 记录当前时间

            step++;
            g_system.sm.state_enter_time = osKernelGetTickCount();
            // 注意：这里没写 run_next = true，所以会主动交出 CPU，去让系统轮询物理等待（气压建立）
            break;

        case 2: // 非阻塞等待建立气压
            if (osKernelGetTickCount() - timer >= PUMP_ON_DELAY_MS) {
                printf("✓ 气泵已开启\r\n");

                step++;
                run_next = true; // 【瞬间接续】气压一建立，瞬间起吊！
                g_system.sm.state_enter_time = osKernelGetTickCount();
            }
            break;

        case 3: // 第一段抬升
            printf("\n→ 第一段抬升\r\n");
            ret = Motion_MoveToXYZ_RuckigSmooth(grab_x, grab_y, grab_z + 70.0f, PICK_PITCH_DEG, 3.0f);
            if (ret != 0) goto ERROR_HANDLER;

            step++;
            run_next = true; // 【瞬间接续】
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break;

        case 4: // 第二段抬升
            printf("\n→ 第二段抬升\r\n");
            ret = Motion_MoveToXYZ_RuckigSmooth(grab_x, grab_y + 30.0f, grab_z + 140.0f, PICK_PITCH_DEG, 3.0f);
            if (ret != 0) goto ERROR_HANDLER;

            step++;
            run_next = true; // 【瞬间接续】
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break;

        case 5: // 第三段抬升
            printf("\n→ 抬升到安全高度\r\n");
            ret = Motion_MoveToXYZ_RuckigSmooth(grab_x, grab_y + 30.0f, PICK_SAFE_LIFT_HEIGHT_MM, PICK_PITCH_DEG, MOTION_LIFT_DURATION_S);
            if (ret == 0) {
                printf("✓ 箱子已抬升到安全高度\r\n");
                step = 0;
                StateMachine_Transition(STATE_LIFT_BOX1);
            } else {
                goto ERROR_HANDLER;
            }
            break;
        }
    }
    return;

ERROR_HANDLER:
    printf("[错误] 抓取失败\r\n");
    step = 0;
    Pump_Off();
    StateMachine_Reset(false);
}

/**
 * @brief 抬升箱子状态处理
 * @note 分步回到初始位置：先转底座到0°，再收大小臂
 */
void State_LiftBox(void) {
    static uint8_t step = 0;
    static uint32_t polling_timer = 0;

    bool run_next = true;

    while (run_next) {
        run_next = false;

        switch (step) {
        case 0:
            printf("\r\n═══════════════════阶段3: 回到初始位置═════════════════════\r\n");
            printf("\n→ 步骤1: 转底座到0°（保持大小臂不动）\r\n");

            // 使用大然库的梯形轨迹模式(mode=1)直接发送角度，60是速度，50是加速度
            set_angle(ID_BASE, 0.0f, 60.0f, 50.0f, 1);
            polling_timer = osKernelGetTickCount();

            step++;
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break; // 发送完指令，交出 CPU 等待硬件反馈到位

        case 1:
            // 降低CAN查询频率，每20ms查询一次真实角度，防止堵塞总线
            if (osKernelGetTickCount() - polling_timer >= 20) {
                polling_timer = osKernelGetTickCount();

                // 【硬件判断到位】判断底座是否到达0度(误差1度)
                if (Check_Motor_Arrived(ID_BASE, 0.0f, 1.0f)) {
                    printf("✓ 底座已转到0°\r\n");

                    // 因为只转了底座，需要更新当前坐标
                    current_joint_0 = 0.0f;
                    forward_kinematics_default(current_joint_0, current_joint_1, current_joint_2, 0,
                                              &current_arm_x, &current_arm_y, &current_arm_z);
                    step++;
                    run_next = true; // 【瞬间接续】底座刚转到位，大小臂立刻开始回收！
                    g_system.sm.state_enter_time = osKernelGetTickCount();
                }
            }
            break;

        case 2:
            printf("\n→ 步骤2: 收大小臂回初始位置\r\n");
            // 为了平滑不撞机，使用 Ruckig 走直线回零，而不是生硬发角度
            int ret = Motion_MoveToXYZ_RuckigSmooth(235.0f, 0.0f, 240.0f, PICK_PITCH_DEG, 0);
            if (ret == 0) {
                printf("✓ 已回到初始位置\r\n");
                step = 0;
                StateMachine_Transition(STATE_MOVE_TO_PLACE);
            } else {
                printf("[错误] 回零失败\r\n");
                step = 0;
                StateMachine_Reset(false);
            }
            break;
        }
    }
}

/**
 * @brief 移动到放置点状态处理
 * @note 防碰撞优化版：先外伸长避开相机 → 再转动底座对齐 → 最后调整大小臂
 */
void State_MoveToPlace(void) {
    static uint8_t step = 0;
    static float target_base_angle = 0.0f;
    static uint32_t polling_timer = 0;
    int ret;

    // 获取放置点坐标
    float place_x = g_system.mission.place.x;
    float place_y = g_system.mission.place.y;
    float place_z = g_system.mission.place.z;

    // 【新增】定义避让相机的安全半径 (毫米)
    const float SAFE_CLEARANCE_RADIUS = 350.0f;

    bool run_next = true;

    while (run_next) {
        run_next = false;

        switch (step) {
        case 0:
            printf("\r\n╔════════════════════════════════════════╗\r\n");
            printf("║  阶段4: 移动到放置点上方              ║\r\n");
            printf("╚════════════════════════════════════════╝\r\n");

            // 因为刚回零，当前Y=0。我们只改变X，让机械臂正向往外伸长，扩大回转半径避开相机
            printf("→ 步骤1: 提前往外伸出以避让相机 (延伸至 X=%.1f)\r\n", SAFE_CLEARANCE_RADIUS);
            ret = Motion_MoveToXYZ_RuckigSmooth(SAFE_CLEARANCE_RADIUS, 0.0f, current_arm_z, PICK_PITCH_DEG, 2.0f);
            if (ret != 0) goto ERROR_HANDLER;

            step++;
            run_next = true; // 【瞬间接续】手臂一伸直，底座立刻开始旋转！
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break;

        case 1:
            // 计算放置点在XY平面的夹角
            target_base_angle = atan2f(place_y, place_x) * (180.0f / M_PI);

            printf("→ 步骤2: 仅转动底座对准方位 (目标角度: %.1f°)\r\n", target_base_angle);
            // 发送梯形轨迹指令单独转底座
            set_angle(ID_BASE, target_base_angle, 60.0f, 50.0f, 1);
            polling_timer = osKernelGetTickCount();

            step++;
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break; // 交出 CPU 控制权，去轮询转盘是否到位

        case 2:
            // 等待底座硬件到位 (20ms查询一次)
            if (osKernelGetTickCount() - polling_timer >= 20) {
                polling_timer = osKernelGetTickCount();

                if (Check_Motor_Arrived(ID_BASE, target_base_angle, 1.0f)) {
                    printf("✓ 底座已转动对准方位\r\n");

                    // 更新记忆角度，并正解计算当前 XYZ，作为下一步 Ruckig 的新起点
                    current_joint_0 = target_base_angle;
                    forward_kinematics_default(current_joint_0, current_joint_1, current_joint_2, 0,
                                              &current_arm_x, &current_arm_y, &current_arm_z);
                    step++;
                    run_next = true; // 【瞬间接续】方向一对准，大小臂立刻下压！
                    g_system.sm.state_enter_time = osKernelGetTickCount();
                }
            }
            break;

        case 3:
            // 底座转完后，调整大小臂，使末端伸出到达放置点正上方
            printf("→ 步骤3: 调整大小臂到达放置点正上方\r\n");
            ret = Motion_MoveToXYZ_RuckigSmooth(place_x, place_y, PLACE_SAFE_LIFT_HEIGHT_MM, PICK_PITCH_DEG, 0);
            if (ret == 0) {
                printf("✓ 已到达放置点正上方\r\n");
                step = 0;
                StateMachine_Transition(STATE_RELEASE_ALL);
            } else {
                goto ERROR_HANDLER;
            }
            break;
        }
    }
    return;

ERROR_HANDLER:
    printf("[错误] 移动到放置点失败, ret=%d\r\n", ret);
    step = 0;
    Pump_Off();
    StateMachine_Reset(false);
}

/**
 * @brief 释放箱子状态处理
 * @note 抓取的逆过程：下压放置 → 释放 → 抬升 → 回零
 */
void State_ReleaseBox(void) {
    static uint8_t step = 0;
    static uint32_t timer = 0;
    int ret;

    float place_x = g_system.mission.place.x;
    float place_y = g_system.mission.place.y;
    float place_z = g_system.mission.place.z;

    bool run_next = true;

    while (run_next) {
        run_next = false;

        switch (step) {
        case 0:
            printf("\n→ 下压到放置点 Z=%.1f\r\n", place_z);
            ret = Motion_MoveToXYZ_RuckigSmooth(place_x, place_y, place_z, PICK_PITCH_DEG, MOTION_PLACE_DURATION_S);
            if (ret != 0) goto ERROR_HANDLER;

            step++;
            run_next = true; // 【瞬间接续】箱子碰到桌面，立刻关气泵！
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break;

        case 1:
            printf("→ 关闭气泵，释放物体\r\n");
            Pump_Off();
            g_system.status.pump_on = false;
            timer = osKernelGetTickCount();

            step++;
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break; // 交出 CPU，让系统物理等待物体落稳

        case 2: // 非阻塞等待气压泄放，物体落地
            if (osKernelGetTickCount() - timer >= PUMP_OFF_DELAY_MS) {
                printf("✓ 物体已释放\r\n");

                step++;
                run_next = true; // 【瞬间接续】物体一落稳，手臂立刻抬起撤退！
                g_system.sm.state_enter_time = osKernelGetTickCount();
            }
            break;

        case 3: // 抬升离开
            printf("→ 抬升到安全高度\r\n");
            ret = Motion_MoveToXYZ_RuckigSmooth(place_x, place_y, PLACE_SAFE_LIFT_HEIGHT_MM, PICK_PITCH_DEG, 2.0f);
            if (ret != 0) goto ERROR_HANDLER;

            // 全部任务完成
            printf("\r\n╔════════════════════════════════════════╗\r\n");
            printf("║  ✓ 任务完成！                         ║\r\n");
            printf("╚════════════════════════════════════════╝\r\n");

            step = 0;
            StateMachine_Reset(true);
            break;
        }
    }
    return;

ERROR_HANDLER:
    printf("[错误] 释放过程失败\r\n");
    step = 0;
    Pump_Off();
    StateMachine_Reset(false);
}

/**
 * @brief 错误状态处理
 * @note 系统进入安全状态，等待手动复位
 */
void State_Error(void) {
    static uint32_t last_print = 0;

    // 确保气泵关闭
    if (g_system.status.pump_on) {
        Pump_Off();
        g_system.status.pump_on = false;
    }

    // 每秒打印一次错误信息
    uint32_t now = osKernelGetTickCount();
    if (now - last_print > 1000) {
        last_print = now;
        LOG_E(TAG, "System in ERROR state! Manual reset required.");
        LOG_E(TAG, "Last state: %s, Retry count: %d",
              StateMachine_GetStateName(g_system.sm.prev_state),
              g_system.sm.retry_count);
    }

    osDelay(100);

    // 可以通过外部命令或按钮复位
    // 这里简单实现：10秒后自动复位
    if (g_system.sm.state_duration > 10000) {
        LOG_W(TAG, "Auto-reset after 10s in ERROR state");
        StateMachine_Reset(true);
    }
}