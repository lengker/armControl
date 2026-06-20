/**
 ******************************************************************************
 * @file    state_machine.c
 * @brief   自动抓取流程状态机实现 (极致丝滑、零延迟衔接、全注释版本)
 * 每个状态函数（State_MoveToBox/State_GrabBox）内部用static step拆分多段子动作：下降→开泵→延时等待→抬升
 *
 * @author  Your Team
 * @date    2026-05-03
 ******************************************************************************
 */

#include "state_machine.h"
#include "logger.h"
#include "config.h"
#include "motion.h"
#include "pump.h"
#include "myuart.h"
#include "cmsis_os2.h"
#include <math.h>
#include <stdio.h>
#include <stdbool.h>
#include "DrEmpower_can.h"
#include "calculate.h"

/* ========== 日志标签 ========== */
#define TAG "StateMachine"

/* ========== 外部全局变量 ========== */
extern SystemContext_t g_system;
// 来自 motion.c 的记忆坐标，用于更新状态
extern float current_arm_x, current_arm_y, current_arm_z;
extern float current_joint_0, current_joint_1, current_joint_2;

/* 这两个标志用于重置带 static step 的子流程。
 * 原因：State_MoveToPlace() / State_ReleaseBox() 内部用 static step 记录执行到第几小步。
 * 如果一轮任务结束后不清零，下一轮任务可能从上次的悬停/释放步骤继续跑。
 * 所以每次状态机“重新进入”对应状态时，在 StateMachine_Transition() 中置位，
 * 对应状态函数第一次执行时再把自己的 step 清零。
 */
static bool g_reset_move_to_place_steps = true;
static bool g_reset_release_steps = true;

/* ========== 状态超时配置表 ========== */
// 规定了每个阶段得最大用时，防止机械臂卡住不动、电机堵转、掉电、堵在半路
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
// 每20ms 查询电机：是否到达目标角度。问的频率太快容易使can总线堵塞
//-----------------------------------------------------------------------------
static bool Check_Motor_Arrived(uint8_t id, float target_angle, float tolerance) {
    // 调用大然库的获取角度函数
    float current_angle = get_angle(id);
    if (fabsf(current_angle - target_angle) <= tolerance) {
        return true;
    }
    return false;
}

static float ClampFloatLocal(float value, float min_value, float max_value) {
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static float CalculatePlaceBaseAngleDeg(float x, float y) {
    const float rad_to_deg = 57.2957795f;
    return ClampFloatLocal(atan2f(y, x) * rad_to_deg, J0_MIN, J0_MAX);
}

static bool TryPullBackBoxForIkRetry(uint8_t failed_step, int ret) {
    if (ret != -11) {
        return false;
    }

    if (g_system.mission.pick_ik_retry_count >= PICK_IK_RETRY_MAX_COUNT) {
        printf("[IK-Retry] 抬升步骤%u IK failed，但已达到最大回收重试次数 %u，停止重试。\r\n",
               failed_step,
               (unsigned int)PICK_IK_RETRY_MAX_COUNT);
        return false;
    }

    float old_x = g_system.mission.box.x;
    float old_y = g_system.mission.box.y;
    float old_z = g_system.mission.box.z;
    float radius = sqrtf(old_x * old_x + old_y * old_y);

    if (radius <= (PICK_IK_RETRY_PULLBACK_MM + 1.0f)) {
        printf("[IK-Retry] 抬升步骤%u IK failed，但当前半径 %.1fmm 太小，无法继续向原点回收。\r\n",
               failed_step,
               radius);
        return false;
    }

    float new_radius = radius - PICK_IK_RETRY_PULLBACK_MM;
    float scale = new_radius / radius;
    float new_x = old_x * scale;
    float new_y = old_y * scale;

    g_system.mission.pick_ik_retry_count++;
    g_system.mission.box.x = new_x;
    g_system.mission.box.y = new_y;
    g_system.mission.box.z = old_z;

    printf("[IK-Retry] 第%u/%u次自动回收重试，触发步骤=%u ret=%d\r\n",
           g_system.mission.pick_ik_retry_count,
           (unsigned int)PICK_IK_RETRY_MAX_COUNT,
           failed_step,
           ret);
    printf("[IK-Retry] 原箱子坐标: (%.1f, %.1f, %.1f), 半径=%.1fmm\r\n",
           old_x, old_y, old_z, radius);
    printf("[IK-Retry] 新箱子坐标: (%.1f, %.1f, %.1f), 半径=%.1fmm，向原点回收 %.1fmm\r\n",
           new_x, new_y, old_z, new_radius, PICK_IK_RETRY_PULLBACK_MM);

    return true;
}

/**
 * @brief 初始化状态机
 */
void StateMachine_Init(void) {
    g_system.sm.current_state = STATE_IDLE;
    g_system.sm.prev_state = STATE_IDLE;
    g_system.sm.state_enter_time = osKernelGetTickCount(); // 获取当前时间，记录这个状态何时开始，是否超时，超时进入ERROR
    g_system.sm.state_duration = 0;
    g_system.sm.retry_count = 0;
    g_system.sm.timeout_flag = false;

    LOG_I(TAG, "State machine initialized");
}

/**
 * @brief 状态机主循环
 */
void StateMachine_Run(void) {
    MyUART_HandlePendingVisionFrame();

    // 处理来自串口中断的待处理狗指令（在任务上下文执行实际状态转换）
    MyUART_HandlePendingDogCmds();

    // 检查工作模式，只在自动模式开始抓取状态机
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
        // 按下急停时停止所有动作
        LOG_E(TAG, "Emergency stop activated!");
        StateMachine_Transition(STATE_ERROR);
        return;
    }

    // 更新状态持续时间
    g_system.sm.state_duration = osKernelGetTickCount() - g_system.sm.state_enter_time;

    // 检查超时
    if (StateMachine_CheckTimeout()) { // 如果超时
        LOG_E(TAG, "State timeout! State=%s Duration=%lums",
              StateMachine_GetStateName(g_system.sm.current_state), // 看看哪个状态超时了
              (unsigned long)g_system.sm.state_duration);
        // 重试次数 +1
        if (StateMachine_IncrementRetry() >= SM_MAX_RETRY_COUNT) {
            LOG_E(TAG, "Max retry reached, entering ERROR state");
            // 重试到上限 → 报错
            StateMachine_Transition(STATE_ERROR);
            return;
        } else {
            // 还没到上限 → 重试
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
    g_system.mission.grab_waiting_next_vision = false;
    g_system.mission.place_release_requested = false;

    if (clear_retry) {
        g_system.sm.retry_count = 0;
        g_system.mission.pick_ik_retry_count = 0;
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

    g_system.sm.prev_state = g_system.sm.current_state; // 记录上一个状态
    g_system.sm.current_state = new_state; // 切换到新状态
    g_system.sm.state_enter_time = osKernelGetTickCount(); // 新状态开始计时
    g_system.sm.state_duration = 0; // 把上一次计时时长清零
    g_system.sm.timeout_flag = false; // 重置上一次超时标志

    if (new_state == STATE_MOVE_TO_PLACE) {
        g_reset_move_to_place_steps = true;
    } else if (new_state == STATE_RELEASE_ALL) {
        g_reset_release_steps = true;
    }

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
 *       我们不再让机械臂在空中的“预备点”刹车停顿。
 *       本阶段只负责将机械臂从当前位置安全平滑地移动到箱子的“投影预备点”（高空Z），
 *       到位后，直接以极速切入下压抓取阶段，实现单笔画流畅运转！
 */
void State_MoveToBox(void) {
    static uint8_t step = 0;
    int ret; // Ruckig函数返回值，0代表移动动作执行成功，到位了

    // 计算预备点坐标（箱子上方 + 偏移）
    float approach_x = g_system.mission.box.x;
    float approach_y = g_system.mission.box.y;
    float approach_z = g_system.mission.box.z + PICK_APPROACH_OFFSET_Z_MM;
    float safe_z = 100.0f;  // 安全高度，比如Z=100mm

    printf("[State_MoveToBox] enter step=%u current_arm=(%.1f, %.1f, %.1f) target=(%.1f, %.1f, %.1f) safe_z=%.1f approach_z=%.1f\r\n",
           step,
           current_arm_x, current_arm_y, current_arm_z,
           approach_x, approach_y, approach_z,
           safe_z, approach_z);

    // 【零延迟引擎核心 2：步骤间的无缝衔接】
    // run_next 为 true 时，当前 while 循环不退出，立刻运行 switch 的下一个 case。
    bool run_next = true;

    while (run_next) {
        run_next = false; // 默认交出 CPU，除非子步骤完成要求瞬间接续

        switch (step) {
        case 0:
            printf("\r\n--- 阶段1: 前往箱子 (%.1f, %.1f) ---\r\n", approach_x, approach_y);
            printf("[State_MoveToBox] step0 safe check current_z=%.1f safe_z=%.1f approach_z=%.1f\r\n",
                   current_arm_z, safe_z, approach_z);

            // 先抬高到安全高度（避免碰撞）
            if (current_arm_z < safe_z && approach_z < safe_z) {
                printf("\n→ 先移动到安全高度 Z=%.1f\r\n", safe_z);
                // Ruckig自带阻塞，返回0即代表物理到达，无需osDelay
                ret = Motion_MoveToXYZ_RuckigSmooth(g_system.mission.box.x, g_system.mission.box.y, safe_z, PICK_PITCH_DEG, 5.0f);
                printf("[State_MoveToBox] step0 safe height ret=%d\r\n", ret);
                if (ret != 0) goto ERROR_HANDLER;
            } else {
                printf("[State_MoveToBox] skip safe height move (current_z=%.1f, approach_z=%.1f)\r\n",
                       current_arm_z, approach_z);
            }

            step++;
            run_next = true; // 【瞬间接续】轨迹走完，立马通知引擎执行下一步，不留停顿！
            // 【超时保护】刷新状态机计时，防止步数过多总时间超限
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break;

        case 1:
            printf("[State_MoveToBox] step1 moving to prepoint target=(%.1f, %.1f, %.1f) duration=%.1f\r\n",
                   approach_x, approach_y, approach_z, MOTION_APPROACH_DURATION_S);
            printf("→ 移动到预备点\r\n");
            // 直接一条直线奔向目标上方的预备点
            ret = Motion_MoveToXYZ_RuckigSmooth(approach_x, approach_y, approach_z, PICK_PITCH_DEG, MOTION_APPROACH_DURATION_S);
            printf("[State_MoveToBox] step1 ret=%d\r\n", ret);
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
    printf("[错误] 阶段1失败, ret=%d\r\n", ret);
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
            printf("\r\n--- 阶段2: 抓取 Z=%.1f ---\r\n", grab_z);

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
            if (ret != 0) {
                if (TryPullBackBoxForIkRetry(step, ret)) {
                    Pump_Off();
                    g_system.status.pump_on = false;
                    step = 0;
                    timer = 0;
                    StateMachine_Transition(STATE_MOVE_TO_BOX1);
                    return;
                }
                goto ERROR_HANDLER;
            }

            step++;
            run_next = true; // 【瞬间接续】
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break;

        case 4: // 第二段抬升
            printf("\n→ 第二段抬升\r\n");
            ret = Motion_MoveToXYZ_RuckigSmooth(grab_x, grab_y + 30.0f, grab_z + 140.0f, PICK_PITCH_DEG, 3.0f);
            if (ret != 0) {
                if (TryPullBackBoxForIkRetry(step, ret)) {
                    Pump_Off();
                    g_system.status.pump_on = false;
                    step = 0;
                    timer = 0;
                    StateMachine_Transition(STATE_MOVE_TO_BOX1);
                    return;
                }
                goto ERROR_HANDLER;
            }

            step++;
            run_next = true; // 【瞬间接续】
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break;

        case 5: // 第三段抬升
            printf("\n→ 抬升到安全高度\r\n");
            ret = Motion_MoveToXYZ_RuckigSmooth(grab_x, grab_y + 30.0f, PICK_SAFE_LIFT_HEIGHT_MM, PICK_PITCH_DEG, MOTION_LIFT_DURATION_S);
            if (ret == 0) {
                printf("✓ 箱子已抬升到安全高度\r\n");
                UART2_Report_Grasped(); // 汇报已经抓到，狗可以走了
                step = 0;
                StateMachine_Transition(STATE_LIFT_BOX1);
            } else {
                if (TryPullBackBoxForIkRetry(step, ret)) {
                    Pump_Off();
                    g_system.status.pump_on = false;
                    step = 0;
                    timer = 0;
                    StateMachine_Transition(STATE_MOVE_TO_BOX1);
                    return;
                }
                goto ERROR_HANDLER;
            }
            break;
        }
    }
    return;

ERROR_HANDLER:
    printf("[错误] 阶段2失败, ret=%d\r\n", ret);
    UART2_Report_OutOfLimit(); // 汇报当前接受到的坐标无法抓取
    step = 0;
    Pump_Off();
    StateMachine_Reset(false);
}

/**
 * @brief 抬升箱子状态处理
 * @note 分步回到初始位置：先转底座到0°，再收大小臂
 */
void State_LiftBox(void) {
    /* 抓取后的等待姿态不再回到正前方。
     * 旧逻辑会先把底盘转到 0 度，再回到 (235, 0, 240)。
     * 现在直接移动到 config.h 的 CARRY_HOVER_* 侧边悬空点，
     * 便于狗移动时让箱子停在机械臂一侧。
     */
    printf("\r\n--- 阶段3: 移动到侧边携带悬空点 ---\r\n");
    printf("→ 携带悬空点 target=(%.1f, %.1f, %.1f)\r\n",
           CARRY_HOVER_X_MM,
           CARRY_HOVER_Y_MM,
           CARRY_HOVER_Z_MM);

    int carry_ret = Motion_MoveToXYZ_RuckigSmooth(CARRY_HOVER_X_MM,
                                                  CARRY_HOVER_Y_MM,
                                                  CARRY_HOVER_Z_MM,
                                                  PICK_PITCH_DEG,
                                                  CARRY_HOVER_DURATION_S);
    if (carry_ret == 0) {
        printf("✓ 已到达侧边携带悬空点，等待放置指令\r\n");
        StateMachine_Transition(STATE_MOVE_TO_PLACE);
    } else {
        printf("[错误] 移动到侧边携带悬空点失败 ret=%d\r\n", carry_ret);
        UART2_Report_OutOfLimit();
        StateMachine_Reset(false);
    }
    return;

    static uint8_t step = 0;
    static uint32_t polling_timer = 0;

    bool run_next = true;

    while (run_next) {
        run_next = false;

        switch (step) {
        case 0:
            printf("\r\n--- 阶段3: 回零 ---\r\n");
            printf("→ 转底座至0°\r\n");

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
                    printf("✓ 底座到位\r\n");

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
            printf("→ 收臂回初始点\r\n");
            // 为了平滑不撞机，使用 Ruckig 走直线回零，而不是生硬发角度
            int ret = Motion_MoveToXYZ_RuckigSmooth(235.0f, 0.0f, 240.0f, PICK_PITCH_DEG, 0);
            if (ret == 0) {
                printf("✓ 已回零\r\n");
                step = 0;
                StateMachine_Transition(STATE_MOVE_TO_PLACE);
            } else {
                printf("[错误] 回零失败\r\n");
                UART2_Report_OutOfLimit();
                step = 0;
                StateMachine_Reset(false);
            }
            break;
        }
    }
}


/**
 * @brief 移动到放置点状态处理
 * @note 【极致丝滑优化版】：将原本的“1.直线外伸 -> 2.单转底座 -> 3.大小臂送出”3段分立动作，
 *       合并为“1.直线外伸 -> 2.复合滑行（底座+大小臂同时联动）” 2段动作。
 *       彻底干掉了原 case 1 中死等底座到位的物理刹车与 CAN 总线查询死区。
 */
void State_MoveToPlace(void) {
    static uint8_t step = 0;
    static uint32_t base_rotate_start_time = 0;
    static uint32_t last_wait_msg_time = 0;
    int ret;

    if (g_reset_move_to_place_steps) {
        step = 0;
        base_rotate_start_time = 0;
        last_wait_msg_time = 0;
        g_reset_move_to_place_steps = false;
    }

    // 获取放置点坐标
    float place_x = g_system.mission.place.x;
    float place_y = g_system.mission.place.y;
    uint8_t place_layer = g_system.mission.place_layer;

    // 定义避让相机的安全半径 (毫米)
    const float SAFE_CLEARANCE_RADIUS = 350.0f;

    bool run_next = true;

    while (run_next) {
        run_next = false;

        switch (step) {
        case 0:
            /* 抓取完成后，狗还需要带着箱子移动到放置区。
             * 新协议中放置层数随 0x02 指令一起发来，因此这里不能提前移动到放置点。
             * 只有收到合法的 0x02 + 层数参数后，才进入后续一层/二层放置路径。
             */
            if (!g_system.mission.place_release_requested) {
                if (osKernelGetTickCount() - last_wait_msg_time > 2000) {
                    printf("✓ 等待狗到达放置区并发送放置指令 AA 99 02 <10|20> checksum 0D...\r\n");
                    last_wait_msg_time = osKernelGetTickCount();
                }
                g_system.sm.state_enter_time = osKernelGetTickCount();
                osDelay(100);
                break;
            }

            printf("\r\n--- 阶段4: 收到第%u层放置请求，安全避障并送出 ---\r\n", place_layer);
            printf("→ 1. 伸长避障 (X=%.1f)\r\n", SAFE_CLEARANCE_RADIUS);

            step = 1;
            run_next = true;
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break;

        case 1:
            printf("→ 2. 伸长避障 (X=%.1f)\r\n", SAFE_CLEARANCE_RADIUS);

            // 第一步：直伸出，将旋转半径拉大，避开近端相机
            ret = Motion_MoveToXYZ_RuckigSmooth(SAFE_CLEARANCE_RADIUS, 0.0f, current_arm_z, PICK_PITCH_DEG, 2.0f);
            if (ret != 0) goto ERROR_HANDLER;

            step = 2;
            run_next = true; // 【瞬间接续】伸展到位瞬间，立刻切入下一步
            g_system.sm.state_enter_time = osKernelGetTickCount();
            break;

        case 2:
            if (place_layer == 2) {
                float target_base_angle = CalculatePlaceBaseAngleDeg(place_x, place_y);

                printf("→ 3. 二层专用：保持Z不变，只旋转底盘到 %.1f°\r\n", target_base_angle);

                /* 二层放置时，箱子底部离第一层很近。
                 * 这里故意不让大小臂同时联动，只让底盘转到放置方向：
                 *   - 大臂、小臂保持当前角度，所以末端 Z 和伸出半径基本不变；
                 *   - 等底盘方向对准后，再进入下一步移动到放置点上方；
                 *   - 这样可以减少箱子横向扫过第一层时发生碰撞的概率。
                 *
                 * 注意：这里使用 set_angle() 下发底盘目标角，不调用 get_angle() 等待回读。
                 * 等待时间由 PLACE_LAYER2_BASE_ROTATE_SETTLE_MS 给定，现场可按底盘速度调大/调小。
                 */
                set_angle(ID_BASE,
                          target_base_angle,
                          PLACE_LAYER2_BASE_ROTATE_SPEED_DEG_S,
                          PLACE_LAYER2_BASE_ROTATE_ACCEL_DEG_S2,
                          1);

                current_joint_0 = target_base_angle;
                forward_kinematics_default(current_joint_0,
                                          current_joint_1,
                                          current_joint_2,
                                          0,
                                          &current_arm_x,
                                          &current_arm_y,
                                          &current_arm_z);

                base_rotate_start_time = osKernelGetTickCount();
                step = 3;
                g_system.sm.state_enter_time = osKernelGetTickCount();
                break;
            }

            printf("→ 3. 一层流程：复合运动直达放置点上方\r\n");
            ret = Motion_MoveToXYZ_RuckigSmooth(place_x, place_y, PLACE_SAFE_LIFT_HEIGHT_MM, PICK_PITCH_DEG, 0);

            if (ret == 0) {
                printf("✓ 一层已到达放置点上方，进入释放流程\r\n");
                g_system.mission.place_release_requested = false;
                step = 0;
                StateMachine_Transition(STATE_RELEASE_ALL);
            } else {
                goto ERROR_HANDLER;
            }
            break;

        case 3:
            if (osKernelGetTickCount() - base_rotate_start_time >= PLACE_LAYER2_BASE_ROTATE_SETTLE_MS) {
                printf("✓ 二层底盘旋转等待完成\r\n");
                step = 4;
                run_next = true;
                g_system.sm.state_enter_time = osKernelGetTickCount();
            }
            break;

        case 4:
            printf("→ 4. 二层专用：移动到放置点上方\r\n");
            ret = Motion_MoveToXYZ_RuckigSmooth(place_x, place_y, PLACE_SAFE_LIFT_HEIGHT_MM, PICK_PITCH_DEG, 0);

            if (ret == 0) {
                printf("✓ 二层已到达放置点上方，进入释放流程\r\n");
                g_system.mission.place_release_requested = false;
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
        printf("[错误] 阶段4失败, ret=%d\r\n", ret);
        UART2_Report_OutOfLimit();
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

    if (g_reset_release_steps) {
        step = 0;
        timer = 0;
        g_reset_release_steps = false;
    }

    float place_x = g_system.mission.place.x;
    float place_y = g_system.mission.place.y;
    float place_z = g_system.mission.place.z;
    uint8_t place_layer = g_system.mission.place_layer;

    bool run_next = true;

    while (run_next) {
        run_next = false;

        switch (step) {
        case 0:
            printf("\r\n--- 阶段5: 释放 第%u层 Z=%.1f ---\r\n", place_layer, place_z);

            printf("→ 下压放置\r\n");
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
                UART2_Report_Placed();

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
            printf("\r\n╔═════════════════ ✓ 任务完成 ═════════════════╗\r\n");

            step = 0;
            StateMachine_Reset(true);
            break;
        }
    }
    return;

ERROR_HANDLER:
    printf("[错误] 阶段5失败\r\n");
    UART2_Report_OutOfLimit();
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
