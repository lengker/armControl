#include "myuart.h"
#include "types.h"
#include "logger.h"
#include "config.h"
#include "pump.h"
#include "motion.h"
#include "state_machine.h"
#include "calculate.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#define TAG "UART"

/* UART4 正式联调协议长度。
 * 新小电脑把“相机+动作协调”合到一个程序里，最终只接 G4 的 UART4。
 * UART4 RX 同时接收：
 *   1) AA 55 + x/y/z(float big-endian, 单位 cm) + checksum + 0D，共 16 字节；
 *   2) AA 99 + cmd + param + checksum + 0D，共 6 字节。
 * 中断里只做收包和拷贝，坐标转换、printf、状态切换都放到任务上下文执行。
 */
#define UART4_VISION_FRAME_LEN      16
#define UART4_DOG_CMD_FRAME_LEN     6

// 引用外部串口句柄
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart4;

/* ========== 全局系统上下文 ========== */
SystemContext_t g_system = {
    .work_mode = WORK_MODE_AUTO,
    .sm = {
        .current_state = STATE_IDLE,
        .prev_state = STATE_IDLE,
        .state_enter_time = 0,
        .state_duration = 0,
        .retry_count = 0,
        .timeout_flag = false
    },
    .camera = {
        .raw = {0, 0, 0},
        .converted = {0, 0, 0},
        .timestamp = 0,
        .valid = false
    },
    .arm_target = {
        .target = {235.0f, 0.0f, 240.0f},
        .pitch = PICK_PITCH_DEG,
        .timestamp = 0
    },
    .mission = {
        .box = {SELF_TEST_BOX_X_MM, SELF_TEST_BOX_Y_MM, SELF_TEST_BOX_Z_MM},
        /* 放置点默认值。
         * 实际比赛时，X/Y 后续可以由小电脑更新；
         * 如果小电脑没有给放置点 X/Y，就使用 config.h 里的 PLACE_POINT_X/Y_MM。
         * Z 默认按第一层高度 PLACE_POINT_Z_MM，也就是 PLACE_LAYER1_Z_MM。
         */
        .place = {PLACE_POINT_X_MM, PLACE_POINT_Y_MM, PLACE_POINT_Z_MM},
        .place_layer = 1,
        .pick_ik_retry_count = 0,
        .grab_waiting_next_vision = false,
        .place_release_requested = false
    },
    .status = {
        .pump_on = false,
        .motion_active = false,
        .emergency_stop = false
    }
};

/* ========== 缓冲区定义 ========== */
uint8_t vofa_buf[10];
uint8_t vision_buf[25];
uint8_t dog_buf[8];
static char usart1_text_buf[64];
static uint8_t usart1_text_index = 0;

/* ========== 协议处理器实例 ========== */
ProtocolHandler vofa_handler;
ProtocolHandler vision_handler;
ProtocolHandler dog_handler;

/* Pending command set by ISR, processed later in task context */
volatile uint8_t g_pending_dog_cmd_id = 0;
volatile uint8_t g_pending_dog_cmd_param = 0;
static volatile uint8_t g_pending_vision_frame[19];
static volatile uint8_t g_pending_vision_frame_ready = 0;

/* UART4 新 16 字节坐标帧的 pending 缓冲。
 * UART4 接收中断只负责把完整 AA55 帧拷贝到这里并置位；
 * StateMachine_Run() 会定期调用 MyUART_HandlePendingVisionFrame()，
 * 在任务态完成校验、float 解析、坐标转换和状态切换。
 */
static volatile uint8_t g_pending_uart4_vision_frame[UART4_VISION_FRAME_LEN];
static volatile uint8_t g_pending_uart4_vision_frame_ready = 0;

/* UART1/VOFA 自发自收测试开关：
 * 0 = 关闭，grab/put/retry 文本命令不会触发状态机
 * 1 = 开启，可在 VOFA 底部输入框发送 grab/put/retry 来模拟小电脑/狗端指令
 */
volatile uint8_t g_self_loopback_enabled = SELF_LOOPBACK_MODE_DEFAULT;

/* 自发自收模式使用的“当前箱子坐标”。
 *
 * 初始值来自 config.h 里的 SELF_TEST_BOX_*，方便完全不接相机时也能自测。
 * 后续只要收到新的相机坐标并完成 Camera->Arm 转换，就会刷新这三个值。
 * 因此 VOFA 里再发送 grab/retry 时，会使用“刚刚收到的最新相机目标”，
 * 而不是一直使用固定写死的测试坐标。
 */
static float g_self_loopback_box_x = SELF_TEST_BOX_X_MM;
static float g_self_loopback_box_y = SELF_TEST_BOX_Y_MM;
static float g_self_loopback_box_z = SELF_TEST_BOX_Z_MM;

static void SelfLoopback_UpdateLatestBoxCoordinate(float x, float y, float z) {
    g_self_loopback_box_x = x;
    g_self_loopback_box_y = y;
    g_self_loopback_box_z = z;
}

/* 自发自收：写入预设放置坐标。
 * 后续 put 会置 g_pending_dog_cmd_id=0x02，
 * 让原有状态机按真实 RELEASE 指令继续执行。
 */
static void SelfLoopback_LoadPlaceCoordinate(float x, float y, float z, uint8_t layer) {
    g_system.mission.place.x = x;
    g_system.mission.place.y = y;
    g_system.mission.place.z = z;
    g_system.mission.place_layer = layer;
}

void MyUART_HandlePendingDogCmds(void) {
    uint8_t cmd;
    uint8_t param;

    taskENTER_CRITICAL();
    cmd = g_pending_dog_cmd_id;
    param = g_pending_dog_cmd_param;
    if (cmd != 0) {
        g_pending_dog_cmd_id = 0; // clear immediately
        g_pending_dog_cmd_param = 0;
    }
    taskEXIT_CRITICAL();

    if (cmd == 0) return;

    /* 简洁联调日志：这里只打印小电脑发来的指令、参数和当前状态。
     * 以前这里会把 raw/converted/mission 全部展开，现场看日志时容易淹没真正关键的信息。
     * 坐标详情由 [Vision-UART4] 打印；状态回传由 [UART4-TX] 打印。
     */
    printf("\r\n[CMD-RX] UART command: cmd=0x%02X param=0x%02X current_state=%s\r\n",
           cmd,
           param,
           StateMachine_GetStateName(g_system.sm.current_state));
    switch (cmd) {
        case 0x01:
            printf("\r\n[USART-RX] Process pending [01] -> ARM_GRAB_ON_NEXT_VISION\r\n");
            if (g_system.sm.current_state == STATE_IDLE) {
                /* 自动流程关键逻辑：
                 * 收到抓取指令后，不再立即使用“之前缓存的相机坐标”开始抓。
                 * 狗移动到箱子附近期间，之前的坐标可能已经过时；因此这里只置位等待标志。
                 * 下一帧视觉坐标到达 Vision_Callback() 时，才把那一帧写入 mission.box 并进入 MOVE_TO_BOX。
                 */
                if (g_system.camera.valid) {
                    /* 已经收到过相机坐标：按自动流程要求，不立刻用旧坐标抓。
                     * 这里先“武装”抓取，等下一帧 UART2 相机坐标到达后，再用最新坐标进入抓取。
                     */
                    g_system.mission.grab_waiting_next_vision = true;
                    g_system.mission.pick_ik_retry_count = 0;
                    printf("[USART-RX] START_GRAB accepted. Camera valid, waiting for next vision frame before moving.\r\n");
                } else {
                    /* 从未收到相机坐标：允许用 config.h 里的默认箱子坐标直接测试抓取。 */
                    g_system.mission.box.x = SELF_TEST_BOX_X_MM;
                    g_system.mission.box.y = SELF_TEST_BOX_Y_MM;
                    g_system.mission.box.z = SELF_TEST_BOX_Z_MM;
                    g_system.mission.grab_waiting_next_vision = false;
                    g_system.mission.pick_ik_retry_count = 0;
                    printf("[USART-RX] No camera coordinate yet, use default box=(%.1f, %.1f, %.1f) and move now.\r\n",
                           g_system.mission.box.x,
                           g_system.mission.box.y,
                           g_system.mission.box.z);
                    StateMachine_Transition(STATE_MOVE_TO_BOX1);
                }
            } else {
                //printf("[USART-RX] 警告：机械臂正忙，忽略指令。当前状态=%s\r\n",
                       //StateMachine_GetStateName(g_system.sm.current_state));
            }
            break;
        case 0x02: //02是放置类型的指令，分为放1/2层
            printf("\r\n[USART-RX] Process pending [02] -> PLACE_REQUEST\r\n");
            if (g_system.sm.current_state == STATE_MOVE_TO_PLACE) {
                if (param == 0x10) {
                    /* 放第一层：小电脑必须把层数写在 param=0x10 中。 */
                    g_system.mission.place_layer = 1;
                    g_system.mission.place.x = FIXED_PLACE_LAYER1_X_MM;
                    g_system.mission.place.y = FIXED_PLACE_LAYER1_Y_MM;
                    g_system.mission.place.z = FIXED_PLACE_LAYER1_Z_MM;
                } else if (param == 0x20) {
                    /* 放第二层：小电脑必须把层数写在 param=0x20 中。 */
                    g_system.mission.place_layer = 2;
                    g_system.mission.place.x = FIXED_PLACE_LAYER2_X_MM;
                    g_system.mission.place.y = FIXED_PLACE_LAYER2_Y_MM;
                    g_system.mission.place.z = FIXED_PLACE_LAYER2_Z_MM;
                } else if (param == 0x00) {
                    printf("[USART-RX] 拒绝释放：AA99 02 缺少层数参数。请小电脑发送 AA 99 02 10 55 0D(一层) 或 AA 99 02 20 65 0D(二层)。\r\n");
                    break;
                } else {
                    printf("[USART-RX] 拒绝释放：放置指令 param=0x%02X 非法，应为 0x10(一层) 或 0x20(二层)。\r\n", param);
                    break;
                }

                g_system.mission.place_release_requested = true;
                printf("[USART-RX] 放置请求已接受：第%u层 place=(%.1f, %.1f, %.1f)，开始移动到放置点。\r\n",
                       g_system.mission.place_layer,
                       g_system.mission.place.x,
                       g_system.mission.place.y,
                       g_system.mission.place.z);
            } else {
                printf("[USART-RX] 警告：当前不在抓取后悬停等待状态，拒绝释放。current_state=%s\r\n",
                       StateMachine_GetStateName(g_system.sm.current_state));
            }
            break;
        case 0x05:
            printf("\r\n[USART-RX] 收到外部 retry/reset 指令 [05]，但该指令已废弃。\r\n");
            printf("[USART-RX] 请小电脑不要发送 retry；坐标过远或抬升 IK failed 时，机械臂会自动向原点回收 %.1fmm 并最多重试 %u 次。\r\n",
                   PICK_IK_RETRY_PULLBACK_MM,
                   (unsigned int)PICK_IK_RETRY_MAX_COUNT);
            break;
        default:
            printf("[USART-RX] 警告：收到未知待处理指令 [0x%02X]\r\n", cmd);
            break;
    }
}

/* ========== UART4 状态回传缓冲区与状态 ========== */
static uint8_t uart4_tx_buf[128];
static volatile bool uart4_tx_busy = false;
static volatile uint8_t uart4_last_tx_cmd = 0;
static volatile uint8_t uart4_last_tx_checksum = 0;

/* ========== 内部辅助函数：大端转float ========== */
static float bytes_to_float_big_endian(uint8_t* b) {
    uint32_t u = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
                 ((uint32_t)b[2] << 8)  | ((uint32_t)b[3]);
    float f;
    memcpy(&f, &u, 4);
    return f;
}

/**
 * @brief 文本命令解析器
 * @param[in] cmd 命令字符串
 * @note 支持的命令：
 *       - set <motor_id> <angle>  : 控制单个电机
 *       - mode <auto|test|follow> : 切换工作模式
 *       - pump <on|off>           : 控制气泵
 *       - reset                   : 软件复位
 */
static void parse_text_command(char* cmd) {
    char* token;
    char cmd_copy[64];
    strncpy(cmd_copy, cmd, sizeof(cmd_copy) - 1);
    cmd_copy[sizeof(cmd_copy) - 1] = '\0';
    
    // 获取第一个单词（命令）
    token = strtok(cmd_copy, " \r\n");
    if (token == NULL) return;
    
    // set 命令：set <motor_id> <angle>
    if (strcmp(token, "set") == 0) {
        char* motor_str = strtok(NULL, " \r\n");
        char* angle_str = strtok(NULL, " \r\n");
        
        if (motor_str && angle_str) {
            int motor_id = atoi(motor_str);
            float angle = atof(angle_str);
            
            // 电机ID: 1=底座, 2=大臂, 3=小臂
            if (motor_id >= 1 && motor_id <= 3) {
                printf("[CMD] Set motor %d to %.1f°\r\n", motor_id, angle);
                Motion_TestSingleMotor(motor_id, angle);
            } else {
                printf("[CMD] Error: Invalid motor ID (1=base, 2=big, 3=small)\r\n");
            }
        } else {
            printf("[CMD] Usage: set <motor_id> <angle>\r\n");
            printf("[CMD] Motor IDs: 1=base, 2=big, 3=small\r\n");
        }
    }
    // mode 命令：mode <auto|test|follow>
    else if (strcmp(token, "mode") == 0) {
        char* mode_str = strtok(NULL, " \r\n");
        
        if (mode_str) {
            if (strcmp(mode_str, "auto") == 0) {
                g_system.work_mode = WORK_MODE_AUTO;
                printf("[CMD] Switched to AUTO mode\r\n");
            } else if (strcmp(mode_str, "test") == 0) {
                g_system.work_mode = WORK_MODE_TEST;
                printf("[CMD] Switched to TEST mode\r\n");
            } else if (strcmp(mode_str, "follow") == 0) {
                g_system.work_mode = WORK_MODE_FOLLOW;
                printf("[CMD] Switched to FOLLOW mode\r\n");
            } else {
                printf("[CMD] Error: Unknown mode (auto|test|follow)\r\n");
            }
        } else {
            printf("[CMD] Usage: mode <auto|test|follow>\r\n");
        }
    }
    // pump 命令：pump <on|off>
    else if (strcmp(token, "pump") == 0) {
        char* state_str = strtok(NULL, " \r\n");
        
        if (state_str) {
            if (strcmp(state_str, "on") == 0) {
                Pump_On();
                fa_Off();
                g_system.status.pump_on = true;
                printf("[CMD] Pump ON\r\n");
            } else if (strcmp(state_str, "off") == 0) {
                Pump_Off();
                fa_On();
                g_system.status.pump_on = false;
                printf("[CMD] Pump OFF\r\n");
            } else {
                printf("[CMD] Error: Unknown state (on|off)\r\n");
            }
        } else {
            printf("[CMD] Usage: pump <on|off>\r\n");
        }
    }
    // reset 命令
    /* ==================== UART1/VOFA 自发自收测试模式 BEGIN ====================
     * 用途：
     *   在 VOFA 底部文本发送栏输入命令，模拟“小电脑/狗”发来的抓取、放下、重抓指令。
     *   这样可以不接小电脑、不接狗，只用 UART1 调试整套抓放状态机。
     *
     * 使用方法：
     *   1) 先发送：self 1   -> 开启自发自收测试模式
     *   2) 再发送：grab     -> 写入“最新相机箱子坐标”，并模拟 START_GRAB
     *   3) 再发送：put 1    -> 写入默认 X/Y + 第一层 Z，并模拟 RELEASE
     *      或发送：put 2    -> 写入默认 X/Y + 第二层 Z，并模拟 RELEASE
     *   4) 如需重抓：retry  -> 复用“最新相机箱子坐标”，并模拟 START_GRAB
     *   5) 发送：self 0     -> 关闭该测试模式
     *
     * 坐标来源：
     *   - 上电后默认为 config.h 中 SELF_TEST_BOX_* 配置的初始测试坐标；
     *   - 后续只要 UART2 收到真实相机坐标，或者 UART1 手动发送 vision x y z，
     *     这里的自测箱子坐标就会自动跟随为刚刚转换出的机械臂坐标。
     *
     * 注意：
     *   grab/put/retry 不直接调用运动函数，而是复用 g_pending_dog_cmd_id。
     *   因此后续仍走原来的 MyUART_HandlePendingDogCmds() 和 StateMachine 流程。
     * ==================== UART1/VOFA 自发自收测试模式 END ==================== */
    else if (strcmp(token, "self") == 0 || strcmp(token, "loop") == 0) {
        char* state_str = strtok(NULL, " \r\n");

        if (state_str) {
            if (strcmp(state_str, "1") == 0 || strcmp(state_str, "on") == 0) {
                g_self_loopback_enabled = 1;
                printf("[CMD] Self-loopback mode ON\r\n");
                printf("[CMD] Self-loopback current box=(%.1f, %.1f, %.1f)\r\n",
                       g_self_loopback_box_x,
                       g_self_loopback_box_y,
                       g_self_loopback_box_z);
            } else if (strcmp(state_str, "0") == 0 || strcmp(state_str, "off") == 0) {
                g_self_loopback_enabled = 0;
                printf("[CMD] Self-loopback mode OFF\r\n");
            } else {
                printf("[CMD] Usage: self <1|0>\r\n");
            }
        } else {
            printf("[CMD] Self-loopback mode: %d\r\n", g_self_loopback_enabled);
        }
    }
    else if (strcmp(token, "grab") == 0) {
        if (!g_self_loopback_enabled) {
            printf("[CMD] Self-loopback disabled. Use: self 1\r\n");
            return;
        }

        g_pending_dog_cmd_id = 0x01;
        printf("[CMD] Self grab: pending START_GRAB. Cached box=(%.1f, %.1f, %.1f), waiting for next vision frame\r\n",
               g_self_loopback_box_x,
               g_self_loopback_box_y,
               g_self_loopback_box_z);
    }
    else if (strcmp(token, "retry") == 0) {
        if (!g_self_loopback_enabled) {
            printf("[CMD] Self-loopback disabled. Use: self 1\r\n");
            return;
        }

        g_pending_dog_cmd_id = 0x01;
        printf("[CMD] Self retry: pending START_GRAB. Cached box=(%.1f, %.1f, %.1f), waiting for next vision frame\r\n",
               g_self_loopback_box_x,
               g_self_loopback_box_y,
               g_self_loopback_box_z);
    }
    else if (strcmp(token, "put") == 0) {
        if (!g_self_loopback_enabled) {
            printf("[CMD] Self-loopback disabled. Use: self 1\r\n");
            return;
        }

        char* layer_str = strtok(NULL, " \r\n");
        uint8_t place_layer = 1;
        float place_x = FIXED_PLACE_LAYER1_X_MM;
        float place_y = FIXED_PLACE_LAYER1_Y_MM;
        float place_z = FIXED_PLACE_LAYER1_Z_MM;
        uint8_t place_param = 0x10;

        /* 自发自收放置层数选择：
         *   put 1：放第一层，Z 使用 SELF_TEST_PLACE_LAYER1_Z_MM；
         *   put 2：放第二层，Z 使用 SELF_TEST_PLACE_LAYER2_Z_MM；
         *   put  ：不带参数时默认按第一层处理，方便临时手动测试。
         *
         * 当前自测模式下，放置点 X/Y 使用 config.h 中的 SELF_TEST_PLACE_X/Y_MM。
         * 以后如果小电脑协议里带了放置点 X/Y，可以在正式指令解析处更新 g_system.mission.place.x/y；
         * 没收到小电脑 X/Y 时，就继续使用这里的默认 X/Y。
         */
        if (layer_str) {
            if (strcmp(layer_str, "1") == 0) {
                place_layer = 1;
                place_x = FIXED_PLACE_LAYER1_X_MM;
                place_y = FIXED_PLACE_LAYER1_Y_MM;
                place_z = FIXED_PLACE_LAYER1_Z_MM;
                place_param = 0x10;
            } else if (strcmp(layer_str, "2") == 0) {
                place_layer = 2;
                place_x = FIXED_PLACE_LAYER2_X_MM;
                place_y = FIXED_PLACE_LAYER2_Y_MM;
                place_z = FIXED_PLACE_LAYER2_Z_MM;
                place_param = 0x20;
            } else {
                printf("[CMD] Usage: put <1|2>\r\n");
                printf("[CMD]   put 1 -> place layer 1, z=%.1fmm\r\n", SELF_TEST_PLACE_LAYER1_Z_MM);
                printf("[CMD]   put 2 -> place layer 2, z=%.1fmm\r\n", SELF_TEST_PLACE_LAYER2_Z_MM);
                return;
            }
        }

        SelfLoopback_LoadPlaceCoordinate(place_x,
                                         place_y,
                                         place_z,
                                         place_layer);
        g_pending_dog_cmd_id = 0x02;
        g_pending_dog_cmd_param = place_param;
        printf("[CMD] Self put layer %u: place=(%.1f, %.1f, %.1f), pending RELEASE\r\n",
               place_layer,
               g_system.mission.place.x,
               g_system.mission.place.y,
               g_system.mission.place.z);
    }
    else if (strcmp(token, "reset") == 0) {
        printf("[CMD] Software reset...\r\n");
        osDelay(100);
        NVIC_SystemReset();
    }
    // help 命令
    else if (strcmp(token, "help") == 0) {
        printf("\r\n=== Available Commands ===\r\n");
        printf("set <motor_id> <angle>  - Control single motor\r\n");
        printf("                          1=base, 2=big_arm, 3=small_arm\r\n");
        printf("mode <auto|test|follow> - Switch work mode\r\n");
        printf("pump <on|off>           - Control pump\r\n");
        printf("self <1|0>              - Enable/disable UART1 self-loopback test mode\r\n");
        printf("grab                    - Self mode: arm grab; next vision frame starts moving\r\n");
        printf("put <1|2>               - Self mode: place to layer 1 or layer 2 and release\r\n");
        printf("retry                   - Self mode: re-arm grab; next vision frame starts moving\r\n");
        printf("reset                   - Software reset\r\n");
        printf("vision <x> <y> <z>      - Simulate vision coordinates (cm)\r\n");
        printf("                         Example: vision 0.1 2.9 22.0\r\n");
        printf("help                    - Show this help\r\n");
        printf("==========================\r\n\r\n");
    }
    // vision 命令：模拟视觉坐标 vision <x> <y> <z>
    else if (strcmp(token, "vision") == 0) {
        char* x_str = strtok(NULL, " \r\n");
        char* y_str = strtok(NULL, " \r\n");
        char* z_str = strtok(NULL, " \r\n");
        
        if (x_str && y_str && z_str) {
            float cam_x = atof(x_str);
            float cam_y = atof(y_str);
            float cam_z = atof(z_str);
            
            printf("[CMD] Simulating vision coordinates: Cam(%.1f, %.1f, %.1f)cm\r\n", 
                   cam_x, cam_y, cam_z);
            
            // 调用模拟视觉坐标函数
            Simulate_VisionCoordinates(cam_x, cam_y, cam_z);
        } else {
            printf("[CMD] Usage: vision <x> <y> <z>\r\n");
            printf("[CMD] Example: vision 0.1 2.9 22.0\r\n");
            printf("[CMD] Units: centimeters (cm)\r\n");
        }
    }
    // 未知命令
    else {
        printf("[CMD] Unknown command: %s (type 'help' for commands)\r\n", token);
    }
}


/* 新增：二进制指令回调函数 */
void DogCmd_Callback(uint8_t* buf) {
    uint8_t cmd_id = buf[2];
    uint8_t cmd_param = buf[3];
    // 在中断上下文仅设置待处理命令，由任务上下文处理
    g_pending_dog_cmd_param = cmd_param;
    g_pending_dog_cmd_id = cmd_id ? cmd_id : 0xFF;
}

/* Forward declaration for vision frame handling used by USART2 parser */
void Vision16_Callback(uint8_t* buf) {
    static uint32_t zero_coord_start_tick = 0;
    static uint32_t zero_coord_last_msg_tick = 0;
    uint8_t checksum = 0;
    for (int i = 0; i < UART4_VISION_FRAME_LEN - 2; i++) {
        checksum += buf[i];
    }

    if (buf[UART4_VISION_FRAME_LEN - 1] != 0x0D) {
        LOG_W(TAG, "UART4 Vision16: tail error! recv=0x%02X", buf[UART4_VISION_FRAME_LEN - 1]);
        return;
    }
    if (checksum != buf[UART4_VISION_FRAME_LEN - 2]) {
        LOG_W(TAG, "UART4 Vision16: Checksum error! calc=0x%02X recv=0x%02X", checksum, buf[UART4_VISION_FRAME_LEN - 2]);
        return;
    }

    /* 新协议：AA 55 后面直接跟 3 个 float32 大端数，单位 cm。
     * 帧结构：AA 55 <x BE> <y BE> <z BE> checksum 0D，共 16 字节。
     */
    float cam_x = bytes_to_float_big_endian(&buf[2]);
    float cam_y = bytes_to_float_big_endian(&buf[6]);
    float cam_z = bytes_to_float_big_endian(&buf[10]);

    g_system.camera.raw.x = cam_x;
    g_system.camera.raw.y = cam_y;
    g_system.camera.raw.z = cam_z;
    g_system.camera.timestamp = osKernelGetTickCount();
    g_system.camera.valid = true;

    /* 全 0 坐标保护：
     * 视觉端有时会在还没有识别到箱子时持续发送 Cam(0,0,0)。
     * 这个值不能直接参与坐标转换和抓取，否则机械臂会去抓一个无意义目标。
     * 处理策略：只有在 AUTO + IDLE 下连续收到全 0 满 VISION_ZERO_FALLBACK_DELAY_MS，
     * 才使用 config.h 里预设的 SELF_TEST_BOX_X/Y/Z_MM 开始抓取。
     */
    bool all_zero_coord = (fabsf(cam_x) < 0.001f) &&
                          (fabsf(cam_y) < 0.001f) &&
                          (fabsf(cam_z) < 0.001f);
    if (all_zero_coord) {
        uint32_t now = osKernelGetTickCount();

        if (g_system.work_mode != WORK_MODE_AUTO || g_system.sm.current_state != STATE_IDLE) {
            zero_coord_start_tick = 0;
            zero_coord_last_msg_tick = 0;
            /* 简洁日志模式：机械臂忙时收到全 0 坐标只重置等待计时，不额外打印，避免刷屏。 */
            return;
        }

        if (zero_coord_start_tick == 0) {
            zero_coord_start_tick = now;
            zero_coord_last_msg_tick = 0;
            /* 收到全 0 坐标时只打印一个短标记，不换行。
             * 这样能看见小电脑确实在发全 0，又不会把 VOFA/串口日志刷成很多行。
             */
            printf("[Z0 wait %ums] ", (unsigned int)VISION_ZERO_FALLBACK_DELAY_MS);
        }
        uint32_t elapsed = now - zero_coord_start_tick;
        if (elapsed >= VISION_ZERO_FALLBACK_DELAY_MS) {
            g_system.mission.box.x = SELF_TEST_BOX_X_MM;
            g_system.mission.box.y = SELF_TEST_BOX_Y_MM;
            g_system.mission.box.z = SELF_TEST_BOX_Z_MM;
            g_system.mission.grab_waiting_next_vision = false;
            g_system.mission.pick_ik_retry_count = 0;

            printf("[Vision-UART4] 全 0 坐标已持续 %lums，使用预设箱子坐标抓取: box=(%.1f, %.1f, %.1f)\r\n",
                   (unsigned long)elapsed,
                   g_system.mission.box.x,
                   g_system.mission.box.y,
                   g_system.mission.box.z);

            zero_coord_start_tick = 0;
            zero_coord_last_msg_tick = 0;
            StateMachine_Transition(STATE_MOVE_TO_BOX1);
        } else if (zero_coord_last_msg_tick == 0 || (now - zero_coord_last_msg_tick) >= 500) {
            /* 等待期间最多 500ms 打印一次短进度，同样不换行。 */
            printf("Z0:%lums ", (unsigned long)elapsed);
            zero_coord_last_msg_tick = now;
        }
        return;
    }

    zero_coord_start_tick = 0;
    zero_coord_last_msg_tick = 0;

    float arm_x, arm_y, arm_z;
    Calculate_CameraToArm(cam_x, cam_y, cam_z, &arm_x, &arm_y, &arm_z);
    g_system.camera.converted.x = arm_x;
    g_system.camera.converted.y = arm_y;
    g_system.camera.converted.z = arm_z;
    SelfLoopback_UpdateLatestBoxCoordinate(arm_x, arm_y, arm_z);


    printf ("[Vision-UART4] Cam (%.1f,%.1f,%.1f) cm → Arm (%.1f,%.1f,%.1f) mm\r\n", cam_x, cam_y, cam_z, arm_x, arm_y, arm_z);

    if (g_system.sm.current_state == STATE_IDLE) {
        if (g_system.work_mode == WORK_MODE_FOLLOW) {
            g_system.arm_target.target.x = arm_x;
            g_system.arm_target.target.y = arm_y;
            g_system.arm_target.target.z = arm_z;
            g_system.arm_target.timestamp = osKernelGetTickCount();
            LOG_D(TAG, "Follow mode: UART4 vision target updated");
        } else if (g_system.work_mode == WORK_MODE_AUTO) {
            /* 新小电脑流程：狗到抓取点后只发送一帧最新 AA55 坐标。
             * 因此 UART4 合法坐标帧本身就是抓取触发，不再等待额外 START_GRAB。
             */
            /* 检查 IK 可行性：坐标太远 IK 会失败 → 改用预设默认坐标 */
            {
                JointAngles_t dummy_ik;
                int ik_ret = inverse_kinematics(arm_x, arm_y, arm_z, PICK_PITCH_DEG, &dummy_ik);
                if (ik_ret != 0) {
                    printf("[Vision-UART4] IK 不可达 (ret=%d)，改用预设箱子坐标: (%.1f, %.1f, %.1f)\r\n",
                           ik_ret,
                           SELF_TEST_BOX_X_MM, SELF_TEST_BOX_Y_MM, SELF_TEST_BOX_Z_MM);
                    g_system.mission.box.x = SELF_TEST_BOX_X_MM;
                    g_system.mission.box.y = SELF_TEST_BOX_Y_MM;
                    g_system.mission.box.z = SELF_TEST_BOX_Z_MM;
                } else {
                    g_system.mission.box.x = arm_x;
                    g_system.mission.box.y = arm_y;
                    g_system.mission.box.z = arm_z;
                }
            }
            g_system.mission.grab_waiting_next_vision = false;
            g_system.mission.pick_ik_retry_count = 0;

            printf("[Vision-UART4] 坐标帧直接触发抓取: box=(%.1f, %.1f, %.1f)\r\n",
                   g_system.mission.box.x,
                   g_system.mission.box.y,
                   g_system.mission.box.z);
            StateMachine_Transition(STATE_MOVE_TO_BOX1);
        }
    } else {
        //printf("[Vision-UART4] 忙，缓存 current_state=%s",StateMachine_GetStateName(g_system.sm.current_state));
    }
}

void Vision_Callback(uint8_t* buf);

void MyUART_HandlePendingVisionFrame(void) {
    uint8_t old_frame[19];
    uint8_t uart4_frame[UART4_VISION_FRAME_LEN];
    bool has_old_frame = false;
    bool has_uart4_frame = false;

    taskENTER_CRITICAL();
    if (g_pending_vision_frame_ready) {
        memcpy(old_frame, (const void*)g_pending_vision_frame, sizeof(old_frame));
        g_pending_vision_frame_ready = 0;
        has_old_frame = true;
    }
    if (g_pending_uart4_vision_frame_ready) {
        memcpy(uart4_frame, (const void*)g_pending_uart4_vision_frame, sizeof(uart4_frame));
        g_pending_uart4_vision_frame_ready = 0;
        has_uart4_frame = true;
    }
    taskEXIT_CRITICAL();

    /* 旧 UART2 19 字节坐标帧仍保留为备用；正式联调优先使用 UART4 新 16 字节坐标帧。 */
    if (has_old_frame) {
        Vision_Callback(old_frame);
    }
    if (has_uart4_frame) {
        Vision16_Callback(uart4_frame);
    }
}
void USART2_RxParser(uint8_t byte) {
    static uint8_t rx_buf[25];
    static uint8_t state = 0;          // 0: 寻找帧头1, 1: 确认帧头2, 2: 接收内容
    static uint8_t payload_len = 0;    // 动态包长度
    static uint8_t index = 0;
    static uint8_t is_coord_frame = 0; // 1 - 坐标包, 0 - 指令包

    if (state == 0) {
        if (byte == 0xAA) {
            rx_buf[0] = byte;
            index = 1;
            state = 1;
        }
    } else if (state == 1) {
        rx_buf[index++] = byte;
        if (byte == 0x55) {
            is_coord_frame = 1;
            payload_len = 19;
            state = 2;
        } else if (byte == 0x99) {
            printf("[USART2-RX] Ignore AA99 command frame header. Commands must use UART4.\r\n");
            state = 0;
            index = 0;
            payload_len = 0;
            is_coord_frame = 0;
        } else if (byte == 0xAA) {
            index = 1;
            state = 1;
        } else {
            state = 0;
        }
    } else if (state == 2) {
        rx_buf[index++] = byte;
        if (index == payload_len) { // 不同的第二个帧头来设置接受字节长度
            if (rx_buf[payload_len - 1] == 0x0D) {
                if (is_coord_frame) {
                    memcpy((void*)g_pending_vision_frame, rx_buf, 19);
                    g_pending_vision_frame_ready = 1;
                } else {
                    uint8_t checksum = 0;
                    for (uint8_t i = 0; i < 4; i++) {
                        checksum += rx_buf[i];
                    }
                    if (checksum == rx_buf[4]) {
                        printf("[USART2-RX] Ignore command frame. Commands must use UART4.\r\n");
                    } else {
                        printf("[USART2-RX] 警告：校验失败，丢弃数据包！\r\n");
                    }
                }
            } else {
                printf("[USART2-RX] 警告：帧尾错误，丢弃数据包！\r\n");
            }
            state = 0;
            index = 0;
            payload_len = 0;
            is_coord_frame = 0;
        }
    }
}

void parse_binary_dog_frame(uint8_t byte, const char* tag) {
    static uint8_t rx[6];
    static uint8_t st = 0; // 0: wait 0xAA, 1: wait 0x99, 2: collect payload
    static uint8_t idx = 0;

    if (st == 0) {
        if (byte == 0xAA) {
            rx[0] = byte;
            idx = 1;
            st = 1;
        }
    } else if (st == 1) {
        rx[idx++] = byte; // expected 0x99
        if (byte == 0x99) {
            st = 2;
        } else if (byte == 0xAA) {
            // possible repeated 0xAA
            idx = 1;
            st = 1;
        } else {
            st = 0; idx = 0;
        }
    } else if (st == 2) {
        rx[idx++] = byte;
        if (idx == 6) {
            // verify tail
            if (rx[5] == 0x0D) {
                uint8_t cs = 0;
                for (int i = 0; i < 4; ++i) cs += rx[i];
                if (cs == rx[4]) {
                    // valid command
                    printf("[%s] DOG binary command accepted: id=0x%02X param=0x%02X\r\n", tag, rx[2], rx[3]);
                    DogCmd_Callback(rx);
                } else {
                    printf("[%s] 警告：校验失败，丢弃数据包！\r\n", tag);
                }
            } else {
                printf("[%s] 警告：帧尾错误，丢弃数据包！\r\n", tag);
            }
            st = 0; idx = 0;
        }
    }
}

/* UART4 正式联调接收入口：同时处理 AA55 新 16 字节坐标帧和 AA99 6 字节动作指令帧。 */
void USART4_RxParser(uint8_t byte) {
    static uint8_t rx[UART4_VISION_FRAME_LEN];
    static uint8_t state = 0;      /* 0: 等 AA, 1: 判断第二帧头, 2: 收完整帧 */
    static uint8_t index = 0;
    static uint8_t frame_len = 0;

    if (state == 0) {
        if (byte == 0xAA) {
            rx[0] = byte;
            index = 1;
            state = 1;
        }
        return;
    }

    if (state == 1) {
        rx[index++] = byte;
        if (byte == 0x55) {
            frame_len = UART4_VISION_FRAME_LEN;
            state = 2;
        } else if (byte == 0x99) {
            frame_len = UART4_DOG_CMD_FRAME_LEN;
            state = 2;
        } else if (byte == 0xAA) {
            rx[0] = 0xAA;
            index = 1;
            state = 1;
        } else {
            state = 0;
            index = 0;
            frame_len = 0;
        }
        return;
    }

    rx[index++] = byte;
    if (index < frame_len) {
        return;
    }

    if (rx[frame_len - 1] != 0x0D) {
        printf("[UART4-RX] frame tail error: head=AA %02X tail=0x%02X, drop.\r\n",
               rx[1], rx[frame_len - 1]);
    } else {
        uint8_t checksum = 0;
        for (uint8_t i = 0; i < frame_len - 2; i++) {
            checksum += rx[i];
        }

        if (checksum != rx[frame_len - 2]) {
            printf("[UART4-RX] checksum error: head=AA %02X calc=0x%02X recv=0x%02X, drop.\r\n",
                   rx[1], checksum, rx[frame_len - 2]);
        } else if (rx[1] == 0x55) {
            /* 新 16 字节坐标帧：中断里只缓存，任务态再解析 float 和触发抓取。 */
            memcpy((void*)g_pending_uart4_vision_frame, rx, UART4_VISION_FRAME_LEN);
            g_pending_uart4_vision_frame_ready = 1;
        } else if (rx[1] == 0x99) {
            /* 6 字节动作指令：只缓存 cmd/param，任务态处理状态机。 */
            DogCmd_Callback(rx);
        }
    }

    state = 0;
    index = 0;
    frame_len = 0;
}

/* USART1 文本命令解析入口。
 * UART1 只保留 VOFA/串口助手自测命令，不再作为正式二进制动作入口。
 */
static void USART1_TextParser(uint8_t byte) {
    if (byte == '\r' || byte == '\n') {
        if (usart1_text_index > 0) {
            usart1_text_buf[usart1_text_index] = '\0';
            parse_text_command(usart1_text_buf);
            usart1_text_index = 0;
        }
        return;
    }

    if (byte == '\b' || byte == 0x7F) {
        if (usart1_text_index > 0) {
            usart1_text_index--;
        }
        return;
    }

    if (byte < 0x20 || byte > 0x7E) {
        return;
    }

    if (usart1_text_index < sizeof(usart1_text_buf) - 1) {
        usart1_text_buf[usart1_text_index++] = (char)byte;
    } else {
        usart1_text_index = 0;
        printf("[USART1-TEXT] 命令过长，已丢弃。请重新输入。\r\n");
    }
}

static void uart_rearm_rx(UART_HandleTypeDef *huart, ProtocolHandler *ph, const char* name) {
    HAL_StatusTypeDef ret;

    if (huart == NULL || ph == NULL) {
        return;
    }

    ret = HAL_UART_Receive_IT(huart, &ph->receive_byte, 1);
    if (ret != HAL_OK) {
        if (ret == HAL_BUSY) {
            return;
        }
        printf("[UART] arm %s failed, ret=%d state=%lu err=0x%08lX\r\n",
               name,
               (int)ret,
               (unsigned long)huart->RxState,
               (unsigned long)huart->ErrorCode);
    }
}

/* =========================================================
 * 中断总入口
 * ========================================================= */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *UartHandle) {
    if (UartHandle->Instance == USART1) {
        uint8_t byte = vofa_handler.receive_byte;
        
        if (byte == 0xFF) {
            // VOFA 二进制协议（以 0xFF 开头）
            uart_RX_decode(&huart1, &vofa_handler);
            return; // uart_RX_decode() 内部已经重新打开 USART1 接收
        } else if (byte == 0xAA) {
            // DOG 二进制指令包解析
            printf("[USART1] Ignore binary start 0xAA. Action commands must use UART4.\r\n");
        } else {
            // 普通 ASCII 文本命令：help/self/grab/put/vision 等
            USART1_TextParser(byte);
        }
        uart_rearm_rx(&huart1, &vofa_handler, "USART1");
    }
    else if (UartHandle->Instance == USART2) {
        uint8_t byte = vision_handler.receive_byte;

        USART2_RxParser(byte);

        // 重新使能串口中断接收
        uart_rearm_rx(&huart2, &vision_handler, "USART2");
    }
    else if (UartHandle->Instance == UART4) {
        uint8_t byte = dog_handler.receive_byte;
        USART4_RxParser(byte);
        uart_rearm_rx(&huart4, &dog_handler, "USART4");
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *UartHandle) {
    if (UartHandle == NULL) {
        return;
    }

    if (UartHandle->Instance == USART1) {
         printf("[UART1] error=0x%08lX state=%lu\r\n",
               (unsigned long)UartHandle->ErrorCode,
               (unsigned long)UartHandle->RxState);
        
        // 清除所有错误标志
        __HAL_UART_CLEAR_OREFLAG(UartHandle);
        __HAL_UART_CLEAR_NEFLAG(UartHandle);
        __HAL_UART_CLEAR_FEFLAG(UartHandle);
        __HAL_UART_CLEAR_PEFLAG(UartHandle);
        
        // 重置状态机
        vofa_handler.buffer_index = 0;
        vofa_handler.header_found = false;
        
        // 重新启动接收
        uart_rearm_rx(&huart1, &vofa_handler, "USART1");
        
    } else if (UartHandle->Instance == USART2) {
        printf("[UART2] error=0x%08lX state=%lu\r\n", 
               (unsigned long)UartHandle->ErrorCode,
               (unsigned long)UartHandle->RxState);
        
        // 清除所有错误标志
        __HAL_UART_CLEAR_OREFLAG(UartHandle);
        __HAL_UART_CLEAR_NEFLAG(UartHandle);
        __HAL_UART_CLEAR_FEFLAG(UartHandle);
        __HAL_UART_CLEAR_PEFLAG(UartHandle);
        
        // 重置状态机
        vision_handler.buffer_index = 0;
        vision_handler.header_found = false;
        
        // 重新启动接收
        uart_rearm_rx(&huart2, &vision_handler, "USART2");
    } else if (UartHandle->Instance == UART4) {
        printf("[UART4] error=0x%08lX state=%lu\r\n",
               (unsigned long)UartHandle->ErrorCode,
               (unsigned long)UartHandle->RxState);

        __HAL_UART_CLEAR_OREFLAG(UartHandle);
        __HAL_UART_CLEAR_NEFLAG(UartHandle);
        __HAL_UART_CLEAR_FEFLAG(UartHandle);
        __HAL_UART_CLEAR_PEFLAG(UartHandle);

        dog_handler.buffer_index = 0;
        dog_handler.header_found = false;
        uart_rearm_rx(&huart4, &dog_handler, "UART4");
    }
}

/**
 * @brief VOFA调参协议回调函数
 * @param[in] buf 接收到的数据包
 * @note 协议格式：0xFF + ID + 4字节float
 */
void VOFA_Callback(uint8_t* buf) {
    uint32_t raw_bits = (buf[5]<<24) | (buf[4]<<16) | (buf[3]<<8) | buf[2];
    float value;
    memcpy(&value, &raw_bits, 4);

    switch (buf[1]) {
    case 0x10: 
        g_system.arm_target.target.x = value;
        LOG_D(TAG, "VOFA: target_x = %.1f", value);
        break;
    case 0x11: 
        g_system.arm_target.target.y = value;
        LOG_D(TAG, "VOFA: target_y = %.1f", value);
        break;
    case 0x12: 
        g_system.arm_target.target.z = value;
        LOG_D(TAG, "VOFA: target_z = %.1f", value);
        break;
    case 0x20:
        if (raw_bits == 1) { 
            Pump_On();
            fa_Off();
            g_system.status.pump_on = true;
            LOG_I(TAG, "VOFA: Pump ON");
        } else { 
            Pump_Off();
            Pump_Off();
            fa_On();
            g_system.status.pump_on = false;
            LOG_I(TAG, "VOFA: Pump OFF");
        }
        break;
    case 0x30:  // 测试模式：控制单个电机
        // 格式：0xFF 0x30 motor_id angle(float)
        // motor_id在buf[2]，angle在buf[3-6]
        {
            uint8_t motor_id = buf[2];
            uint32_t angle_bits = (buf[6]<<24) | (buf[5]<<16) | (buf[4]<<8) | buf[3];
            float angle;
            memcpy(&angle, &angle_bits, 4);
            LOG_I(TAG, "VOFA: Test mode - Motor %d -> %.1f°", motor_id, angle);
            Motion_TestSingleMotor(motor_id, angle);
        }
        break;
    case 0x31:  // 切换到测试模式
        g_system.work_mode = WORK_MODE_TEST;
        LOG_I(TAG, "VOFA: Switched to TEST mode");
        break;
    case 0x32:  // 切换到自动模式
        g_system.work_mode = WORK_MODE_AUTO;
        LOG_I(TAG, "VOFA: Switched to AUTO mode");
        break;
    case 0x33:  // 切换到跟随模式
        g_system.work_mode = WORK_MODE_FOLLOW;
        LOG_I(TAG, "VOFA: Switched to FOLLOW mode");
        break;
    case 0x3F:  // 软件复位（用于测试）
        LOG_I(TAG, "VOFA: Software reset requested");
        osDelay(100);  // 等待打印完成
        NVIC_SystemReset();  // 触发软件复位
        break;
    default:
        LOG_W(TAG, "VOFA: Unknown ID 0x%02X", buf[1]);
        break;
    }
}

/**
 * @brief 模拟视觉坐标输入（用于无相机调试）
 * @param[in] cam_x 相机X坐标 (cm)
 * @param[in] cam_y 相机Y坐标 (cm)
 * @param[in] cam_z 相机Z坐标 (cm)
 * @note 此函数模拟真实的视觉数据接收，用于在没有相机时调试
 */
void Simulate_VisionCoordinates(float cam_x, float cam_y, float cam_z) {
    LOG_I(TAG, "Simulating vision coordinates: Cam(%.1f, %.1f, %.1f)cm", 
          cam_x, cam_y, cam_z);
    
    // 保存原始相机数据
    g_system.camera.raw.x = cam_x;
    g_system.camera.raw.y = cam_y;
    g_system.camera.raw.z = cam_z;
    g_system.camera.timestamp = osKernelGetTickCount();
    g_system.camera.valid = true;

    // 从相机坐标系转换到机械臂坐标系
    float arm_x, arm_y, arm_z;
    Calculate_CameraToArm(cam_x, cam_y, cam_z, &arm_x, &arm_y, &arm_z);
    
    // 保存转换后的坐标
    g_system.camera.converted.x = arm_x;
    g_system.camera.converted.y = arm_y;
    g_system.camera.converted.z = arm_z;

    /* 自发自收模式的箱子坐标也跟随这次模拟相机结果。
     * 调试时可以先在 VOFA 发送 vision x y z 更新目标，再发送 grab/retry 触发抓取流程。
     * 如果从未收到过模拟或真实相机坐标，则仍使用 config.h 里的 SELF_TEST_BOX_* 初始值。
     */
    SelfLoopback_UpdateLatestBoxCoordinate(arm_x, arm_y, arm_z);

    // 打印模拟数据
    printf("\r\n[Vision-SIM] 模拟视觉数据: Cam(%.1f, %.1f, %.1f)cm\r\n", 
           cam_x, cam_y, cam_z);
    printf("[Vision-SIM] 转换后目标: Arm(%.1f, %.1f, %.1f)mm\r\n", 
           arm_x, arm_y, arm_z);
    printf("[SelfLoopback] 自测箱子坐标已跟随模拟相机: (%.1f, %.1f, %.1f)mm\r\n",
           g_self_loopback_box_x,
           g_self_loopback_box_y,
           g_self_loopback_box_z);

    // 逻辑处理（与真实视觉数据相同）
    if (g_system.sm.current_state == STATE_IDLE) {
        // 如果机械臂当前没事干
        if (g_system.work_mode == WORK_MODE_FOLLOW) {
            // 跟随模式：直接更新目标坐标
            g_system.arm_target.target.x = arm_x;
            g_system.arm_target.target.y = arm_y;
            g_system.arm_target.target.z = arm_z;
            g_system.arm_target.timestamp = osKernelGetTickCount();
            LOG_D(TAG, "Follow mode: target updated (simulated)");
            
        } else if (g_system.work_mode == WORK_MODE_AUTO) {
            // 自动模式：平时只缓存坐标；收到抓取指令后，必须等“下一帧”视觉坐标才启动抓取
            g_system.mission.box.x = arm_x;
            g_system.mission.box.y = arm_y;
            g_system.mission.box.z = arm_z;
            g_system.camera.valid = true;

            if (g_system.mission.grab_waiting_next_vision) {
                g_system.mission.grab_waiting_next_vision = false;
                g_system.mission.pick_ik_retry_count = 0;
                LOG_I(TAG, "Auto mode: next vision after START_GRAB accepted. Moving to box...");
                StateMachine_Transition(STATE_MOVE_TO_BOX1);
            } else {
                LOG_I(TAG, "Auto mode: Box coordinate cached. Waiting for START_GRAB, then next vision frame...");
            }
        }
    } else {
        LOG_D(TAG, "Simulated vision data received but system busy (state=%s)", 
              StateMachine_GetStateName(g_system.sm.current_state));
    }
}

/**
 * @brief 视觉数据协议回调函数
 * @param[in] buf 接收到的数据包
 * @note 协议格式：0xAA 0x55 + 3个字节 + 3个float(12字节) + 校验和 + 0x0D
 *       数据内容：相机坐标系下的目标位置 (单位: cm)
 */
void Vision_Callback(uint8_t* buf) {
    // 校验和验证 (buf[0..16]是数据, buf[17]是校验)
    uint8_t checksum = 0;
    for (int i = 0; i < 17; i++) checksum += buf[i];
    
    if (checksum != buf[17]) {
        LOG_W(TAG, "Vision: Checksum error! calc=0x%02X recv=0x%02X", checksum, buf[17]);
        return; // 校验失败直接退出
    }

    // 1. 解析相机坐标 (大端序float)
    float cam_x = bytes_to_float_big_endian(&buf[5]);
    float cam_y = bytes_to_float_big_endian(&buf[9]);
    float cam_z = bytes_to_float_big_endian(&buf[13]);

    // 保存原始相机数据
    g_system.camera.raw.x = cam_x;
    g_system.camera.raw.y = cam_y;
    g_system.camera.raw.z = cam_z;
    g_system.camera.timestamp = osKernelGetTickCount();
    g_system.camera.valid = true;

    // 2. 从相机坐标系转换到机械臂坐标系
    float arm_x, arm_y, arm_z;
    Calculate_CameraToArm(cam_x, cam_y, cam_z, &arm_x, &arm_y, &arm_z);
    
    // 保存转换后的坐标
    g_system.camera.converted.x = arm_x;
    g_system.camera.converted.y = arm_y;
    g_system.camera.converted.z = arm_z;

    /* 自发自收模式的箱子坐标跟随真实相机结果。
     * grab/retry 只是模拟“狗端允许抓取”的动作指令，目标点应当取最近一次相机解析出的箱子位置。
     * 如果真实相机还没有发过数据，则缓存保持为 config.h 中 SELF_TEST_BOX_* 的初始值。
     */
    SelfLoopback_UpdateLatestBoxCoordinate(arm_x, arm_y, arm_z);

    // 打印接收到的原始数据
    printf("\r\n[Vision] 收到原始数据: Cam(%.1f, %.1f, %.1f)cm\r\n", 
           cam_x, cam_y, cam_z);
    printf("[Vision] 转换后目标: Arm(%.1f, %.1f, %.1f)mm\r\n", 
           arm_x, arm_y, arm_z);
    printf("[SelfLoopback] 自测箱子坐标已跟随真实相机: (%.1f, %.1f, %.1f)mm\r\n",
           g_self_loopback_box_x,
           g_self_loopback_box_y,
           g_self_loopback_box_z);

    // 3. 逻辑处理
    if (g_system.sm.current_state == STATE_IDLE) {
        // 如果机械臂当前没事干
        if (g_system.work_mode == WORK_MODE_FOLLOW) {
            // 跟随模式：直接更新目标坐标
            g_system.arm_target.target.x = arm_x;
            g_system.arm_target.target.y = arm_y;
            g_system.arm_target.target.z = arm_z;
            g_system.arm_target.timestamp = osKernelGetTickCount();
            LOG_D(TAG, "Follow mode: target updated");
            
        } else if (g_system.work_mode == WORK_MODE_AUTO) {
            // 自动模式：平时只缓存坐标；收到抓取指令后，必须等“下一帧”视觉坐标才启动抓取
            g_system.mission.box.x = arm_x;
            g_system.mission.box.y = arm_y;
            g_system.mission.box.z = arm_z;
            
            g_system.camera.valid = true;

            if (g_system.mission.grab_waiting_next_vision) {
                g_system.mission.grab_waiting_next_vision = false;
                g_system.mission.pick_ik_retry_count = 0;
                LOG_I(TAG, "Auto mode: next vision after START_GRAB accepted. Moving to box...");
                StateMachine_Transition(STATE_MOVE_TO_BOX1);
            } else {
                LOG_I(TAG, "Auto mode: Box coordinate cached. Waiting for START_GRAB, then next vision frame...");
            }
        }
    } else {
        LOG_D(TAG, "Vision data received but system busy (state=%s)", 
              StateMachine_GetStateName(g_system.sm.current_state));
    }
}

/**
 * @brief 初始化串口协议处理器
 * @note 配置VOFA和视觉协议的参数，并启动中断接收
 */
void My_UART_Init(void) {
    LOG_I(TAG, "Initializing UART protocols");
    
    // USART1: VOFA (7字节, 头0xFF)
    vofa_handler.buffer = vofa_buf;
    vofa_handler.package_length = 7;
    vofa_handler.header = 0xFF;
    vofa_handler.header_length = 1;
    vofa_handler.tail_flag = false;
    vofa_handler.callback = VOFA_Callback;
    vofa_handler.buffer_index = 0;
    vofa_handler.header_found = false;
    uart_rearm_rx(&huart1, &vofa_handler, "USART1");

    // USART2: Vision (19字节, 头0xAA55, 尾0x0D)
    vision_handler.buffer = vision_buf;
    vision_handler.package_length = 19;
    vision_handler.header = 0x55AA; // 小端存储在寄存器，匹配时等效于 0xAA 0x55
    vision_handler.header_length = 2;
    vision_handler.tail_flag = true;
    vision_handler.tail = 0x0D;
    vision_handler.callback = Vision_Callback;
    vision_handler.buffer_index = 0;
    vision_handler.header_found = false;
    uart_rearm_rx(&huart2, &vision_handler, "USART2");

    // USART4: Dog commands (6字节二进制, AA 99 .. 0D)
    dog_handler.buffer = dog_buf;
    dog_handler.package_length = 6;
    dog_handler.header = 0x99; // not used by parser but set for completeness
    dog_handler.header_length = 2;
    dog_handler.tail_flag = true;
    dog_handler.tail = 0x0D;
    dog_handler.callback = NULL;
    dog_handler.buffer_index = 0;
    dog_handler.header_found = false;
    uart_rearm_rx(&huart4, &dog_handler, "USART4");
    
    LOG_I(TAG, "UART protocols initialized");
}

/**
 * @brief 通过 UART4 发送机械臂状态消息
 * @param[in] status 状态类型
 * @param[in] detail 额外描述字符串，可以为空
 */
static void UART4_Send_Binary_Command(uint8_t cmd_id) {
    /* UART4 是小电脑动作指令和状态回传串口：
     *   - RX 会一直挂着中断接收，所以 HAL_UART_GetState(&huart4) 可能是 BUSY_RX；
     *   - BUSY_RX 不代表 TX 不能发。
     * 因此这里只检查 TX 方向状态，不因为 RX 正在监听就跳过状态回传。
     */
    if (uart4_tx_busy || huart4.gState != HAL_UART_STATE_READY) {
        printf("\r\n[UART4-TX] skip report cmd=0x%02X uart4_tx_busy=%d gState=%lu RxState=%lu\r\n",
               cmd_id,
               uart4_tx_busy,
               (unsigned long)huart4.gState,
               (unsigned long)huart4.RxState);
        return;
    }

    uart4_tx_buf[0] = 0xAA;
    uart4_tx_buf[1] = 0x99;
    uart4_tx_buf[2] = cmd_id;
    uart4_tx_buf[3] = 0x00;

    uint8_t checksum = 0;
    for (int i = 0; i < 4; i++) {
        checksum += uart4_tx_buf[i];
    }
    uart4_tx_buf[4] = checksum;
    uart4_tx_buf[5] = 0x0D;

    switch (cmd_id) {
        case 0x03:
            printf("\r\n[UART4-TX] >> 发送 [03]：【已经抓稳，狗可以移动了】\r\n");
            break;
        case 0x04:
            printf("\r\n[UART4-TX] >> 发送 [04]：【已经放下，狗可以移动了】\r\n");
            break;
        case 0x06:
            printf("\r\n[UART4-TX] >> 发送 [06]：【超出限制，无法抓取】\r\n");
            break;
        default:
            printf("\r\n[UART4-TX] >> 发送 [0x%02X]：未知指令\r\n", cmd_id);
            break;
    }

    uart4_last_tx_cmd = cmd_id;
    uart4_last_tx_checksum = uart4_tx_buf[4];
    HAL_StatusTypeDef ret = HAL_UART_Transmit(&huart4, uart4_tx_buf, 6, 20);
    if (ret != HAL_OK) {
        printf("[UART4-TX] send failed cmd=0x%02X ret=%d gState=%lu RxState=%lu\r\n",
               cmd_id,
               (int)ret,
               (unsigned long)huart4.gState,
               (unsigned long)huart4.RxState);
    } else {
        printf("[UART4-TX] send complete frame=AA 99 %02X 00 %02X 0D\r\n",
               uart4_last_tx_cmd,
               uart4_last_tx_checksum);
    }
}

void UART4_ReportStatus(ArmReportStatus_t status, const char *detail) {
    (void)detail;
    switch (status) {
        case ARM_REPORT_GRASPED:
            UART4_Send_Binary_Command(0x03);
            break;
        case ARM_REPORT_PLACED:
            UART4_Send_Binary_Command(0x04);
            break;
        case ARM_REPORT_OUT_OF_LIMIT:
            UART4_Send_Binary_Command(0x06);
            break;
        default:
            LOG_W(TAG, "UART4_ReportStatus: unsupported status %02X", (uint8_t)status);
            break;
    }
}

void UART4_Report_OutOfLimit(void) {
    UART4_Send_Binary_Command(0x06);
}

void UART4_Report_Grasped(void) {
    UART4_Send_Binary_Command(0x03);
}

void UART4_Report_Placed(void) {
    UART4_Send_Binary_Command(0x04);
}

/* =========================================================
 * 核心：通用解析状态机
 * ========================================================= */
void uart_RX_decode(UART_HandleTypeDef *huart, ProtocolHandler *ph) {
    if (!ph->header_found) { // 寻找帧头
        ph->buffer[ph->buffer_index] = ph->receive_byte; // // 当前收到的字节存入 buffer[0]，buffer[1]
        ph->buffer_index++;

        // 匹配帧头
        bool match = true;
        for (int i = 0; i < ph->buffer_index; i++) {
            uint8_t target_head = (ph->header >> (i * 8)) & 0xFF;
            if (ph->buffer[i] != target_head) {
                match = false;
                break;
            }
        }

        if (match && ph->buffer_index == ph->header_length) {
            ph->header_found = true; // 找到了完整帧头
            ph->buffer_index = 0; // 接下来开始存header之后的内容
        } else if (!match) {
            ph->buffer_index = 0;
        }
    }
    else { //匹配上帧头，开始从 buffer[2] 存数据
        // 填充帧头之后的数据
        ph->buffer[ph->header_length + ph->buffer_index] = ph->receive_byte;
        ph->buffer_index++;

        // 填满了整个包 (总长度 package_length)
        if (ph->buffer_index == (ph->package_length - ph->header_length)) {
            bool tail_ok = true;
            // 如果协议规定了有帧尾，检查最后一个字节对不对
            if (ph->tail_flag) {
                if (ph->buffer[ph->package_length - 1] != ph->tail) tail_ok = false;
            }
            // 这包数据完整了，交给对应的函数去处理
            if (tail_ok) {
                ph->callback(ph->buffer);
            }
            // 复位状态机，准备找下一帧
            ph->buffer_index = 0;
            ph->header_found = false;
        }
    }
    HAL_UART_Receive_IT(huart, &ph->receive_byte, 1);
}
