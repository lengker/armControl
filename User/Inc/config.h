#ifndef CONFIG_H
#define CONFIG_H

/* ========== 系统配置 ========== */
#define SYSTEM_INIT_DELAY_MS        1000    // 系统初始化延时
#define MOTOR_READY_DELAY_MS        2000    // 电机回零完成延时


/* ========== 抓取流程参数 ========== */
/* ========== UART1 自发自收 ========== */
#define SELF_LOOPBACK_MODE_DEFAULT  0
#define SELF_TEST_BOX_X_MM          21.7f // 默认抓取点的坐标
#define SELF_TEST_BOX_Y_MM          -446.4f
#define SELF_TEST_BOX_Z_MM          -214.1f

#define PICK_PUSH_Z   -220.0f   // 抓取下压Z轴偏移
#define PICK_APPROACH_OFFSET_Z_MM   150.0f   // 抓取预备点Z轴偏移（箱子上方的安全距离）
#define PICK_LIFT_OFFSET_Z_MM       630.0f   // [已弃用] 改为使用绝对高度抬升
#define PICK_SAFE_LIFT_HEIGHT_MM    250.0f   // 抓取后抬升到的绝对高度（安全高度）
#define PICK_PITCH_DEG              -90.0f   // 抓取时俯仰角（垂直向下）

/* 抓取成功后的悬空等待位置参数。
 * 设计意图：
 *   箱子吸起来以后，不再回到机械臂正前方，而是停在“刚刚抓箱子的那一侧”。
 *   这样狗移动到放置区时，箱子保持在抓取侧悬空等待。
 *
 * 实现方式：
 *   X 沿用本次抓取点 X；
 *   Y 使用本次抓取点 Y + CARRY_HOVER_Y_OFFSET_MM；
 *   Z 使用 CARRY_HOVER_Z_MM，可现场调高/调低。
 */
#define CARRY_HOVER_Y_OFFSET_MM     30.0f    // 抓取后悬空等待时，相对抓取点 Y 的微调量

/* 抓取后抬升 IK 失败自动重试参数。
 * 场景：箱子坐标太靠外时，能下压抓到，但后续抬升姿态可能 IK 无解或超限。
 * 处理：每次失败后，把箱子 X/Y 沿着“朝机械臂原点方向”回收一小段，再重新抓。
 */
#define PICK_IK_RETRY_PULLBACK_MM   20.0f    // 每次重试时，XY 平面向原点回收的距离
#define PICK_IK_RETRY_MAX_COUNT     2        // 最多自动回收重试次数

// 注意：抬升采用分段策略（避免远距离低位置时IK无解）
// 1. 先在原地小幅抬升50mm
// 2. 然后Y方向收回100mm，同时抬升50mm
// 3. 最后抬升到PICK_SAFE_LIFT_HEIGHT_MM

#define PUMP_ON_DELAY_MS            4000     // 气泵开启后真空压力建立等待时间
#define PUMP_OFF_DELAY_MS           300     // 放置前等待时间
#define RELEASE_LIFT_DELAY_MS       500     // 放置后抬升前等待，确认物体稳固落地了，机械臂再离开


/* ========== 圆弧运动参数 ========== */
#define ARC_HEIGHT_MM               100.0f   // 圆弧凸起高度（正值向外凸，避免碰撞）

/* ========== 运动速度参数（超慢速调试模式） ========== */
#define MOTION_APPROACH_DURATION_S  3.0f   // 移动到预备点的时间（秒）- 超慢速观察
#define MOTION_GRAB_DURATION_S      3.0f   // 下压到抓取点的时间（秒）- 超慢速观察
#define MOTION_LIFT_DURATION_S      2.0f   // 抬升的时间（秒）
#define MOTION_PLACE_DURATION_S     3.0f   // 移动到放置点的时间（秒）

/* ========== 抓取后携带悬空点 ==========
 * 用途：
 *   箱子抓起来以后，不再回到机械臂正前方原点方向，而是移动到机械臂一侧悬空等待狗移动。
 *   这样狗带着机械臂/箱子运动时，箱子不会挡在正前方干扰雷达。
 *
 * 坐标说明：
 *   - 下面三个值都是机械臂坐标系下的 mm。
 *   - CARRY_HOVER_X_MM / CARRY_HOVER_Y_MM 决定悬空点在机械臂哪一侧。现在固定在右边
 *   - CARRY_HOVER_Z_MM 是悬空等待高度，现场如果箱子离地太低或太高，调这个值。
 */
#define CARRY_HOVER_X_MM            0.0f
#define CARRY_HOVER_Y_MM            -350.0f
#define CARRY_HOVER_Z_MM            260.0f
#define CARRY_HOVER_DURATION_S      2.0f //这个参数其实不起作用，不管

/* ========== 调试打印参数 ========== */
#define DEBUG_MOTION_PRINT_INTERVAL_MS  500  // 运动过程中打印间隔（毫秒）

/* ========== 放置点坐标 ==========  横向放置版本，已经废弃
 * 实际比赛时：
 *   - 放置点 X/Y 优先由小电脑发送；
 *   - 如果小电脑暂时没有发送 X/Y，就使用下面这组默认 X/Y。
 *
 * 放置高度 Z 分两层：
 *   - PLACE_LAYER1_Z_MM：放第一层时的 Z；
 *   - PLACE_LAYER2_Z_MM：放第二层时的 Z。
 *
 * 这几个值都是机械臂坐标系下的 mm，现场调试时直接改这里即可。
 */
#define PLACE_POINT_X_MM            0.0f
#define PLACE_POINT_Y_MM            -400.0f
#define PLACE_LAYER1_Z_MM           -100.0f
#define PLACE_LAYER2_Z_MM           140.0f

/* ========== 放置流程参数 ========== */
#define PLACE_APPROACH_OFFSET_Z_MM  150.0f   // 放置预备点Z轴偏移（放置点上方的安全距离）
#define PLACE_FIRST_LIFT_MM         50.0f    // 放置后第一段抬升高度（避免碰撞）
#define PLACE_SAFE_LIFT_HEIGHT_MM   100.0f   // [兼容保留] 默认安全高度

// === 新增：第一层专属抬升与回收参数 ===
#define PLACE_LAYER1_SAFE_LIFT_HEIGHT_MM   120.0f   // 放完第一层后的抬升绝对高度 (Z)
#define PLACE_LAYER1_RETRACT_X_MM          235.0f   // 放完第一层后回到的初始位置 X 值

// === 新增：第二层专属抬升与回收参数 ===
#define PLACE_LAYER2_SAFE_LIFT_HEIGHT_MM   100.0f   // 放完第二层后的抬升绝对高度 (Z)，需高过两层箱子
#define PLACE_LAYER2_RETRACT_X_MM          235.0f   // 放完第二层后回到的初始位置 X 值 (可以设计得偏内缩，防止回抽时挂碰)


/* ========== 放置点参数 ==========
 * 当前版本放箱子时不再接收小电脑发来的放置坐标。
 * put 1 / UART4 0x02 param=0x10 使用第一组固定放置坐标。
 * put 2 / UART4 0x02 param=0x20 使用第二组固定放置坐标。
 * 下面两组初始值都先设为 (500, 0, 0)，现场只需要改这里即可。
 */
#define FIXED_PLACE_LAYER1_X_MM     500.0f
#define FIXED_PLACE_LAYER1_Y_MM     0.0f
#define FIXED_PLACE_LAYER1_Z_MM     -110.0f

#define FIXED_PLACE_LAYER2_X_MM     500.0f
#define FIXED_PLACE_LAYER2_Y_MM     0.0f
#define FIXED_PLACE_LAYER2_Z_MM     100.0f

/* 放置前的正前方过渡点。
 * 抓取完成后箱子先悬空在抓取侧；收到 put 后，机械臂先在这个 Z 高度转到正前方，
 * 再前往上面的固定放置点，避免带箱子从侧边直接横扫过去撞到狗腿。
 */
#define FIXED_PLACE_FRONT_X_MM      350.0f
#define FIXED_PLACE_FRONT_Y_MM      0.0f
#define FIXED_PLACE_FRONT_Z_MM      190.0f

/* 兼容旧代码：没有明确指定层数时，默认按第一层放置。 */
#define PLACE_POINT_Z_MM            PLACE_LAYER1_Z_MM

/* ========== 运动控制参数 ========== */
#define FOLLOW_MODE_UPDATE_MS       200     // 跟随模式更新周期
#define FOLLOW_MODE_DURATION_S      0.8f    // 跟随模式运动时长

/* ========== 调试开关 ========== */
#define DEBUG_PRINT_POSITION        1       // 打印位置信息
#define DEBUG_PRINT_STATE           1       // 打印状态转换

/* ========== 联调日志开关 ==========
 * 目标：串口日志只保留机械臂和小电脑联调时真正需要看的内容。
 * 默认只打印：
 *   1) UART4 收到/发送的关键指令状态；
 *   2) 收到的相机坐标、转换后的机械臂坐标；
 *   3) 状态机关键阶段和即将前往的目标坐标；
 *   4) 运动失败、IK 超限、关节限位等错误原因。
 * 底层 Ruckig 每步、电机 CAN 每帧这类高频日志默认关闭，避免拖慢机械臂动作。
 */
#define DEBUG_STATE_VERBOSE          0       // 1=打印状态机内部 step 细节；0=只打印关键阶段
#define DEBUG_MOTION_RUCKIG_VERBOSE  0       // 1=打印 Ruckig 每步/首步/osDelay 细节；0=只打印目标和错误
#define DEBUG_CAN_VERBOSE            0       // 1=打印大然 CAN 每帧发包；0=关闭高频 CAN 日志



/* UART4 新坐标帧全 0 保护：
 * 如果小电脑连续发送 Cam(0,0,0)，说明视觉端可能还没识别到有效箱子。
 * 才使用上面的 SELF_TEST_BOX_X/Y/Z_MM 预设箱子坐标开始抓取。
 * 现场如果想改等待时长，只需要改下面这个 VISION_ZERO_FALLBACK_DELAY_MS。
 */
#define VISION_ZERO_FALLBACK_DELAY_MS  2000  //  机械臂不会立刻把 0 坐标当成真实目标；持续全 0 满这个时间后，
#define SELF_TEST_RETRY_BOX_X_MM    32.0f
#define SELF_TEST_RETRY_BOX_Y_MM    -447.1f
#define SELF_TEST_RETRY_BOX_Z_MM    -214.2f

// 自发自收时的放箱子位置，因为现在放箱子地点完全固定，所以和联调时放箱子坐标一致
#define SELF_TEST_PLACE_X_MM        FIXED_PLACE_LAYER1_X_MM
#define SELF_TEST_PLACE_Y_MM        FIXED_PLACE_LAYER1_Y_MM
#define SELF_TEST_PLACE_LAYER1_Z_MM FIXED_PLACE_LAYER1_Z_MM
#define SELF_TEST_PLACE_LAYER2_Z_MM FIXED_PLACE_LAYER2_Z_MM

#endif // CONFIG_H
