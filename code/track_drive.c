
#include "track_drive.h" // 引入视觉与轮速控制之间的接口。
#include "motor_drive.h" // 复用台架测试过的双路电机输出。
#include "wheel_speed_pid.h" // 复用台架测试的增量式轮速 PID。
#include "track_log.h" // 记录每拍的视觉和轮速控制数据。
#include "zf_common_headfile.h" // 引入逐飞按键 GPIO 等接口。
#include "IfxGpt12.h" // 使用 T4 和 T6 的单相硬件计数。
#include "IfxStm.h" // 使用 STM0 计算实际采样时间。

#define CONTROL_MS 10U // 使用台架参数的10毫秒轮速控制周期。
#define FRAME_TIMEOUT_MS 100U // 最近画面超过此时限时停机。
#define CONTROL_TIMEOUT_MS 100U // 调度间隔超过此时限时停机。
#define BUTTON_DEBOUNCE_MS 30U // S3 按下和释放都需稳定 30 毫秒。
#define RUN_LIMIT_MS 8000U // 沿用台架每次长按最多运行 8 秒。
#define NO_PULSE_MS 400U // 施加驱动后持续无编码器脉冲的停机时限。
#define NO_PULSE_DUTY 2000.0f // 台架以 20% 占空比作为无脉冲检查门槛。
#define MAX_DUTY 8000U // 满量程为 10000，提高到 8000（80%，实测稳态上限约 485~495 RPM）。
#define PULSES_PER_REV_LEFT 260.0f // 沿用原左轮台架的单相换算值。
#define PULSES_PER_REV_RIGHT 260.0f // 沿用原右轮台架的单相换算值。
#define BASE_RPM 450.0f // 直道高速巡航（8000 占空比下稳态约 7300 PWM，留足纠偏余量）。
#define MIN_BASE_RPM 350.0f // 急弯大偏差基速下限提高到 350 RPM，弯心不再猛刹掉速。
#define CURVE_BASE_RPM 360.0f // 普通弯道基速上限提高到 360 RPM，缩小与直道 450 RPM 落差，过弯更丝滑。
#define CROSS_BASE_RPM 360.0f // 十字路段基速上限与普通弯一致，过十字不再掉速。
#define CROSS_CONFIRM_FRAMES 2U // 连续两张入口画面才允许进入白带后继续行驶。
#define CROSS_TIMEOUT_MS 10000U // 从入口确认起最多允许低速通行10秒。
#define CROSS_MAX_ERROR_STEP 24 // 出口中线比上一帧跳动过大时拒绝补线。
#define CROSS_CLEAR_MAX_WIDE_ROWS 5 // 恢复普通循迹前，宽区须小于识别十字白带的最短行数。
#define CROSS_HOLD_MS 200U // 已确认十字短暂看不清出口时的续行时限。
#define CROSS_HOLD_BASE_RPM 360.0f // 等待十字出口时的基速上限与普通弯一致，消除过十字中途的速度落差。
#define S_BEND_BASE_RPM 360.0f // S弯基速上限与普通弯一致，不再单独降速。
#define S_BEND_FILTER_MS 10U // 超高速 S 弯缩短滤波时间常数，提升连续换向响应。
#define S_BEND_STEER_FRACTION 0.35f // 仅在有 S 形边线证据时放宽相对差速上限。
#define RING_BASE_RPM 180.0f // 环岛进场及出环稳速期基速上限（原 145 × 1.24）。
#define RING_ENTRY_RPM 110.0f // 入环保持适度保守（原 95 × 1.16），防止小半径右环推头。
#define RING_INNER_RPM 220.0f // 环内沿弧巡航大幅提速（原 170 × 1.30）。
#define RING_EXIT_RPM 150.0f // 识别到出口及出环阶段自动回落到 150 RPM 稳出。
#define RING_HOLD_RPM 140.0f // 入环或沿环暂时缺线时的基速上限。
#define RING_HOLD_MS 480U // 短时沿用上一次环岛目标的时限（左环大半径入口宽区实测约需 320 ms，放宽到 480 ms 避免刚要出宽区前 20 ms 误报 RING LOST）。
#define RING_TIMEOUT_MS 30000U // 确认入口后整段环岛的通行时限。
#define RING_STEER_FRACTION 0.70f // 单轮差速修正最多为实测平均转速的比例，兼顾入环力度与防过度内甩。
#define RING_STEER_REFERENCE_RPM 60.0f // 随实测车速缩放转向时使用的参考速度（保持不变，让差速随车速自动 ×1.5）。
#define RING_STEER_RPM_PER_PIXEL 1.2f // 环岛出入口偏差每像素对应的修正量。
#define RING_INNER_STEER_RPM_PER_PIXEL 0.6f // 环内沿弧行驶使用较柔和的比例增益，避免环末期压内环。
#define RING_EXIT_STEER_RPM_PER_PIXEL 0.7f // 右环出环保持适中柔和的转向增益，稳定切回直道。
#define RING_LEFT_EXIT_STEER_RPM_PER_PIXEL 0.65f // 左环配合 180 ms 出口延迟后，用柔和增益平稳切回直道，避免拐过头引发二次入环。
#define RING_STEER_RISE_RPM 45.0f // 每个控制拍允许增加的转向修正（原 36 × 1.25）。
#define RING_STEER_STEP_RESERVE_FRACTION 0.8f // 在单轮调速步长中为转向预留的比例。
#define RING_MAX_ERROR_STEP 16 // 环岛目标偏差每帧的最大变化量。
#define RING_APPROACH_MS 5000U // 最近一次进场证据超过此时限时重新确认。
#define RING_APPROACH_CLEAR_RESET_MS 750U // 兼顾直道进环段约 500 ms 的 CLEAR 窗口，避免刚到入口前 20 ms 提前清零漏进右环。
#define RING_STAGE2_VALID_MS 1700U // 匹配 180 RPM 进场速度的岛心闭合有效期。
#define RING_APPROACH_NEAR_Y 100 // 入环前只看靠近车头的扫描行。
#define RING_APPROACH_EDGE_MARGIN 7 // 贴近图像两端的边界可能是画面边缘或开口。
#define RING_APPROACH_MIN_ROWS 4 // 至少四条近处实测行才更新进场中线。
#define RING_APPROACH_DEADBAND_PIXELS 10 // 接近环岛时允许小偏置，避免提早往开口转向。
#define RING_APPROACH_DEFAULT_WIDTH 130 // 首帧未测得双边时采用近处透视默认路宽。
#define RING_APPROACH_MIN_WIDTH 116 // 限制近处主路基准宽度下限，避免局部暗影缩窄基准。
#define RING_APPROACH_MAX_WIDTH 138 // 限制近处主路基准宽度上限，避免缺口外扩污染基准。
#define RING_APPROACH_FLARE_MARGIN 4 // 近处实测宽度超出基准此余量时视为缺口圆角外扩，改跟外侧直边。
#define RING_FIRST_OPEN_MIN_ROWS 5 // 第一缺口到达车头附近时至少五条近处扫描行向环侧敞开。
#define RING_FIRST_OPEN_FRAMES 1U // 第一缺口确认帧数；小环高速时缺口窗口很短，一帧即算到达。
#define RING_ISLAND_CLOSE_MIN_ROWS 3 // 岛心闭合段至少三行近处双边。
#define RING_ISLAND_CLOSE_MAX_OPEN 2 // 闭合段允许的环侧敞开行数上限。
#define RING_ISLAND_CLOSE_FRAMES 1U // 闭合窗口可能只有一两帧，一帧即解锁第二缺口。
#define RING_AHEAD_CONFIRM_FRAMES 1U // 高速出弯进环岛时完整岛心窗口仅约 1 帧，一帧即进 APPROACH 降速并走两阶段门控。
#define RING_CONFIRM_FRAMES 2U // 入口、圆弧和出口共用的确认帧数。
#define RING_CLEAR_FRAMES 3U // 连续恢复的普通边线满足此帧数后交回循迹。
#define RING_MIN_TURN_PULSES 350 // 实测完整绕环约千脉冲，达到此门槛后才允许接受出口。
#define RING_ENTRY_INNER_MIN_PULSES 70 // 右环入环转够约 70 脉冲（实测 9355 ms 已入环居中）即允许切沿环，避免强转过头撞岛心。
#define RING_LEFT_ENTRY_INNER_MIN_PULSES 90 // 左环半径较大，入环转够 90 脉冲再切沿环。
#define RING_ENTRY_START_ERROR_PIXELS 40 // 右环进入 ENTRY 时的最小初始偏置，首帧直接满额起转。
#define RING_LEFT_ENTRY_START_ERROR_PIXELS 40 // 左环入环起转同样直接满额起转。
#define RING_ENTRY_FORCE_MS 175U // 匹配 110 RPM 入环速度的强转时限，确保大半径左环与小半径右环都稳稳转入。
#define RING_ENTRY_HANDOVER_MS 220U // 强转结束后最多再等 220 ms 强制切入沿环。
#define RING_ENTRY_HOLD_ERROR_PIXELS 15 // ENTRY 阶段缺线保持时逐步衰减到的温和同向偏置。
#define RING_ENTRY_HOLD_DECAY_PIXELS 3 // ENTRY 缺线保持时每帧向温和偏置靠拢的像素数。
#define RING_ENTRY_FORCE_ERROR_PIXELS 54 // 强制入环期间使用的满额转向目标。
#define RING_ENTRY_CLEAR_MIN_ERROR -16 // 强转结束后只要已在环道内（含居中或微过转需回正），均立即交接给 INNER 循迹，避免落入 HOLD 锁死 +54 撞岛心。
#define RING_EXIT_WAIT_MS 4000U // 已看到出口但转向未达门槛时，继续沿环的最长时间。
#define RING_EXIT_GUIDE_MS 40U // 出口横带消失后给原方向留出短暂的转向时间。
#define RING_EXIT_ERROR_PIXELS 26 // 右环出环采用温和偏置逐步切回直道，避免满额差速右转过头。
#define RING_LEFT_EXIT_ERROR_PIXELS 24 // 左环配合 180 ms 出口延迟后，降低出环偏置（原 32 实测 st=-450 拐过头），柔和对正直道。
#define RING_LEFT_EXIT_DELAY_MS 220U // 左环识别到出口后先直行 220 ms 远离内蓝岛、真正驶入主直道后再左转出环。
#define RING_LEFT_COOLDOWN_MS 1200U // 左环出环冷却期 1200 ms（与右环独立），仅屏蔽误触发新环岛/十字。
#define RING_RIGHT_COOLDOWN_MS 1500U // 右环出环冷却期 1500 ms：宽口(+1250 ms)结束后留约 250 ms 防回拐，不再拖 400 ms 憋爆到 +92。
#define RING_EXIT_SLOW_MS RING_RIGHT_COOLDOWN_MS // 右环稳速期直接跟随冷却期：转向限幅解除与开始提速必须是同一时刻，避免"边锁方向边加速"冲出赛道。
#define RING_LEFT_EXIT_SLOW_MS 1200U // 左环出环稳速 1200 ms，确保在 150 RPM 低速下彻底越过 10 点钟开口后再提速。
#define RING_EXIT_RAMP_MS 450U // 左环越口后用 450 ms 平滑爬升到直道基速。
#define RING_RIGHT_EXIT_RAMP_MS 700U // 右环离开宽口后用 700 ms 平缓爬升（冷却结束时约 250 RPM），避免高速叠转向限幅冲出赛道。
#define RING_LEFT_COOLDOWN_WIDE_HOLD_MS 80U // 左环出环仅在宽口及随后 80 ms 内禁左转（E<0 清零），离开宽口后立刻放开，避免憋到 -71 才猛打进环。
#define RING_RIGHT_COOLDOWN_WIDE_HOLD_MS 40U // 右环出环宽口仅做 2 帧防抖，离开宽口后立刻放开正常回正，不再屏蔽纠偏导致冲出左外边或甩尾。
#define RING_RIGHT_COOLDOWN_WIDE_MAX_ERROR 6 // 右环出环宽口期向左偏差限幅 -6 px（同时禁止 E>0 右转），既防过早左偏冲外边，又防向右拐回环岛。
#define RING_RIGHT_COOLDOWN_REENTRY_MAX_ERROR 26 // 右环出环冷却期内（宽口外，此时车速 150~250 RPM）放宽至 +26 px 温和拉回赛道，既不憋爆 +92 也不至于拐回环岛。
#define RING_LEFT_COOLDOWN_REENTRY_MAX_ERROR 45 // 左环出环冷却期内（宽口外）仅防 >45 px 的极端跳变，正常 -16~-35 顺滑入弯不再憋死。
#define RIGHT_RING_LOG_OFFSET 4U // 保留现有右环日志编号。
#define LEFT_RING_LOG_OFFSET 10U // 给统一判据后的左环分配新编号，避免重用旧编号。
#define ROAD_CONFIRM_FRAMES 3U // 需要连续三张有效画面才能确认弯道或恢复直道。
#define STEER_SPEED_FILTER_S 0.06f // 保留原车速平滑时间常数，仅用于缩放转向幅度。
#define TRACK_ERROR_FILTER_MS 12U // 跨帧偏差低通滤波时间常数，缩短以适应 370~455 RPM 高速过弯。
#define STEER_DEADBAND_PIXELS 4 // 忽略图像中心附近 4 像素以内的偏差。
#define STEER_RPM_PER_PIXEL 0.80f // 普通循迹像素增益，兼顾急弯能力与出弯后不正对赛道的稳定性。
#define CURVE_ERROR_PIXELS 16 // 放宽降速起步偏差（原 12 → 16），小弯不再过早刹车。
#define CURVE_RELEASE_ERROR_PIXELS 22 // 解除弯道限速用的独立窗口：90 度出弯后车身尚未居中就会一直卡在弯道基速，需比降速窗口更宽。
#define CURVE_STEER_RPM_PER_PIXEL 1.4f // 弯曲证据对应的额外加力增益，急弯需要更硬的转向。
#define CURVE_SLOW_RPM_PER_PIXEL 2.5f // 缓和弯中降速斜率（原 3.6 → 2.5），避免入弯心瞬间突然刹停感。
#define BEND_NOISE_PIXELS 4 // 忽略中线形状里较小的像素波动。
#define BEND_BOOST_PIXELS_PER_PIXEL 2 // 弯曲证据每增加一像素允许的额外修正像素数。
#define MAX_STEER_RISE_RPM 28.0f // 每个10毫秒控制拍的普通转向增量（原 22 × 1.30）。
#define MAX_STEER_RPM 430.0f // 单轮最大转向修正量（原 330 × 1.30），避免 370~455 RPM 差速削顶。
#define STEER_REFERENCE_RPM 100.0f // 固定转向参考速度，保持不变以让差速随实测车速自动放大。
#define MAX_STEER_SPEED_FRACTION 0.55f // 普通弯单轮修正上限，放宽后内轮可降到约25RPM，显著缩小转弯半径。
#define CURVE_HOLD_MS 110U // 急弯大偏差短暂丢线续转时间（随弯道 ×1.30 缩短）。
#define CURVE_HOLD_MIN_ERROR 12 // 丢线前偏差达到此值时按急弯续转窗口保持。
#define STRAIGHT_HOLD_MS 60U // 直道反光或板缝导致单帧丢线时的短暂防误停窗口（约 3 帧）。
#define STARTUP_SLEW_END_RPM 200.0f // 起步斜率分界：低于此速用起步斜率，之上用运行斜率。必须远低于 BASE_RPM，否则全程都在起步斜率上猛冲。
#define ROAD_HOLD_FLOOR_RPM 250.0f // 路况未确认时的提速上限：低于 BASE_RPM 才真正拦得住盲冲，同时不至于让出环后一直爬行。
#define STARTUP_SLEW_RPM_PER_S 8000.0f // 起步阶段目标转速变化率（原 6200 × 1.30）。
#define TARGET_SLEW_RPM_PER_S 5500.0f // 运行阶段目标转速变化率（原 4200 × 1.30）。
#define STEER_STEP_RESERVE_FRACTION 0.4f // 有纠偏需求时为差速变化预留最多四成的单轮步长。
#define STRAIGHT_STEER_ACCEL_FRACTION 0.75f // 直道加速时差速变化最多占基速增量的四分之三。

typedef enum
{
    WAIT_RELEASE, // 上电或停机后必须先看到物理松手。
    DEBOUNCE_RELEASE, // 等待松手状态持续稳定。
    WAIT_PRESS, // 等待新一次按下。
    DEBOUNCE_PRESS, // 等待按下状态持续稳定。
    DRIVING, // 本轮已取得启动许可。
    DRIVING_WAIT_RELEASE,    // 已经发车，等待第一次按压松开。
    DRIVING_DEBOUNCE_RELEASE // 已经读到松手，确认它稳定了 30 ms。
} drive_mode_t;

typedef struct // 左右轮分别保存上一拍测量值和控制状态。
{ // 开始定义单轮运行数据。
    wheel_pid_state_t pid; // 保存原始转速、占空比和历史误差。
    uint16 previous_counter; // 保存上次读取的 16 位硬件计数。
    float target; // 保存经过限速变化的当前目标 RPM。
    float steer_speed_rpm; // 保存供转向使用的平滑车轮转速。
} drive_wheel_t; // 定义单轮运行数据类型。

static drive_wheel_t left; // 左轮控制状态。
static drive_wheel_t right; // 右轮控制状态。
static drive_mode_t mode; // 只由 CPU0 主循环更新。
static uint32 ticks_per_ms; // STM0 每毫秒的时钟节拍数。
static uint64 button_since; // 当前按键去抖开始时刻。
static uint64 drive_since; // 本次 S4 发车的时刻，用作日志时间零点。
static uint64 control_since; // 上次读取编码器的时刻。
static float steer_rpm; // 保存上一拍的单轮转向修正量，用于限制本拍加力。
static float drive_base_rpm; // 根据偏差计算的基速需求，随后施加路况限速。
static uint64 last_frame_ticks; // 最近一次取帧开始时的时刻。
static float filtered_track_error; // 跨帧滤波后的像素偏差，保留小数避免累积舍入误差。
static int track_bend; // 最近有效帧的中线弯曲量，正数表示中线向右弯。
static int raw_track_error; // 保存同一帧未经滤波的偏差 E，供日志对照。
static track_road_t observed_road_now; // 保存最新一帧检测到的近处路段。
static track_road_t observed_road_ahead; // 保存最新一帧检测到的前方路段。
static int target_valid; // 保存最近接受的帧是否具有可用目标。
static track_road_t road_candidate = TRACK_ROAD_UNKNOWN; // 保存最新画面给出的综合路段候选。
static uint8 road_candidate_frames; // 记录同一路段候选已连续出现的有效帧数。
static uint8 curve_speed_active; // 确认有弯后保持限速，直到确认近处和前方都恢复直道。
static uint8 road_ahead_clear; // 保存前方是否已有明确的直道或弯道证据。
static uint8 cross_entry_frames; // 保存连续识别到十字入口的帧数。
static uint8 cross_active; // 标记本趟已经确认十字入口。
static uint8 cross_reached_band; // 确认看到车头进入白带后才允许按普通边线退出。
static uint64 cross_since; // 保存确认十字入口的时刻。
static uint64 cross_last_good_ticks; // 保存最近一次收到可信入口或出口的时刻。
static int cross_last_error; // 保存上一次认可的十字中线偏差。
static uint8 log_ring_raw; // 保存区分左右方向的环岛证据编号。
static track_path_source_t log_path_raw, log_target_source;
static int log_ring_error;
static uint8 log_normal_ok, log_inner_normal_ok; // 本帧普通中线 normal / inner_normal 判定结果，供交接诊断。
static int log_normal_error; // 环岛接管前普通循迹的原始偏差。
static track_cross_t log_cross_raw;
static track_ring_side_t ring_side = TRACK_RING_NO_SIDE; // 锁定本趟正在确认或跟踪的方向。
static track_ring_cue_t ring_phase; // 两个方向共用进场、入口、圆弧和出口阶段。
static uint8 ring_frames; // 保存当前阶段的确认帧数。
static uint64 ring_since; // 保存进场证据或确认入口的时刻。
static uint64 ring_last_good_ticks; // 保存上次接受环道目标的时刻。
static int ring_last_error; // 保存限幅后的像素偏差，仍用原图正负号。
static int ring_turn_pulses; // 按当前环方向累计两轮脉冲差。
static uint8 ring_turn_confirmed; // 达到朝向门槛后保留转向记录。
static uint64 ring_exit_wait_since; // 看见出口但脉冲不足时开始等待。
static uint8 ring_exit_waiting; // 标记正在等待转向证据。
static uint8 ring_exit_wait_expired; // 控制拍区分转向不足和丢线。
static uint8 curve_hold_active; // 急弯大偏差丢线后是否正在沿原方向续转。
static uint64 curve_hold_since; // 急弯保持开始时刻。
static uint64 ring_exit_cue_ticks; // 保存出环阶段最后一次看到出口横带的时刻。
static uint8 ring_exit_delay_active; // 标记已确认出口、正在按原状态延迟往前走。
static uint64 ring_exit_delay_since; // 记录确认出口开始延迟计时的时刻。
static int ring_exit_recovery_error; // 保存上一帧恢复候选的偏差，用于判断中线是否连续。
static uint8 ring_arm_gap; // 岛心确认期间是否已经使用一次闪断容错。
static int ring_approach_width; // 缓存本次进场在近处同时看到两侧时的测量宽度。
static uint8 ring_approach_stage; // 0=等待第一缺口到车头，1=正直行越过第一缺口，2=岛心闭合完成可进真入口。
static uint8 ring_stage_frames; // 保存进场子阶段切换的连续确认帧数。
static uint64 ring_stage_since; // 记录岛心闭合后开始等待真入口的时刻。
static uint64 ring_clear_since; // 记录进场阶段连续出现普通直道候选的起点。
static uint8 ring_clear_timing; // 标记当前是否正在累计连续普通直道候选。
static uint64 ring_cooldown_until; // 成功出环后的冷却截止时刻。
static uint64 ring_exit_slow_until; // 出环后短时限速截止时刻，等车头回正再提速。
static uint64 ring_cooldown_wide_until; // 冷却期检测到宽口后继续直行跨过缺口圆角的截止时刻。
static track_ring_side_t ring_cooldown_side = TRACK_RING_NO_SIDE; // 区分左右环出环后的越口保护策略。
static const char *status = "PRESS S4 TO RUN"; // 提示停车时用 S4 请求启动。

static void reset_cross(void) // 发车、停车和正常出十字时清除通行许可。
{ // 开始重置十字状态。
    cross_entry_frames = 0U; // 清空入口确认计数。
    cross_active = 0U; // 清除已确认的通行状态。
    cross_reached_band = 0U; // 下一趟仍要看到白带到达近处。
} // 完成状态重置。

static void reset_ring(void) // 启停、放弃候选或驶出后清除本趟状态。
{ // 下一趟从完整岛心重新确认方向。
    ring_side = TRACK_RING_NO_SIDE; // 清除已选择的方向。
    ring_phase = TRACK_RING_NONE; // 恢复普通循迹阶段。
    ring_frames = 0U; // 清空确认帧数。
    ring_turn_pulses = 0; // 清空转向累计。
    ring_turn_confirmed = 0U; // 重新等待达到转向门槛。
    ring_exit_waiting = 0U; // 清除出口等待状态。
    ring_exit_delay_active = 0U; // 清除出口延迟状态。
    ring_exit_delay_since = 0U; // 清除出口延迟计时起点。
    ring_arm_gap = 0U; // 清空岛心闪断记录。
    ring_approach_width = 0; // 下一趟重新测量车头附近的主路宽度。
    ring_approach_stage = 0U; // 下一趟重新按第一缺口到岛心闭合的顺序解锁真入口。
    ring_stage_frames = 0U; // 清空进场子阶段确认帧计数。
    ring_stage_since = 0U; // 清除岛心闭合后的入口等待时刻。
    ring_clear_since = 0U; // 清除连续普通直道计时起点。
    ring_clear_timing = 0U; // 清除普通直道连续计时标记。
} // 完成环岛状态重置。

static int ring_driving(void) // 判断环岛是否已接管转向。
{ // 预告阶段仍沿主路循迹。
    return ring_phase == TRACK_RING_ENTRY || ring_phase == TRACK_RING_INNER || ring_phase == TRACK_RING_EXIT; // 进环、沿环和出环使用环岛差速。
} // 返回环岛接管状态。

static uint8 ring_log_code(track_ring_cue_t cue) // 用 CSV 中的编号同时记录方向和阶段。
{ // 视觉和控制阶段共用相同的编号规则。
    if (ring_side == TRACK_RING_NO_SIDE || cue == TRACK_RING_NONE) return 0U; // 未确认方向或没有线索时使用零。
    return (uint8)((ring_side == TRACK_RING_LEFT ? LEFT_RING_LOG_OFFSET : RIGHT_RING_LOG_OFFSET) + (unsigned int)cue); // 两侧阶段编号分别落在各自范围。
} // 完成日志编号映射。

static void wheel_counters_init(void) // 将两路已验证的编码器输入接到独立硬件计数器。
{ // 开始配置 GPT12。
    IfxGpt12_enableModule(&MODULE_GPT120); // 开启 GPT12 模块时钟。
    IfxGpt12_setGpt1BlockPrescaler(&MODULE_GPT120, IfxGpt12_Gpt1BlockPrescaler_4); // 沿用左轮台架配置。
    IfxGpt12_setGpt2BlockPrescaler(&MODULE_GPT120, IfxGpt12_Gpt2BlockPrescaler_4); // 沿用右轮台架配置。
    IfxGpt12_initTxInPinWithPadLevel(&IfxGpt120_T4INA_P02_8_IN, IfxPort_InputMode_pullUp, IfxPort_PadDriver_cmosAutomotiveSpeed1); // 读取左轮 P02.8。
    IfxGpt12_initTxInPinWithPadLevel(&IfxGpt120_T6INA_P20_3_IN, IfxPort_InputMode_pullUp, IfxPort_PadDriver_cmosAutomotiveSpeed1); // 读取右轮 P20.3。
    IfxGpt12_T4_setMode(&MODULE_GPT120, IfxGpt12_Mode_counter); // T4 使用外部计数模式。
    IfxGpt12_T4_setCounterInputMode(&MODULE_GPT120, IfxGpt12_CounterInputMode_risingEdgeTxIN); // 左轮每个上升沿计一次。
    IfxGpt12_T4_setDirectionSource(&MODULE_GPT120, IfxGpt12_TimerDirectionSource_internal); // 左轮使用固定计数方向。
    IfxGpt12_T4_setTimerDirection(&MODULE_GPT120, IfxGpt12_TimerDirection_up); // 前后滚动均增加计数。
    IfxGpt12_T4_setTimerValue(&MODULE_GPT120, 0); // 将左轮计数清零。
    IfxGpt12_T6_setMode(&MODULE_GPT120, IfxGpt12_Mode_counter); // T6 使用外部计数模式。
    IfxGpt12_T6_setCounterInputMode(&MODULE_GPT120, IfxGpt12_CounterInputMode_risingEdgeTxIN); // 右轮每个上升沿计一次。
    IfxGpt12_T6_setDirectionSource(&MODULE_GPT120, IfxGpt12_TimerDirectionSource_internal); // 右轮使用固定计数方向。
    IfxGpt12_T6_setTimerDirection(&MODULE_GPT120, IfxGpt12_TimerDirection_up); // 前后滚动均增加计数。
    IfxGpt12_T6_setTimerValue(&MODULE_GPT120, 0); // 将右轮计数清零。
    IfxGpt12_T4_run(&MODULE_GPT120, IfxGpt12_TimerRun_start); // 启动左轮计数。
    IfxGpt12_T6_run(&MODULE_GPT120, IfxGpt12_TimerRun_start); // 启动右轮计数。
} // 完成编码器初始化。

static void log_drive_sample(uint64 now, uint16 left_pulses, uint16 right_pulses, uint8 terminal);

static void stop_drive(const char *reason)
{
    motor_drive_stop();
    if (track_drive_is_running())
    {
        const uint64 now = IfxStm_get(&MODULE_STM0);
        log_drive_sample(now, 0U, 0U, 1U); // 停车事件先保存阶段；无新编码器采样，event=1 的脉冲列不参与分析。
        track_log_end((uint32)((now - drive_since) / ticks_per_ms), reason);
    }
    reset_cross(); // 停车后必须重新观察入口才能续行。
    reset_ring(); // 保存停车现场后清除本趟环岛状态。
    curve_hold_active = 0U; // 停车后不再沿急弯方向续转。
    mode = WAIT_RELEASE;
    status = reason;
}

static void start_drive(uint64 now)
{
    static const drive_wheel_t reset = {{0.0f, 0.0f, 0.0f, 0.0f, 0u}, 0u, 0.0f, 0.0f}; // 启动时清零两轮PID、目标和转向用车速。
    // 初始化 PID 状态、计数器和目标转速。 // 每轮使用相同的零初值。
    left = reset;
    right = reset;
    reset_cross(); // 每次发车独立确认十字入口。
    reset_ring(); // 发车后用新的图像确认环岛方向。
    ring_cooldown_until = 0U; // 新一趟发车立即允许识别环岛。
    ring_exit_slow_until = 0U; // 新一趟发车不继承上一趟出环限速。
    ring_cooldown_wide_until = 0U; // 新一趟发车不继承上一趟出环直行越口窗口。
    ring_cooldown_side = TRACK_RING_NO_SIDE; // 清除上一趟出环方向。
    curve_hold_active = 0U; // 新一趟不继承上一趟的急弯保持。
    left.previous_counter = IfxGpt12_T4_getTimerValue(&MODULE_GPT120);
    right.previous_counter = IfxGpt12_T6_getTimerValue(&MODULE_GPT120);
    // 忽略启动前累计脉冲。
    drive_since = now;
    track_log_begin(); // 从本次发车重新记录。
    control_since = now;
    steer_rpm = 0.0f; // 清除上一次运行留下的转向修正。
    drive_base_rpm = BASE_RPM; // 初始化基速需求，实际轮速目标随后按路况从零爬升。
    status = "RUNNING S4";
    mode = DRIVING_WAIT_RELEASE;
    motor_drive_enable();
}

static float limit_rpm_step(float step, float limit) // 将目标转速变化限制在正负步长以内。
{ // 开始限制单次调速的变化量。
    if (step > limit) return limit; // 限制增加的幅度。
    if (step < -limit) return -limit; // 限制降低的幅度。
    return step; // 保留范围内的变化量。
} // 返回限幅后的转速增量。

static void plan_wheel_targets(float dt, float *left_target, float *right_target) // 同时规划基速和差速，再分配给两轮。
{ // 从上一拍的两轮目标重建当前基速和修正量。
    const float base = (left.target + right.target) * 0.5f; // 基速是两轮目标的平均值。
    const float steer = (left.target - right.target) * 0.5f; // 差速修正量是两轮目标差的一半。
    const float slew_rate = left.target < STARTUP_SLEW_END_RPM && right.target < STARTUP_SLEW_END_RPM ? // 两轮都还在低速区才用起步变化率。
            STARTUP_SLEW_RPM_PER_S : TARGET_SLEW_RPM_PER_S; // 任一轮进入运行区后采用常规变化率。
    const float wheel_step_limit = slew_rate * dt; // 换算出这一拍的单轮目标变化上限。
    const float steer_request = steer_rpm - steer; // 算出从当前差速到所需差速还要变化多少。
    const float abs_steer_request = steer_request < 0.0f ? -steer_request : steer_request; // 取差速变化需求的大小。
    const float steer_step_reserve_fraction = ring_driving() ? // 接管环岛后给差速更多调节余量。
            RING_STEER_STEP_RESERVE_FRACTION : STEER_STEP_RESERVE_FRACTION; // 环岛外按普通步长分配。
    const float max_reserve = wheel_step_limit * steer_step_reserve_fraction; // 算出本拍最多为差速留多少余量。
    const float steer_reserve = abs_steer_request < max_reserve ? abs_steer_request : max_reserve; // 只按实际需要预留。
    const float base_step_limit = wheel_step_limit - steer_reserve; // 剩余步长用于调整共用基速。
    float base_demand = drive_base_rpm; // 先取偏差降速后的基速需求。
    float base_step; // 保存本拍基速变化。
    float steer_step_limit; // 保存基速变化后可用的差速步长。
    float steer_step; // 保存本拍实际采用的差速变化。
    float next_base; // 保存发给两轮的下一拍共用基速。
    float next_steer; // 保存发给两轮的下一拍单轮修正量。
    if (curve_speed_active && base_demand > CURVE_BASE_RPM) base_demand = CURVE_BASE_RPM; // 已确认入弯时限制基速。
    if ((observed_road_now == TRACK_ROAD_CROSS || observed_road_ahead == TRACK_ROAD_CROSS) && base_demand > CROSS_BASE_RPM) base_demand = CROSS_BASE_RPM; // 进入或通过十字时保持低速。
    if (observed_road_now == TRACK_ROAD_CROSS_HOLD && base_demand > CROSS_HOLD_BASE_RPM) base_demand = CROSS_HOLD_BASE_RPM; // 沿用旧方向时进一步降速。
    if (observed_road_now == TRACK_ROAD_S_BEND && base_demand > S_BEND_BASE_RPM) base_demand = S_BEND_BASE_RPM; // S 弯用短前瞻并提前降速。
    if ((ring_phase == TRACK_RING_APPROACH || observed_road_ahead == TRACK_ROAD_RIGHT_RING_AHEAD || observed_road_ahead == TRACK_ROAD_RING_AHEAD) && // 进场预告阶段限制在 RING_BASE_RPM。
            base_demand > RING_BASE_RPM) base_demand = RING_BASE_RPM;
    if ((control_since < ring_exit_slow_until || control_since < ring_cooldown_wide_until) && base_demand > RING_EXIT_RPM) base_demand = RING_EXIT_RPM; // 出环稳速期及直行越口期内均保持 150 RPM，绝不在缺口上提前猛加速。
    if (ring_exit_slow_until != 0U && control_since >= ring_exit_slow_until) // 出环稳速与宽口都结束后再从 150 RPM 零阶跃线性爬升。
    {
        const uint32 exit_ramp_ms = (ring_cooldown_side == TRACK_RING_RIGHT) ? RING_RIGHT_EXIT_RAMP_MS : RING_EXIT_RAMP_MS;
        if (control_since < ring_exit_slow_until + (uint64)ticks_per_ms * exit_ramp_ms)
        {
            const float ramp_frac = (float)(control_since - ring_exit_slow_until) / ((float)ticks_per_ms * (float)exit_ramp_ms);
            const float ramp_limit = RING_EXIT_RPM + ramp_frac * (BASE_RPM - RING_EXIT_RPM);
            if (base_demand > ramp_limit) base_demand = ramp_limit;
        }
    }
    if (ring_phase == TRACK_RING_ENTRY && base_demand > RING_ENTRY_RPM) base_demand = RING_ENTRY_RPM; // 入环瞬间保持保守速度缩小转弯半径。
    if (ring_phase == TRACK_RING_INNER) // 入环初段(<280脉冲)先稳在 150 RPM 转过入口宽区，完全进环后再放开 220 RPM 巡航。
    {
        const float inner_limit = ring_turn_pulses < 280 ? RING_EXIT_RPM : RING_INNER_RPM;
        if (base_demand > inner_limit) base_demand = inner_limit;
    }
    if ((ring_phase == TRACK_RING_EXIT || ring_exit_delay_active) && base_demand > RING_EXIT_RPM) base_demand = RING_EXIT_RPM; // 识别到出口及出环过程自动回落到稳妥速度。
    if (ring_phase != TRACK_RING_EXIT && (observed_road_now == TRACK_ROAD_RING_HOLD || observed_road_now == TRACK_ROAD_RIGHT_RING_HOLD) && // 入环和沿环的丢线等待使用原限速。
            base_demand > RING_HOLD_RPM) base_demand = RING_HOLD_RPM; // 出环交接期间继续使用环内速度。
    if (observed_road_ahead == TRACK_ROAD_UNKNOWN &&
            (filtered_track_error > CURVE_ERROR_PIXELS || filtered_track_error < -CURVE_ERROR_PIXELS) &&
            base_demand > CURVE_BASE_RPM) base_demand = CURVE_BASE_RPM; // 仅在偏差确实超限时才因前方 UNKNOWN 降速，避免直道单帧闪烁突然猛刹。
    if (!cross_active && (!road_ahead_clear || road_candidate_frames < ROAD_CONFIRM_FRAMES)) // 远处未知、宽区或正在确认切换时暂停继续提速；十字有自己的基速上限，不参与此限制。
    { // 路况未稳定时根据当前基速设上限。
        const float hold_rpm = base > ROAD_HOLD_FLOOR_RPM ? base : ROAD_HOLD_FLOOR_RPM; // 静止时只允许起步到低速，已有速度则维持不再提速。
        if (base_demand > hold_rpm) base_demand = hold_rpm; // 已达到低速后最多维持当前基速。
    } // 结束路况未确认时的提速限制。
    base_step = limit_rpm_step(base_demand - base, base_step_limit); // 以统一的步长调整两轮平均目标。
    steer_step_limit = wheel_step_limit - (base_step < 0.0f ? -base_step : base_step); // 基速与差速的变化总量须符合单轮限幅。
    if (road_candidate == TRACK_ROAD_STRAIGHT && road_candidate_frames >= ROAD_CONFIRM_FRAMES && base_step > 0.0f && // 只在已确认直道的提速阶段要求两轮一起增加目标。
            filtered_track_error >= -CURVE_ERROR_PIXELS && filtered_track_error <= CURVE_ERROR_PIXELS) // 大偏差时优先纠偏。
    { // 给内侧轮也保留一部分正向加速量。
        const float straight_limit = base_step * STRAIGHT_STEER_ACCEL_FRACTION; // 小幅纠偏时差速变化应小于共同提速量。
        if (steer_step_limit > straight_limit) steer_step_limit = straight_limit; // 收紧差速步长以使两轮目标一起上升。
    } // 出弯或大偏差时采用正常差速预算。
    next_base = base + base_step; // 得到下一拍两轮共用基速。
    steer_step = limit_rpm_step(steer_request, steer_step_limit); // 把差速变化限制在本拍余量内。
    next_steer = limit_rpm_step(steer + steer_step, next_base); // 更新差速并确保两个前进目标非负。
    *left_target = next_base + next_steer; // 正向修正抬高左轮目标。
    *right_target = next_base - next_steer; // 正向修正降低右轮相对基速的目标。
} // 完成本拍两轮目标分配。

static uint16 update_wheel( // 返回这一拍实际用于测速的编码器增量。
        drive_wheel_t *wheel,
        uint16 counter,
        float pulses_per_rev,
        float target, uint64 elapsed, // 使用同一拍已规划好的转速和本拍时长。
        float dt)
{
    const uint16 pulses = (uint16)(counter - wheel->previous_counter);
    const float target_step = target - wheel->target; // 用目标变化量更新本轮的基础PWM。
    wheel->previous_counter = counter;
    wheel->target = target; // 保存共同规划后的单轮目标。
    wheel->pid.no_pulse_ticks = (pulses == 0U && wheel->pid.duty >= NO_PULSE_DUTY) ? wheel->pid.no_pulse_ticks + elapsed : 0U;
    wheel_pid_step(&wheel->pid, wheel->target,
            target_step,
            60.0f * pulses / (pulses_per_rev * dt),
            dt,
            MAX_DUTY);
    wheel->steer_speed_rpm += (dt / (STEER_SPEED_FILTER_S + dt)) * (wheel->pid.rpm - wheel->steer_speed_rpm); // 单独平滑转向用的转速，减小低速计数量化对差速的影响。
    return pulses; // 让日志记录原始脉冲，不用再次读取计数器。
}

static void log_drive_sample(uint64 now, uint16 left_pulses, uint16 right_pulses, uint8 terminal) // 记录控制采样或停机前状态。
{ // 所有字段来自同一个轮速控制周期。
    track_log_sample_t sample; // 单条样本先在栈上组装。
    sample.time_ms = (uint32)((now - drive_since) / ticks_per_ms); // 转成发车后的毫秒数。
    sample.frame_age_ms = (uint16)((now - last_frame_ticks) / ticks_per_ms); // 记录本拍图像已过去多久。
    sample.error_px = (int16)raw_track_error; // 原始视觉误差 E。
    sample.filtered_x10 = (int16)(filtered_track_error * 10.0f + (filtered_track_error < 0.0f ? -0.5f : 0.5f)); // 滤波误差 F 保留一位小数。
    sample.steer_x10 = (int16)(steer_rpm * 10.0f + (steer_rpm < 0.0f ? -0.5f : 0.5f)); // 记录还未经过轮速步长分配的差速指令。
    sample.bend_px = (int16)track_bend; // 记录产生弯道加力的视觉依据。
    sample.road_now = (uint8)observed_road_now; // 记录本帧近区判断。
    sample.road_ahead = (uint8)observed_road_ahead; // 记录本帧远区判断。
    sample.left_target_x10 = (uint16)(left.target * 10.0f + 0.5f); // 左轮实际下发目标保留一位小数。
    sample.right_target_x10 = (uint16)(right.target * 10.0f + 0.5f); // 右轮实际下发目标保留一位小数。
    sample.left_rpm_x10 = (uint32)(left.pid.rpm * 10.0f + 0.5f); // 记录左轮PID实际使用的RPM，保留一位小数。
    sample.right_rpm_x10 = (uint32)(right.pid.rpm * 10.0f + 0.5f); // 记录右轮PID实际使用的RPM，保留一位小数。
    sample.left_duty = (uint16)(left.pid.duty + 0.5f); // 与左轮输出占空比同样取整。
    sample.right_duty = (uint16)(right.pid.duty + 0.5f); // 与右轮输出占空比同样取整。
    sample.left_pulses = left_pulses; // 保存左轮本拍真实脉冲增量。
    sample.right_pulses = right_pulses; // 保存右轮本拍真实脉冲增量。
    sample.ring_turn_pulses = ring_turn_pulses; // 正值表示向本趟环岛方向转动。
    sample.ring_raw = log_ring_raw; // 用不同编号区分左右环的视觉证据。
    sample.ring_phase = ring_log_code(ring_phase); // 记录本趟确认阶段和方向。
    sample.path_raw = (uint8)log_path_raw;
    sample.target_source = (uint8)log_target_source;
    sample.cross_raw = (uint8)log_cross_raw;
    sample.ring_error = (int16)log_ring_error;
    sample.target_valid = (uint8)target_valid;
    sample.event = terminal;
    sample.normal_ok = log_normal_ok; // 记录普通中线是否有效。
    sample.inner_normal_ok = log_inner_normal_ok; // 记录不看十字的环内普通中线是否有效。
    sample.normal_error_px = (int16)log_normal_error; // 记录普通循迹原始偏差。
    { // 按真实时间记录当前环岛目标的使用时间。
        const uint64 age = (now - ring_last_good_ticks) / ticks_per_ms; // 计算距上次接受环岛目标的毫秒数。
        sample.ring_age_ms = ring_driving() ? (uint16)(age > 65535U ? 65535U : age) : 0U; // 环岛接管后才记录帧龄。
    } // 完成环岛帧龄记录。
    track_log_add(&sample); // 将各字段一起写入运行日志。
} // 完成采样，运行期间无串口格式化和发送。

static void update_drive(uint64 now)
{
    const uint64 elapsed = now - control_since;
    const uint64 no_pulse_limit = (uint64)ticks_per_ms * NO_PULSE_MS;
    float dt;
    float left_target; // 保存本拍已分配的左轮目标。
    float right_target; // 保存本拍已分配的右轮目标。
    uint16 left_pulses; // 保存左轮实际用于测速的脉冲数。
    uint16 right_pulses; // 保存右轮实际用于测速的脉冲数。
    //if (GPIO_LOW != gpio_get_level(P20_6)) { stop_drive("RELEASED - HOLD S3"); return; }
    if (cross_active && now - cross_since >= (uint64)ticks_per_ms * CROSS_TIMEOUT_MS) { stop_drive("STOP: CROSS TIMEOUT"); return; } // 未及时出十字则停车。
    if (ring_driving() && now - ring_since >= (uint64)ticks_per_ms * RING_TIMEOUT_MS) { stop_drive("STOP: RING TIMEOUT"); return; } // 共用单趟环岛通行时限。
    if (!target_valid) { stop_drive(ring_exit_wait_expired ? "STOP: RING TURN SHORT" : cross_active ? "STOP: CROSS LOST" : ring_driving() ? "STOP: RING LOST" : "STOP: NO TRACK"); return; } // 按通行阶段记录目标失效原因。
    if( now - last_frame_ticks >= (uint64)ticks_per_ms * FRAME_TIMEOUT_MS) { stop_drive("STOP: OLD"); return; }
    if (observed_road_now == TRACK_ROAD_CROSS_HOLD &&
            now - cross_last_good_ticks >= (uint64)ticks_per_ms * CROSS_HOLD_MS) { stop_drive("STOP: CROSS LOST"); return; } // 即使没有下一张图，也按实际时间结束续行。
    if ((observed_road_now == TRACK_ROAD_RING_HOLD || observed_road_now == TRACK_ROAD_RIGHT_RING_HOLD) && // 维持旧转向时按实际时间计时。
            now - ring_last_good_ticks >= (uint64)ticks_per_ms * RING_HOLD_MS) { stop_drive("STOP: RING LOST"); return; } // 两个方向共用缺线停车保护。
    //if (now - drive_since >= (uint64)ticks_per_ms * RUN_LIMIT_MS) { stop_drive("DONE - RELEASE S3"); return; }

    if (elapsed >= (uint64)ticks_per_ms * CONTROL_TIMEOUT_MS) { stop_drive("STOP: CONTROL TIMEOUT"); return; } // 控制超时按原保护处理。
    if (elapsed < (uint64)ticks_per_ms * CONTROL_MS) return; // 控制周期未到时立即回到主循环。

    control_since = now; // 记录两轮这次读取计数的时刻。
    dt = (float)elapsed / ((float)ticks_per_ms * 1000.0f); // 按 STM0 频率把节拍换算成秒。
    if (observed_road_now != TRACK_ROAD_CROSS_HOLD) // 等待出口时沿用上一拍的转向需求。
    { // 正常时每个轮速控制拍都用最近的有效画面计算转向修正。
        const int error = track_drive_filtered_error(); // 使用与停车预览 F 相同的滤波偏差。
        const int abs_error = error < 0 ? -error : error; // 统一用偏差大小计算转向幅度。
        const int following_ring = ring_driving(); // 入口确认之后才用环岛差速。
        const int ring_approaching = ring_side != TRACK_RING_NO_SIDE && !following_ring; // 有单侧岛心候选但还未确认开口。
        const int deadband = ring_approaching ? RING_APPROACH_DEADBAND_PIXELS : STEER_DEADBAND_PIXELS; // 进场时容许较小的横向偏置。
        const int steer_error = abs_error > deadband ? abs_error - deadband : 0; // 超过当前阶段的死区才产生差速。
        const int curve_error = abs_error > CURVE_ERROR_PIXELS ? abs_error - CURVE_ERROR_PIXELS : 0; // 保存用于降速的超限偏差。
        const int aligned_bend = error < 0 ? -track_bend : track_bend; // 只使用与所需转向同方向的弯曲证据。
        const int bend_allowance = aligned_bend > BEND_NOISE_PIXELS ? (aligned_bend - BEND_NOISE_PIXELS) * BEND_BOOST_PIXELS_PER_PIXEL : 0; // 证据越强，允许的弯道加力越大。
        const int wide_scene = observed_road_now == TRACK_ROAD_WIDE || observed_road_ahead == TRACK_ROAD_WIDE; // 宽区大偏差多是岔口单侧敞开造成的假偏差。
        const int error_boost = (!wide_scene && abs_error > CURVE_ERROR_PIXELS) ? abs_error - CURVE_ERROR_PIXELS : 0; // 宽区不叠加兜底加力，避免被岔口拽偏。
        const int effective_allowance = bend_allowance > error_boost ? bend_allowance : error_boost; // 取弯曲证据和大偏差中较大者。
        const int boost_error = curve_error < effective_allowance ? curve_error : effective_allowance; // 让额外加力同时受位置偏差和可用额度限制。
        const float measured_base = (left.steer_speed_rpm + right.steer_speed_rpm) * 0.5f; // 用两轮平滑后的平均转速缩放差速。
        const float steer_fraction = following_ring ? RING_STEER_FRACTION : // 两个方向共用环岛差速上限。
                observed_road_now == TRACK_ROAD_S_BEND ? S_BEND_STEER_FRACTION : MAX_STEER_SPEED_FRACTION; // 普通直道和十字继续用原限幅。
        const float steer_speed_limit = measured_base * steer_fraction; // 速度降低时同步收紧单轮修正上限。
        const float previous_steer = error < 0 ? -steer_rpm : steer_rpm; // 上次修正按本次转向的方向表示。
        const float steer_rise_limit = following_ring ? RING_STEER_RISE_RPM : MAX_STEER_RISE_RPM; // 接管环岛后更快建立转向。
        const float steer_limit = (previous_steer > 0.0f ? previous_steer : 0.0f) + steer_rise_limit; // 换方向时从零起算加力上限。
        const float steer_gain = ring_phase == TRACK_RING_INNER ? RING_INNER_STEER_RPM_PER_PIXEL :
                ring_phase == TRACK_RING_EXIT ? (ring_side == TRACK_RING_LEFT ? RING_LEFT_EXIT_STEER_RPM_PER_PIXEL : RING_EXIT_STEER_RPM_PER_PIXEL) :
                following_ring ? RING_STEER_RPM_PER_PIXEL : STEER_RPM_PER_PIXEL; // 环内最柔和、左环出环更果断、右环出环适中、入环保留大增益。
        float steer = steer_error * steer_gain + boost_error * CURVE_STEER_RPM_PER_PIXEL; // 先计算这一拍需要的单轮修正幅度。
        steer *= measured_base / (following_ring ? RING_STEER_REFERENCE_RPM : STEER_REFERENCE_RPM); // 按实测速度与参考速度的比例缩放。
        if (steer > steer_speed_limit) steer = steer_speed_limit; // 防止大偏差或弯道加力给出过大的相对差速。
        if (steer > MAX_STEER_RPM) steer = MAX_STEER_RPM; // 限制最大单轮修正幅度。
        if (steer > steer_limit) steer = steer_limit; // 加大转向时限制步长，回正时立即减小修正命令。
        steer_rpm = error < 0 ? -steer : steer; // 用偏差符号决定哪个车轮加速。
        drive_base_rpm = BASE_RPM - curve_error * CURVE_SLOW_RPM_PER_PIXEL; // 偏差明显增大时逐步降低两轮的基础转速。
        if (drive_base_rpm < MIN_BASE_RPM) drive_base_rpm = MIN_BASE_RPM; // 限制大偏差时的降速幅度。
    } // 本拍轮速 PID 使用刚更新的转向修正。
    plan_wheel_targets(dt, &left_target, &right_target); // 用同一拍的历史轮速目标分配基速与差速。
    left_pulses = update_wheel(&left, IfxGpt12_T4_getTimerValue(&MODULE_GPT120), PULSES_PER_REV_LEFT, left_target, elapsed, dt); // 更新左轮 PID 并取本拍脉冲。
    right_pulses = update_wheel(&right, IfxGpt12_T6_getTimerValue(&MODULE_GPT120), PULSES_PER_REV_RIGHT, right_target, elapsed, dt); // 更新右轮 PID 并取本拍脉冲。
    if (ring_driving()) // 从确认入口开始累计实际转向。
    { // 右转用左轮减右轮，左转取相反符号。
        const int turn_step = (int)left_pulses - (int)right_pulses; // 计算本拍两轮前进脉冲的差值。
        ring_turn_pulses += ring_side == TRACK_RING_LEFT ? -turn_step : turn_step; // 以本趟环岛方向为正。
        if (ring_turn_pulses >= RING_MIN_TURN_PULSES) ring_turn_confirmed = 1U; // 达到同一门槛后保留转向证据。
    } // 完成转向过程累计。
    //修正
    if (left.pid.no_pulse_ticks >= no_pulse_limit) { stop_drive("STOP: L NO PULSE"); return; }
    if (right.pid.no_pulse_ticks >= no_pulse_limit) { stop_drive("STOP: R NO PULSE"); return; }
    //异常停车
    //if (GPIO_LOW != gpio_get_level(P20_6)) { stop_drive("RELEASED - HOLD S3"); return; } // 计算后再次核对按键，避免松手后写入新 PWM。
    motor_drive_set_duty((uint32)(left.pid.duty + 0.5f), (uint32)(right.pid.duty + 0.5f)); // 同拍更新两轮占空比。
    log_drive_sample(now, left_pulses, right_pulses, 0U); // 记录已经下发的本拍指令和反馈。
} // 完成本次运行检查。

void track_drive_init(void) // 在启动视觉前初始化电机、编码器和 S3。
{ // 开始配置循迹用的板载资源。
    motor_drive_init_forward();
    wheel_counters_init();
    gpio_set_dir(P20_6, GPI, GPI_PULL_UP);
    gpio_set_dir(P20_7, GPI, GPI_PULL_UP);
    ticks_per_ms = (uint32)IfxStm_getFrequency(&MODULE_STM0) / 1000U;
    mode = WAIT_RELEASE; // 禁止在上电时按住 S3 直接启动。
} // 完成循迹控制初始化。

static uint8 road_is_bend(track_road_t road) // 判断路段是否需要弯道速度。
{ // 检查普通弯道和连续弯道。
    return road == TRACK_ROAD_LEFT || road == TRACK_ROAD_RIGHT || road == TRACK_ROAD_S_BEND; // 左右弯及 S 弯都参与低速确认。
} // 返回弯道候选标志。

static void update_road_speed(const track_result_t *result) // 按新画面确认入弯或恢复直道。
{ // 先合并近处和前方的路段判断。
    track_road_t candidate = TRACK_ROAD_UNKNOWN; // 双直道或明确弯向之外的画面暂停确认。
    road_ahead_clear = result->road_ahead == TRACK_ROAD_STRAIGHT || road_is_bend(result->road_ahead); // 前方宽区或未知时仍限制提速。
    if (road_is_bend(result->road_now)) candidate = result->road_now; // 近处进入弯道后优先使用近处弯向。
    else if (road_is_bend(result->road_ahead)) candidate = result->road_ahead; // 近处还未入弯时提前采用前方弯向。
    else if (ring_side == TRACK_RING_NO_SIDE && // 已锁定环岛方向时不解锁弯道限速，保证进场前车速与原来完全一致。
            result->road_now == TRACK_ROAD_STRAIGHT && !road_is_bend(result->road_ahead) &&
            result->error >= -CURVE_RELEASE_ERROR_PIXELS && result->error <= CURVE_RELEASE_ERROR_PIXELS) // 近处已恢复直道且前方非弯道即解除弯道限速，允许 90 度出弯后尚未完全居中时提前放行。
        candidate = TRACK_ROAD_STRAIGHT; // 准备确认出弯或普通直道。
    if (candidate != road_candidate || candidate == TRACK_ROAD_UNKNOWN) road_candidate_frames = 0U; // 证据变化或不足时重新累计。
    road_candidate = candidate; // 记录本帧合并后的候选。
    if (candidate == TRACK_ROAD_UNKNOWN) return; // 暂时看不清时保留已确认的弯道限速。
    if (road_candidate_frames < ROAD_CONFIRM_FRAMES) ++road_candidate_frames; // 每张有效画面只记一次。
    if (road_candidate_frames == ROAD_CONFIRM_FRAMES) curve_speed_active = road_is_bend(candidate); // 连续证据足够后切换弯道限速。
} // 完成本帧的路况确认。

static void hold_cross_target(track_result_t *result, uint64 frame_ticks) // 短时使用已确认的十字方向等待新出口。
{ // 检查当前帧是否允许续行。
    result->target_valid = 0; // 默认退出到原丢线停车判断。
    if (!cross_active || result->threshold < 0 ||
            frame_ticks - cross_last_good_ticks >= (uint64)ticks_per_ms * CROSS_HOLD_MS) return; // 仅在已确认十字、仍有可分割画面且窗口未满时续行。
    result->road_now = TRACK_ROAD_CROSS_HOLD; // 在日志中区分旧目标续行和本帧重新找到出口。
    result->error = cross_last_error; // 保留最近一次可靠的十字偏差。
    result->steering_bend = 0; // 等待时不接受新的弯道加力。
    result->target_valid = 1; // 有限时间内允许低速续行。
} // 完成短时续行判断。

static void update_cross(track_result_t *result, uint64 frame_ticks, uint64 frame_interval) // 确认入口并选择十字补线或普通目标。
{ // 开始处理这一帧的十字状态。
    const uint8 running = track_drive_is_running(); // 停车预览只展示入口候选。
    const int step = result->cross == TRACK_CROSS_ENTRY || result->cross == TRACK_CROSS_PASSAGE ?
            result->cross_error - cross_last_error : 0; // 仅在本帧有十字中线时比较方向变化。
    if (cross_active && frame_ticks - cross_since >= (uint64)ticks_per_ms * CROSS_TIMEOUT_MS) return; // 保留超时状态供控制拍执行停车。
    if (frame_interval >= (uint64)ticks_per_ms * FRAME_TIMEOUT_MS) reset_cross(); // 断帧取消已有通行许可，后续必须重新确认入口。
    if (result->cross == TRACK_CROSS_ENTRY) // 当前图同时看到了开口及其前后通道。
    { // 记录入口并令控制目标沿补线通过。
        if (cross_active && (step > CROSS_MAX_ERROR_STEP || step < -CROSS_MAX_ERROR_STEP)) // 通行中遇到跳变的入口候选也要拒绝。
        { // 新的测量偏离上一拍太多。
            hold_cross_target(result, frame_ticks); // 用原方向等待，避免错误入口重置计时。
            return; // 不接受本帧跳变的十字中线。
        } // 完成入口一致性检查。
        if (running && !cross_active && ++cross_entry_frames >= CROSS_CONFIRM_FRAMES) // 行驶中确认连续两帧入口。
        { // 允许后续从白带中间观察出口。
            cross_active = 1U; // 锁定本趟的十字通行状态。
            cross_since = frame_ticks; // 从确认这帧开始计时。
        } // 完成入口确认。
        cross_last_error = result->cross_error; // 保存已看到的进场方向。
        result->road_ahead = TRACK_ROAD_CROSS; // 在屏幕和日志中标记前方十字。
    } // 完成入口分支。
    else // 当前不再看到完整的十字入口形状。
    { // 检查续行或恢复普通巡线。
        cross_entry_frames = 0U; // 中断尚未确认的入口计数。
        if (result->cross == TRACK_CROSS_BLOCKED && cross_active) // 只有已确认十字后，白带到车头且出口不可靠才进入阻塞续行。
        { // 保留本趟状态供停车逻辑使用。
            if (cross_active) cross_reached_band = 1U; // 当前原图已看到白带到达车头。
            hold_cross_target(result, frame_ticks); // 暂时沿已确认的方向找出口，窗口到期即停车。
            return; // 当前帧没有新的可靠出口，不能刷新续行计时。
        } // 完成无可用出口处理。
        if (result->cross == TRACK_CROSS_PASSAGE) // 车头在白带处但仍能看到出口。
        { // 已确认十字时校验连续性；未确认十字时绝不清空本就有效的普通循迹目标。
            if (!cross_active)
            {
                const int filt_step = result->cross_error - track_drive_filtered_error();
                if (!running || filt_step > CROSS_MAX_ERROR_STEP || filt_step < -CROSS_MAX_ERROR_STEP) return; // 保留原有普通 target_valid（停车时不误激活，行驶中方向不连续则继续走普通循迹）。
                cross_active = 1U; // 行驶中白带直接贴近车头且出口方向连续时，允许补激活十字通过。
                cross_since = frame_ticks;
            }
            else if (step > CROSS_MAX_ERROR_STEP || step < -CROSS_MAX_ERROR_STEP)
            {
                cross_reached_band = 1U;
                hold_cross_target(result, frame_ticks); // 拒绝跳变目标，仅在已有确认时短暂保持。
                return;
            }
            cross_reached_band = 1U; // 记录已经进入白带，供退出条件使用。
            cross_last_error = result->cross_error; // 更新本趟认可的出口方向。
            result->road_now = TRACK_ROAD_CROSS; // 记录当前正在通过十字。
        } // 完成十字续行分支。
        else // 这一帧没有十字补线证据。
        { // 只有恢复车头附近的连续边线才退出。
            if (cross_active && cross_reached_band && result->cross_near_clear && result->target_valid &&
                    result->road_now != TRACK_ROAD_WIDE) reset_cross(); // 近处边线恢复且近处宽区消失即退出，避免被前方第二个十字的远端宽区锁死。
            if (cross_active) hold_cross_target(result, frame_ticks); // 未确认退出时短暂沿用已确认方向。
            return; // 普通路段沿用原结果。
        } // 完成出十字判断。
    } // 完成状态判断。
    result->error = result->cross_error; // 使用白带内补出的通行中线。
    cross_last_good_ticks = frame_ticks; // 只有真实检测成功的入口或出口才能刷新续行起点。
    result->steering_bend = 0; // 十字通行用补线纠偏，清除普通弯道额外修正量。
    result->target_valid = 1; // 本帧可用于低速通过。
} // 完成十字状态与视觉目标选择。

int track_drive_cross_hint(uint64 frame_ticks) // 在处理图像前提供上一帧确认的通行方向。
{ // 开始检查跨帧提示是否仍可用。
    if (!cross_active || !target_valid ||
            frame_ticks - last_frame_ticks >= (uint64)ticks_per_ms * FRAME_TIMEOUT_MS ||
            frame_ticks - cross_since >= (uint64)ticks_per_ms * CROSS_TIMEOUT_MS) return TRACK_NO_EDGE; // 只使用本趟时限内连续有效的参考。
    return TRACK_WIDTH / 2 + cross_last_error; // 将偏差还原成图像上的中线横坐标。
} // 完成十字中线提示计算。

static track_road_t ring_road(track_ring_cue_t cue) // 把共用的阶段映射为当前方向的显示路况。
{ // 两个方向保留现有的 NOW 和 AHEAD 编号。
    const int on_left = ring_side == TRACK_RING_LEFT; // 判断应显示哪一侧环岛。
    if (cue == TRACK_RING_ENTRY) return on_left ? TRACK_ROAD_RING_ENTRY : TRACK_ROAD_RIGHT_RING_ENTRY; // 确认入口。
    if (cue == TRACK_RING_INNER) return on_left ? TRACK_ROAD_RING_INNER : TRACK_ROAD_RIGHT_RING_INNER; // 正在沿环。
    if (cue == TRACK_RING_EXIT) return on_left ? TRACK_ROAD_RING_EXIT : TRACK_ROAD_RIGHT_RING_EXIT; // 向出口转向。
    return on_left ? TRACK_ROAD_RING_AHEAD : TRACK_ROAD_RIGHT_RING_AHEAD; // 前方已看到岛心。
} // 完成路况编号映射。

static track_path_source_t ring_path_source(track_ring_cue_t cue) // 记录环岛转向目标来自哪类边线。
{ // 入环、沿环和出环使用相同的路径编号。
    if (cue == TRACK_RING_ENTRY) return TRACK_PATH_ENTRY; // 入环时使用近处开口。
    if (cue == TRACK_RING_INNER) return TRACK_PATH_RING_ARC; // 沿环时使用圆弧。
    if (cue == TRACK_RING_EXIT) return TRACK_PATH_RING_EXIT; // 出环时沿可见出口引导。
    if (cue == TRACK_RING_CLEAR) return TRACK_PATH_NORMAL; // 边线恢复后采用普通中线。
    return TRACK_PATH_NONE; // 进场观察只限速，不产生专用目标。
} // 完成路径来源映射。

static void follow_ring_approach(track_result_t *result, track_ring_side_t side) // 沿外侧连续直边跟踪主路中线，进场和出环冷却期共用防缺口拉偏。
{ // 在当前帧有近处双边或外侧直边时更新中线。
    const int on_right = side == TRACK_RING_RIGHT; // 按开口的对侧选择单边跟踪依据。
    const int right_limit = TRACK_WIDTH - 1 - RING_APPROACH_EDGE_MARGIN; // 排除右端贴屏的伪边线。
    int i, pair_rows = 0, width_sum = 0, center_sum = 0; // 统计真实双边的宽度和两倍中点。
    int outer_rows = 0, outer_sum = 0; // 单边缺失时统计远离开口的边线。
    int center_x; // 用原图横坐标保存进场目标。
    result->steering_bend = 0; // 已见岛心但尚未切入时取消普通弯道加力。
    for (i = 0; i < result->row_count && result->rows[i].y >= RING_APPROACH_NEAR_Y; ++i) // 只看靠近车头的扫描行。
    { // 暂存当前行的实测边界证据。
        const track_row_t *row = &result->rows[i]; // 从原图方向读取已提取的扫描行。
        const int left_ok = row->left >= RING_APPROACH_EDGE_MARGIN && row->left <= right_limit; // 左边线须离开画面两端。
        const int right_ok = row->right >= RING_APPROACH_EDGE_MARGIN && row->right <= right_limit; // 右边线使用相同的有效范围。
        if (row->edges == 2 && left_ok && right_ok) // 双边均真实可见时直接估计主路中点。
        { // 根据本帧近处双边更新中线和宽度。
            ++pair_rows; // 累计真实双边行数。
            width_sum += row->right - row->left; // 记录当前行检测到的路宽。
            center_sum += row->left + row->right; // 保留半像素精度到最后计算。
        } // 完成双边测量。
        if (on_right ? left_ok : right_ok) // 开口侧边线出画时仍保留另一侧。
        { // 只累计远离环岛开口的实测边线。
            ++outer_rows; // 记录该侧可用边线的行数。
            outer_sum += on_right ? row->left : row->right; // 左右环互换取边方向。
        } // 完成单侧测量。
    } // 完成车头区域扫描。
    if (pair_rows >= RING_APPROACH_MIN_ROWS) // 近处有足够的双边实测行。
    { // 仅在首次未外扩时锁定主路基准宽度，防止过口前圆角把中线向缺口拉偏。
        const int measured_width = (width_sum + pair_rows / 2) / pair_rows; // 计算本帧近处平均路宽。
        if (ring_approach_width <= 0) // 首次在进场直道看到完整双边时缓存基准路宽。
        {
            ring_approach_width = measured_width < RING_APPROACH_MIN_WIDTH ? RING_APPROACH_MIN_WIDTH :
                    (measured_width > RING_APPROACH_MAX_WIDTH ? RING_APPROACH_MAX_WIDTH : measured_width);
        }
        if (measured_width <= ring_approach_width + RING_APPROACH_FLARE_MARGIN) // 未发生缺口外扩时采用双边中点。
            center_x = (center_sum + pair_rows) / (2 * pair_rows); // 用双边中点的平均值得到进场目标。
        else // 缺口侧边线开始外扩时改由对侧连续外直边推算主路中心。
        {
            center_x = (outer_sum + outer_rows / 2) / outer_rows; // 以对侧直边为基准。
            center_x += on_right ? ring_approach_width / 2 : -ring_approach_width / 2; // 退回未外扩的主路中点。
        }
    } // 完成当前帧双边定位。
    else if (outer_rows >= RING_APPROACH_MIN_ROWS) // 双边不足时使用对侧外直边和主路宽度恢复中线。
    { // 用对侧边线向路内移动半个路宽，首帧未标定时用默认透视近宽兜底。
        const int width = ring_approach_width > 0 ? ring_approach_width : RING_APPROACH_DEFAULT_WIDTH;
        center_x = (outer_sum + outer_rows / 2) / outer_rows; // 以当前帧实测的对侧边线为基准。
        center_x += on_right ? width / 2 : -width / 2; // 从实际边线退回主路中点。
    } // 完成根据单边恢复中线。
    else return; // 近处证据不足时沿用当前帧的普通位置纠偏。
    result->error = center_x - TRACK_WIDTH / 2; // 把进场目标换算为原图方向的误差。
    result->target_valid = 1; // 近处双边或外直边有效时恢复目标，避免进场过第一缺口单帧丢线误停。
    log_target_source = TRACK_PATH_RING_APPROACH; // 在运行日志中区分近处引导和专用入口引导。
} // 完成左右通用的进场路径选择。

static int update_ring(track_result_t *result, uint64 frame_ticks, uint64 frame_interval) // 用右环原有流程驱动两个方向。
{ // 返回本帧是否已由环岛接管。
    const int normal = result->target_valid && result->cross == TRACK_CROSS_NONE && result->road_now != TRACK_ROAD_WIDE; // 普通备用目标需要当前帧的可信边线。
    const int inner_normal = result->target_valid && result->road_now != TRACK_ROAD_WIDE; // 环内已屏蔽十字逻辑，不再因十字误报丢弃普通车道。
    const track_ring_observation_t *obs; // 保存本环方向的观测，进场和出环共用。
    track_ring_cue_t cue; // 读取选定方向的单帧观测。
    int error; // 保存本帧选用的原图方向偏差。
    int step; // 保存采用新路径时的单帧变化量。
    int use_previous_exit = 0; // 短时沿用旧出口方向时保留原来的丢线计时。
    track_path_source_t source = TRACK_PATH_NONE; // 默认没有可用的环岛路径。
    if (frame_interval >= (uint64)ticks_per_ms * FRAME_TIMEOUT_MS) reset_ring(); // 图像间隔过大时重新寻找岛心。
    if (!ring_driving()) // 在接管前仍以普通循迹和十字为主。
    { // 方向只由最初的完整岛心证据建立。
        if (result->cross == TRACK_CROSS_ENTRY || result->cross == TRACK_CROSS_PASSAGE) // 当前帧已经给出可通行的十字证据。
        { // 未接管的环岛候选交回已有十字逻辑。
            reset_ring(); // 清除仍在确认的环岛。
            return 0; // 本帧没有接管转向。
        } // 完成十字和环岛候选的仲裁。
        if (ring_phase == TRACK_RING_APPROACH && frame_ticks - ring_since >= (uint64)ticks_per_ms * RING_APPROACH_MS) reset_ring(); // 进场证据过期时重新确认。
        if (ring_side == TRACK_RING_NO_SIDE) // 尚未从完整岛心选定方向。
        { // 只在一侧判据成立时确定方向。
            if (frame_ticks < ring_cooldown_until) return 0; // 出环冷却期内忽略旁侧缺口，防止二次入环。
            const int left_ahead = result->ring[TRACK_RING_LEFT].cue == TRACK_RING_AHEAD; // 左方向完整岛心。
            const int right_ahead = result->ring[TRACK_RING_RIGHT].cue == TRACK_RING_AHEAD; // 右方向完整岛心。
            if (left_ahead == right_ahead) return 0; // 两侧都不成立或两侧同时成立时维持普通循迹。
            result->road_ahead = left_ahead ? TRACK_ROAD_RING_AHEAD : TRACK_ROAD_RIGHT_RING_AHEAD; // 单侧候选先预告并限速。
            if (!track_drive_is_running()) return 0; // 停车预览不累计通行证据。
            ring_side = left_ahead ? TRACK_RING_LEFT : TRACK_RING_RIGHT; // 只在行驶时保存本趟候选方向。
        } // 完成方向选择。
    } // 完成接管前的候选处理。

    obs = &result->ring[ring_side]; // 确定方向后读取相应的环岛观测。
    cue = obs->cue; // 两个方向从同一种视觉结果读取阶段。
    error = obs->error; // 视觉层已按原图坐标给出左右符号。
    log_ring_raw = ring_log_code(cue); // 记录本帧原始几何证据。
    log_path_raw = ring_path_source(cue); // 记录候选路径来源。
    log_ring_error = error; // 保存未限幅的目标偏差。
    if (!ring_driving()) // 看见岛心和真正切入之间先沿主路行驶。
    { // 进场阶段只负责限速和累积证据，并必须先直行越过第一缺口（出环口）。
        if (cue == TRACK_RING_AHEAD || ring_phase == TRACK_RING_APPROACH) result->road_ahead = ring_road(TRACK_RING_AHEAD); // 显示当前方向的进场预告。
        if (ring_phase == TRACK_RING_NONE) // 先确认至少一帧完整岛心。
        { // 完整岛心之后，接近画面也可以成为下一条证据。
            if (cue == TRACK_RING_AHEAD || (cue == TRACK_RING_APPROACH && ring_frames != 0U)) // 仅累计同一个方向的观测。
            { // 两个有效观测后等待靠近的入口。
                ring_arm_gap = 0U; // 本帧有效，允许后续一次闪断。
                if (++ring_frames >= RING_AHEAD_CONFIRM_FRAMES) // 确认已接近环岛（高速下 1 帧即进进场降速与两阶段门控）。
                { // 接下来先跟踪第一缺口与岛心闭合，再响应第二缺口（真入环口）。
                    ring_phase = TRACK_RING_APPROACH; // 普通中线继续控制进场。
                    ring_frames = 0U; // 清除岛心帧数。
                    ring_approach_stage = 0U; // 从等待第一缺口到达车头开始。
                    ring_stage_frames = 0U; // 清空子阶段帧计数。
                    ring_stage_since = 0U; // 尚未到达岛心闭合阶段。
                    ring_clear_since = 0U; // 清空普通直道连续计时起点。
                    ring_clear_timing = 0U; // 清除普通直道连续计时标记。
                    ring_since = frame_ticks; // 保存最近确认的进场时刻。
                } // 完成进场确认。
            } // 完成本帧岛心观测。
            else if (ring_frames != 0U && !ring_arm_gap) ring_arm_gap = 1U; // 允许中间漏识别一帧。
            else reset_ring(); // 再次缺少证据时重新选择方向。
            return 0; // 尚未接管常规转向。
        } // 完成远处岛心判断。
        if (ring_phase == TRACK_RING_APPROACH &&
                (cue == TRACK_RING_NONE || (cue == TRACK_RING_CLEAR && ring_approach_stage == 0U))) // 连续无环岛特征，或尚未过第一缺口时连续普通直道，均开始超时清零；已进入岛心闭合段(stage>=1)后的 CLEAR 是正常岛心直墙，不清零。
        { // 连续直道说明先前的环岛进场候选已经过期。
            if (!ring_clear_timing) // 当前普通直道段刚开始。
            { // 保存连续直道计时起点。
                ring_clear_since = frame_ticks; // 从本帧开始累计直道持续时间。
                ring_clear_timing = 1U; // 标记直道连续计时已经启动。
            } // 完成直道计时启动。
            else if (frame_ticks - ring_clear_since >= (uint64)ticks_per_ms * RING_APPROACH_CLEAR_RESET_MS) // 普通直道持续足够久时放弃旧环岛状态。
            { // 避免数秒前的进场阶段残留到后续缺口。
                reset_ring(); // 清除方向、进场阶段和所有确认计时。
                return 0; // 本帧恢复普通循迹并等待新的完整环岛证据。
            } // 完成过期环岛候选清理。
        } // 完成普通直道候选计时。
        else if (ring_phase == TRACK_RING_APPROACH) // 当前画面已离开连续普通直道候选。
        { // 清除直道计时，以便下一段直道重新计时。
            ring_clear_since = 0U; // 清除上一次普通直道起点。
            ring_clear_timing = 0U; // 重新等待连续普通直道候选。
        } // 完成普通直道计时复位。
        if (cue == TRACK_RING_AHEAD || cue == TRACK_RING_APPROACH || cue == TRACK_RING_ENTRY) ring_since = frame_ticks; // 只有环岛进场几何证据才刷新候选有效期。
        if (cue == TRACK_RING_AHEAD && ring_approach_stage != 0U) // 仍能看到远处岛心说明尚未到达第一缺口，清零前面弯道误推进的阶段。
        {
            ring_approach_stage = 0U;
            ring_stage_frames = 0U;
            ring_stage_since = 0U;
            ring_frames = 0U;
        }
        if (ring_approach_stage == 2U && frame_ticks - ring_stage_since >= (uint64)ticks_per_ms * RING_STAGE2_VALID_MS) // 岛心闭合后过久未见入口时放弃本趟候选。
        { // 不允许旧的 stage 2 在很久以后放行另一处开口。
            reset_ring(); // 清除过期的岛心闭合和入口确认状态。
            return 0; // 本帧交回普通循迹并重新等待完整环岛证据。
        } // 完成 stage 2 有效期检查。
        if (ring_approach_stage == 0U) // 阶段0：只等待第一缺口到达车头，不用入口候选绕过进场门控。
        { // 第一缺口铺满中近段时可能提前满足 ENTRY 几何，此处拦截并转为记录越口。
            ring_frames = 0U; // stage 0 不允许入口 cue 绕过第一缺口和岛心闭合门控。
            if (obs->near_open < RING_FIRST_OPEN_MIN_ROWS) ring_stage_frames = 0U; // 第一缺口尚未到达车头时清空确认帧数。
            else if (++ring_stage_frames >= RING_FIRST_OPEN_FRAMES) // 小环或高速时缺口窗口很短，一帧即视为到达。
            { // 确认第一缺口已经到达车头。
                ring_approach_stage = 1U; // 转入直行越过第一缺口阶段。
                ring_stage_frames = 0U; // 清空等待岛心闭合的计数。
            } // 完成第一缺口判断。
            if (ring_approach_stage < 2U) return 0; // 尚未解锁入口确认。
        } // 完成阶段0。
        if (ring_approach_stage == 1U) // 阶段1：车头正在直行越过第一缺口。
        { // 等待岛心外墙在车头附近重新形成双边闭合（图3）；小半径右环这段直墙很短。
            if (obs->near_pairs < RING_ISLAND_CLOSE_MIN_ROWS || obs->near_open > RING_ISLAND_CLOSE_MAX_OPEN) ring_stage_frames = 0U;
            else if (++ring_stage_frames >= RING_ISLAND_CLOSE_FRAMES) // 闭合窗口可能只有一两帧，放宽到一帧即解锁。
            {
                ring_approach_stage = 2U; // 已到达岛心闭合段，正式解锁第二缺口（真入环口）。
                ring_stage_frames = 0U; // 清空第一缺口闭合确认计数。
                ring_frames = 0U; // 清空入口确认计数。
                ring_stage_since = frame_ticks; // 从确认岛心闭合时刻开始计算真入口有效期。
            }
            if (ring_approach_stage < 2U) return 0; // 尚未越过第一缺口。
        } // 完成阶段1。
        if (cue != TRACK_RING_ENTRY) ring_frames = 0U; // 开口不连续时重新累计。
        else if (++ring_frames >= RING_CONFIRM_FRAMES) // 阶段2下连续看到第二缺口延伸到车头后接管差速。
        { // 从原来的普通目标过渡到入口目标。
            ring_phase = TRACK_RING_ENTRY; // 启动当前方向的入环引导。
            ring_frames = 0U; // 接下来等待连续圆弧。
            ring_since = frame_ticks; // 从确认入口起计通行时间。
            ring_last_error = normal ? result->error : track_drive_filtered_error(); // 继承之前可用的中线。
            if (ring_side == TRACK_RING_LEFT && ring_last_error > -RING_LEFT_ENTRY_START_ERROR_PIXELS) ring_last_error = -RING_LEFT_ENTRY_START_ERROR_PIXELS; // 左环半径较大，起转给足更大初始偏置。
            else if (ring_side == TRACK_RING_RIGHT && ring_last_error < RING_ENTRY_START_ERROR_PIXELS) ring_last_error = RING_ENTRY_START_ERROR_PIXELS; // 右环同理保证至少具备初始偏置。
        } // 完成入口切换。
        if (!ring_driving()) return 0; // 未确认入口时沿用普通控制。
    } // 完成环岛接管前的确认。

    if (ring_phase == TRACK_RING_ENTRY) // 入环后确认车头已经接上圆弧或环内清晰通道。
    { // 前 500 ms 强制保持高强度入环转向，避免中途丢线索停机或过早切回柔和沿环。
        const int entry_min_pulses = ring_side == TRACK_RING_LEFT ? RING_LEFT_ENTRY_INNER_MIN_PULSES : RING_ENTRY_INNER_MIN_PULSES; // 左环半径更大，多拐一些再切沿环。
        const int aligned_normal = ring_side == TRACK_RING_LEFT ? -result->error : result->error; // 把普通循迹偏差换算到朝向本环的符号。
        const int forcing_entry = frame_ticks - ring_since < (uint64)ticks_per_ms * RING_ENTRY_FORCE_MS; // 是否仍在强制入环转向窗口内。
        const int clear_inner = !forcing_entry && (cue == TRACK_RING_CLEAR || cue == TRACK_RING_EXIT || cue == TRACK_RING_NONE) && inner_normal &&
                ring_turn_pulses >= entry_min_pulses &&
                aligned_normal >= RING_ENTRY_CLEAR_MIN_ERROR; // 强制窗口结束后，转角已够且普通中线未明显反向（含居中或微过转）即交接给 INNER。
        if (forcing_entry)
        { // 强制入环窗口内持续给满额同向目标，确保车头真正拐进环道。
            ring_frames = 0U;
            source = TRACK_PATH_ENTRY;
            error = (ring_side == TRACK_RING_LEFT ? -1 : 1) * RING_ENTRY_FORCE_ERROR_PIXELS;
        }
        else
        {
            const int handover_timeout = ring_turn_pulses >= entry_min_pulses &&
                    frame_ticks - ring_since >= (uint64)ticks_per_ms * (RING_ENTRY_FORCE_MS + RING_ENTRY_HANDOVER_MS); // 强转结束后迟迟等不到交接证据，但转角已经足够。
            if (handover_timeout) // 不再挂在 HOLD 上耗到 RING LOST。
            { // 直接进入沿环，由环内普通中线或圆弧接管。
                ring_phase = TRACK_RING_INNER;
                ring_frames = 0U;
            }
            else if ((cue != TRACK_RING_INNER && !clear_inner) || ring_turn_pulses < entry_min_pulses) ring_frames = 0U; // 须已转入足够角度且连续两帧看到环内证据才切入沿环。
            else if (++ring_frames >= RING_CONFIRM_FRAMES) // 圆弧或清晰环内双边通道连续可见时进入沿环阶段。
            { // 沿环后才检查出口。
                ring_phase = TRACK_RING_INNER; // 正式进入环内。
                ring_frames = 0U; // 重新统计出口证据。
            } // 完成沿环切换。
            if (cue == TRACK_RING_ENTRY || cue == TRACK_RING_INNER) source = ring_path_source(cue); // 选用当前的开口或圆弧目标。
            else if (clear_inner) // 已转入清晰环内双边道时，交给下方步长限幅平滑过渡，避免被入口大偏差锁死在 HOLD。
            { // 直接采用普通循迹中线作为环内过渡目标。
                source = TRACK_PATH_NORMAL; // 记录实际采用的路径来源。
                error = result->error; // 读取普通循迹偏差。
            } // 完成入口至清晰环内通道交接。
        }
    } // 完成入口至环内处理。
    else if (ring_phase == TRACK_RING_INNER) // 沿环时同时核对出口和累计转向。
    { // 转向门槛只决定是否允许接受出口。
        const int exit_seen = cue == TRACK_RING_EXIT ||
                (ring_turn_confirmed && !inner_normal && result->wide_rows >= 6); // 达到转向门槛后，若撞上出口宽白带导致普通中线失效也视为到达出口。
        const uint32 exit_delay_ms = ring_side == TRACK_RING_LEFT ? RING_LEFT_EXIT_DELAY_MS : 0U; // 左环识别到出口后先按原状态往前走一段再拐弯。
        if (!ring_exit_delay_active)
        {
            if (!exit_seen || !ring_turn_confirmed) ring_frames = 0U; // 缺少出口或转向证据时继续沿环。
            else if (++ring_frames >= RING_CONFIRM_FRAMES) // 连续两帧看到同侧出口。
            {
                ring_exit_delay_active = 1U;
                ring_exit_delay_since = frame_ticks;
                ring_frames = 0U;
            }
        }
        if (ring_exit_delay_active && frame_ticks - ring_exit_delay_since >= (uint64)ticks_per_ms * exit_delay_ms) // 延迟结束（右环立即、左环前走 180 ms 后）正式切入出环引导。
        { // 转向目标切到出口开口。
            ring_phase = TRACK_RING_EXIT; // 进入出环引导。
            ring_exit_delay_active = 0U; // 清除延迟标记。
            ring_frames = 0U; // 之后重新统计普通边线恢复帧。
            ring_exit_cue_ticks = frame_ticks; // 记录确认出口的画面时刻。
            source = TRACK_PATH_RING_EXIT; // 从本帧开始采用出口目标。
            error = ring_side == TRACK_RING_LEFT ? -RING_LEFT_EXIT_ERROR_PIXELS : RING_EXIT_ERROR_PIXELS; // 左右环分别给出合适的出环偏置。
        } // 完成沿环至出口切换。
        else if (ring_exit_delay_active) // 左环出口延迟窗口内直接直行向外切入主直道，不再继续左转贴着内蓝岛绕圈。
        {
            source = TRACK_PATH_RING_ARC;
            error = 0;
        }
        if (source == TRACK_PATH_NONE && cue == TRACK_RING_INNER) // 圆弧兜底仅在出口还未接管时使用。
        { // 环内优先跟随普通中线居中行驶，避免弦中点偏大反复把车拉压到内环；普通中线失效时再用圆弧兜底。
            ring_exit_waiting = 0U;
            if (inner_normal) { source = TRACK_PATH_NORMAL; error = result->error; }
            else source = TRACK_PATH_RING_ARC;
        }
        else if (cue == TRACK_RING_EXIT && !ring_turn_confirmed) // 看见出口但累计转向仍不足。
        { // 按原右环策略，短时维持已有圆弧目标。
            if (!ring_exit_waiting) { ring_exit_waiting = 1U; ring_exit_wait_since = frame_ticks; } // 首次看见出口时记录起点。
            if (frame_ticks - ring_exit_wait_since < (uint64)ticks_per_ms * RING_EXIT_WAIT_MS) // 等待时限对两个方向相同。
            { // 在等待窗口内保持朝向本环的沿环转向，避免锁死在接近零或反向的偏差上。
                const int aligned_last = ring_side == TRACK_RING_LEFT ? -ring_last_error : ring_last_error;
                source = TRACK_PATH_RING_ARC; // 保留沿环控制。
                error = aligned_last >= 15 ? ring_last_error : (ring_side == TRACK_RING_LEFT ? -15 : 15); // 确保等待期间仍持续向环内转。
            } // 完成等待窗口内的目标选择。
            else ring_exit_wait_expired = 1U; // 超时后进入缺线限时并记录转向不足。
        } // 完成出口等待判断。
    } // 完成沿环控制。
    else // 已经进入出环阶段，等待新通道与车头接上。
    { // 先维持出口引导，普通循迹需要连续的实测边线才能接管。
        const int exit_visible = result->threshold >= 0 && (cue == TRACK_RING_EXIT || (!inner_normal && result->wide_rows >= 6)); // 专用出口横带消失且普通中线已恢复后，不再被 wide_rows 反复拉回出环死转。
        const int exit_recovered = inner_normal && (cue == TRACK_RING_CLEAR || cue == TRACK_RING_NONE); // 普通中线有效且专用出口标记消失后，允许开始恢复（忽略出环口偶发十字误报）。
        if (exit_visible || !exit_recovered) ring_frames = 0U; // 白带仍在或恢复证据消失时中断连续计数。
        else // 核对新出现的普通中线是否稳定。
        { // 候选跳变过大时从当前帧重新累计。
            const int recovery_step = result->error - ring_exit_recovery_error; // 比较相邻恢复候选的原始偏差。
            if (ring_frames != 0U && (recovery_step > RING_MAX_ERROR_STEP || recovery_step < -RING_MAX_ERROR_STEP)) ring_frames = 0U; // 连续性断开后重新确认。
            ring_exit_recovery_error = result->error; // 保存当前候选供下一帧比较。
            if (ring_frames < RING_CLEAR_FRAMES) ++ring_frames; // 累计连续可信的恢复帧。
        } // 完成边线确认。
        if (exit_visible) ring_exit_cue_ticks = frame_ticks; // 只有看到出口证据才重开引导窗口。
        use_previous_exit = !exit_visible&& !exit_recovered && result->threshold >= 0 && // 有新画面时才允许短时沿用出口引导。
                frame_ticks - ring_exit_cue_ticks < (uint64)ticks_per_ms * RING_EXIT_GUIDE_MS; // 白带消失后保持出环方向到窗口结束。
        if (exit_visible || use_previous_exit) // 出口仍可见或刚消失，继续执行出环目标。
        { // 公用偏差按环岛方向取正负号。
            source = TRACK_PATH_RING_EXIT; // 日志仍记录由出口引导。
            error = ring_side == TRACK_RING_LEFT ? -RING_LEFT_EXIT_ERROR_PIXELS : RING_EXIT_ERROR_PIXELS; // 保持朝出口转向（左环偏置略大）。
        } // 完成出口引导。
        else if (exit_recovered) // 引导结束后第一帧有效普通中线就开始平滑回正。
        { // 采用普通中线并沿用原有偏差限幅完成交接。
            source = TRACK_PATH_NORMAL; // 日志记录开始采用普通中线。
            error = result->error; // 允许按真实主路方向回正。
        } // 完成接回普通循迹的目标选择。
    } // 完成出环阶段处理。

    if (source == TRACK_PATH_NONE && cue != TRACK_RING_EXIT && // 专用边线未接管时仅在环内允许切回普通中线，ENTRY 期间禁止中途退回直道。
            ring_phase == TRACK_RING_INNER && inner_normal) // 环内居中行驶时忽略 AHEAD/ENTRY/十字 误报，直接用普通中线接续。
    { // 入环初期（<180脉冲）防止直道单边估算把车反向拉回直道。
        const int aligned_normal = ring_side == TRACK_RING_LEFT ? -result->error : result->error;
        source = TRACK_PATH_NORMAL; // 记录当前实际使用的路径。
        error = (ring_turn_pulses < 280 && aligned_normal < 14) ? (ring_side == TRACK_RING_LEFT ? -14 : 14) : result->error; // 入环前段(<280脉冲)保持同向偏置，彻底越过入口宽区，防止大半径左环被直道反拉回直道。
    } // 完成普通目标接续。
    if (source == TRACK_PATH_NONE) // 本帧没有通过检查的路径。
    { // 沿用上一帧后及时回到控车轮询。
        result->target_valid = result->threshold >= 0 && frame_ticks - ring_last_good_ticks < (uint64)ticks_per_ms * RING_HOLD_MS; // 只有对比度正常且尚未超时才保持方向。
        if (ring_phase == TRACK_RING_ENTRY) // 入环强转结束后缺线保持时，不再一直满打 ±54 撞岛心。
        { // 每帧向温和同向偏置靠拢。
            const int hold_error = ring_side == TRACK_RING_LEFT ? -RING_ENTRY_HOLD_ERROR_PIXELS : RING_ENTRY_HOLD_ERROR_PIXELS;
            if (ring_last_error > hold_error + RING_ENTRY_HOLD_DECAY_PIXELS) ring_last_error -= RING_ENTRY_HOLD_DECAY_PIXELS;
            else if (ring_last_error < hold_error - RING_ENTRY_HOLD_DECAY_PIXELS) ring_last_error += RING_ENTRY_HOLD_DECAY_PIXELS;
            else ring_last_error = hold_error;
        }
        result->error = ring_phase == TRACK_RING_EXIT ? 0 : ring_last_error; // 出环丢线时改直行过渡，不再继续死转过头。
        result->steering_bend = 0; // 清除缺线时的弯道加力。
        result->road_now = ring_side == TRACK_RING_LEFT ? TRACK_ROAD_RING_HOLD : TRACK_ROAD_RIGHT_RING_HOLD; // 根据当前方向显示保持状态。
        return 1; // 本帧继续由环岛控制。
    } // 完成短时缺线保护。

    step = error - ring_last_error; // 计算目标偏差的单帧变化。
    if (step > RING_MAX_ERROR_STEP) step = RING_MAX_ERROR_STEP; // 限制向右变化。
    if (step < -RING_MAX_ERROR_STEP) step = -RING_MAX_ERROR_STEP; // 限制向左变化。
    ring_last_error += step; // 平滑接上已选路径。
    if (!use_previous_exit) ring_last_good_ticks = frame_ticks; // 短时沿用出口目标不能刷新丢线计时。
    result->error = ring_last_error; // 把限幅目标交给差速。
    result->target_valid = 1; // 当前仍有转向目标。
    log_target_source = source; // 记录最终采用的路径。
    if (ring_phase == TRACK_RING_EXIT && source == TRACK_PATH_NORMAL && ring_frames >= RING_CLEAR_FRAMES && ring_last_error == error) // 连续三帧确认且目标已平滑接上后才结束出环。
    { // 恢复当前帧原有路况判断。
        ring_cooldown_until = frame_ticks + (uint64)ticks_per_ms * (ring_side == TRACK_RING_LEFT ? RING_LEFT_COOLDOWN_MS : RING_RIGHT_COOLDOWN_MS); // 左右环各自使用独立的出环冷却时间。
        ring_exit_slow_until = frame_ticks + (uint64)ticks_per_ms * (ring_side == TRACK_RING_LEFT ? RING_LEFT_EXIT_SLOW_MS : RING_EXIT_SLOW_MS); // 左右环按各自出环直道长度设置稳速越口时间。
        ring_cooldown_wide_until = 0U; // 等待本趟出环后真正遇到同侧宽口时再启动直行越口窗口。
        ring_cooldown_side = ring_side; // 记录刚出环方向。
        reset_ring(); // 结束本趟环岛。
        return 1; // 本帧完成交接。
    } // 完成出环恢复。
    if (source != TRACK_PATH_NORMAL || ring_phase == TRACK_RING_INNER) result->steering_bend = 0; // 环内不叠加普通弯道额外加力，避免偶发大曲率把车拽向内环。
    result->road_now = ring_road(ring_phase); // 显示当前方向和已确认的阶段。
    return 1; // 环岛仍接管当前帧。
} // 完成共用环岛控制。

void track_drive_accept_frame(track_result_t *result, // 在交给差速控制前应用已确认的特殊赛道目标。
        uint64 frame_ticks) // 接收主循环记录的取帧时间。
{
    const uint64 frame_interval = frame_ticks - last_frame_ticks; // 用相邻两张已复制帧的时间戳计算实际间隔。
    const track_path_source_t previous_target_source = log_target_source; // 记住上一帧采用的路径来源。
    float raw_error; // 保存普通循迹或十字补线给出的偏差。
    log_ring_raw = 0U; // 没有选定环岛候选时记录零。
    log_path_raw = TRACK_PATH_NONE; // 等待视觉环岛分支报告路径。
    log_ring_error = 0; // 还未采用环岛目标时清空日志偏差。
    log_cross_raw = result->cross; // 保存控制修改前的十字证据。
    log_normal_ok = (uint8)(result->target_valid && result->cross == TRACK_CROSS_NONE && result->road_now != TRACK_ROAD_WIDE); // 与 update_ring 中 normal 判定一致，在环岛改写前记录。
    log_inner_normal_ok = (uint8)(result->target_valid && result->road_now != TRACK_ROAD_WIDE); // 与 update_ring 中 inner_normal 判定一致。
    log_normal_error = result->target_valid ? result->error : 0; // 普通循迹原始偏差，环岛/十字接管前的值。
    log_target_source = TRACK_PATH_NONE; // 由最终采用的控制分支更新。
    ring_exit_wait_expired = 0U; // 每帧更新等待超时状态。
    if (!cross_active && update_ring(result, frame_ticks, frame_interval)) cross_entry_frames = 0U; // 已接管的环岛先走完本趟，清除未确认十字。
    else if (cross_active || frame_ticks >= ring_cooldown_until) update_cross(result, frame_ticks, frame_interval); // 出环冷却期内禁止十字逻辑误接管。
    else reset_cross(); // 冷却期内清掉十字候选，避免出口宽区把车重新拽向右侧。
    if (result->threshold >= 0 && !cross_active && ring_side == TRACK_RING_NO_SIDE &&
            frame_ticks < ring_cooldown_until) // 出环冷却期内越口保护（左右环完全分开控制）。
    {
        const uint32 wide_hold_ms = (ring_cooldown_side == TRACK_RING_LEFT) ?
                RING_LEFT_COOLDOWN_WIDE_HOLD_MS : RING_RIGHT_COOLDOWN_WIDE_HOLD_MS;
        if (result->road_now == TRACK_ROAD_WIDE || result->cross != TRACK_CROSS_NONE)
        {
            ring_cooldown_wide_until = frame_ticks + (uint64)ticks_per_ms * wide_hold_ms;
            if (ring_cooldown_wide_until > ring_exit_slow_until)
                ring_exit_slow_until = ring_cooldown_wide_until; // 宽口晚于稳速期结束时同步顺延爬坡起点，消除出宽口瞬间的速度阶跃猛冲。
        }
        if (frame_ticks < ring_cooldown_wide_until)
        {
            if (!result->target_valid) // 全宽白带真正丢线时兜底直行避免误停。
            {
                result->error = 0;
                result->steering_bend = 0;
                result->target_valid = 1;
            }
            else if (ring_cooldown_side == TRACK_RING_LEFT) // 左环保持原策略：过宽口及其后 400 ms 内禁左转（E<0 清零）。
            {
                if (result->error < 0)
                {
                    result->error = 0;
                    result->steering_bend = 0;
                }
            }
            else if (ring_cooldown_side == TRACK_RING_RIGHT) // 右环独立策略：宽口期严禁右转（E>0 清零）并限制左偏不超 -6 px，出宽口 40 ms 后立刻放开回正。
            {
                if (result->error > 0) result->error = 0;
                else if (result->error < -RING_RIGHT_COOLDOWN_WIDE_MAX_ERROR) result->error = -RING_RIGHT_COOLDOWN_WIDE_MAX_ERROR;
                result->steering_bend = 0;
            }
        }
        else if (result->target_valid) // 冷却期内离开宽口后，允许温和回正，但限制向刚出环一侧的大幅度转向，防止被环口拉回二次进岛。
        {
            if (ring_cooldown_side == TRACK_RING_RIGHT && result->error > RING_RIGHT_COOLDOWN_REENTRY_MAX_ERROR)
            {
                result->error = RING_RIGHT_COOLDOWN_REENTRY_MAX_ERROR;
                result->steering_bend = 0;
            }
            else if (ring_cooldown_side == TRACK_RING_LEFT && result->error < -RING_LEFT_COOLDOWN_REENTRY_MAX_ERROR)
            {
                result->error = -RING_LEFT_COOLDOWN_REENTRY_MAX_ERROR;
                result->steering_bend = 0;
            }
        }
    }
    if (result->threshold >= 0 && !cross_active && ring_side != TRACK_RING_NO_SIDE && !ring_driving()) follow_ring_approach(result, ring_side); // 进场过口时只要图像有效就尝试用近处外直边保底。
    if (!result->target_valid && result->threshold >= 0 && !cross_active && !ring_driving() &&
            track_drive_is_running()) // 普通循迹短暂丢线时保留短暂续行窗口，避免反光或板缝单帧误停。
    { // 弯道大偏差给较长续转，直道小偏差仅给短暂防抖窗口，真冲出赛道仍快速停机。
        const int last_err = track_drive_filtered_error();
        const uint32 hold_ms = (last_err >= CURVE_HOLD_MIN_ERROR || last_err <= -CURVE_HOLD_MIN_ERROR) ?
                CURVE_HOLD_MS : STRAIGHT_HOLD_MS;
        if (!curve_hold_active)
        {
            curve_hold_active = 1U;
            curve_hold_since = frame_ticks;
        }
        if (frame_ticks - curve_hold_since < (uint64)ticks_per_ms * hold_ms)
        { // 限时沿用丢线前的转向方向。
            result->error = last_err;
            result->steering_bend = 0;
            result->target_valid = 1;
            log_target_source = TRACK_PATH_HOLD;
        }
        else curve_hold_active = 0U; // 超过时限后交回停机判断。
    }
    else curve_hold_active = 0U;
    if (!result->target_valid) log_target_source = TRACK_PATH_NONE; // 无有效目标时清除来源。
    else if (result->road_now == TRACK_ROAD_RING_HOLD || result->road_now == TRACK_ROAD_RIGHT_RING_HOLD || result->road_now == TRACK_ROAD_CROSS_HOLD) log_target_source = TRACK_PATH_HOLD; // 两个方向都记录为使用旧目标。
    else if (log_target_source == TRACK_PATH_NONE) log_target_source = // 环岛未指定目标时记录十字或普通循迹。
            (result->road_now == TRACK_ROAD_CROSS || result->road_ahead == TRACK_ROAD_CROSS) ? TRACK_PATH_CROSS : TRACK_PATH_NORMAL; // 保留非环岛日志含义。
    raw_error = result->target_valid ? (float)result->error : 0.0f; // 无有效目标时清零。
    if (result->target_valid && target_valid && frame_interval < (uint64)ticks_per_ms * FRAME_TIMEOUT_MS) // 只在连续有效帧之间平滑。
    { // 用真实帧间隔计算滤波系数。
        const float interval_ticks = (float)frame_interval; // 将节拍转换为浮点数参与比例计算。
        const uint32 filter_ms = result->road_now == TRACK_ROAD_S_BEND ? S_BEND_FILTER_MS : TRACK_ERROR_FILTER_MS; // 以整数毫秒保存选中的滤波时间常数。
        const float alpha = interval_ticks / (interval_ticks + (float)ticks_per_ms * (float)filter_ms); // 计算滤波系数时显式转换为浮点数。
        filtered_track_error += alpha * (raw_error - filtered_track_error); // 将滤波偏差向本帧原始偏差移动一部分。
    } // 结束连续帧滤波。
    else // 首帧、丢线或帧间隔超时后重新初始化。
    { // 旧画面不能作为连续路况证据。
        filtered_track_error = raw_error; // 用当前帧的偏差重新初始化。
        road_candidate = TRACK_ROAD_UNKNOWN; // 清除旧的路段候选。
        road_candidate_frames = 0U; // 重新累计有效画面。
        curve_speed_active = 0U; // 清除断帧前的弯道状态，恢复后重新确认。
        road_ahead_clear = 0U; // 清除断帧前的前方证据。
    } // 结束连续性重置。
    if (log_target_source == TRACK_PATH_RING_APPROACH && previous_target_source != TRACK_PATH_RING_APPROACH) filtered_track_error = raw_error; // 第一次采用近处目标时立即清除开口拉偏的旧误差。
    if (result->target_valid) update_road_speed(result); // 仅用有效目标所在的画面判断路况。
    track_bend = result->steering_bend; // 读取视觉模块按原采样区间算出的弯曲量。
    raw_track_error = result->error; // 供日志对比同一帧的原始偏差 E 和滤波偏差 F。
    observed_road_now = result->road_now; // 保留逐帧近处路况供离线分析。
    observed_road_ahead = result->road_ahead; // 保留逐帧前方路况供离线分析。
    target_valid = result->target_valid;
    last_frame_ticks = frame_ticks;
}

int track_drive_filtered_error(void) // 返回当前差速控制和 IPS 共用的偏差整数。
{ // 保持左偏与右偏的取整方式对称。
    return (int)(filtered_track_error + (filtered_track_error < 0.0f ? -0.5f : 0.5f)); // 按最接近的整数像素取整。
} // 返回滤波结果。

//void track_drive_poll(void)
//{
//    const uint64 now = IfxStm_get(&MODULE_STM0); // 获取时间
//    const uint64 debounce = (uint64)ticks_per_ms * BUTTON_DEBOUNCE_MS; // 消抖。
//    const uint8 pressed = (GPIO_LOW == gpio_get_level(P20_6)); //s3
//    switch (mode)
//    {
//        case WAIT_RELEASE: // 停机后观察 S3 松开。
//            if (!pressed) { button_since = now; mode = DEBOUNCE_RELEASE; } // 开始确认稳定释放。
//            break; // 保持当前输出关闭。
//        case DEBOUNCE_RELEASE: // 防止松开时的接点抖动造成再启动。
//            if (pressed) mode = WAIT_RELEASE; // 松开期间反弹则重新等待。
//            else if (now - button_since >= debounce) mode = WAIT_PRESS; // 释放稳定后等待新按压。
//            break; // 本拍不启动。
//        case WAIT_PRESS: // 等待启动动作。
//            if (pressed) { button_since = now; mode = DEBOUNCE_PRESS; } // 开始按压消抖。
//            break; // 等下一次轮询。
//        case DEBOUNCE_PRESS: // 确认按住并检查赛道是否可用。
//            if (!pressed) mode = WAIT_PRESS; // 中途松手则取消本次请求。
//            else if (now - button_since >= debounce) // 按住时间达到阈值才作决定。
//            { // 开始检查目标时效。
//                if (target_valid && now - last_frame_ticks < (uint64)ticks_per_ms * FRAME_TIMEOUT_MS) start_drive(now); // 只有新鲜有效的画面才能发车。
//                else stop_drive("NO TRACK - RELEASE S3"); // 当前无可用赛道时保持停机并等待再按。
//            } // 完成启动判断。
//            break; // 退出启动分支。
//        case DRIVING: // 运行期间优先处理停机条件。
//            update_drive(now); // 到达采样周期时更新两轮。
//            break;
//    }
//}
uint8 track_drive_is_running(void)
{
    return (mode == DRIVING)||(mode ==DRIVING_WAIT_RELEASE)||(mode ==DRIVING_DEBOUNCE_RELEASE);
}

void track_drive_require_start_release(void) // 停车抓拍结束后要求重新确认 S4 松开。
{ // 恢复停车状态下的启动按键检查。
    if (!track_drive_is_running()) mode = WAIT_RELEASE; // 仅在停机时清除旧的发车按压。
} // 结束启动按键重置。

const char *track_drive_status(void)
{
    return status;
}

void track_line_poll(void)
{
    const uint64 now = IfxStm_get(&MODULE_STM0); // 获取时间
    const uint64 debounce = (uint64)ticks_per_ms * BUTTON_DEBOUNCE_MS; // 消抖。
    const uint8 pressed = (GPIO_LOW == gpio_get_level(P20_7));
    switch(mode)
    {
        case WAIT_RELEASE:
            if (!pressed){mode=DEBOUNCE_RELEASE;button_since = now;};
            break;
        case DEBOUNCE_RELEASE:
            if (pressed) mode = WAIT_RELEASE;
            else if (now - button_since >= debounce) mode = WAIT_PRESS;
            break;
        case WAIT_PRESS:
            if (pressed) { button_since = now; mode = DEBOUNCE_PRESS; }
            break;
        case DEBOUNCE_PRESS:
            if (!pressed) {mode = WAIT_RELEASE; break;}
            else if (now - button_since >= debounce)
            {
                if (target_valid && now - last_frame_ticks < (uint64)ticks_per_ms * FRAME_TIMEOUT_MS) {start_drive(now); }
                else stop_drive("NO TRACK - RELEASE S4");
            }
            break;
        case DRIVING_WAIT_RELEASE:
            if (!pressed) {button_since = now;mode = DRIVING_DEBOUNCE_RELEASE; }
            update_drive(now);
            break;
        case DRIVING_DEBOUNCE_RELEASE: // 确认松手稳定。
            if (pressed) mode = DRIVING_WAIT_RELEASE;
            else if (now - button_since >= debounce) mode = DRIVING;
            update_drive(now);
            break;
        case DRIVING:
            if (pressed)
            {
                stop_drive("STOPPED BY S4");
                break;
            }
            update_drive(now);
            break;
    }

}

