/** @file app_navigation.c
 *  @brief 管理 NavFn 任务及现有差速底盘的逐点跟踪。
 */
#include "app_navigation.h"
#include "app_navigation_plan.h"
#include "app_buildmap.h"
#include "nav_local_avoid.h"
#include "nav_tracker.h"
#include "nav_usb_protocol.h"
#include "stm32_data_process.h"
#include "hal_data.h"
#include "gpt.h"
#include "app_vision.h"
#include <math.h>
#include <string.h>

#define BRAKE_SETTLE_US 300000U /**< 在发送制动后留出停车时间再采集规划起点。 */
#define START_TOLERANCE_M 0.08f /**< 起步前偏离预览起点超过此距离时先重规划。 */
#define RECOVERY_REPLAN_US 1500000U /**< 原地安全等待期间的全局重规划间隔。 */
#define CLEARANCE_RETRY_US 300000U /**< 清障证据变化时，整图重试的最小间隔。 */
#define TRACK_PERIOD_US 18000U /**< 50 Hz 高频跟踪周期（留 2 ms 裕量防止与 20 ms 主循环节拍抖动丢帧），单位为微秒。 */
#define ODOM_STALE_US 150000U /**< 自动控制允许的最长里程计样本停更时间。 */
#define TX_STALE_US 100000U /**< 底盘发送长时间未完成时进入制动恢复。 */
#define LIDAR_SLOWDOWN_START_MS 120U /**< 雷达短时停更后开始平滑收紧巡航上限（留足 N10 DMA 分块周期裕量）。 */
#define LIDAR_STALE_MS 280U /**< 雷达停更达到此时间时必须降至保守巡航上限（160 ms 平滑降速斜坡）。 */
#define CLEARANCE_STEP_M 0.02f /**< 视觉防撞测距的采样步长，单位为米。 */
#define TURN_PROGRESS_M 0.30f /**< 低位移绕圈监控的累计转向重置距离。 */
#define TURN_LIMIT_RAD 3.8f /**< 允许正常掉头，持续低位移旋转则停车重规划。 */
#define FIX_GRACE_US 1100000U /**< 自最后一次地图定位确认起允许低速绕行的最长时间。 */
#define FIX_GRACE_V_MPS 0.35f
#define FIX_GRACE_W_RPS 1.00f

volatile NavigationState g_navigation_state;
volatile NavigationError g_navigation_error;
volatile uint32_t g_navigation_plan_us;
volatile float g_navigation_cmd_v, g_navigation_cmd_w, g_navigation_profile_v;
volatile uint8_t g_navigation_avoid_mode;
volatile uint32_t g_navigation_replans;

static unsigned target; /**< 当前跟踪的路径点序号。 */
static float goal_x, goal_y; /**< 请求目标点在地图中的米制坐标。 */
static uint8_t last_command, sequence, plan_sequence;
static uint64_t plan_requested, brake_since, last_drive, last_status, last_preview;
static uint64_t recovery_brake_at, recovery_still_since, recovery_retry_at, tx_started;
static uint64_t route_replan_brake_at;
static uint64_t last_obstacle_plan_at;
static uint32_t replan_clearance_revision;
static uint32_t tracking_pose_revision;
static uint64_t goal_confirm_after_us;
static bool recovering_obstacle, replan_after_stop, recovery_can_coast;
static bool brake_sent, replay_path, preview_sent;
static bool status_pending;
static uint8_t drive_frame[18]; /**< 串口发送完成前由底盘 UART 独占。 */
static volatile bool tx_busy;
static bool tx_ready;
static bool remote_press_seen;
static uint32_t remote_press_id, remote_press_ms;
static NavTracker tracker;
static NavTrackerConfig tracker_cfg;
static NavLocalAvoid local_avoid;
static NavLocalAvoidConfig local_avoid_cfg;
static NavPath replan_path;
static Stm32PoseDef turn_anchor;
static float turn_last_yaw, turn_net_yaw;
static bool turn_tracking;

/** @brief 计算底盘协议使用的 CRC-16/MODBUS。 */
static uint16_t crc16(const uint8_t *p, unsigned n)
{
    uint16_t c = 0xffff;
    while (n--) { c ^= *p++; for (unsigned i=0; i<8; ++i) c=(c>>1)^((c&1)?0xa001:0); }
    return c;
}

/** @brief 底盘 UART 完成发送后释放帧缓冲。 */
static void tx_callback(uart_callback_args_t *args)
{
    if (args->event == UART_EVENT_TX_COMPLETE) tx_busy = false;
}

/** @brief 发送手动、速度或制动指令，速度单位为 m/s 和 rad/s。 */
static bool drive(uint8_t mode, float v, float w)
{
    if (!tx_ready || tx_busy) return false;
    drive_frame[0]=0xaa; drive_frame[1]=0x55; drive_frame[2]=0x20;
    drive_frame[3]=9; drive_frame[4]=0; drive_frame[5]=mode;
    memcpy(drive_frame+6,&v,4); memcpy(drive_frame+10,&w,4);
    uint16_t crc=crc16(drive_frame+2,12);
    drive_frame[14]=(uint8_t)crc; drive_frame[15]=(uint8_t)(crc>>8);
    drive_frame[16]=13; drive_frame[17]=10;
    tx_busy=true;
    if (R_SCI_B_UART_Write(&g_uart0_ctrl,drive_frame,sizeof(drive_frame)) != FSP_SUCCESS) {
        tx_busy=false; return false;
    }
    tx_started = gpt_get_timestamp_us();
    return true;
}

/** @brief 回传导航状态，USB 断开时无需等待。 */
static void status(void)
{
    status_pending = !NavUsb_SendStatus(last_command, sequence, g_navigation_state, g_navigation_error,
                                       (unsigned)g_nav_path.count, target);
    if (!status_pending) last_status = gpt_get_timestamp_us();
}

static void set_recovery_reason(NavigationError reason)
{
    if (g_navigation_error == reason) return;
    g_navigation_error = reason;
    status();
}

/** @brief 从速度规划模块同步在线跟踪参数与动态避障参数，保证动力学上限一致。 */
static void sync_tracker_config(void)
{
    NavTracker_DefaultConfig(&tracker_cfg);
    NavLocalAvoid_DefaultConfig(&local_avoid_cfg);
    if (g_nav_vel_config.max_linear_vel_mps > 0.0f) {
        tracker_cfg.max_linear_vel_mps = g_nav_vel_config.max_linear_vel_mps;
        tracker_cfg.min_passage_vel_mps = g_nav_vel_config.min_linear_vel_mps;
        tracker_cfg.max_angular_vel_rps = g_nav_vel_config.max_angular_vel_rps;
        tracker_cfg.wheel_track_m = g_nav_vel_config.wheel_track_m;
        tracker_cfg.max_wheel_linear_mps = g_nav_vel_config.max_wheel_linear_mps;
        tracker_cfg.max_accel_mps2 = g_nav_vel_config.max_accel_mps2;
        tracker_cfg.max_decel_mps2 = g_nav_vel_config.max_decel_mps2;
        tracker_cfg.max_lateral_accel_mps2 = g_nav_vel_config.max_lateral_accel_mps2;

        local_avoid_cfg.avoid_max_linear_mps = fminf(local_avoid_cfg.avoid_max_linear_mps,
                                                     g_nav_vel_config.max_linear_vel_mps);
        local_avoid_cfg.avoid_min_linear_mps = fminf(local_avoid_cfg.avoid_min_linear_mps,
                                                     local_avoid_cfg.avoid_max_linear_mps);
        local_avoid_cfg.max_angular_vel_rps = g_nav_vel_config.max_angular_vel_rps;
        local_avoid_cfg.wheel_track_m = g_nav_vel_config.wheel_track_m;
        local_avoid_cfg.max_wheel_linear_mps = fminf(local_avoid_cfg.max_wheel_linear_mps,
                                                     g_nav_vel_config.max_wheel_linear_mps);
        local_avoid_cfg.max_accel_mps2 = g_nav_vel_config.max_accel_mps2;
        local_avoid_cfg.max_decel_mps2 = g_nav_vel_config.max_decel_mps2;
    }
}

/** @brief 建图模块实时雷达回调：在非建图运行/待机阶段持续刷新滚动局部动态障碍层。 */
static void on_lidar_rays(Pose pose, const Ray *rays, int count, uint64_t observed_at_us, void *ctx)
{
    (void)ctx;
    if (!g_nav_dynamic_avoid_enabled) return;
    if (g_navigation_state == NAV_IDLE) return;
    if (!g_timestamp_ready) return;
    const uint64_t now = gpt_get_timestamp_us();
    if (observed_at_us > now || now - observed_at_us >= LIDAR_STALE_MS * 1000ULL) return;
    App_NavigationPlan_OnLidarRays(pose, rays, count, (uint32_t)(observed_at_us / 1000ULL));
}

static bool lidar_is_fresh(uint64_t now)
{
    return g_nav_local_map.has_lidar_update &&
           (uint32_t)(now / 1000ULL) - g_nav_local_map.last_lidar_update_ms < LIDAR_STALE_MS;
}

static bool can_coast(uint64_t now)
{
    return g_nav_dynamic_avoid_enabled && g_nav_path.count > 0 &&
           g_nav_profile.count == g_nav_path.count && lidar_is_fresh(now) &&
           App_BuildMap_NavigationFixRecent(now, FIX_GRACE_US);
}

static uint32_t combined_map_revision(void)
{
    return g_nav_local_map.clearance_revision + g_build_map_obstacle_revision;
}

static void note_obstacle_search(uint64_t now)
{
    replan_clearance_revision = combined_map_revision();
    last_obstacle_plan_at = now;
}

static bool new_clearance_evidence(void)
{
    return combined_map_revision() != replan_clearance_revision;
}

/** @brief 结束任务并锁存制动状态，后续轮询持续发送制动指令。 */
static void halt(NavigationState state, NavigationError error)
{
    g_navigation_state = state;
    g_navigation_error = error;
    NavTracker_Reset(&tracker);
    NavLocalAvoid_Reset(&local_avoid);
    g_navigation_avoid_mode = 0U;
    g_navigation_cmd_v = 0.0f;
    g_navigation_cmd_w = 0.0f;
    g_navigation_profile_v = 0.0f;
    drive(2, 0, 0);
    status();
}

/** @brief 保留同一个终点和发车授权，制动后自动等待并重规划。 */
static void enter_recovery(NavigationError reason)
{
    replan_after_stop = reason == NAV_LOCALIZATION_UNCERTAIN || reason == NAV_TURN_STALLED;
    recovery_can_coast = reason == NAV_OBSTACLE || reason == NAV_NO_ROUTE;
    goal_confirm_after_us = 0U;
    recovering_obstacle = g_nav_dynamic_avoid_enabled && (local_avoid.route_replan || reason == NAV_OBSTACLE ||
                                                          reason == NAV_NO_ROUTE || reason == NAV_TURN_STALLED);
    if (recovering_obstacle && !local_avoid.route_replan) note_obstacle_search(gpt_get_timestamp_us());
    g_navigation_state = NAV_RECOVERING;
    g_navigation_error = reason;
    g_navigation_avoid_mode = NAV_AVOID_SCAN;
    g_navigation_cmd_v = g_navigation_cmd_w = g_navigation_profile_v = 0.0f;
    recovery_brake_at = recovery_still_since = recovery_retry_at = 0U;
    NavTracker_Reset(&tracker);
    drive(2, 0, 0);
    status();
}

/** @brief 把规划结果转换为上位机状态错误码。 */
static NavigationError plan_error(NavPlanResult result)
{
    switch (result) {
    case NAV_PLAN_NO_POSE: return NAV_NO_POSE;
    case NAV_PLAN_OUTSIDE_MAP: return NAV_BOUNDARY;
    case NAV_PLAN_ENDPOINT_BLOCKED: return NAV_OBSTACLE;
    case NAV_PLAN_NO_PATH: case NAV_PLAN_ITERATION_LIMIT: return NAV_NO_ROUTE;
    case NAV_PLAN_PATH_FULL: case NAV_PLAN_WORKSPACE_FULL: return NAV_FULL;
    default: return NAV_PLAN_FAILED;
    }
}

/** @brief 处理 USB 规划、预览确认及手动指令。USB 指令不能发车。 */
static void handle_command(const NavUsbCommand *request, uint64_t now)
{
    switch (request->code) {
    case NAV_USB_PATH_RECEIVED:
        if (g_navigation_state == NAV_PREVIEW && preview_sent && request->sequence == plan_sequence) {
            g_navigation_state = NAV_READY;
            g_navigation_error = NAV_OK;
            status();
        }
        return;
    case NAV_USB_GET_PATH:
        replay_path = g_nav_path.count > 0;
        status();
        return;
    case NAV_USB_PLAN: case NAV_USB_STOP: case NAV_USB_MANUAL:
        break;
    default: return;
    }
    last_command = request->code;
    sequence = request->sequence;
    if (request->code == NAV_USB_STOP) {
        halt(NAV_STOPPED, NAV_OK);
        return;
    }
    if (request->code == NAV_USB_MANUAL) {
        g_navigation_error = NAV_OK;
        g_navigation_state = NAV_IDLE;
        g_nav_path.count = 0;
        target = 0;
        NavTracker_Reset(&tracker);
        NavLocalAvoid_Reset(&local_avoid);
        App_NavigationPlan_ResetLocalMap();
        g_navigation_avoid_mode = 0U;
        g_navigation_cmd_v = g_navigation_cmd_w = g_navigation_profile_v = 0.0f;
    } else if (g_navigation_state == NAV_RUNNING || g_navigation_state == NAV_RECOVERING) {
        g_navigation_error = NAV_BAD_STATE;
    } else {
        goal_x = request->x;
        goal_y = request->y;
        plan_sequence = request->sequence;
        g_nav_path.count = 0;
        target = 0;
        NavLocalAvoid_Reset(&local_avoid);
        g_navigation_avoid_mode = 0U;
        g_navigation_replans = 0U;
        brake_sent = replay_path = preview_sent = false;
        plan_requested = now;
        g_navigation_state = NAV_PLANNING;
        g_navigation_error = NAV_OK;
    }
    status();
}

/** @brief 仅在已制动时同步规划，与地图更新串行复用临时缓冲。 */
static void plan_if_stopped(uint64_t now)
{
    if (!brake_sent && drive(2, 0, 0)) {
        brake_sent = true;
        brake_since = now;
    }
    if (!brake_sent && now - plan_requested >= 1000000U) halt(NAV_ERROR, NAV_TRANSPORT);
    if (!brake_sent || now - brake_since < BRAKE_SETTLE_US) return;

    uint64_t started = gpt_get_timestamp_us();
    if (g_nav_dynamic_avoid_enabled) {
        NavLocalMap_RebuildDynamic(&g_nav_local_map, (uint32_t)(started / 1000ULL));
    }
    NavPlanResult result = App_NavigationPlan_CreateWithLocal(goal_x, goal_y, true, &g_nav_path);
    g_navigation_plan_us = (uint32_t)(gpt_get_timestamp_us() - started);
    if (result != NAV_PLAN_OK) {
        halt(NAV_ERROR, plan_error(result));
        return;
    }
    g_navigation_state = NAV_PREVIEW;
    replay_path = true;
    status();
}

void App_Navigation_OnRemoteStart(uint32_t press_id, uint32_t timestamp_ms)
{
    if (remote_press_seen && press_id == remote_press_id && timestamp_ms == remote_press_ms) return;
    remote_press_seen = true;
    remote_press_id = press_id;
    remote_press_ms = timestamp_ms;

    const bool retryable_plan_error = g_navigation_state == NAV_ERROR &&
        (g_navigation_error == NAV_NO_POSE || g_navigation_error == NAV_TRANSPORT ||
         g_navigation_error == NAV_OBSTACLE || g_navigation_error == NAV_NO_ROUTE);
    const bool needs_plan = g_navigation_state == NAV_PLANNING || retryable_plan_error;
    if (!needs_plan && ((g_navigation_state != NAV_PREVIEW && g_navigation_state != NAV_READY) ||
                        g_nav_path.count <= 0)) return;

    last_command = NAV_USB_REMOTE;
    sync_tracker_config();
    if (needs_plan) {
        enter_recovery(retryable_plan_error ? g_navigation_error : NAV_OK);
        return;
    }
    Pose pose;
    if (!App_BuildMap_GetRobotPose(&pose)) {
        enter_recovery(NAV_NO_POSE);
        return;
    }
    const uint64_t now = gpt_get_timestamp_us();
    const bool located = App_BuildMap_NavigationPoseReliable(now, 0U);
    if (!located && !can_coast(now)) {
        enter_recovery(NAV_LOCALIZATION_UNCERTAIN);
        return;
    }
    const NavPathPoint *anchor = &g_nav_path.points[0];
    if (hypotf(pose.x - anchor->x, pose.y - anchor->y) > START_TOLERANCE_M) {
        enter_recovery(NAV_START_MOVED);
        return;
    }

    NavTracker_Reset(&tracker);
    NavLocalAvoid_Reset(&local_avoid);
    g_navigation_avoid_mode = 0U;
    App_NavigationPlan_SyncLocalMap(pose, (uint32_t)(now / 1000ULL), true);
    if (App_NavigationPlan_QueryFusedCost(pose.x, pose.y) < NAV_COST_INSCRIBED) {
        NavLocalAvoid_RecordSafePose(&local_avoid, pose);
    }
    last_drive = 0;
    turn_tracking = false;
    tracking_pose_revision = g_slam_pose_revision;
    goal_confirm_after_us = 0U;
    g_navigation_state = NAV_RUNNING;
    g_navigation_error = located ? NAV_OK : NAV_LOCALIZATION_COASTING;
    status();
}

/** @brief 适配层回调：把车载足迹分段检查转换为跟踪器状态枚举。 */
static NavTrackClearance check_nav_segment(float x0, float y0, float x1, float y1, void *ctx)
{
    (void)ctx;
    NavFootprint check = App_NavigationPlan_CheckSegment(x0, y0, x1, y1);
    if (check == NAV_FOOTPRINT_OUTSIDE) return NAV_TRACK_HIT_BOUNDARY;
    if (check == NAV_FOOTPRINT_BLOCKED) return NAV_TRACK_HIT_OBSTACLE;
    return NAV_TRACK_CLEAR;
}

static NavTrackClearance check_known_segment(float x0, float y0, float x1, float y1, void *ctx)
{
    (void)ctx;
    return App_NavigationPlan_CheckKnownSegment(x0, y0, x1, y1) == NAV_FOOTPRINT_CLEAR
               ? NAV_TRACK_CLEAR : NAV_TRACK_HIT_OBSTACLE;
}

static uint8_t query_avoid_cost(float x, float y, void *ctx)
{
    const bool known_only = ctx && *(const bool *)ctx;
    bool local = true;
    const uint8_t cost = known_only ? NavLocalMap_GetFusedCost(&g_nav_local_map, x, y, &local)
                                    : App_NavigationPlan_QueryFusedCost(x, y);
    if (!local) return NAV_COST_UNKNOWN;
    if (cost >= NAV_COST_INSCRIBED) return cost;

    const Map *map = &g_build_map;
    const float gx = (x - map->c.origin_x) / map->c.resolution;
    const float gy = (y - map->c.origin_y) / map->c.resolution;
    if (!map->cells || !(gx >= 0.0f && gy >= 0.0f && gx < map->c.width && gy < map->c.height)) {
        return NAV_COST_UNKNOWN;
    }
    const Cell *cell = &map->cells[(int)gy * map->c.width + (int)gx];
    if (!cell->observed || !isfinite(cell->log_odds)) {
        return known_only ? NAV_COST_UNKNOWN : NAV_AVOID_COST_UNOBSERVED;
    }
    return cost < NAV_AVOID_COST_UNOBSERVED ? cost : NAV_AVOID_COST_UNOBSERVED - 1U;
}

/** @brief 检查底盘反馈并取得当前地图预测位姿。 */
static NavigationError read_control_feedback(uint64_t now, Pose *pose, OdomMotion *motion)
{
    const OdomMotionStatus odom = stm32_odom_motion(now, ODOM_STALE_US, motion);
    if (odom == ODOM_MOTION_STALE) return NAV_ODOM_STALE;
    if (!App_BuildMap_GetRobotPose(pose)) return NAV_NO_POSE;
    return odom == ODOM_MOTION_READY ? NAV_OK : NAV_ODOM_SPEED_UNAVAILABLE;
}

/** @brief 尝试替换当前路线，搜索失败时保留原任务和预览。 */
static NavPlanResult replan_active_route(void)
{
    const uint64_t started = gpt_get_timestamp_us();
    const NavPlanResult result = App_NavigationPlan_CreateWithLocal(goal_x, goal_y, true, &replan_path);
    g_navigation_plan_us = (uint32_t)(gpt_get_timestamp_us() - started);
    g_navigation_replans++;
    if (result == NAV_PLAN_OK) {
        g_nav_path = replan_path;
        target = 0U;
        replay_path = true;
        NavTracker_Reset(&tracker);
    }
    return result;
}

static void resume_navigation(Pose pose, NavigationError reason)
{
    NavTracker_Reset(&tracker);
    NavLocalAvoid_Reset(&local_avoid);
    NavLocalAvoid_RecordSafePose(&local_avoid, pose);
    recovering_obstacle = false;
    replan_after_stop = false;
    turn_tracking = false;
    tracking_pose_revision = g_slam_pose_revision;
    goal_confirm_after_us = 0U;
    g_navigation_avoid_mode = NAV_AVOID_PASS_THROUGH;
    last_drive = 0U;
    g_navigation_state = NAV_RUNNING;
    g_navigation_error = reason;
    status();
}

/** @brief 原路线清障后沿原游标继续，避免停车时重复改道。 */
static bool resume_clear_route(Pose pose)
{
    if (!new_clearance_evidence() || g_nav_path.count <= 0 || g_nav_profile.count != g_nav_path.count ||
        target >= (unsigned)g_nav_path.count) return false;

    const NavPathPoint first = g_nav_path.points[target];
    if (hypotf(first.x - pose.x, first.y - pose.y) > 0.25f ||
        App_NavigationPlan_CheckKnownSegment(pose.x, pose.y, first.x, first.y) != NAV_FOOTPRINT_CLEAR) return false;

    const float preview_end = g_nav_profile.s_m[target] + local_avoid_cfg.corridor_lookahead_m;
    for (unsigned i = target; i + 1U < (unsigned)g_nav_path.count && g_nav_profile.s_m[i] < preview_end; ++i) {
        const NavPathPoint a = g_nav_path.points[i], b = g_nav_path.points[i + 1U];
        if (App_NavigationPlan_CheckKnownSegment(a.x, a.y, b.x, b.y) != NAV_FOOTPRINT_CLEAR) return false;
    }

    NavTracker probe = {0};
    unsigned probe_target = target;
    NavTrackOutput out;
    NavTracker_Step(&probe, &g_nav_path, &g_nav_profile, pose, 0.0f, 0.02f, &probe_target,
                    check_known_segment, NULL, &tracker_cfg, &out);
    if (out.status != NAV_TRACK_DRIVE || probe.rotating_to_path || out.v <= 0.0f) return false;

    target = probe_target;
    resume_navigation(pose, NAV_OK);
    return true;
}

/** @brief 制动观察，确认位姿与速度恢复后按间隔重搜原终点。 */
/** @brief 在已有原路径上寻找距离当前位姿最近的续行游标（不改写原路径）。 */
static unsigned find_resume_target(Pose pose, unsigned current_target)
{
    const unsigned n = (unsigned)g_nav_path.count;
    if (n == 0U) return 0U;
    if (current_target >= n) current_target = n - 1U;
    unsigned best = current_target;
    float best_d2 = 1e30f;
    for (unsigned i = current_target; i < n; ++i) {
        const float dx = g_nav_path.points[i].x - pose.x;
        const float dy = g_nav_path.points[i].y - pose.y;
        const float d2 = dx * dx + dy * dy;
        if (d2 <= best_d2) {
            best_d2 = d2;
            best = i;
        }
    }
    return best;
}

/** @brief 停稳并确认反馈后恢复任务，原路线仍受阻时从当前位置绕路。 */
static void recover_if_stopped(uint64_t now)
{
    if (!drive(2, 0.0f, 0.0f)) {
        if (!tx_busy || now - tx_started >= TX_STALE_US) {
            recovery_brake_at = recovery_still_since = 0U;
            set_recovery_reason(NAV_TRANSPORT);
        }
        return;
    }

    if (recovery_brake_at == 0U) recovery_brake_at = now;
    Pose pose;
    OdomMotion motion;
    const NavigationError feedback = read_control_feedback(now, &pose, &motion);
    if (feedback != NAV_OK) {
        recovery_still_since = 0U;
        set_recovery_reason(feedback);
        return;
    }
    const bool located = App_BuildMap_NavigationPoseReliable(now, 0U);
    if (!located) replan_after_stop = true;
    if (tracking_pose_revision != g_slam_pose_revision) {
        tracking_pose_revision = g_slam_pose_revision;
        App_NavigationPlan_ClearLocalDynamic();
        replan_after_stop = true;
        recovery_can_coast = false;
    }
    if (located && g_nav_dynamic_avoid_enabled) App_NavigationPlan_SyncLocalMap(pose, (uint32_t)(now / 1000ULL), false);
    if (motion.sample_us < recovery_brake_at || fabsf(motion.linear_mps) > 0.04f ||
        fabsf(motion.angular_rps) > 0.20f) {
        recovery_still_since = 0U;
        if (!located) set_recovery_reason(NAV_LOCALIZATION_UNCERTAIN);
        else if (g_navigation_error != NAV_TURN_STALLED) set_recovery_reason(NAV_WAIT_STILL);
        return;
    }
    if (recovery_still_since == 0U || motion.sample_us < recovery_still_since) {
        recovery_still_since = motion.sample_us;
    }
    if (motion.sample_us - recovery_still_since < BRAKE_SETTLE_US) {
        if (!located) set_recovery_reason(NAV_LOCALIZATION_UNCERTAIN);
        else if (g_navigation_error != NAV_TURN_STALLED) set_recovery_reason(NAV_WAIT_STILL);
        return;
    }
    if (!located || (replan_after_stop && !App_BuildMap_NavigationPoseReliable(now, recovery_still_since))) {
        if (!located && recovery_can_coast && can_coast(now)) {
            resume_navigation(pose, NAV_LOCALIZATION_COASTING);
            return;
        }
        set_recovery_reason(NAV_LOCALIZATION_UNCERTAIN);
        return;
    }
    if (replan_after_stop && hypotf(pose.x - goal_x, pose.y - goal_y) <= tracker_cfg.goal_tolerance_m) {
        target = (unsigned)g_nav_path.count;
        halt(NAV_DONE, NAV_OK);
        return;
    }
    if (recovering_obstacle || (replan_after_stop && g_nav_dynamic_avoid_enabled)) {
        if (!lidar_is_fresh(now)) {
            set_recovery_reason(NAV_WAIT_LIDAR);
            return;
        }
        if (!replan_after_stop && resume_clear_route(pose)) return;
    }

    /* 普通反馈恢复可以沿用原路径，障碍恢复须先通过上面的清障检查。 */
    if (!recovering_obstacle && !replan_after_stop &&
        g_nav_path.count > 0 && g_nav_profile.count == g_nav_path.count) {
        target = find_resume_target(pose, target);
        sync_tracker_config();
        resume_navigation(pose, NAV_OK);
        return;
    }

    const bool retry_early = recovering_obstacle && new_clearance_evidence() &&
                             now - last_obstacle_plan_at >= CLEARANCE_RETRY_US;
    if (now < recovery_retry_at && !retry_early) return;
    note_obstacle_search(now);
    const NavPlanResult result = replan_active_route();
    if (result != NAV_PLAN_OK) {
        recovery_retry_at = gpt_get_timestamp_us() + RECOVERY_REPLAN_US;
        const NavigationError reason = plan_error(result);
        if (g_nav_dynamic_avoid_enabled && (reason == NAV_OBSTACLE || reason == NAV_NO_ROUTE)) recovering_obstacle = true;
        set_recovery_reason(reason);
        return;
    }
    sync_tracker_config();
    resume_navigation(pose, NAV_OK);
}

/** @brief 执行局部避障动作；只有停稳并确认定位后才能替换原路径。 */
static void handle_avoid_output(const NavAvoidOutput *avoid_out, Pose pose, const OdomMotion *motion,
                                uint64_t now, bool coasting)
{
    g_navigation_avoid_mode = (uint8_t)avoid_out->mode;
    if (avoid_out->action == NAV_AVOID_ACTION_DRIVE) {
        set_recovery_reason(coasting ? NAV_LOCALIZATION_COASTING : NAV_OK);
        tracker.last_v = (avoid_out->v > 0.0f) ? avoid_out->v : 0.0f;
        tracker.last_w = (avoid_out->v >= 0.0f) ? avoid_out->w : 0.0f;
        tracker.rotating_to_path = false;
        g_navigation_profile_v = (target < (unsigned)g_nav_profile.count)
                                     ? g_nav_profile.v_limit[target]
                                     : 0.0f;
        g_navigation_cmd_v = avoid_out->v;
        g_navigation_cmd_w = avoid_out->w;
        if (!drive(1, avoid_out->v, avoid_out->w) && !tx_busy) {
            enter_recovery(NAV_TRANSPORT);
        }
        return;
    }
    if (avoid_out->action == NAV_AVOID_ACTION_REPLAN) {
        enter_recovery(NAV_TURN_STALLED);
        return;
    }
    if (avoid_out->action == NAV_AVOID_ACTION_BRAKE) {
        if (!drive(2, 0.0f, 0.0f)) {
            if (!tx_busy) enter_recovery(NAV_TRANSPORT);
            return;
        }
        NavTracker_Reset(&tracker);
        g_navigation_cmd_v = g_navigation_cmd_w = g_navigation_profile_v = 0.0f;
        if (coasting) {
            set_recovery_reason(NAV_LOCALIZATION_COASTING);
            return;
        }
        if (local_avoid.mode == NAV_AVOID_SCAN) {
            if (route_replan_brake_at == 0U) route_replan_brake_at = tx_started;
            if (!lidar_is_fresh(now)) {
                set_recovery_reason(NAV_WAIT_LIDAR);
                return;
            }
            if (g_navigation_error == NAV_OK || g_navigation_error == NAV_WAIT_LIDAR) set_recovery_reason(NAV_OBSTACLE);
            const float settle_s = local_avoid.route_replan ? local_avoid_cfg.route_replan_settle_s
                                                           : local_avoid_cfg.scan_settle_s;
            /* 里程计必须覆盖实际发出制动后的确认窗口。 */
            const uint64_t settle_us = (uint64_t)lroundf(settle_s * 1e6f);
            if (motion->sample_us < route_replan_brake_at + settle_us) return;
            if (local_avoid.scan_timer_s < settle_s) return;
            if (resume_clear_route(pose)) return;
            if (local_avoid.route_replan) enter_recovery(NAV_OBSTACLE);
        }
        return;
    }
    enter_recovery(NAV_OBSTACLE);
}

/** @brief 在跟踪、避障和短暂停车切换时连续监视底盘航向，避免地图修正被当成实际转动。 */
static bool turning_without_progress(const Stm32PoseDef *odom)
{
    const float dx = odom->x - turn_anchor.x, dy = odom->y - turn_anchor.y;
    if (!turn_tracking || dx * dx + dy * dy >= TURN_PROGRESS_M * TURN_PROGRESS_M) {
        turn_tracking = true;
        turn_anchor = *odom;
        turn_net_yaw = 0.0f;
    } else {
        const float dyaw = odom->yaw - turn_last_yaw;
        turn_net_yaw += atan2f(sinf(dyaw), cosf(dyaw));
    }
    turn_last_yaw = odom->yaw;
    return fabsf(turn_net_yaw) >= TURN_LIMIT_RAD;
}

/** @brief 50 Hz 速度自适应 RPP 路径跟踪，仅在前方受阻走不过时切入局部动态避障。 */
static void follow(float dt, uint64_t now)
{
    if (tracking_pose_revision != g_slam_pose_revision) {
        enter_recovery(NAV_LOCALIZATION_UNCERTAIN);
        return;
    }
    Pose pose;
    OdomMotion motion;
    const NavigationError feedback = read_control_feedback(now, &pose, &motion);
    if (feedback != NAV_OK) {
        enter_recovery(feedback);
        return;
    }
    bool coasting = !App_BuildMap_NavigationPoseReliable(now, 0U);
    if (coasting && !can_coast(now)) {
        enter_recovery(NAV_LOCALIZATION_UNCERTAIN);
        return;
    }
    if (turning_without_progress(&motion.pose)) {
        enter_recovery(NAV_TURN_STALLED);
        return;
    }
    const float measured_v = motion.linear_mps;
    const uint32_t now_ms = (uint32_t)(now / 1000ULL);
    if (g_nav_dynamic_avoid_enabled) {
        App_NavigationPlan_SyncLocalMap(pose, now_ms, false);
        if (coasting && query_avoid_cost(pose.x, pose.y, &coasting) >= NAV_COST_INSCRIBED) {
            enter_recovery(NAV_LOCALIZATION_UNCERTAIN);
            return;
        }
        if (local_avoid.mode == NAV_AVOID_SCAN && !lidar_is_fresh(now)) {
            /* 动态障碍随时间衰减，重扫阶段仍需新观测才能确认原路已清空。 */
            const NavAvoidOutput wait = {.action = NAV_AVOID_ACTION_BRAKE, .mode = NAV_AVOID_SCAN};
            handle_avoid_output(&wait, pose, &motion, now, false);
            return;
        }
    }

    NavTrackerConfig active_cfg = tracker_cfg;
    const uint32_t lidar_age_ms = (g_nav_dynamic_avoid_enabled && g_nav_local_map.has_lidar_update)
                                      ? now_ms - g_nav_local_map.last_lidar_update_ms : LIDAR_STALE_MS;
    if (lidar_age_ms >= LIDAR_STALE_MS) {
        active_cfg.max_linear_vel_mps = fminf(active_cfg.max_linear_vel_mps, 0.65f);
    } else if (lidar_age_ms > LIDAR_SLOWDOWN_START_MS) {
        const float ratio = (float)(lidar_age_ms - LIDAR_SLOWDOWN_START_MS) /
                            (float)(LIDAR_STALE_MS - LIDAR_SLOWDOWN_START_MS);
        active_cfg.max_linear_vel_mps -= ratio * fmaxf(0.0f, active_cfg.max_linear_vel_mps - 0.65f);
    }
    NavLocalAvoidConfig avoid_cfg = local_avoid_cfg;
    if (coasting) {
        active_cfg.max_linear_vel_mps = fminf(active_cfg.max_linear_vel_mps, FIX_GRACE_V_MPS);
        active_cfg.max_angular_vel_rps = fminf(active_cfg.max_angular_vel_rps, FIX_GRACE_W_RPS);
        avoid_cfg.avoid_max_linear_mps = fminf(avoid_cfg.avoid_max_linear_mps, active_cfg.max_linear_vel_mps);
        avoid_cfg.avoid_min_linear_mps = fminf(avoid_cfg.avoid_min_linear_mps, avoid_cfg.avoid_max_linear_mps);
        avoid_cfg.max_angular_vel_rps = active_cfg.max_angular_vel_rps;
        avoid_cfg.prefer_local_detour = true;
        if (fabsf(measured_v) > FIX_GRACE_V_MPS + 0.05f || fabsf(motion.angular_rps) > FIX_GRACE_W_RPS + 0.20f) {
            const NavAvoidOutput wait = {.action = NAV_AVOID_ACTION_BRAKE, .mode = local_avoid.mode};
            handle_avoid_output(&wait, pose, &motion, now, true);
            return;
        }
    }

    NavTracker next_tracker = tracker;
    unsigned next_target = target;
    NavTrackOutput out;
    NavTracker_Step(&next_tracker, &g_nav_path, &g_nav_profile, pose, measured_v, dt, &next_target,
                    coasting ? check_known_segment : check_nav_segment, NULL, &active_cfg, &out);
    if (coasting && (out.status == NAV_TRACK_GOAL_REACHED || out.status == NAV_TRACK_OUTSIDE)) {
        enter_recovery(NAV_LOCALIZATION_UNCERTAIN);
        return;
    }
    const bool tracker_blocked = out.status == NAV_TRACK_BLOCKED ||
                                 (coasting && (out.status != NAV_TRACK_DRIVE || out.v <= 0.0f ||
                                               next_tracker.rotating_to_path));
    if (out.status != NAV_TRACK_GOAL_REACHED) goal_confirm_after_us = 0U;

    /* 正常行驶严格沿初始规划路径直通；仅当被障碍挡住走不过去时启用局部动态避障。 */
    if (g_nav_dynamic_avoid_enabled && out.status != NAV_TRACK_GOAL_REACHED &&
        out.status != NAV_TRACK_OUTSIDE) {
        NavAvoidOutput avoid_out;
        const bool was_scanning = local_avoid.mode == NAV_AVOID_SCAN;
        if (!was_scanning) route_replan_brake_at = 0U;
        if (was_scanning && lidar_is_fresh(now) && new_clearance_evidence() &&
            now - last_obstacle_plan_at >= CLEARANCE_RETRY_US) local_avoid.replan_cooldown_timer_s = 0.0f;
        NavLocalAvoid_Step(&local_avoid, &g_nav_path, &g_nav_profile, pose,
                           tracker.last_v, tracker.last_w, measured_v, dt, tracker_blocked,
                           &target, query_avoid_cost, &coasting,
                           &avoid_cfg, &avoid_out);
        if (!was_scanning && local_avoid.mode == NAV_AVOID_SCAN) note_obstacle_search(now);
        g_navigation_avoid_mode = (uint8_t)local_avoid.mode;
        if (avoid_out.action != NAV_AVOID_ACTION_PASS_THROUGH) {
            if (coasting && (avoid_out.action == NAV_AVOID_ACTION_REPLAN ||
                             avoid_out.action == NAV_AVOID_ACTION_BLOCKED || avoid_out.v < 0.0f)) {
                enter_recovery(NAV_LOCALIZATION_UNCERTAIN);
                return;
            }
            handle_avoid_output(&avoid_out, pose, &motion, now, coasting);
            return;
        }
    }
    if (coasting && tracker_blocked) {
        enter_recovery(NAV_LOCALIZATION_UNCERTAIN);
        return;
    }
    set_recovery_reason(coasting ? NAV_LOCALIZATION_COASTING : NAV_OK);

    tracker = next_tracker;
    target = next_target;
    g_navigation_profile_v = out.profile_v;
    g_navigation_cmd_v = out.v;
    g_navigation_cmd_w = out.w;

    if (out.status == NAV_TRACK_BLOCKED || out.status == NAV_TRACK_OUTSIDE) {
        enter_recovery(out.status == NAV_TRACK_OUTSIDE ? NAV_BOUNDARY : NAV_OBSTACLE);
        return;
    }
    if (out.status == NAV_TRACK_GOAL_REACHED) {
        if (goal_confirm_after_us == 0U) goal_confirm_after_us = now;
        if (!App_BuildMap_NavigationPoseReliable(now, goal_confirm_after_us)) {
            drive(2, 0.0f, 0.0f);
            g_navigation_cmd_v = g_navigation_cmd_w = g_navigation_profile_v = 0.0f;
            set_recovery_reason(NAV_LOCALIZATION_UNCERTAIN);
            return;
        }
        target = (unsigned)g_nav_path.count;
        halt(NAV_DONE, NAV_OK);
        return;
    }
    if (!drive(1, out.v, out.w) && !tx_busy) {
        enter_recovery(NAV_TRANSPORT);
    }
}

void App_Navigation_Init(void)
{
    NavUsb_Reset();
    g_nav_path.count = 0;
    g_nav_profile.count = 0;
    g_navigation_state = NAV_IDLE;
    g_navigation_error = NAV_OK;
    g_navigation_plan_us = 0;
    g_navigation_cmd_v = g_navigation_cmd_w = g_navigation_profile_v = 0.0f;
    g_navigation_avoid_mode = 0U;
    g_navigation_replans = 0U;
    target = last_command = sequence = plan_sequence = 0;
    last_drive = last_status = last_preview = 0;
    status_pending = true;
    turn_tracking = false;
    replay_path = tx_busy = remote_press_seen = false;
    recovering_obstacle = false;
    replan_after_stop = false;
    recovery_can_coast = false;
    tracking_pose_revision = g_slam_pose_revision;
    goal_confirm_after_us = 0U;
    NavTracker_Reset(&tracker);
    NavLocalAvoid_Reset(&local_avoid);
    sync_tracker_config();
    App_NavigationPlan_ResetLocalMap();
    App_BuildMap_SetRayObserver(on_lidar_rays, NULL);
    tx_ready = R_SCI_B_UART_CallbackSet(&g_uart0_ctrl, tx_callback, NULL, NULL) == FSP_SUCCESS;
}

void App_Navigation_Poll(void)
{
    uint64_t now = gpt_get_timestamp_us();
    NavUsbCommand request;
    unsigned budget = 128;
    while (NavUsb_ReadCommand(&request, &budget)) handle_command(&request, now);

    if (g_navigation_state == NAV_IDLE) drive(0, 0, 0);
    else if (g_navigation_state == NAV_RUNNING) {
        if (tx_busy && now - tx_started >= TX_STALE_US) enter_recovery(NAV_TRANSPORT);
        else if (last_drive == 0U || now - last_drive >= TRACK_PERIOD_US) {
            float dt = (last_drive > 0U && now > last_drive)
                           ? (float)(now - last_drive) * 1e-6f
                           : 0.02f;
            last_drive = now;
            follow(dt, now);
        }
    } else if (g_navigation_state == NAV_RECOVERING) {
        recover_if_stopped(now);
    } else if (g_navigation_state == NAV_PLANNING) {
        plan_if_stopped(now);
    }
    else {
        if (g_nav_dynamic_avoid_enabled) {
            NavLocalMap_RebuildDynamic(&g_nav_local_map, (uint32_t)(now / 1000ULL));
        }
        /** 视觉模块接管底盘后不再下发制动，避免每个周期把视觉速度指令覆盖掉。 */
        if (!App_Vision_Active()) drive(2, 0, 0);
    }

    now = gpt_get_timestamp_us();
    if (status_pending || now - last_status >= 500000U) status();
    const uint64_t path_period = g_navigation_state == NAV_RUNNING ? 100000U : 500000U;
    if ((replay_path || g_navigation_state == NAV_PREVIEW) && now - last_preview >= path_period &&
        NavUsb_SendPath(plan_sequence, &g_nav_path)) {
        preview_sent = true;
        replay_path = false;
        last_preview = now;
    }
}

bool App_Navigation_VisionDrive(float v, float w)
{
    return drive(1, v, w);
}

float App_Navigation_Clearance(float max_distance)
{
    Pose pose;
    if (!App_BuildMap_GetRobotPose(&pose)) return 0.0f;
    if (g_nav_dynamic_avoid_enabled) {
        App_NavigationPlan_SyncLocalMap(pose, (uint32_t)(gpt_get_timestamp_us() / 1000ULL), false);
    }

    float limit = (max_distance < 0.0f) ? 0.0f : max_distance;
    for (float d = 0.0f; d <= limit; d += CLEARANCE_STEP_M) {
        if (App_NavigationPlan_CheckFootprint(pose.x + d * cosf(pose.theta),
                                              pose.y + d * sinf(pose.theta)) != NAV_FOOTPRINT_CLEAR) {
            return d;
        }
    }
    return limit;
}
