#include "app_buildmap.h"
#include "app_navigation.h"
#include "app_navigation_plan.h"
#include "nav_local_avoid.h"
#include "nav_usb_protocol.h"
#include "hal_data.h"
#include "stm32_data_process.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

int g_uart0_ctrl;
volatile bool g_timestamp_ready = true;
static bool connected = true, pose_ok = true, tx_complete, path_space = true;
static bool tx_write_ok = true, odom_frozen;
static uint64_t clock_us;
static uint64_t last_motion_frame_us;
static TimedPose odom_history[32];
static uint32_t odom_count;
static Pose robot;
static uint8_t rx[32], path_frame[12 + 8 * NAV_PATH_MAX_POINTS], reported_state, reported_error;
static unsigned rx_pos, rx_len, mode_out, path_frames, path_length;
static float velocity, angular, peak_velocity;
static bool simulate_inertia;
static unsigned simulated_brake_delay_cycles;
static float simulated_drive_deadband;
static float actual_velocity;
static const float goal_tolerance_m = 0.08f;
static void (*uart_callback)(uart_callback_args_t *);

static uint16_t checksum(const uint8_t *p, unsigned n)
{
    uint16_t crc = 0xffff;
    while (n--) {
        crc ^= *p++;
        for (unsigned i = 0; i < 8; ++i) crc = (crc >> 1) ^ ((crc & 1U) ? 0xa001U : 0U);
    }
    return crc;
}

uint64_t gpt_get_timestamp_us(void) { return clock_us; }
bool stm32_pose_at(uint64_t time_us, Stm32PoseDef *out)
{
    assert(time_us == clock_us);
    if (!pose_ok) return false;
    *out = (Stm32PoseDef){.timestamp = (uint32_t)(clock_us / 1000U),
                         .x = robot.x, .y = robot.y, .yaw = robot.theta};
    return true;
}
OdomMotionStatus stm32_odom_motion(uint64_t now, uint64_t max_age, OdomMotion *out)
{
    return pose_history_motion(odom_history, 32, odom_count, now, max_age, out);
}
bool Serial_debug_send(const uint8_t *p, uint32_t n) { (void)p; (void)n; return true; }
bool App_Vision_Active(void) { return false; }
bool UsbSerial_can_send(uint32_t n) { (void)n; return connected && path_space; }
bool UsbSerial_read(uint8_t *b)
{
    if (!connected || rx_pos == rx_len) return false;
    *b = rx[rx_pos++];
    return true;
}
bool UsbSerial_send(const uint8_t *p, uint32_t n)
{
    if (!connected) return false;
    assert(checksum(p + 2, n - 4) == (uint16_t)(p[n - 2] | p[n - 1] << 8));
    if (p[4] == 'N') {
        assert(n == 16);
        reported_state = p[8]; reported_error = p[9];
    } else if (p[4] == 'P') {
        assert(n <= sizeof(path_frame));
        memcpy(path_frame, p, n);
        path_length = n;
        ++path_frames;
    } else if (p[4] == 'M') {
        assert(n == 12702U && p[5] == 10);
    } else {
        assert(n >= 23U && n == (uint32_t)(23U + 8U * p[20]));
    }
    return true;
}
int R_SCI_B_UART_CallbackSet(void *ctrl, void (*callback)(uart_callback_args_t *), void *a, void *b)
{
    (void)ctrl; (void)a; (void)b;
    uart_callback = callback;
    return 0;
}
int R_SCI_B_UART_Write(void *ctrl, const uint8_t *f, uint32_t n)
{
    (void)ctrl;
    assert(!tx_complete && n == 18 && checksum(f + 2, 12) == (uint16_t)(f[14] | f[15] << 8));
    if (!tx_write_ok) return -1;
    last_motion_frame_us = clock_us;
    mode_out = f[5];
    memcpy(&velocity, f + 6, 4); memcpy(&angular, f + 10, 4);
    assert(fabsf(velocity) <= 1.05f && fabsf(angular) <= 4.50f);
    if (mode_out == 1 && velocity > peak_velocity) peak_velocity = velocity;
    if (mode_out != 1) velocity = angular = 0;
    tx_complete = true;
    return 0;
}

static void advance_chassis(void)
{
    clock_us += 20000;
    if (mode_out == 1 && clock_us - last_motion_frame_us > 350000U) {
        mode_out = 2;
        velocity = angular = 0.0f;
    }
    robot.theta += angular * 0.02f;
    if (simulate_inertia && mode_out == 2 && simulated_brake_delay_cycles > 0U) {
        --simulated_brake_delay_cycles;
    } else if (simulate_inertia) {
        const float dv = mode_out == 2 ? 0.45f * 0.02f : 1.80f * 0.02f;
        actual_velocity += fminf(dv, fmaxf(-dv, velocity - actual_velocity));
    } else {
        actual_velocity = fabsf(velocity) < simulated_drive_deadband ? 0.0f : velocity;
    }
    robot.x += actual_velocity * cosf(robot.theta) * 0.02f;
    robot.y += actual_velocity * sinf(robot.theta) * 0.02f;
    if (!odom_frozen) {
        odom_history[odom_count % 32U] = (TimedPose){
            .receive_us = clock_us,
            .pose = {.timestamp = (uint32_t)(clock_us / 1000U),
                     .x = robot.x, .y = robot.y, .yaw = robot.theta}};
        ++odom_count;
    }
    if (tx_complete) {
        tx_complete = false;
        uart_callback(&(uart_callback_args_t){.event = UART_EVENT_TX_COMPLETE});
    }
}

static void step(void)
{
    advance_chassis();
    App_Navigation_Poll();
}

static void command(uint8_t code, uint8_t seq, float x, float y, bool corrupt)
{
    unsigned payload = code == NAV_USB_PLAN ? 12 : 4;
    uint8_t data[18] = {0xa5, 0x5a, (uint8_t)payload, 0, 'N', 1, code, seq};
    if (code == NAV_USB_PLAN) { memcpy(data + 8, &x, 4); memcpy(data + 12, &y, 4); }
    uint16_t crc = checksum(data + 2, payload + 2);
    data[payload + 4] = (uint8_t)(crc ^ corrupt);
    data[payload + 5] = (uint8_t)(crc >> 8);
    memcpy(rx, data, payload + 6);
    rx_pos = 0; rx_len = 5;
    step();                  /* 首次只收到一部分命令。 */
    rx_len = payload + 6;
    step();
}

static void preview(uint8_t seq, float x, float y)
{
    unsigned before = path_frames;
    command(NAV_USB_PLAN, seq, x, y, false);
    assert(reported_state == NAV_PLANNING && mode_out == 2 && g_nav_path.count == 0);
    command(NAV_USB_PATH_RECEIVED, seq, 0, 0, false);
    for (unsigned i = 0; i < 50 && path_frames == before; ++i) step();
    assert(reported_state == NAV_PREVIEW && path_frames == before + 1 && mode_out == 2);
    assert(path_frame[5] == 1 && path_frame[6] == seq);
    unsigned count = path_frame[8] | path_frame[9] << 8;
    assert(count == (unsigned)g_nav_path.count && path_length == 12 + 8 * count);
    float first_x, last_x, last_y;
    memcpy(&first_x, path_frame + 10, 4);
    memcpy(&last_x, path_frame + 10 + 8 * (count - 1), 4);
    memcpy(&last_y, path_frame + 14 + 8 * (count - 1), 4);
    assert(fabsf(first_x - robot.x) < 0.0001f && last_x == x && last_y == y);
}

static void test_dynamic_start(void)
{
    robot = (Pose){0};
    App_Navigation_Init();
    preview(11, 0.0f, 1.2f);

    /* 冻结地图中已有的墙由静态层处理，雷达复测不能把它标成新增障碍。 */
    const Pose scanner = {0.02f, 0.02f, 0.0f};
    const Ray wall = {.distance = 0.44f, .hit = 1};
    const uint32_t now_ms = (uint32_t)(clock_us / 1000U);
    App_NavigationPlan_OnLidarRays(scanner, &wall, 1, now_ms);
    App_NavigationPlan_OnLidarRays(scanner, &wall, 1, now_ms);
    App_NavigationPlan_SyncLocalMap(scanner, now_ms, false);
    assert(App_NavigationPlan_QueryDynamicCost(0.46f, 0.02f) == NAV_COST_FREE);
    assert(App_NavigationPlan_QueryFusedCost(0.46f, 0.02f) == NAV_COST_LETHAL);
    assert(App_NavigationPlan_QueryFusedCost(0.58f, 0.02f) == NAV_COST_INSCRIBED);
    const uint8_t soft_cost = App_NavigationPlan_QueryFusedCost(0.62f, 0.02f);
    assert(soft_cost > NAV_COST_FREE && soft_cost < NAV_COST_INSCRIBED);
    assert(App_NavigationPlan_QueryFusedCost(0.66f, 0.02f) == NAV_COST_FREE);

    /* 起步前窗口内的真实障碍须保留其地图坐标，即使强刷静态层。 */
    const Pose shifted_scan = {0.02f, 0.10f, 0.0f};
    const Ray obstacle = {.angle = 1.5707963f, .distance = 0.15f, .hit = 1};
    App_NavigationPlan_ResetLocalMap();
    App_NavigationPlan_OnLidarRays(shifted_scan, &obstacle, 1, now_ms);
    App_NavigationPlan_SyncLocalMap(shifted_scan, now_ms, false);
    assert(App_NavigationPlan_QueryDynamicCost(0.02f, 0.25f) == NAV_COST_LETHAL);
    assert(!NavLocalMap_HasConfirmedObstacle(&g_nav_local_map, 0.02f, 0.25f));
    App_NavigationPlan_OnLidarRays(shifted_scan, &obstacle, 1, now_ms);
    App_NavigationPlan_SyncLocalMap(shifted_scan, now_ms, false);
    assert(NavLocalMap_HasConfirmedObstacle(&g_nav_local_map, 0.02f, 0.25f));
    App_Navigation_OnRemoteStart(30, 1000);
    assert(App_NavigationPlan_QueryDynamicCost(0.02f, 0.25f) == NAV_COST_LETHAL);
    assert(g_navigation_state == NAV_RUNNING);

    App_NavigationPlan_ClearLocalDynamic();
    for (unsigned i = 0; i < 20; ++i) step();
    assert(g_navigation_state == NAV_RUNNING && mode_out == 1 && angular > 0.0f);
    for (unsigned i = 0; i < 200 && hypotf(robot.x, robot.y) < 0.05f; ++i) step();
    assert(g_navigation_state == NAV_RUNNING && hypotf(robot.x, robot.y) >= 0.05f);
}

static void test_blocked_start(bool persistent)
{
    robot = (Pose){.x = 0.02f, .theta = 1.5707963f};
    App_Navigation_Init();
    preview(12, robot.x, 1.2f);
    const unsigned path_count = (unsigned)g_nav_path.count;
    const Ray near_hit = {.distance = 0.15f, .hit = 1};
    const Pose forward_scanner = {0.02f, 0.0f, robot.theta};
    const uint32_t hit_ms = (uint32_t)(clock_us / 1000U);
    App_NavigationPlan_OnLidarRays(forward_scanner, &near_hit, 1, hit_ms);
    App_NavigationPlan_OnLidarRays(forward_scanner, &near_hit, 1, hit_ms);
    App_Navigation_OnRemoteStart(31, 1100);
    for (unsigned i = 0; i < 85 && g_navigation_replans == 0U; ++i) {
        App_NavigationPlan_OnLidarRays(forward_scanner, &near_hit, 1, (uint32_t)(clock_us / 1000U));
        step();
        assert(g_navigation_state == NAV_RUNNING && mode_out == 2);
    }
    assert(g_navigation_replans == 1 && (unsigned)g_nav_path.count == path_count);

    if (persistent) {
        /* 模拟阻塞持续超过旧的三次上限，且上位机已断开。 */
        connected = false;
        for (unsigned i = 0; i < 600 && g_navigation_replans < 5U; ++i) {
            App_NavigationPlan_OnLidarRays(forward_scanner, &near_hit, 1, (uint32_t)(clock_us / 1000U));
            step();
            assert((g_navigation_state == NAV_RUNNING || g_navigation_state == NAV_RECOVERING) && mode_out == 2);
        }
        assert(g_navigation_state == NAV_RECOVERING && g_navigation_error == NAV_OBSTACLE);
        assert(g_navigation_replans == 5U && (unsigned)g_nav_path.count == path_count);
    } else {
        for (unsigned i = 0; i < 24U; ++i) step();
        assert(g_navigation_error == NAV_WAIT_LIDAR && mode_out == 2 && g_navigation_replans == 1U);
    }

    /* 通过定位模式的真实射线回调喂入扫描，模拟障碍移开。 */
    App_BuildMap_SetSlamEnabled(true);
    App_BuildMap_SetLocalizationMode(true);
    connected = false;
    const unsigned replans_while_blocked = g_navigation_replans;
    const uint64_t clear_start = clock_us;
    const OnePointDef clear = {.distance = 3000U};
    if (!persistent) {
        const Stm32PoseDef stopped = {.x = robot.x, .y = robot.y, .yaw = robot.theta};
        App_BuildMap_OnPoints(&clear, 1, &stopped, clock_us - 300000U);
        step();
        assert(g_navigation_error == NAV_WAIT_LIDAR && mode_out == 2);
    }
    bool resumed = false;
    for (unsigned i = 0; i < 500 && g_navigation_state != NAV_DONE; ++i) {
        const Stm32PoseDef scanner = {.x = robot.x, .y = robot.y, .yaw = robot.theta};
        const uint32_t observed_ms = (uint32_t)(clock_us / 1000U);
        App_BuildMap_OnPoints(&clear, 1, &scanner, clock_us);
        assert(g_nav_local_map.last_lidar_update_ms == observed_ms);
        assert(g_navigation_state == NAV_RUNNING || g_navigation_state == NAV_RECOVERING);
        step();
        if (!resumed && mode_out == 1 && velocity > 0.0f) {
            assert(clock_us - clear_start <= 420000U);
            assert(g_navigation_replans == replans_while_blocked && (unsigned)g_nav_path.count == path_count);
            resumed = true;
        }
    }
    App_BuildMap_SetSlamEnabled(false);
    connected = true;
    assert(resumed && g_navigation_state == NAV_DONE && fabsf(robot.y - 1.2f) <= goal_tolerance_m);
}

typedef enum { DROP_POSE, FREEZE_ODOMETRY, DROP_MOTION_TX } FeedbackFault;

static void test_feedback_recovery(FeedbackFault fault)
{
    robot = (Pose){.theta = 1.5707963f};
    App_Navigation_Init();
    preview(18, 0.0f, 2.0f);
    App_Navigation_OnRemoteStart(36, 1500);
    connected = false;
    for (unsigned i = 0; i < 100 && robot.y < 0.30f; ++i) step();
    assert(g_navigation_state == NAV_RUNNING && robot.y >= 0.30f);

    pose_ok = fault != DROP_POSE;
    odom_frozen = fault == FREEZE_ODOMETRY;
    tx_write_ok = fault != DROP_MOTION_TX;
    for (unsigned i = 0; i < 30; ++i) step();
    assert(g_navigation_state == NAV_RECOVERING && mode_out == 2 && g_navigation_replans == 0U);
    const NavigationError expected = fault == DROP_MOTION_TX ? NAV_TRANSPORT :
                                     (fault == FREEZE_ODOMETRY ? NAV_ODOM_STALE : NAV_NO_POSE);
    assert(g_navigation_error == expected);

    pose_ok = tx_write_ok = true;
    odom_frozen = false;
    for (unsigned i = 0; i < 15; ++i) {
        step();
        assert(g_navigation_state == NAV_RECOVERING && mode_out == 2);
    }
    for (unsigned i = 0; i < 650 && g_navigation_state != NAV_DONE; ++i) {
        assert(g_navigation_state == NAV_RUNNING || g_navigation_state == NAV_RECOVERING);
        step();
    }
    connected = true;
    assert(g_navigation_state == NAV_DONE && g_navigation_replans == 1U &&
           hypotf(robot.x, robot.y - 2.0f) <= goal_tolerance_m);
}

static void test_feedback_survives_late_poll(void)
{
    robot = (Pose){.theta = 1.5707963f};
    App_Navigation_Init();
    preview(20, 0.0f, 2.0f);
    App_Navigation_OnRemoteStart(39, 1800);
    step();
    assert(g_navigation_state == NAV_RUNNING && mode_out == 1);

    /* Simulate laser work delaying the control poll while DMA continues receiving odometry. */
    for (unsigned i = 0; i < 3; ++i) {
        for (unsigned tick = 0; tick < 12; ++tick) advance_chassis();
        App_Navigation_Poll();
        assert(g_navigation_state == NAV_RUNNING && mode_out == 1);
    }

    odom_frozen = true;
    for (unsigned tick = 0; tick < 12; ++tick) advance_chassis();
    App_Navigation_Poll();
    assert(g_navigation_state == NAV_RECOVERING && mode_out == 2 && reported_error == NAV_ODOM_STALE);

    odom_frozen = false;
    step();
    assert(g_navigation_state == NAV_RECOVERING && reported_error == NAV_ODOM_SPEED_UNAVAILABLE);
    for (unsigned i = 0; i < 3; ++i) {
        for (unsigned tick = 0; tick < 12; ++tick) advance_chassis();
        App_Navigation_Poll();
    }
    assert(g_navigation_state == NAV_RUNNING && g_navigation_replans == 1U);
    for (unsigned i = 0; i < 600 && g_navigation_state != NAV_DONE; ++i) step();
    assert(g_navigation_state == NAV_DONE && g_navigation_replans == 1U);
}

static void test_start_before_preview(bool initial_pose_lost)
{
    robot = (Pose){.theta = 1.5707963f};
    App_Navigation_Init();
    pose_ok = !initial_pose_lost;
    command(NAV_USB_PLAN, 19, 0, 1.2f, false);
    assert(g_navigation_state == NAV_PLANNING && g_nav_path.count == 0);
    if (initial_pose_lost) {
        for (unsigned i = 0; i < 25; ++i) step();
        assert(g_navigation_state == NAV_ERROR && g_navigation_error == NAV_NO_POSE);
    }
    App_Navigation_OnRemoteStart(37, 1600);
    assert(g_navigation_state == NAV_RECOVERING);
    connected = false;
    pose_ok = true;
    for (unsigned i = 0; i < 500 && g_navigation_state != NAV_DONE; ++i) step();
    connected = true;
    assert(g_navigation_state == NAV_DONE && hypotf(robot.x, robot.y - 1.2f) <= goal_tolerance_m);
}

static void test_normal_cruise(bool introduce_obstacle)
{
    robot = (Pose){.theta = 1.5707963f};
    App_Navigation_Init();
    preview(13, 0.0f, 4.0f);
    peak_velocity = 0.0f;
    App_Navigation_OnRemoteStart(32, 1200);
    const Ray hit = {.distance = 0.85f, .hit = 1};
    if (introduce_obstacle) {
        const uint32_t hit_ms = (uint32_t)(clock_us / 1000U);
        App_NavigationPlan_OnLidarRays(robot, &hit, 1, hit_ms);
        App_NavigationPlan_OnLidarRays(robot, &hit, 1, hit_ms);
        step();
        assert(g_navigation_state == NAV_RUNNING && mode_out == 1 && velocity > 0.0f);
        assert(g_navigation_avoid_mode == 0U);
        App_NavigationPlan_ClearLocalDynamic();
    }
    for (unsigned i = 0; i < 120 && g_navigation_state == NAV_RUNNING && peak_velocity < 0.64f; ++i) {
        step();
    }
    assert(g_navigation_state == NAV_RUNNING && peak_velocity >= 0.64f && peak_velocity <= 0.65f);

    if (introduce_obstacle) {
        simulate_inertia = true;
        const Ray stop_hit = {.distance = 0.85f, .hit = 1};
        const float obstacle_y = robot.y + stop_hit.distance;
        const uint32_t hit_ms = (uint32_t)(clock_us / 1000U);
        App_NavigationPlan_OnLidarRays(robot, &stop_hit, 1, hit_ms);
        step();
        assert(g_navigation_state == NAV_RUNNING && mode_out == 2 && velocity == 0.0f);
        assert(actual_velocity > 0.60f);
        for (unsigned i = 0; i < 100 && actual_velocity > 0.0f; ++i) {
            const Ray wall = {.distance = obstacle_y - robot.y, .hit = 1};
            App_NavigationPlan_OnLidarRays(robot, &wall, 1, (uint32_t)(clock_us / 1000U));
            step();
            assert(mode_out == 2 && robot.y + NAV_BODY_RADIUS_M < obstacle_y);
        }
        assert(actual_velocity == 0.0f && obstacle_y - robot.y > NAV_BODY_RADIUS_M + NAV_BRAKE_MARGIN_M);
        simulate_inertia = false;
        return;
    }

    for (unsigned i = 0; i < 400 && g_navigation_state == NAV_RUNNING; ++i) step();
    assert(g_navigation_state == NAV_DONE && mode_out == 2 && fabsf(robot.y - 4.0f) <= goal_tolerance_m);
}

static void test_short_straight(void)
{
    robot = (Pose){.theta = 1.5707963f};
    App_Navigation_Init();
    preview(22, 0.0f, 1.6f);
    peak_velocity = 0.0f;
    App_Navigation_OnRemoteStart(41, 2000);
    const Ray clear = {.distance = 3.0f};
    for (unsigned i = 0; i < 200 && g_navigation_state == NAV_RUNNING; ++i) {
        App_NavigationPlan_OnLidarRays(robot, &clear, 1, (uint32_t)(clock_us / 1000U));
        step();
    }
    assert(peak_velocity >= 1.04f && peak_velocity <= NAV_CHASSIS_MAX_LINEAR_MPS);
    assert(g_navigation_state == NAV_DONE && fabsf(robot.y - 1.6f) <= goal_tolerance_m);
}

static uint8_t detour_wall_cost(float x, float y, void *ctx)
{
    (void)y;
    return x >= *(const float *)ctx ? NAV_COST_INSCRIBED : NAV_COST_FREE;
}

static void test_detour_collision_authority(void)
{
    static NavPath path;
    static NavVelocityProfile profile;
    for (unsigned i = 0; i <= 95; ++i) {
        NavPath_AddPoint(&path, i * 0.04f, 0.0f, 0.0f);
    }
    assert(NavVelocityProfile_Build(&path, NULL, NULL, &profile));
    NavLocalAvoid avoid;
    NavLocalAvoid_Reset(&avoid);
    avoid.mode = NAV_AVOID_DETOUR;
    const Pose pose = {1.0f, 0.20f, -0.20f};
    unsigned target = 25U;
    NavAvoidOutput out;
    /* 全局跟踪圆弧受阻时，可用的局部轨迹应继续执行。 */
    float wall_x = 3.5f;
    NavLocalAvoid_Step(&avoid, &path, &profile, pose, 0.47f, 0.0f, 0.47f, 0.02f, true,
                       &target, detour_wall_cost, &wall_x, NULL, &out);
    assert(out.mode == NAV_AVOID_DETOUR && out.action == NAV_AVOID_ACTION_DRIVE);
    assert(out.v >= 0.49f && out.v <= 0.50f);

    /* 局部绕行前方被堵时，即便全局跟踪未报障也应按实测速度制动。 */
    wall_x = 1.20f;
    NavLocalAvoid_Step(&avoid, &path, &profile, pose, 0.25f, 0.0f, 0.47f, 0.02f, false,
                       &target, detour_wall_cost, &wall_x, NULL, &out);
    assert(out.mode == NAV_AVOID_WAIT && out.action == NAV_AVOID_ACTION_BRAKE && out.v == 0.0f);

    /* 横移持续超过看门狗时间，随后在同一区域来回时仍应触发重规划。 */
    NavLocalAvoid_Reset(&avoid);
    avoid.mode = NAV_AVOID_DETOUR;
    Pose lateral_pose = {1.0f, 0.20f, 1.5707963f};
    wall_x = 3.5f;
    for (unsigned i = 0; i < 175U; ++i) {
        lateral_pose.y += 0.0036f;
        NavLocalAvoid_Step(&avoid, &path, &profile, lateral_pose, 0.18f, 0.0f, 0.18f, 0.02f, true,
                           &target, detour_wall_cost, &wall_x, NULL, &out);
        assert(out.mode == NAV_AVOID_DETOUR && out.action == NAV_AVOID_ACTION_DRIVE);
    }
    const float reached_y = lateral_pose.y;
    for (unsigned i = 0; i < 160U && avoid.mode == NAV_AVOID_DETOUR; ++i) {
        lateral_pose.y = reached_y - ((i & 1U) ? 0.04f : 0.0f);
        NavLocalAvoid_Step(&avoid, &path, &profile, lateral_pose, 0.0f, 0.0f, 0.0f, 0.02f, true,
                           &target, detour_wall_cost, &wall_x, NULL, &out);
    }
    assert(avoid.mode == NAV_AVOID_SCAN && out.action == NAV_AVOID_ACTION_BRAKE);
}

static void test_full_speed_with_live_lidar(void)
{
    robot = (Pose){.theta = 1.5707963f};
    App_Navigation_Init();
    preview(21, 0.0f, 6.0f);
    App_Navigation_OnRemoteStart(40, 1900);
    const Ray clear = {.distance = 3.0f};
    for (unsigned i = 0; i < 120 && actual_velocity < 1.04f; ++i) {
        App_NavigationPlan_OnLidarRays(robot, &clear, 1, (uint32_t)(clock_us / 1000U));
        step();
    }
    assert(g_navigation_state == NAV_RUNNING && actual_velocity >= 1.04f &&
           actual_velocity <= NAV_CHASSIS_MAX_LINEAR_MPS);

    // 暂停雷达更新时降速，恢复更新后继续同一导航任务。
    for (unsigned i = 0; i < 12; ++i) {
        const float previous_v = velocity;
        step();
        assert(mode_out == 1 && previous_v - velocity <= 0.051f);
    }
    assert(g_navigation_state == NAV_RUNNING && mode_out == 1 && velocity <= 0.65f);
    for (unsigned i = 0; i < 90 && actual_velocity < 1.04f; ++i) {
        App_NavigationPlan_OnLidarRays(robot, &clear, 1, (uint32_t)(clock_us / 1000U));
        step();
    }
    assert(g_navigation_state == NAV_RUNNING && actual_velocity >= 1.04f);

    // 突现的障碍进入全速停车范围时立即制动并停在安全余量之外。
    const Ray first_hit = {.distance = 1.76f, .hit = 1};
    const float wall_y = robot.y + first_hit.distance;
    simulate_inertia = true;
    App_NavigationPlan_OnLidarRays(robot, &first_hit, 1, (uint32_t)(clock_us / 1000U));
    step();
    assert(g_navigation_state == NAV_RUNNING && mode_out == 2 && velocity == 0.0f);
    assert(g_navigation_avoid_mode == NAV_AVOID_SCAN && g_navigation_replans == 0U);
    simulated_brake_delay_cycles = 10U; /* 底盘收到制动后再滑行 0.20 s。 */
    for (unsigned i = 0; i < 150 && actual_velocity > 0.0f; ++i) {
        const Ray wall = {.distance = wall_y - robot.y, .hit = 1};
        App_NavigationPlan_OnLidarRays(robot, &wall, 1, (uint32_t)(clock_us / 1000U));
        step();
        assert(mode_out == 2 && robot.y + NAV_BODY_RADIUS_M < wall_y);
        if (actual_velocity > 0.04f) assert(g_navigation_replans == 0U);
    }
    assert(actual_velocity == 0.0f && wall_y - robot.y > NAV_BODY_RADIUS_M + NAV_BRAKE_MARGIN_M);
    simulate_inertia = false;

    // 障碍移开后沿用原比赛任务，无需再发 START。
    for (unsigned i = 0; i < 450 && g_navigation_state != NAV_DONE; ++i) {
        assert(g_navigation_state == NAV_RUNNING || g_navigation_state == NAV_RECOVERING);
        App_NavigationPlan_OnLidarRays(robot, &clear, 1, (uint32_t)(clock_us / 1000U));
        step();
    }
    assert(g_navigation_state == NAV_DONE && fabsf(robot.y - 6.0f) <= goal_tolerance_m);
}

static void test_collision_recovery(bool rear_blocked)
{
    robot = (Pose){0.02f, 0.02f, 1.5707963f};
    App_Navigation_Init();
    preview(17, robot.x, 3.0f);
    App_Navigation_OnRemoteStart(35, 1450);
    for (unsigned i = 0; i < 150 && robot.y < 0.55f; ++i) step();
    assert(robot.y >= 0.55f && velocity > 0.5f);

    const Ray first_hit = {.distance = 0.30f, .hit = 1};
    const float wall_y = robot.y + first_hit.distance;
    App_NavigationPlan_OnLidarRays(robot, &first_hit, 1, (uint32_t)(clock_us / 1000U));
    step();
    assert(g_navigation_avoid_mode == NAV_AVOID_SCAN && mode_out == 2);

    /* 模拟制动重扫期间继续滑行，车头进入障碍膨胀区。 */
    const float contact_y = wall_y - 0.10f;
    robot.y = contact_y;
    const float rear_wall_y = contact_y - 0.22f;
    bool reversed = false;
    unsigned braked_cycles = 0;
    for (unsigned i = 0; i < 250 && g_navigation_state == NAV_RUNNING && g_navigation_replans == 0U; ++i) {
        Pose scanner = robot;
        scanner.y -= 0.10f;
        const Ray front = {.distance = wall_y - scanner.y, .hit = 1};
        const uint32_t now_ms = (uint32_t)(clock_us / 1000U);
        App_NavigationPlan_OnLidarRays(scanner, &front, 1, now_ms);
        if (rear_blocked) {
            const Ray rear = {.angle = 3.14159265f, .distance = robot.y - rear_wall_y, .hit = 1};
            App_NavigationPlan_OnLidarRays(robot, &rear, 1, now_ms);
        }
        step();
        if (velocity < 0.0f) {
            assert(!rear_blocked && braked_cycles >= 8U && g_navigation_avoid_mode == NAV_AVOID_BACKUP);
            reversed = true;
        } else if (!reversed) {
            assert(mode_out == 2);
            ++braked_cycles;
        }
    }
    assert(g_navigation_replans == 1U);
    if (rear_blocked) {
        assert(!reversed && robot.y == contact_y && mode_out == 2);
    } else {
        assert(reversed && robot.y <= contact_y - 0.30f && mode_out == 2);
    }
}

static void test_goal_without_final_heading(void)
{
    robot = (Pose){.theta = 1.5707963f};
    App_Navigation_Init();
    preview(14, 0.07f, 0.0f);
    assert(g_nav_path.count > 1);
    App_Navigation_OnRemoteStart(33, 1300);
    assert(g_navigation_state == NAV_RUNNING);

    const Ray hit = {.angle = -1.5707963f, .distance = 0.18f, .hit = 1};
    const uint32_t hit_ms = (uint32_t)(clock_us / 1000U);
    App_NavigationPlan_OnLidarRays(robot, &hit, 1, hit_ms);
    App_NavigationPlan_OnLidarRays(robot, &hit, 1, hit_ms);
    step();
    assert(g_navigation_state == NAV_DONE && mode_out == 2 && angular == 0.0f);
    assert(fabsf(robot.theta - 1.5707963f) < 1e-4f);
}

static void test_static_clear_evidence(void)
{
    App_Navigation_Init();
    const Pose scanner = {0.02f, 0.02f, 0.0f};
    const Ray through = {.distance = 0.80f, .hit = 1};
    const Ray wall = {.distance = 0.44f, .hit = 1};
    const int gx = BUILD_MAP_WIDTH / 2 + 11;
    const int gy = BUILD_MAP_HEIGHT / 2;
    const uint32_t now_ms = (uint32_t)(clock_us / 1000U);

    for (unsigned i = 0; i < 6; ++i) {
        App_NavigationPlan_OnLidarRays(scanner, &through, 1, now_ms);
    }
    App_NavigationPlan_OnLidarRays(scanner, &through, 1, now_ms + 100);
    App_NavigationPlan_SyncLocalMap(scanner, now_ms + 100, false);
    assert(!NavLocalMap_IsStaticCleared(&g_nav_local_map, gx, gy));
    App_NavigationPlan_OnLidarRays(scanner, &through, 1, now_ms + 200);
    const Pose shifted = {0.30f, 0.02f, 0.0f};
    App_NavigationPlan_SyncLocalMap(shifted, now_ms + 200, false);
    assert(NavLocalMap_IsStaticCleared(&g_nav_local_map, gx, gy));
    assert(App_NavigationPlan_QueryFusedCost(0.46f, 0.02f) != NAV_COST_LETHAL);
    assert(g_build_map_cells[gy * BUILD_MAP_WIDTH + gx].log_odds == 3.0f);

    App_NavigationPlan_OnLidarRays(scanner, &wall, 1, now_ms + 201);
    App_NavigationPlan_SyncLocalMap(scanner, now_ms + 201, false);
    assert(!NavLocalMap_IsStaticCleared(&g_nav_local_map, gx, gy));
    assert(App_NavigationPlan_QueryFusedCost(0.46f, 0.02f) == NAV_COST_LETHAL);
    for (unsigned i = 3; i <= 5; ++i) {
        App_NavigationPlan_OnLidarRays(scanner, &through, 1, now_ms + 100 * i);
    }
    App_NavigationPlan_SyncLocalMap(scanner, now_ms + 500, false);
    assert(NavLocalMap_IsStaticCleared(&g_nav_local_map, gx, gy));
    App_NavigationPlan_SyncLocalMap(scanner, now_ms + 3600, false);
    assert(!NavLocalMap_IsStaticCleared(&g_nav_local_map, gx, gy));
    assert(App_NavigationPlan_QueryFusedCost(0.46f, 0.02f) == NAV_COST_LETHAL);
}

typedef enum { SIDE_OPEN, SIDE_CLEARED_BY_LIDAR, SIDE_BLOCKED } SidePassage;

static void test_moving_bypass(void)
{
    for (unsigned i = 0; i < BUILD_MAP_CELLS; ++i) {
        g_build_map_cells[i] = (Cell){.observed = 1, .log_odds = -1.0f};
    }
    const float center_x = 0.02f, cone_y = 1.66f, goal_y = 3.6f;
    robot = (Pose){center_x, 0.02f, 1.5707963f};
    App_Navigation_Init();
    preview(22, robot.x, goal_y);
    App_Navigation_OnRemoteStart(45, 2150);
    simulate_inertia = true;
    connected = false;
    bool switched_while_moving = false;
    bool passed_cone = false;
    bool slowed_before_switch = false;

    for (unsigned i = 0; i < 600 && g_navigation_state != NAV_DONE; ++i) {
        Ray rays[3];
        for (int j = 0; j < 3; ++j) {
            const float dx = center_x + 0.04f * (j - 1) - robot.x;
            const float dy = cone_y - robot.y;
            rays[j] = (Ray){atan2f(dy, dx) - robot.theta, hypotf(dx, dy), 1};
        }
        App_NavigationPlan_OnLidarRays(robot, rays, 3, (uint32_t)(clock_us / 1000U));
        const float previous_v = velocity;
        const float previous_w = angular;
        const float previous_y = robot.y;
        const unsigned previous_replans = g_navigation_replans;
        step();
        assert(g_navigation_state == NAV_RUNNING || g_navigation_state == NAV_DONE);
        assert(App_NavigationPlan_CheckFootprint(robot.x, robot.y) == NAV_FOOTPRINT_CLEAR);
        if (g_navigation_state == NAV_RUNNING && (mode_out != 1 || velocity <= 0.0f)) {
            fprintf(stderr, "Moving bypass interrupted at step %u pose=(%.3f,%.3f,%.3f), speed %.3f, yaw rate %.3f, mode %u, avoidance %u, replans %lu\n",
                    i, robot.x, robot.y, robot.theta, previous_v, previous_w, mode_out,
                    g_navigation_avoid_mode, (unsigned long)g_navigation_replans);
        }
        if (g_navigation_state == NAV_RUNNING) assert(mode_out == 1 && velocity > 0.0f);
        if (previous_replans == 0U && previous_v - velocity > 0.005f) slowed_before_switch = true;
        if (g_navigation_replans > previous_replans) {
            assert(!switched_while_moving && actual_velocity > 0.12f && mode_out == 1);
            assert(fabsf(velocity - previous_v) <= 0.055f && fabsf(angular - previous_w) <= 0.25f);
            switched_while_moving = true;
        }
        if (previous_y < cone_y && robot.y >= cone_y) {
            assert(fabsf(robot.x - center_x) > NAV_BODY_RADIUS_M + 0.04f);
            passed_cone = true;
        }
    }
    simulate_inertia = false;
    connected = true;
    assert(slowed_before_switch && switched_while_moving && passed_cone && g_navigation_replans == 1U);
    assert(g_navigation_state == NAV_DONE && hypotf(robot.x - center_x, robot.y - goal_y) <= goal_tolerance_m);
}

static void test_global_detour(SidePassage side)
{
    const int center_x = BUILD_MAP_WIDTH / 2;
    const int wall_y = BUILD_MAP_HEIGHT / 2 + 21;
    const float wall_y_m = (21.0f + 0.5f) * BUILD_MAP_RESOLUTION;
    const float goal_y = 1.70f;
    for (unsigned i = 0; i < BUILD_MAP_CELLS; ++i) {
        g_build_map_cells[i].observed = 1;
        g_build_map_cells[i].log_odds = -1.0f;
    }
    for (int gx = 0; gx < BUILD_MAP_WIDTH; ++gx) {
        const int x = gx - center_x;
        const bool main_opening = x >= -6 && x <= 6;
        const bool side_opening = x >= -32 && x <= -16;
        if (!main_opening && (side != SIDE_OPEN || !side_opening)) {
            g_build_map_cells[wall_y * BUILD_MAP_WIDTH + gx].log_odds = 3.0f;
        }
    }

    robot = (Pose){0.02f, 0.02f, 1.5707963f};
    App_Navigation_Init();
    preview(16, robot.x, goal_y);
    for (int i = 0; i < g_nav_path.count; ++i) assert(fabsf(g_nav_path.points[i].x) < 0.10f);
    const unsigned initial_frames = path_frames;
    App_Navigation_OnRemoteStart(34, 1400);
    bool crossed_side_opening = false;
    bool reported_detour = false;
    uint64_t first_brake_at = 0U;

    for (unsigned i = 0; i < 1200 && g_navigation_state != NAV_DONE; ++i) {
        assert(g_navigation_state == NAV_RUNNING || g_navigation_state == NAV_RECOVERING);
        Ray rays[43];
        int n = 0;
        for (int x = -6; x <= 6; ++x) {
            const float dx = (x + 0.5f) * BUILD_MAP_RESOLUTION - robot.x;
            const float dy = wall_y_m - robot.y;
            const Ray hit = {atan2f(dy, dx) - robot.theta, hypotf(dx, dy), 1};
            rays[n++] = hit;
            rays[n++] = hit;
        }
        if (side == SIDE_CLEARED_BY_LIDAR) {
            for (int x = -32; x <= -16; ++x) {
                const float dx = (x + 0.5f) * BUILD_MAP_RESOLUTION - robot.x;
                const float dy = wall_y_m - robot.y;
                rays[n++] = (Ray){atan2f(dy, dx) - robot.theta, hypotf(dx, dy) + 0.12f, 0};
            }
        }
        App_NavigationPlan_OnLidarRays(robot, rays, n, (uint32_t)(clock_us / 1000U));
        const float previous_y = robot.y;
        const unsigned previous_replans = g_navigation_replans;
        step();
        assert(App_NavigationPlan_CheckFootprint(robot.x, robot.y) == NAV_FOOTPRINT_CLEAR);
        if (g_navigation_replans == 0U && g_navigation_avoid_mode == NAV_AVOID_SCAN && first_brake_at == 0U) {
            first_brake_at = clock_us;
        }
        if (first_brake_at != 0U && previous_replans == 0U) {
            assert(mode_out == 2 && angular == 0.0f);
        }
        if (g_navigation_replans > previous_replans) {
            assert(mode_out == 2);
            if (previous_replans == 0U) {
                assert(first_brake_at != 0U && clock_us - first_brake_at <= 250000U);
                if (side == SIDE_OPEN) assert(g_nav_path.points[g_nav_path.count / 2].x < -0.63f);
            }
        }
        if (path_frames > initial_frames) {
            assert(path_frame[6] == 16);
            reported_detour = true;
        }
        if (previous_y < wall_y_m && robot.y >= wall_y_m) {
            assert(robot.x < -0.63f && robot.x > -1.29f);
            crossed_side_opening = true;
        }
        if (side == SIDE_BLOCKED && g_navigation_replans >= 5U) break;
    }
    if (side == SIDE_BLOCKED) {
        assert(g_navigation_state == NAV_RECOVERING && reported_error == NAV_NO_ROUTE && mode_out == 2);
        assert(g_navigation_replans == 5U && !reported_detour && !crossed_side_opening);
        return;
    }
    if (g_navigation_state != NAV_DONE) {
        fprintf(stderr, "Detour: side=%d state=%d error=%d replans=%lu pose=(%f,%f,%f)\n",
                side, g_navigation_state, g_navigation_error,
                (unsigned long)g_navigation_replans, robot.x, robot.y, robot.theta);
    }
    assert(g_navigation_replans > 0U && reported_detour && crossed_side_opening);
    assert(g_navigation_state == NAV_DONE && hypotf(robot.x - 0.02f, robot.y - goal_y) <= goal_tolerance_m);
}

static void test_corridor_inflation(void)
{
    robot = (Pose){.x = 0.02f, .y = 0.02f};
    App_Navigation_Init();
    const unsigned center_y = BUILD_MAP_HEIGHT / 2U;
    const unsigned center_x = BUILD_MAP_WIDTH / 2U;
    for (unsigned y = 0; y < BUILD_MAP_HEIGHT; ++y) {
        const bool wall = y == center_y - 4U || y == center_y + 4U;
        for (unsigned x = 0; x < BUILD_MAP_WIDTH; ++x) {
            Cell *cell = &g_build_map_cells[y * BUILD_MAP_WIDTH + x];
            cell->observed = 1;
            cell->log_odds = wall ? 3.0f : -1.0f;
        }
    }
    const float goal_x = 3.42f;
    preview(15, goal_x, robot.y);
    const uint8_t center = g_build_map_obstacles[center_y * BUILD_MAP_WIDTH + center_x];
    const uint8_t near = g_build_map_obstacles[(center_y + 8U) * BUILD_MAP_WIDTH + center_x];
    const uint8_t beyond = g_build_map_obstacles[(center_y + 9U) * BUILD_MAP_WIDTH + center_x];
    assert(center > NAV_COST_FREE && center < NAV_COST_INSCRIBED);
    assert(near > NAV_COST_FREE && near < NAV_COST_INSCRIBED && beyond == NAV_COST_FREE);
    assert(g_nav_profile.v_limit[g_nav_profile.count / 2] >= 1.04f);
    App_NavigationPlan_SyncLocalMap(robot, (uint32_t)(clock_us / 1000U), true);
    const uint8_t local_inside = App_NavigationPlan_QueryFusedCost(robot.x, robot.y + 0.04f);
    const uint8_t local_near = App_NavigationPlan_QueryFusedCost(robot.x, robot.y + 0.32f);
    assert(local_inside >= NAV_COST_INSCRIBED && local_near > NAV_COST_FREE && local_near < NAV_COST_INSCRIBED);
    assert(App_NavigationPlan_QueryFusedCost(robot.x, robot.y + 0.36f) == NAV_COST_FREE);

    App_Navigation_OnRemoteStart(34, 1400);
    simulated_drive_deadband = 0.12f;
    step();
    assert(mode_out == 1 && velocity >= simulated_drive_deadband);
    float fastest = 0.0f;
    for (unsigned i = 0; i < 300 && robot.x < 2.10f; ++i) {
        const Ray side_walls[] = {{.angle = 1.5707963f, .distance = 0.16f, .hit = 1},
                                  {.angle = -1.5707963f, .distance = 0.16f, .hit = 1}};
        App_NavigationPlan_OnLidarRays(robot, side_walls, 2, (uint32_t)(clock_us / 1000U));
        const float previous_v = velocity;
        step();
        assert(g_navigation_state == NAV_RUNNING && mode_out == 1);
        assert(velocity + 0.001f >= previous_v);
        fastest = fmaxf(fastest, velocity);
    }
    assert(robot.x >= 2.10f && fastest >= 1.04f && g_navigation_replans == 0U);
    simulated_drive_deadband = 0.0f;
    for (unsigned i = 0; i < 600 && g_navigation_state == NAV_RUNNING; ++i) step();
    assert(g_navigation_state == NAV_DONE && fabsf(robot.x - goal_x) <= goal_tolerance_m);
}

static void test_expanded_map_navigation(void)
{
    for (unsigned i = 0; i < BUILD_MAP_CELLS; ++i) {
        g_build_map_cells[i].observed = 1;
        g_build_map_cells[i].log_odds = -1.0f;
    }
    robot = (Pose){.x = -8.6f, .y = -8.6f};
    App_Navigation_Init();
    preview(21, 8.6f, 8.6f);
    assert(g_nav_profile.total_length_m > 24.0f);
    assert(App_NavigationPlan_CheckFootprint(-9.1f, 0.0f) == NAV_FOOTPRINT_OUTSIDE);
    assert(App_NavigationPlan_CheckFootprint(0.0f, -9.1f) == NAV_FOOTPRINT_OUTSIDE);
    assert(App_NavigationPlan_CheckFootprint(0.0f, 9.1f) == NAV_FOOTPRINT_OUTSIDE);
}

int main(void)
{
    App_BuildMap_Init();
    App_BuildMap_SetSlamEnabled(false);
    const OnePointDef ray = {.distance = 1000};
    const Stm32PoseDef origin = {0};
    App_BuildMap_OnPoints(&ray, 1, &origin, clock_us);
    for (unsigned i = 0; i < BUILD_MAP_CELLS; ++i) {
        g_build_map_cells[i].observed = 1;
        g_build_map_cells[i].log_odds = -1;
    }
    for (int y = BUILD_MAP_HEIGHT / 2 - 5; y <= BUILD_MAP_HEIGHT / 2 + 5; ++y) {
        g_build_map_cells[y * BUILD_MAP_WIDTH + BUILD_MAP_WIDTH / 2 + 11].log_odds = 3;
    }
    App_Navigation_Init();
    /* 无路径时按下 START 应被忽略并保持原状态。 */
    App_Navigation_OnRemoteStart(10, 50);
    assert(g_navigation_state == NAV_IDLE && g_navigation_error == NAV_OK);

    command(NAV_USB_PLAN, 1, 0.9f, 0, true);
    assert(g_navigation_state == NAV_IDLE);
    preview(2, 0.9f, 0);
    bool detour = false;
    for (int i = 0; i < g_nav_path.count; ++i) detour |= fabsf(g_nav_path.points[i].y) > 0.25f;
    assert(detour);
    App_BuildMap_PublishSnapshot();
    assert(g_navigation_state == NAV_PREVIEW);
    command(NAV_USB_PATH_RECEIVED, 1, 0, 0, false);
    assert(g_navigation_state == NAV_PREVIEW);
    command(NAV_USB_PATH_RECEIVED, 2, 0, 0, false);
    assert(g_navigation_state == NAV_READY);
    command(3, 3, 0, 0, false);
    assert(g_navigation_state == NAV_READY);
    connected = false;
    for (unsigned i = 0; i < 100; ++i) step();
    assert(g_navigation_state == NAV_READY && mode_out == 2);
    /* 断开 USB 且按下序号不连续时，仍可直接启动。 */
    App_Navigation_OnRemoteStart(20, 200);
    App_Navigation_OnRemoteStart(20, 200);
    for (unsigned i = 0; i < 350 && hypotf(robot.x, robot.y) <= 0.03f; ++i) step();
    assert(g_navigation_state == NAV_RUNNING && hypotf(robot.x, robot.y) > 0.03f);
    App_Navigation_OnRemoteStart(21, 300);
    App_Navigation_OnRemoteStart(21, 300);
    for (unsigned i = 0; i < 20; ++i) step();
    assert(g_navigation_state == NAV_RUNNING);
    connected = true;
    unsigned before = path_frames;
    command(NAV_USB_GET_PATH, 0, 0, 0, false);
    for (unsigned i = 0; i < 30 && path_frames == before; ++i) step();
    assert(path_frames == before + 1 && path_frame[6] == 2);

    /* 运行时收到额外 START 不影响任务，拔掉 USB 仍继续到终点。 */
    connected = false;
    assert(g_navigation_state == NAV_RUNNING);
    for (unsigned i = 0; i < 4000 && (g_navigation_state == NAV_RUNNING ||
                                      g_navigation_state == NAV_RECOVERING); ++i) step();
    if (g_navigation_state != NAV_DONE)
        fprintf(stderr, "Arrival: state=%d error=%d pose=(%f,%f,%f)\n", g_navigation_state,
                g_navigation_error, robot.x, robot.y, robot.theta);
    assert(g_navigation_state == NAV_DONE && mode_out == 2 && hypotf(robot.x - 0.9f, robot.y) <= goal_tolerance_m);

    /* 处于 NAV_PREVIEW 且未收到上位机预览确认时，断开 USB 按下 START 也能直接发车。 */
    connected = true;
    robot = (Pose){0};
    preview(4, 0.9f, 0);
    assert(g_navigation_state == NAV_PREVIEW);
    connected = false;
    App_Navigation_OnRemoteStart(25, 500);
    assert(g_navigation_state == NAV_RUNNING);
    for (unsigned i = 0; i < 4000 && (g_navigation_state == NAV_RUNNING ||
                                      g_navigation_state == NAV_RECOVERING); ++i) step();
    assert(g_navigation_state == NAV_DONE && mode_out == 2 && hypotf(robot.x - 0.9f, robot.y) <= goal_tolerance_m);
    assert(peak_velocity > 0.25f);
    connected = true;
    preview(5, 1, 0);
    command(NAV_USB_PATH_RECEIVED, 5, 0, 0, false);
    robot.y += 0.10f;
    App_Navigation_OnRemoteStart(6, 600);
    assert(g_navigation_state == NAV_RECOVERING && reported_error == NAV_START_MOVED);
    for (unsigned i = 0; i < 500 && g_navigation_state != NAV_DONE; ++i) step();
    assert(g_navigation_state == NAV_DONE && g_navigation_replans == 1U &&
           hypotf(robot.x - 1.0f, robot.y) <= goal_tolerance_m);
    command(NAV_USB_PLAN, 6, 9.1f, 0, false);
    for (unsigned i = 0; i < 30; ++i) step();
    assert(g_navigation_state == NAV_ERROR && reported_error == NAV_BOUNDARY && g_nav_path.count == 0);
    command(NAV_USB_MANUAL, 7, 0, 0, false);
    assert(g_navigation_state == NAV_IDLE && mode_out == 0);

    path_space = false;
    before = path_frames;
    command(NAV_USB_PLAN, 8, 1.1f, 0, false);
    for (unsigned i = 0; i < 30; ++i) step();
    assert(g_navigation_state == NAV_PREVIEW && path_frames == before);
    command(NAV_USB_PATH_RECEIVED, 8, 0, 0, false);
    assert(g_navigation_state == NAV_PREVIEW);
    path_space = true;
    for (unsigned i = 0; i < 30 && path_frames == before; ++i) step();
    assert(path_frames == before + 1);
    command(NAV_USB_PATH_RECEIVED, 8, 0, 0, false);
    App_Navigation_OnRemoteStart(7, 700);
    assert(g_navigation_state == NAV_RUNNING);
    pose_ok = false;
    step();
    assert(g_navigation_state == NAV_RECOVERING && mode_out == 2 && reported_error == NAV_NO_POSE);

    /* 丢失规划帧的尾部后，紧跟的急停帧仍能重新对齐并识别。 */
    const uint8_t truncated[] = {0xa5, 0x5a, 12, 0, 'N', 1, NAV_USB_PLAN, 9, 0, 0};
    memcpy(rx, truncated, sizeof(truncated));
    uint8_t *stop = rx + sizeof(truncated);
    memcpy(stop, (uint8_t[]){0xa5, 0x5a, 4, 0, 'N', 1, NAV_USB_STOP, 10}, 8);
    uint16_t crc = checksum(stop + 2, 6);
    stop[8] = (uint8_t)crc;
    stop[9] = (uint8_t)(crc >> 8);
    rx_pos = 0; rx_len = sizeof(truncated) + 10;
    step();
    assert(g_navigation_state == NAV_STOPPED && reported_error == NAV_OK);
    pose_ok = true;
    App_Navigation_OnRemoteStart(38, 1700);
    for (unsigned i = 0; i < 100; ++i) {
        step();
        assert(g_navigation_state == NAV_STOPPED && mode_out == 2);
    }
    test_dynamic_start();
    test_blocked_start(false);
    test_blocked_start(true);
    test_feedback_recovery(DROP_POSE);
    test_feedback_recovery(FREEZE_ODOMETRY);
    test_feedback_recovery(DROP_MOTION_TX);
    test_feedback_survives_late_poll();
    test_start_before_preview(false);
    test_start_before_preview(true);
    test_normal_cruise(false);
    test_normal_cruise(true);
    test_short_straight();
    test_detour_collision_authority();
    test_full_speed_with_live_lidar();
    test_collision_recovery(false);
    test_collision_recovery(true);
    test_goal_without_final_heading();
    test_static_clear_evidence();
    test_moving_bypass();
    test_global_detour(SIDE_OPEN);
    test_global_detour(SIDE_CLEARED_BY_LIDAR);
    test_global_detour(SIDE_BLOCKED);
    test_corridor_inflation();
    test_expanded_map_navigation();
    puts("NavFn, USB preview, single-START autonomous recovery and emergency stop tests passed");
}
