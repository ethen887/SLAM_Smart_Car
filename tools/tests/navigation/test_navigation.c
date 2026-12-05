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
static bool status_space = true;
static bool tx_write_ok = true, odom_frozen;
static uint64_t clock_us;
static uint64_t last_motion_frame_us;
static TimedPose odom_history[32];
static uint32_t odom_count;
static Pose robot;
static float odom_yaw_bias;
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
                         .x = robot.x, .y = robot.y, .yaw = robot.theta + odom_yaw_bias};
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
        if (!status_space) return false;
        reported_state = p[8]; reported_error = p[9];
    } else if (p[4] == 'P') {
        assert(n <= sizeof(path_frame));
        memcpy(path_frame, p, n);
        path_length = n;
        ++path_frames;
    } else if (p[4] == 'M') {
        assert(n == 12702U && p[5] == 10);
    } else if (p[4] == 'D') {
        assert((n == 66U && p[5] == 1) || (n == 106U && p[5] == 2));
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
        const float dv = mode_out == 2 ? 1.15f * 0.02f : 1.80f * 0.02f;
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
                     .x = robot.x, .y = robot.y, .yaw = robot.theta + odom_yaw_bias}};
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

static void feed_obstacle_bar(Pose scanner, float cx, float cy, float step_x, float step_y, uint32_t now_ms)
{
    Ray bar[3];
    for (int j = 0; j < 3; ++j) {
        const float px = cx + step_x * (float)(j - 1);
        const float py = cy + step_y * (float)(j - 1);
        bar[j] = (Ray){atan2f(py - scanner.y, px - scanner.x) - scanner.theta,
                       hypotf(px - scanner.x, py - scanner.y), 1};
    }
    App_NavigationPlan_OnLidarRays(scanner, bar, 3, now_ms);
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
    assert(App_NavigationPlan_QueryFusedCost(0.50f, 0.02f) == NAV_COST_INSCRIBED);
    assert(App_NavigationPlan_QueryFusedCost(0.54f, 0.02f) == NAV_COST_INSCRIBED);
    const uint8_t wall_margin = App_NavigationPlan_QueryFusedCost(0.58f, 0.02f);
    assert(wall_margin > NAV_COST_FREE && wall_margin < NAV_COST_INSCRIBED);

    /* 起步前窗口内的真实障碍（宽 12 cm = 3 格）须保留其地图坐标，即使强刷静态层。 */
    const Pose shifted_scan = {0.02f, 0.10f, 0.0f};
    App_NavigationPlan_ResetLocalMap();
    feed_obstacle_bar(shifted_scan, 0.02f, 0.25f, 0.04f, 0.0f, now_ms);
    App_NavigationPlan_SyncLocalMap(shifted_scan, now_ms, false);
    assert(App_NavigationPlan_QueryDynamicCost(0.02f, 0.25f) == NAV_COST_LETHAL);
    assert(!NavLocalMap_HasConfirmedObstacle(&g_nav_local_map, 0.02f, 0.25f));
    feed_obstacle_bar(shifted_scan, 0.02f, 0.25f, 0.04f, 0.0f, now_ms);
    App_NavigationPlan_SyncLocalMap(shifted_scan, now_ms, false);
    assert(NavLocalMap_HasConfirmedObstacle(&g_nav_local_map, 0.02f, 0.25f));
    assert(App_NavigationPlan_QueryFusedCost(0.02f, 0.34f) == NAV_COST_INSCRIBED);
    const uint8_t near_obstacle = App_NavigationPlan_QueryFusedCost(0.02f, 0.38f);
    const uint8_t farther_obstacle = App_NavigationPlan_QueryFusedCost(0.02f, 0.50f);
    assert(near_obstacle < NAV_COST_INSCRIBED && near_obstacle > farther_obstacle);
    assert(farther_obstacle > NAV_COST_FREE);
    assert(App_NavigationPlan_QueryFusedCost(0.02f, 0.70f) == NAV_COST_FREE);
    App_Navigation_OnRemoteStart(30, 1000);
    assert(App_NavigationPlan_QueryDynamicCost(0.02f, 0.25f) == NAV_COST_LETHAL);
    assert(g_navigation_state == NAV_RUNNING);

    App_NavigationPlan_ClearLocalDynamic();
    for (unsigned i = 0; i < 20; ++i) step();
    assert(g_navigation_state == NAV_RUNNING && mode_out == 1 && angular > 0.0f);
    for (unsigned i = 0; i < 200 && hypotf(robot.x, robot.y) < 0.05f; ++i) step();
    assert(g_navigation_state == NAV_RUNNING && hypotf(robot.x, robot.y) >= 0.05f);
}

static void test_blocked_start_detours_offline(void)
{
    const float obstacle_y = 0.15f;
    robot = (Pose){.x = 0.02f, .theta = 1.5707963f};
    App_Navigation_Init();
    preview(12, robot.x, 1.2f);
    const uint32_t hit_ms = (uint32_t)(clock_us / 1000U);
    feed_obstacle_bar(robot, 0.02f, obstacle_y, 0.04f, 0.0f, hit_ms);
    feed_obstacle_bar(robot, 0.02f, obstacle_y, 0.04f, 0.0f, hit_ms);
    for (unsigned i = 0; i < 16U; ++i) step();
    connected = false;
    App_Navigation_OnRemoteStart(31, 1100);
    /* 雷达在发车前已停更，障碍缓存过期也不能放行。 */
    for (unsigned i = 0; i < 120U; ++i) {
        step();
        assert(mode_out == 2 && robot.y == 0.0f && g_navigation_replans == 0U);
    }
    assert(g_navigation_error == NAV_WAIT_LIDAR);
    bool passed = false;
    for (unsigned i = 0; i < 600U && g_navigation_state != NAV_DONE; ++i) {
        feed_obstacle_bar(robot, 0.02f, obstacle_y, 0.04f, 0.0f, (uint32_t)(clock_us / 1000U));
        const float prev_y = robot.y;
        step();
        assert(g_navigation_state == NAV_RUNNING || g_navigation_state == NAV_RECOVERING ||
               g_navigation_state == NAV_DONE);
        if (g_navigation_replans == 0U) assert(mode_out == 2 && fabsf(robot.theta - 1.5707963f) < 0.001f);
        for (int j = -1; j <= 1; ++j) {
            assert(hypotf(robot.x - (0.02f + 0.04f * j), robot.y - obstacle_y) >= NAV_BODY_RADIUS_M);
        }
        if (prev_y < obstacle_y && robot.y >= obstacle_y) {
            assert(fabsf(robot.x - 0.02f) >= NAV_BODY_RADIUS_M + 0.04f);
            passed = true;
        }
    }
    connected = true;
    assert(passed && g_navigation_replans == 1U);
    assert(g_navigation_state == NAV_DONE && hypotf(robot.x - 0.02f, robot.y - 1.2f) <= goal_tolerance_m);
}

static void test_blocked_start_waits_for_clearance_offline(void)
{
    const unsigned center_x = BUILD_MAP_WIDTH / 2U;
    const unsigned wall_y = BUILD_MAP_HEIGHT / 2U + 3U;
    const float obstacle_y = 3.5f * BUILD_MAP_RESOLUTION;
    Cell *wall = &g_build_map_cells[wall_y * BUILD_MAP_WIDTH];
    Cell saved_row[BUILD_MAP_WIDTH];
    memcpy(saved_row, wall, sizeof(saved_row));
    for (unsigned x = 0; x < BUILD_MAP_WIDTH; ++x) {
        if (x < center_x - 4U || x > center_x + 4U) wall[x] = (Cell){.observed = 1, .log_odds = 3.0f};
    }
    robot = (Pose){.x = 0.02f, .theta = 1.5707963f};
    App_Navigation_Init();
    preview(12, robot.x, 1.2f);
    const unsigned path_count = (unsigned)g_nav_path.count;
    const uint32_t hit_ms = (uint32_t)(clock_us / 1000U);
    Ray doorway[18];
    for (int j = -4; j <= 4; ++j) {
        const float dx = j * BUILD_MAP_RESOLUTION;
        Ray hit = {atan2f(obstacle_y, dx) - robot.theta, hypotf(dx, obstacle_y), 1};
        doorway[(j + 4) * 2] = doorway[(j + 4) * 2 + 1] = hit;
    }
    App_NavigationPlan_OnLidarRays(robot, doorway, 18, hit_ms);
    App_Navigation_OnRemoteStart(31, 1100);
    connected = false;
    for (unsigned i = 0; i < 100U; ++i) {
        App_NavigationPlan_OnLidarRays(robot, doorway, 18, (uint32_t)(clock_us / 1000U));
        step();
        assert(mode_out == 2 && robot.y == 0.0f && (unsigned)g_nav_path.count == path_count);
    }
    assert(g_navigation_state == NAV_RECOVERING && g_navigation_error == NAV_NO_ROUTE && g_navigation_replans > 0U);
    for (unsigned i = 0; i < 24U; ++i) step();
    assert(g_navigation_error == NAV_WAIT_LIDAR && mode_out == 2);
    for (unsigned i = 0; i < 18U; ++i) {
        doorway[i].hit = 0;
        doorway[i].distance += 1.0f;
    }
    App_NavigationPlan_OnLidarRays(robot, doorway, 18, (uint32_t)(clock_us / 1000U) - 300U);
    step();
    assert(g_navigation_error == NAV_WAIT_LIDAR && mode_out == 2);
    const unsigned blocked_replans = g_navigation_replans;
    for (unsigned i = 0; i < 500U && g_navigation_state != NAV_DONE; ++i) {
        App_NavigationPlan_OnLidarRays(robot, doorway, 18, (uint32_t)(clock_us / 1000U));
        step();
    }
    connected = true;
    memcpy(wall, saved_row, sizeof(saved_row));
    ++g_build_map_obstacle_revision;
    assert(g_navigation_state == NAV_DONE && hypotf(robot.x - 0.02f, robot.y - 1.2f) <= goal_tolerance_m);
    assert(g_navigation_replans == blocked_replans && (unsigned)g_nav_path.count == path_count);
}

typedef enum { DROP_POSE, FREEZE_ODOMETRY, DROP_MOTION_TX } FeedbackFault;

static void test_turn_stall_and_status_retry(void)
{
    robot = (Pose){.theta = 1.5707963f};
    App_Navigation_Init();
    preview(20, 0.0f, 1.2f);
    App_Navigation_OnRemoteStart(40, 1500);
    step();
    assert(g_navigation_state == NAV_RUNNING && reported_state == NAV_RUNNING);

    status_space = false;
    for (unsigned i = 0; i < 24U; ++i) {
        robot.theta = Slam_NormalizeAngle(robot.theta + 0.17f);
        velocity = angular = 0.0f;
        step();
        if (i < 19U) assert(g_navigation_state == NAV_RUNNING);
        if (g_navigation_state == NAV_RECOVERING) break;
    }
    assert(g_navigation_state == NAV_RECOVERING && g_navigation_error == NAV_TURN_STALLED && mode_out == 2);
    assert(reported_state == NAV_RUNNING);
    status_space = true;
    /* Even without a state change, the next poll retries a rejected status. */
    App_Navigation_Poll();
    assert(reported_state == NAV_RECOVERING && reported_error == NAV_TURN_STALLED);
}

static void test_unconfirmed_localization_brakes(void)
{
    robot = (Pose){.theta = 1.5707963f};
    App_Navigation_Init();
    preview(18, 0.0f, 1.2f);
    App_Navigation_OnRemoteStart(36, 1500);
    for (unsigned i = 0; i < 100 && robot.y < 0.20f; ++i) step();
    assert(g_navigation_state == NAV_RUNNING && mode_out == 1 && robot.y >= 0.20f);

    /* 里程计声称已到终点，局部雷达包保持新鲜，但没有匹配过地图的完整扫描。 */
    App_BuildMap_SetSlamEnabled(true);
    App_BuildMap_SetLocalizationMode(true);
    robot.y = 1.2f;
    const Ray clear = {.distance = 3.0f};
    for (unsigned i = 0; i < 50; ++i) {
        App_NavigationPlan_OnLidarRays(robot, &clear, 1, (uint32_t)(clock_us / 1000U));
        step();
        assert(g_navigation_state == NAV_RECOVERING && mode_out == 2);
    }
    assert(g_navigation_error == NAV_LOCALIZATION_UNCERTAIN && g_navigation_replans == 0U);
    App_BuildMap_SetSlamEnabled(false);
}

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
    assert(g_navigation_state == NAV_DONE && g_navigation_replans == 0U &&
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
    assert(g_navigation_state == NAV_RUNNING && g_navigation_replans == 0U);
    for (unsigned i = 0; i < 600 && g_navigation_state != NAV_DONE; ++i) step();
    assert(g_navigation_state == NAV_DONE && g_navigation_replans == 0U);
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
    if (introduce_obstacle) {
        const uint32_t hit_ms = (uint32_t)(clock_us / 1000U);
        feed_obstacle_bar(robot, robot.x, robot.y + 0.85f, 0.04f, 0.0f, hit_ms);
        feed_obstacle_bar(robot, robot.x, robot.y + 0.85f, 0.04f, 0.0f, hit_ms);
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
        const float obstacle_y = robot.y + NAV_BODY_RADIUS_M + 0.36f;
        const uint32_t hit_ms = (uint32_t)(clock_us / 1000U);
        feed_obstacle_bar(robot, robot.x, obstacle_y, 0.04f, 0.0f, hit_ms);
        step();
        assert(g_navigation_state == NAV_RUNNING && mode_out == 2 && velocity == 0.0f);
        assert(actual_velocity > 0.60f);
        for (unsigned i = 0; i < 100 && actual_velocity > 0.0f; ++i) {
            feed_obstacle_bar(robot, robot.x, obstacle_y, 0.04f, 0.0f, (uint32_t)(clock_us / 1000U));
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

    /* 跨过 ±π 时仍累计真实转角，原地绕到一整圈前必须停车。 */
    for (int sign = -1; sign <= 1; sign += 2) {
        NavLocalAvoid_Reset(&avoid);
        avoid.mode = NAV_AVOID_DETOUR;
        target = 25U;
        Pose turning = {1.0f, 0.20f, 0.0f};
        for (unsigned i = 0; i <= 44U; ++i) {
            const float yaw = sign * (3.10f + 0.10f * i);
            turning.theta = atan2f(sinf(yaw), cosf(yaw));
            NavLocalAvoid_Step(&avoid, &path, &profile, turning, 0.0f, 0.0f, 0.0f, 0.02f, true,
                               &target, detour_wall_cost, &wall_x, NULL, &out);
            if (i <= 40U) assert(out.action == NAV_AVOID_ACTION_DRIVE);
            if (out.action == NAV_AVOID_ACTION_REPLAN) break;
        }
        assert(out.mode == NAV_AVOID_SCAN && out.action == NAV_AVOID_ACTION_REPLAN);
        assert(out.v == 0.0f && out.w == 0.0f);
    }
}

static uint8_t corner_wall_cost(float x, float y, void *ctx)
{
    (void)x; (void)ctx;
    if (y >= 0.30f) return NAV_COST_LETHAL;
    return y >= 0.30f - NAV_BODY_RADIUS_M ? NAV_COST_INSCRIBED : NAV_COST_FREE;
}

/** 起步时车头朝墙、车体已在膨胀区内且无倒车足迹：不重规划也必须原地转向并驶出，不能永久卡在重扫。 */
static void test_escape_from_start_inflation(void)
{
    static NavPath path;
    static NavVelocityProfile profile;
    NavPath_Clear(&path);
    for (unsigned i = 0; i <= 60; ++i) NavPath_AddPoint(&path, 0.0f, 0.12f - i * 0.05f, -1.5707963f);
    assert(NavVelocityProfile_Build(&path, NULL, NULL, &profile));
    NavLocalAvoid avoid;
    NavLocalAvoid_Reset(&avoid);
    Pose pose = {0.0f, 0.12f, 1.5707963f};
    unsigned target = 0U;
    float v = 0.0f, w = 0.0f;
    bool escaped = false;
    for (unsigned i = 0; i < 600U && !escaped; ++i) {
        NavAvoidOutput out;
        NavLocalAvoid_Step(&avoid, &path, &profile, pose, v, w, v, 0.02f, true,
                           &target, corner_wall_cost, NULL, NULL, &out);
        if (out.action == NAV_AVOID_ACTION_DRIVE) { v = out.v; w = out.w; }
        else { v = 0.0f; w = 0.0f; }
        assert(v >= 0.0f);
        pose.theta += w * 0.02f;
        pose.x += v * 0.02f * cosf(pose.theta);
        pose.y += v * 0.02f * sinf(pose.theta);
        assert(corner_wall_cost(pose.x, pose.y, NULL) != NAV_COST_LETHAL);
        escaped = corner_wall_cost(pose.x, pose.y, NULL) == NAV_COST_FREE;
    }
    assert(escaped && pose.y < 0.30f - NAV_BODY_RADIUS_M);
}

static void test_full_speed_with_live_lidar(void)
{
    robot = (Pose){.theta = 1.5707963f};
    App_Navigation_Init();
    preview(21, 0.0f, 6.0f);
    App_Navigation_OnRemoteStart(40, 1900);
    const Ray clear = {.distance = 3.0f};
    const float full_speed = NAV_CHASSIS_MAX_LINEAR_MPS - 0.001f;
    for (unsigned i = 0; i < 120 && actual_velocity < full_speed; ++i) {
        App_NavigationPlan_OnLidarRays(robot, &clear, 1, (uint32_t)(clock_us / 1000U));
        step();
    }
    assert(g_navigation_state == NAV_RUNNING && actual_velocity >= full_speed &&
           actual_velocity <= NAV_CHASSIS_MAX_LINEAR_MPS);

    // 暂停雷达更新时平滑降速，恢复更新后继续同一导航任务。
    for (unsigned i = 0; i < 14; ++i) {
        const float previous_v = velocity;
        step();
        assert(mode_out == 1 && previous_v - velocity <= 0.051f);
    }
    assert(g_navigation_state == NAV_RUNNING && mode_out == 1 && velocity <= 0.65f);
    for (unsigned i = 0; i < 90 && actual_velocity < full_speed; ++i) {
        App_NavigationPlan_OnLidarRays(robot, &clear, 1, (uint32_t)(clock_us / 1000U));
        step();
    }
    assert(g_navigation_state == NAV_RUNNING && actual_velocity >= full_speed);

    // 突现的真实障碍（12 cm 宽）进入全速停车范围（0.80 m）时立即制动并停在安全余量之外。
    const float wall_y = robot.y + NAV_BODY_RADIUS_M + 0.74f;
    simulate_inertia = true;
    feed_obstacle_bar(robot, robot.x, wall_y, 0.04f, 0.0f, (uint32_t)(clock_us / 1000U));
    step();
    assert(g_navigation_state == NAV_RUNNING && mode_out == 2 && velocity == 0.0f);
    assert(g_navigation_avoid_mode == NAV_AVOID_WAIT && g_navigation_replans == 0U);
    simulated_brake_delay_cycles = 5U; /* 底盘收到制动后再滑行 0.10 s（匹配实车延迟）。 */
    for (unsigned i = 0; i < 150 && actual_velocity > 0.0f; ++i) {
        feed_obstacle_bar(robot, robot.x, wall_y, 0.04f, 0.0f, (uint32_t)(clock_us / 1000U));
        step();
        assert(mode_out == 2 && robot.y + NAV_BODY_RADIUS_M < wall_y);
        if (actual_velocity > 0.04f) assert(g_navigation_replans == 0U);
    }
    assert(actual_velocity == 0.0f && wall_y - robot.y > NAV_BODY_RADIUS_M + NAV_BRAKE_MARGIN_M);
    simulate_inertia = false;

    // 障碍移开后沿用原比赛任务，无需再发 START。
    for (unsigned i = 0; i < 450 && g_navigation_state != NAV_DONE; ++i) {
        assert(g_navigation_state == NAV_RUNNING || g_navigation_state == NAV_RECOVERING);
        Ray clear_fan[3];
        for (int j = 0; j < 3; ++j) {
            clear_fan[j] = (Ray){.angle = 0.05f * (float)(j - 1), .distance = 3.0f, .hit = 0};
        }
        App_NavigationPlan_OnLidarRays(robot, clear_fan, 3, (uint32_t)(clock_us / 1000U));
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

    const float wall_y = robot.y + NAV_BODY_RADIUS_M + 0.15f;
    feed_obstacle_bar(robot, robot.x, wall_y, 0.04f, 0.0f, (uint32_t)(clock_us / 1000U));
    step();
    assert(g_navigation_avoid_mode == NAV_AVOID_WAIT && mode_out == 2);

    /* 模拟制动重扫期间继续滑行，车头进入障碍膨胀区。 */
    const float contact_y = wall_y - (NAV_BODY_RADIUS_M - 0.05f);
    robot.y = contact_y;
    const float rear_wall_y = contact_y - (NAV_BODY_RADIUS_M + 0.07f);
    bool reversed = false;
    bool settled_scan = false;
    unsigned braked_cycles = 0;
    for (unsigned i = 0; i < 200 && g_navigation_state == NAV_RUNNING && !settled_scan; ++i) {
        Pose scanner = robot;
        scanner.y -= 0.10f;
        const uint32_t now_ms = (uint32_t)(clock_us / 1000U);
        feed_obstacle_bar(scanner, robot.x, wall_y, 0.04f, 0.0f, now_ms);
        if (rear_blocked) {
            feed_obstacle_bar(robot, robot.x, rear_wall_y, 0.04f, 0.0f, now_ms);
        }
        step();
        if (velocity < 0.0f) {
            assert(!rear_blocked && braked_cycles >= 8U && g_navigation_avoid_mode == NAV_AVOID_BACKUP);
            reversed = true;
        } else if (!reversed) {
            assert(mode_out == 2);
            ++braked_cycles;
            if (rear_blocked && g_navigation_avoid_mode == NAV_AVOID_SCAN && braked_cycles >= 35U) {
                settled_scan = true;
            }
        } else if (g_navigation_avoid_mode == NAV_AVOID_SCAN && mode_out == 2) {
            settled_scan = true;
        }
    }
    assert(settled_scan && g_navigation_replans == 0U);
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

static void test_local_detour_around_cone(float preferred_side, bool unknown_side)
{
    for (unsigned i = 0; i < BUILD_MAP_CELLS; ++i) {
        g_build_map_cells[i] = (Cell){.observed = 1, .log_odds = -1.0f};
    }
    const float center_x = 0.02f, cone_y = 1.66f, goal_y = 3.6f;
    robot = (Pose){center_x, 0.02f, 1.5707963f};
    App_Navigation_Init();
    preview(22, robot.x, goal_y);
    const unsigned initial_path_count = (unsigned)g_nav_path.count;
    App_Navigation_OnRemoteStart(45, 2150);
    if (preferred_side != 0.0f || unknown_side) {
        /* 固定原路线，在局部地图中设置窄墙或未观测区域。 */
        for (int gy = 0; gy < BUILD_MAP_HEIGHT; ++gy) {
            const float y = BUILD_MAP_ORIGIN_Y + (gy + 0.5f) * BUILD_MAP_RESOLUTION;
            if (y < 0.70f || y > 2.50f) continue;
            for (int gx = 0; gx < BUILD_MAP_WIDTH; ++gx) {
                const float x = BUILD_MAP_ORIGIN_X + (gx + 0.5f) * BUILD_MAP_RESOLUTION;
                const float offset = preferred_side == 0.0f ? fabsf(x - center_x)
                                                             : (x - center_x) * -preferred_side;
                Cell *cell = &g_build_map_cells[gy * BUILD_MAP_WIDTH + gx];
                if (unknown_side && offset >= 0.10f) cell->observed = 0;
                if (!unknown_side && fabsf(offset - 0.40f) < 0.01f) cell->log_odds = 3.0f;
            }
        }
        ++g_build_map_obstacle_revision;
    }
    simulate_inertia = true;
    connected = false;
    bool used_local_detour = false;
    bool rejoined_original_path = false;
    bool passed_cone = false;

    for (unsigned i = 0; i < 900 && g_navigation_state != NAV_DONE; ++i) {
        Ray rays[3];
        for (int j = 0; j < 3; ++j) {
            const float dx = center_x + 0.04f * (j - 1) - robot.x;
            const float dy = cone_y - robot.y;
            rays[j] = (Ray){atan2f(dy, dx) - robot.theta, hypotf(dx, dy), 1};
        }
        App_NavigationPlan_OnLidarRays(robot, rays, 3, (uint32_t)(clock_us / 1000U));
        const float previous_y = robot.y;
        step();
        assert(g_navigation_state == NAV_RUNNING || g_navigation_state == NAV_DONE);
        assert(App_NavigationPlan_CheckFootprint(robot.x, robot.y) == NAV_FOOTPRINT_CLEAR);
        if (g_navigation_avoid_mode == NAV_AVOID_DETOUR) used_local_detour = true;
        if (used_local_detour && g_navigation_avoid_mode == NAV_AVOID_PASS_THROUGH && robot.y > cone_y) {
            rejoined_original_path = true;
        }
        if (previous_y < cone_y && robot.y >= cone_y) {
            assert(fabsf(robot.x - center_x) > NAV_BODY_RADIUS_M + 0.04f);
            assert(preferred_side == 0.0f || (robot.x - center_x) * preferred_side > 0.0f);
            passed_cone = true;
        }
    }
    simulate_inertia = false;
    connected = true;
    if (g_navigation_state != NAV_DONE || !used_local_detour || !rejoined_original_path || !passed_cone ||
        g_navigation_replans != 0U) {
        fprintf(stderr, "Local detour cone: state=%d detour=%d rejoin=%d passed=%d replans=%lu pose=(%.3f,%.3f,%.3f)\n",
                g_navigation_state, used_local_detour, rejoined_original_path, passed_cone,
                (unsigned long)g_navigation_replans, robot.x, robot.y, robot.theta);
    }
    /* 不做动态全局重规划：保持原路径，受阻时局部动态绕过锥桶后回归原路径到终点。 */
    assert(used_local_detour && rejoined_original_path && passed_cone);
    assert(g_navigation_replans == 0U && (unsigned)g_nav_path.count == initial_path_count);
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
    App_Navigation_OnRemoteStart(34, 1400);
    bool crossed_side_opening = false;
    bool used_local_detour = false;
    bool braked_for_replan = false;
    unsigned scan_braked_ticks = 0U;

    for (unsigned i = 0; i < 1800 && g_navigation_state != NAV_DONE; ++i) {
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
        step();
        if (g_navigation_state == NAV_RECOVERING) {
            assert(mode_out == 2);
            braked_for_replan = true;
        }
        if (g_navigation_replans) assert(braked_for_replan);
        assert(App_NavigationPlan_CheckFootprint(robot.x, robot.y) == NAV_FOOTPRINT_CLEAR);
        if (g_navigation_avoid_mode == NAV_AVOID_DETOUR) used_local_detour = true;
        if (previous_y < wall_y_m && robot.y >= wall_y_m) {
            assert(robot.x < -0.63f && robot.x > -1.29f);
            crossed_side_opening = true;
        }
        if (side == SIDE_BLOCKED && g_navigation_avoid_mode == NAV_AVOID_SCAN && mode_out == 2) {
            ++scan_braked_ticks;
            if (scan_braked_ticks >= 80U) break;
        } else {
            scan_braked_ticks = 0U;
        }
    }
    if (side == SIDE_BLOCKED) {
        assert(g_navigation_state == NAV_RECOVERING && g_navigation_error == NAV_NO_ROUTE &&
               g_navigation_avoid_mode == NAV_AVOID_SCAN && mode_out == 2);
        assert(g_navigation_replans == 1U && !crossed_side_opening && scan_braked_ticks >= 80U);
        return;
    }
    if (g_navigation_state != NAV_DONE) {
        fprintf(stderr, "Detour: side=%d state=%d error=%d avoid=%u replans=%lu pose=(%f,%f,%f)\n",
                side, g_navigation_state, g_navigation_error, g_navigation_avoid_mode,
                (unsigned long)g_navigation_replans, robot.x, robot.y, robot.theta);
    }
    assert(used_local_detour && crossed_side_opening && g_navigation_replans == 1U);
    assert(g_navigation_state == NAV_DONE && hypotf(robot.x - 0.02f, robot.y - goal_y) <= goal_tolerance_m);
}

static void test_open_race_route(void)
{
    const int center_x = BUILD_MAP_WIDTH / 2;
    const int center_y = BUILD_MAP_HEIGHT / 2;
    robot = (Pose){.x = 0.02f, .y = 0.02f};
    App_Navigation_Init();

    /* 验证短窄捷径与宽路竞争，以及宽路只能满足第二档净空的情况。 */
    NavPath path;
    for (unsigned layout = 0; layout < 2U; ++layout) {
        const int shortcut_half_width = layout == 0U ? 7 : 4;
        const int wide_top = layout == 0U ? 51 : 32;
        for (int y = 0; y < BUILD_MAP_HEIGHT; ++y) {
            const int row = y - center_y;
            const bool opening = (row >= -shortcut_half_width && row <= shortcut_half_width) ||
                                 (row >= 15 && row <= wide_top);
            for (int x = 0; x < BUILD_MAP_WIDTH; ++x) {
                const int col = x - center_x;
                const bool endpoint_wall = row == 4 && ((col >= -2 && col <= 2) || (col >= 98 && col <= 102));
                const bool wall = (col >= 46 && col <= 54 && !opening) || endpoint_wall;
                g_build_map_cells[y * BUILD_MAP_WIDTH + x] = (Cell){
                    .observed = 1, .log_odds = wall ? 3.0f : -1.0f};
            }
        }
        assert(App_NavigationPlan_Create(4.02f, robot.y, &path) == NAV_PLAN_OK);
        assert(path.points[0].y == robot.y && path.points[path.count - 1].y == robot.y);
        bool crossed = false;
        for (int i = 0; i < path.count; ++i) {
            if (path.points[i].x >= 1.9f && path.points[i].x <= 2.1f) {
                assert(path.points[i].y > 0.75f);
                crossed = true;
            }
        }
        assert(crossed);
    }

    /* 未知区两侧夹住的已观测直道仍可规划，软代价不应压低巡航速度。 */
    for (int y = 0; y < BUILD_MAP_HEIGHT; ++y) {
        for (int x = 0; x < BUILD_MAP_WIDTH; ++x) {
            g_build_map_cells[y * BUILD_MAP_WIDTH + x] = (Cell){
                .observed = (y == center_y), .log_odds = -1.0f};
        }
    }
    assert(App_NavigationPlan_Create(4.02f, robot.y, &path) == NAV_PLAN_OK);
    const uint8_t stripe_cost = g_build_map_obstacles[center_y * BUILD_MAP_WIDTH + center_x];
    assert(stripe_cost > NAV_COST_FREE && stripe_cost < NAV_COST_INSCRIBED);
    assert(g_build_map_obstacles[(center_y + 1) * BUILD_MAP_WIDTH + center_x] == NAV_COST_UNKNOWN);
    assert(fabsf(g_nav_profile.v_limit[path.count / 2] - NAV_CHASSIS_MAX_LINEAR_MPS) < 0.001f);
}

static void test_corridor_inflation(void)
{
    robot = (Pose){.x = 0.02f, .y = 0.02f};
    App_Navigation_Init();
    const unsigned center_y = BUILD_MAP_HEIGHT / 2U;
    const unsigned center_x = BUILD_MAP_WIDTH / 2U;

    /* ±2 格时碰撞，±3 格时可通行，足够长的直道可达到巡航上限。 */
    NavPath path;
    for (unsigned half_width = 2U; half_width <= 3U; ++half_width) {
        for (unsigned y = 0; y < BUILD_MAP_HEIGHT; ++y) {
            const bool wall = y == center_y - half_width || y == center_y + half_width;
            for (unsigned x = 0; x < BUILD_MAP_WIDTH; ++x) {
                g_build_map_cells[y * BUILD_MAP_WIDTH + x] = (Cell){
                    .observed = 1, .log_odds = wall ? 3.0f : -1.0f};
            }
        }
        const NavPlanResult result = App_NavigationPlan_Create(1.50f, robot.y, &path);
        if (half_width == 2U) {
            assert(result == NAV_PLAN_ENDPOINT_BLOCKED);
        } else {
            assert(result == NAV_PLAN_OK);
            assert(fabsf(g_nav_profile.v_limit[path.count / 2] - NAV_CHASSIS_MAX_LINEAR_MPS) < 0.001f);
        }
    }

    /* 使用可被雷达测到的侧墙验证畅通走廊的代价地图和巡航。 */
    for (unsigned y = 0; y < BUILD_MAP_HEIGHT; ++y) {
        const bool wall = y == center_y - 6U || y == center_y + 6U;
        for (unsigned x = 0; x < BUILD_MAP_WIDTH; ++x) {
            Cell *cell = &g_build_map_cells[y * BUILD_MAP_WIDTH + x];
            cell->observed = 1;
            cell->log_odds = wall ? 3.0f : -1.0f;
        }
    }
    const float goal_x = 3.42f;
    /* 起终点偏向同一面墙时，中段仍应主动接近走廊中线。 */
    robot.y = 0.10f;
    assert(App_NavigationPlan_Create(goal_x, robot.y, &path) == NAV_PLAN_OK);
    assert(path.points[0].y == robot.y && path.points[path.count - 1].y == robot.y);
    for (int i = 0; i < path.count; ++i) {
        if (path.points[i].x >= 1.0f && path.points[i].x <= 2.5f) {
            assert(fabsf(path.points[i].y - 0.02f) < 0.035f);
        }
    }
    robot.y = 0.02f;
    preview(15, goal_x, robot.y);
    const uint8_t center = g_build_map_obstacles[center_y * BUILD_MAP_WIDTH + center_x];
    const uint8_t near = g_build_map_obstacles[(center_y + 7U) * BUILD_MAP_WIDTH + center_x];
    const uint8_t soft = g_build_map_obstacles[(center_y + 9U) * BUILD_MAP_WIDTH + center_x];
    const uint8_t beyond = g_build_map_obstacles[(center_y + 25U) * BUILD_MAP_WIDTH + center_x];
    assert(center > NAV_COST_FREE && center < soft);
    assert(near == NAV_COST_INSCRIBED && soft < near && beyond == NAV_COST_FREE);
    assert(g_nav_profile.v_limit[g_nav_profile.count / 2] >= 1.04f);
    App_NavigationPlan_SyncLocalMap(robot, (uint32_t)(clock_us / 1000U), true);
    assert(App_NavigationPlan_QueryFusedCost(robot.x, robot.y + 0.20f) == NAV_COST_INSCRIBED);
    assert(App_NavigationPlan_QueryFusedCost(robot.x, robot.y + 0.28f) == NAV_COST_INSCRIBED);
    assert(App_NavigationPlan_QueryFusedCost(robot.x, robot.y + 0.32f) == NAV_COST_INSCRIBED);
    const uint8_t wall_margin = App_NavigationPlan_QueryFusedCost(robot.x, robot.y + 0.36f);
    assert(wall_margin > NAV_COST_FREE && wall_margin < NAV_COST_INSCRIBED);

    App_Navigation_OnRemoteStart(34, 1400);
    simulated_drive_deadband = 0.12f;
    step();
    assert(mode_out == 1 && velocity >= simulated_drive_deadband);
    float fastest = 0.0f;
    for (unsigned i = 0; i < 300 && robot.x < 2.10f; ++i) {
        const Ray side_walls[] = {{.angle = 1.5707963f, .distance = 0.24f, .hit = 1},
                                  {.angle = -1.5707963f, .distance = 0.24f, .hit = 1}};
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

static void test_zero_replan_near_walls_and_jitter(void)
{
    robot = (Pose){.x = 0.02f, .y = 0.02f, .theta = 0.0f};
    App_Navigation_Init();
    const unsigned center_y = BUILD_MAP_HEIGHT / 2U;
    for (unsigned y = 0; y < BUILD_MAP_HEIGHT; ++y) {
        const bool wall = y == center_y - 7U || y == center_y + 7U;
        for (unsigned x = 0; x < BUILD_MAP_WIDTH; ++x) {
            Cell *cell = &g_build_map_cells[y * BUILD_MAP_WIDTH + x];
            cell->observed = 1;
            cell->log_odds = wall ? 3.0f : -1.0f;
        }
    }
    const float goal_x = 3.22f;
    preview(23, goal_x, robot.y);
    App_Navigation_OnRemoteStart(46, 2200);
    float peak = 0.0f;
    for (unsigned i = 0; i < 400 && g_navigation_state == NAV_RUNNING; ++i) {
        /* 模拟贴墙高速行驶时单帧 1 格（4 cm）噪点向走廊内侧抖动，不得触发误刹车或误重规划。 */
        const float jitter_left = (i % 5U == 0U) ? 0.24f : 0.28f;
        const float jitter_right = (i % 7U == 0U) ? 0.24f : 0.28f;
        const Ray rays[] = {
            {.angle = 0.0f, .distance = 3.0f, .hit = 0},
            {.angle = 1.5707963f, .distance = jitter_left, .hit = 1},
            {.angle = -1.5707963f, .distance = jitter_right, .hit = 1}
        };
        App_NavigationPlan_OnLidarRays(robot, rays, 3, (uint32_t)(clock_us / 1000U));
        step();
        if (g_navigation_state == NAV_RUNNING) {
            assert(mode_out == 1 && velocity > 0.0f && g_navigation_avoid_mode == 0U);
            peak = fmaxf(peak, velocity);
        }
    }
    assert(g_navigation_state == NAV_DONE && g_navigation_replans == 0U);
    assert(peak >= 1.04f && fabsf(robot.x - goal_x) <= goal_tolerance_m);
}

static void test_competition_moved_obstacles_and_local_avoid(void)
{
    /* 1. 模拟比赛场景：建图时旧障碍在 (1.20, 0.0)，赛前被搬走并放到新位置 (2.30, 0.0)。 */
    for (unsigned i = 0; i < BUILD_MAP_CELLS; ++i) {
        g_build_map_cells[i].observed = 1;
        g_build_map_cells[i].log_odds = -1.0f;
    }
    const int old_x0 = (int)floorf((1.10f - BUILD_MAP_ORIGIN_X) / BUILD_MAP_RESOLUTION);
    const int old_x1 = (int)floorf((1.30f - BUILD_MAP_ORIGIN_X) / BUILD_MAP_RESOLUTION);
    const int old_y0 = (int)floorf((-0.24f - BUILD_MAP_ORIGIN_Y) / BUILD_MAP_RESOLUTION);
    const int old_y1 = (int)floorf((0.24f - BUILD_MAP_ORIGIN_Y) / BUILD_MAP_RESOLUTION);
    for (int gy = old_y0; gy <= old_y1; ++gy) {
        for (int gx = old_x0; gx <= old_x1; ++gx) {
            g_build_map_cells[gy * BUILD_MAP_WIDTH + gx].log_odds = 3.5f;
        }
    }
    robot = (Pose){.x = 0.0f, .y = 0.0f, .theta = 0.0f};
    App_Navigation_Init();
    assert(App_NavigationPlan_CheckFootprint(1.20f, 0.0f) == NAV_FOOTPRINT_BLOCKED);

    /* 实时导航更新：射线穿透旧障碍区并命中 2.30 m 处新搬入的障碍物。 */
    Ray sweep[33];
    for (int i = 0; i < 33; ++i) {
        const float ang = -0.32f + 0.02f * (float)i;
        const float y_at_new = 2.30f * tanf(ang);
        const bool hit_box = fabsf(y_at_new) <= 0.25f;
        sweep[i] = (Ray){.angle = ang, .distance = hit_box ? (2.30f / cosf(ang)) : 4.0f, .hit = hit_box ? 1 : 0};
    }
    for (uint32_t f = 1U; f <= 6U; ++f) {
        uint32_t added = 0U, cleared = 0U;
        assert(map_update_nav(&g_build_map, robot, sweep, 33, f, NULL, &added, &cleared) == 0);
        if (added + cleared > 0U) g_build_map_obstacle_revision++;
    }
    /* 旧障碍在主地图中彻底永久清除，新障碍已写入主地图；即使过去 4.5 s（> 旧 3 s 超时）旧障碍也绝不复活。 */
    const int old_cx = (int)floorf((1.20f - BUILD_MAP_ORIGIN_X) / BUILD_MAP_RESOLUTION);
    const int old_cy = (int)floorf((0.00f - BUILD_MAP_ORIGIN_Y) / BUILD_MAP_RESOLUTION);
    const int new_cx = (int)floorf((2.30f - BUILD_MAP_ORIGIN_X) / BUILD_MAP_RESOLUTION);
    assert(g_build_map_cells[old_cy * BUILD_MAP_WIDTH + old_cx].log_odds < 0.0f);
    assert(g_build_map_cells[old_cy * BUILD_MAP_WIDTH + new_cx].log_odds >= 1.5f);
    clock_us += 4500000U;
    App_NavigationPlan_SyncLocalMap(robot, (uint32_t)(clock_us / 1000U), false);
    assert(App_NavigationPlan_CheckFootprint(1.20f, 0.0f) == NAV_FOOTPRINT_CLEAR);
    assert(App_NavigationPlan_CheckFootprint(2.25f, 0.0f) == NAV_FOOTPRINT_BLOCKED);

    /* 2. 按原路径全速行驶，遇到前方新搬入宽障碍走不过去时，不改写全局路径、直接局部动态绕障后归队到终点。 */
    for (unsigned i = 0; i < BUILD_MAP_CELLS; ++i) {
        g_build_map_cells[i].observed = 1;
        g_build_map_cells[i].log_odds = -1.0f;
    }
    robot = (Pose){.x = 0.0f, .y = 0.0f, .theta = 0.0f};
    App_Navigation_Init();
    preview(24, 4.20f, 0.0f);
    App_Navigation_OnRemoteStart(47, 2300);

    bool obstacle_active = false;
    bool used_local_detour = false;
    bool rejoined_path = false;
    float peak_before_block = 0.0f;
    float min_box_clearance = 99.0f;
    uint32_t nav_frame = 100U;

    for (unsigned i = 0; i < 1000 && g_navigation_state == NAV_RUNNING; ++i) {
        if (!obstacle_active && robot.x >= 0.45f) obstacle_active = true;
        Ray rays[61];
        for (int k = 0; k < 61; ++k) {
            const float rel_ang = -0.45f + 0.015f * (float)k;
            const float world_ang = robot.theta + rel_ang;
            const float dx = cosf(world_ang), dy = sinf(world_ang);
            float dist = 4.2f;
            int hit = 0;
            if (obstacle_active) {
                /* 新搬入障碍盒：[2.75, 2.95] x [-0.22, 0.22]（宽 44 cm + 1.5 倍膨胀） */
                const float p[4] = {-dx, dx, -dy, dy};
                const float q[4] = {robot.x - 2.75f, 2.95f - robot.x, robot.y - (-0.22f), 0.22f - robot.y};
                float tmin = 0.0f, tmax = dist;
                bool ok = true;
                for (int s = 0; s < 4; ++s) {
                    if (fabsf(p[s]) < 1e-6f) { if (q[s] < 0.0f) { ok = false; break; } }
                    else {
                        const float t = q[s] / p[s];
                        if (p[s] < 0.0f) { if (t > tmin) tmin = t; }
                        else { if (t < tmax) tmax = t; }
                        if (tmin > tmax) { ok = false; break; }
                    }
                }
                if (ok && tmin > 0.14f && tmin < dist) { dist = tmin; hit = 1; }
            }
            rays[k] = (Ray){.angle = rel_ang, .distance = dist, .hit = hit};
        }
        App_NavigationPlan_OnLidarRays(robot, rays, 61, (uint32_t)(clock_us / 1000U));
        if (i % 5U == 0U) {
            uint32_t added = 0U, cleared = 0U;
            assert(map_update_nav(&g_build_map, robot, rays, 61, ++nav_frame, NULL, &added, &cleared) == 0);
            if (added + cleared > 0U) g_build_map_obstacle_revision++;
        }

        step();
        if (!used_local_detour && g_navigation_avoid_mode == NAV_AVOID_PASS_THROUGH) {
            peak_before_block = fmaxf(peak_before_block, velocity);
        }
        if (g_navigation_avoid_mode == NAV_AVOID_DETOUR) used_local_detour = true;
        if (used_local_detour && g_navigation_avoid_mode == NAV_AVOID_PASS_THROUGH && robot.x > 3.15f) {
            rejoined_path = true;
        }
        if (obstacle_active) {
            const float cx = fmaxf(2.75f, fminf(robot.x, 2.95f));
            const float cy = fmaxf(-0.22f, fminf(robot.y, 0.22f));
            min_box_clearance = fminf(min_box_clearance, hypotf(robot.x - cx, robot.y - cy));
        }
    }

    if (g_navigation_state != NAV_DONE || !used_local_detour || !rejoined_path || g_navigation_replans != 0U) {
        fprintf(stderr, "Competition local avoid: state=%d detour=%d rejoin=%d replans=%lu peak=%.2f clr=%.3f pose=(%.3f,%.3f,%.3f)\n",
                g_navigation_state, used_local_detour, rejoined_path, (unsigned long)g_navigation_replans,
                peak_before_block, min_box_clearance, robot.x, robot.y, robot.theta);
    }
    assert(g_navigation_state == NAV_DONE);
    assert(peak_before_block >= 1.04f);
    assert(used_local_detour && rejoined_path && g_navigation_replans == 0U);
    assert(min_box_clearance >= NAV_BODY_RADIUS_M - 0.02f);
    assert(hypotf(robot.x - 4.20f, robot.y) <= goal_tolerance_m);
}

static void test_speckle_and_tiny_obstacle_filtered(void)
{
    /* 保墙去噪验证：跨度不超过车体半径的静态杂点、以及开阔区 1~2 格动态雷达飞点均不得引发刹车或重规划，
     * 同时 1 格厚的真实走廊墙壁必须完整保留。 */
    robot = (Pose){.x = 0.02f, .y = 0.02f, .theta = 0.0f};
    App_Navigation_Init();
    const unsigned cy = BUILD_MAP_HEIGHT / 2U;
    const unsigned cx = BUILD_MAP_WIDTH / 2U;
    for (unsigned y = 0; y < BUILD_MAP_HEIGHT; ++y) {
        const bool wall = y == cy - 7U || y == cy + 7U;
        for (unsigned x = 0; x < BUILD_MAP_WIDTH; ++x) {
            g_build_map_cells[y * BUILD_MAP_WIDTH + x] = (Cell){
                .observed = 1, .log_odds = wall ? 3.5f : -1.0f};
        }
    }
    /* 在直道正中央埋入 1 格孤立杂点（x=1.0 m）和 2 格孤立碎点（x=1.8 m），模拟建图毛刺/地面微小杂物。 */
    g_build_map_cells[cy * BUILD_MAP_WIDTH + cx + 25U].log_odds = 3.5f;
    g_build_map_cells[cy * BUILD_MAP_WIDTH + cx + 45U].log_odds = 3.5f;
    g_build_map_cells[cy * BUILD_MAP_WIDTH + cx + 46U].log_odds = 3.5f;
    for (unsigned y = cy; y <= cy + 1U; ++y) {
        for (unsigned x = cx + 62U; x <= cx + 63U; ++x) {
            g_build_map_cells[y * BUILD_MAP_WIDTH + x].log_odds = 3.5f;
        }
    }
    for (unsigned x = cx + 100U; x <= cx + 102U; ++x) {
        g_build_map_cells[cy * BUILD_MAP_WIDTH + x].log_odds = 3.5f;
    }

    /* 1 格厚的真墙必须依然被足迹检查拦住，而 1~2 格孤立碎点必须被滤除。 */
    assert(App_NavigationPlan_CheckFootprint(1.02f, 0.02f) == NAV_FOOTPRINT_CLEAR);
    assert(App_NavigationPlan_CheckFootprint(1.82f, 0.02f) == NAV_FOOTPRINT_CLEAR);
    assert(App_NavigationPlan_CheckFootprint(2.54f, 0.06f) == NAV_FOOTPRINT_CLEAR);
    assert(App_NavigationPlan_CheckFootprint(4.06f, 0.02f) == NAV_FOOTPRINT_BLOCKED);
    assert(App_NavigationPlan_CheckFootprint(1.02f, 0.26f) == NAV_FOOTPRINT_BLOCKED);

    const float goal_x = 3.22f;
    preview(25, goal_x, robot.y);
    for (int i = 0; i < g_nav_path.count; ++i) {
        assert(fabsf(g_nav_path.points[i].y - robot.y) < 0.08f);
    }

    App_Navigation_OnRemoteStart(48, 2400);
    float peak = 0.0f;
    for (unsigned i = 0; i < 400 && g_navigation_state == NAV_RUNNING; ++i) {
        /* 运行中持续向固定世界坐标打入 1 格(1.22,0.02) 与 2 格(2.02~2.06,0.02) 小障碍（连续多帧确认），
         * 以及周期性孤立单帧飞点，均不得触发顿挫、刹车或改道。 */
        Ray rays[4];
        int n = 0;
        rays[n++] = (Ray){.angle = -0.25f, .distance = 3.0f, .hit = 0};
        if (robot.x < 1.05f) {
            rays[n++] = (Ray){atan2f(0.02f - robot.y, 1.22f - robot.x) - robot.theta,
                              hypotf(1.22f - robot.x, 0.02f - robot.y), 1};
        }
        if (robot.x > 0.60f && robot.x < 1.85f) {
            rays[n++] = (Ray){atan2f(0.02f - robot.y, 2.02f - robot.x) - robot.theta,
                              hypotf(2.02f - robot.x, 0.02f - robot.y), 1};
            rays[n++] = (Ray){atan2f(0.02f - robot.y, 2.06f - robot.x) - robot.theta,
                              hypotf(2.06f - robot.x, 0.02f - robot.y), 1};
        } else if (i % 15U == 0U) {
            rays[n++] = (Ray){.angle = 0.0f, .distance = 0.75f, .hit = 1};
        }
        App_NavigationPlan_OnLidarRays(robot, rays, n, (uint32_t)(clock_us / 1000U));
        const float prev_v = velocity;
        step();
        if (g_navigation_state == NAV_RUNNING) {
            assert(mode_out == 1 && velocity > 0.0f && g_navigation_avoid_mode == 0U);
            if (robot.x < 2.20f) assert(velocity + 0.01f >= prev_v);
            peak = fmaxf(peak, velocity);
        }
    }
    assert(g_navigation_state == NAV_DONE && g_navigation_replans == 0U);
    assert(peak >= 1.04f && fabsf(robot.x - goal_x) <= goal_tolerance_m);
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

static void feed_room_scan(float yaw_error, float obstacle_x)
{
    const Stm32PoseDef odom = {.x = robot.x, .y = robot.y, .yaw = robot.theta + odom_yaw_bias};
    const unsigned packets = 24U;
    for (unsigned p = 0; p < packets; ++p) {
        OnePointDef points[POINT_PER_PACK];
        for (unsigned j = 0; j < POINT_PER_PACK; ++j) {
            const float angle = 2.0f * SLAM_PI * (float)(p * POINT_PER_PACK + j) /
                                (float)(packets * POINT_PER_PACK);
            const float world = robot.theta - angle + yaw_error;
            const float dx = cosf(world), dy = sinf(world);
            const float tx = ((dx >= 0.0f ? 3.1f : -2.4f) - robot.x) / (fabsf(dx) > 1e-6f ? dx : 1e-6f);
            const float ty = ((dy >= 0.0f ? 1.65f : -1.35f) - robot.y) / (fabsf(dy) > 1e-6f ? dy : 1e-6f);
            float distance = fminf(tx, ty);
            if (isfinite(obstacle_x) && fabsf(dx) > 1e-6f) {
                const float t = (obstacle_x - robot.x) / dx;
                if (t > 0.0f && t < distance && fabsf(robot.y + t * dy) < 0.15f) distance = t;
            }
            points[j] = (OnePointDef){.angle = (uint16_t)(angle * 18000.0f / SLAM_PI),
                                     .distance = (uint16_t)(1000.0f * distance)};
        }
        App_BuildMap_OnPoints(points, POINT_PER_PACK, &odom, clock_us);
    }
}

static void test_short_localization_loss_at_blocked_start(void)
{
    const float obstacle_x = 0.28f, goal_x = 2.55f;
    robot = (Pose){0};
    App_BuildMap_Init();
    App_BuildMap_SetSlamEnabled(true);
    App_Navigation_Init();
    for (unsigned i = 0; i < 10U; ++i) {
        step();
        feed_room_scan(0.0f, NAN);
    }
    App_BuildMap_SetLocalizationMode(true);
    command(NAV_USB_PLAN, 30, goal_x, 0.0f, false);
    for (unsigned i = 0; i < 40U && g_navigation_state == NAV_PLANNING; ++i) step();
    assert(g_navigation_state == NAV_PREVIEW);
    command(NAV_USB_PATH_RECEIVED, 30, 0.0f, 0.0f, false);
    assert(g_navigation_state == NAV_READY);
    feed_room_scan(0.0f, NAN);
    assert(App_BuildMap_NavigationPoseReliable(clock_us, 0U));
    for (unsigned i = 0; i < 12U && App_BuildMap_NavigationPoseReliable(clock_us, 0U); ++i) {
        advance_chassis();
        feed_room_scan(0.23f, NAN);
        App_Navigation_Poll();
    }
    assert(!App_BuildMap_NavigationPoseReliable(clock_us, 0U));

    connected = false;
    App_Navigation_OnRemoteStart(81, 2100);
    assert(g_navigation_state == NAV_RUNNING && g_navigation_error == NAV_LOCALIZATION_COASTING);
    App_BuildMap_SetNavLiveUpdateMode(true);
    bool moving_around_obstacle = false;
    for (unsigned i = 0; i < 30U; ++i) {
        advance_chassis();
        const uint32_t now_ms = (uint32_t)(clock_us / 1000U);
        feed_obstacle_bar(robot, obstacle_x, -0.08f, 0.0f, 0.04f, now_ms);
        feed_obstacle_bar(robot, obstacle_x, 0.0f, 0.0f, 0.04f, now_ms);
        feed_obstacle_bar(robot, obstacle_x, 0.08f, 0.0f, 0.04f, now_ms);
        App_Navigation_Poll();
        assert(g_navigation_state == NAV_RUNNING && g_navigation_error == NAV_LOCALIZATION_COASTING);
        assert(velocity >= 0.0f && velocity <= 0.35f && fabsf(angular) <= 1.0f);
        assert(hypotf(robot.x - obstacle_x, fmaxf(0.0f, fabsf(robot.y) - 0.15f)) >= NAV_BODY_RADIUS_M);
        if (g_navigation_avoid_mode == NAV_AVOID_DETOUR && velocity > 0.0f) moving_around_obstacle = true;
    }
    assert(moving_around_obstacle && fabsf(robot.y) > 0.01f);

    peak_velocity = 0.0f;
    bool passed = false;
    bool moved_during_second_loss = false;
    unsigned disturbance_scans = 0U;
    for (unsigned i = 0; i < 400U && g_navigation_state != NAV_DONE; ++i) {
        if (g_navigation_state == NAV_RECOVERING) App_BuildMap_SetNavRecoveryMode();
        else App_BuildMap_SetNavLiveUpdateMode(true);
        advance_chassis();
        const bool briefly_lost = passed && disturbance_scans < 10U;
        if (briefly_lost && disturbance_scans == 0U) peak_velocity = 0.0f;
        if (briefly_lost) ++disturbance_scans;
        feed_room_scan(briefly_lost ? 0.23f : 0.0f, obstacle_x);
        App_Navigation_Poll();
        const float dx = fabsf(robot.x - obstacle_x);
        const float dy = fmaxf(0.0f, fabsf(robot.y) - 0.15f);
        assert(hypotf(dx, dy) >= NAV_BODY_RADIUS_M);
        if (robot.x > obstacle_x + NAV_BODY_RADIUS_M) passed = true;
        if (briefly_lost && g_navigation_error == NAV_LOCALIZATION_COASTING && velocity > 0.0f) {
            assert(velocity <= 0.35f && fabsf(angular) <= 1.0f);
            moved_during_second_loss = true;
        }
    }
    assert(passed && moved_during_second_loss && peak_velocity > 0.50f);
    assert(g_navigation_state == NAV_DONE && g_navigation_error == NAV_OK);
    connected = true;
    App_BuildMap_SetSlamEnabled(false);
}

static void test_localization_recovers_without_operator(void)
{
    robot = (Pose){0};
    App_BuildMap_Init();
    App_BuildMap_SetSlamEnabled(true);
    App_BuildMap_SetLocalizationMode(false);
    App_Navigation_Init();
    for (unsigned i = 0; i < 10U; ++i) {
        step();
        feed_room_scan(0.0f, NAN);
    }
    App_BuildMap_SetLocalizationMode(true);
    command(NAV_USB_PLAN, 29, 1.85f, 0.0f, false);
    for (unsigned i = 0; i < 40U && g_navigation_state == NAV_PLANNING; ++i) step();
    assert(g_navigation_state == NAV_PREVIEW);
    command(NAV_USB_PATH_RECEIVED, 29, 0.0f, 0.0f, false);
    assert(g_navigation_state == NAV_READY);
    feed_room_scan(0.0f, NAN);
    App_Navigation_OnRemoteStart(80, 2000);
    assert(g_navigation_state == NAV_RUNNING);
    connected = false;
    App_BuildMap_SetNavLiveUpdateMode(true);
    for (unsigned i = 0; i < 30U && robot.x < 0.30f; ++i) {
        advance_chassis();
        feed_room_scan(0.0f, NAN);
        App_Navigation_Poll();
    }
    assert(robot.x >= 0.15f && mode_out == 1);
    bool saw_coasting = false;
    for (unsigned i = 0; i < 8U && g_navigation_state == NAV_RUNNING; ++i) {
        advance_chassis();
        feed_room_scan(0.23f, NAN);
        App_Navigation_Poll();
        if (g_navigation_error == NAV_LOCALIZATION_COASTING) {
            saw_coasting = true;
            assert(velocity >= 0.0f && velocity <= 0.35f && fabsf(angular) <= 1.0f);
        }
    }
    assert(saw_coasting && g_navigation_state == NAV_RUNNING);
    for (unsigned i = 0; i < 6U; ++i) {
        advance_chassis();
        feed_room_scan(0.0f, NAN);
        App_Navigation_Poll();
        assert(g_navigation_state == NAV_RUNNING && mode_out == 1);
    }
    assert(g_navigation_error == NAV_OK);
    for (unsigned i = 0; i < 8U; ++i) {
        advance_chassis();
        feed_room_scan(0.23f, NAN);
        App_Navigation_Poll();
    }
    assert(g_navigation_state == NAV_RUNNING && g_navigation_error == NAV_LOCALIZATION_COASTING);
    /* 在无有效整圈定位的情况下跨过短时续行窗口，直到板端自行制动。 */
    const Ray clear = {.angle = 0.0f, .distance = 2.0f, .hit = 0};
    for (unsigned i = 0; i < 55U; ++i) {
        App_NavigationPlan_OnLidarRays(robot, &clear, 1, (uint32_t)(clock_us / 1000U));
        step();
    }
    assert(g_navigation_state == NAV_RECOVERING && mode_out == 2 && g_navigation_replans == 0U);
    /* 障碍物留在停稳后的原路上，板端必须通过新雷达扫描定位，并自行绕行。 */
    const float obstacle_x = robot.x + 0.60f;
    bool resumed = false, detoured = false;
    bool drift_injected = false, recovered_after_detour = false;
    uint64_t stopped_after_detour = 0U;
    for (unsigned i = 0; i < 300U && g_navigation_state != NAV_DONE; ++i) {
        if (detoured && !drift_injected && robot.x > obstacle_x + 0.10f) {
            /* 绕过障碍后模拟底盘航向估计突变，雷达仍观测真实的车身航向。 */
            odom_yaw_bias = 0.31f;
            drift_injected = true;
            App_BuildMap_ResetScanAccum();
        }
        if (g_navigation_state == NAV_RECOVERING) App_BuildMap_SetNavRecoveryMode();
        else App_BuildMap_SetNavLiveUpdateMode(true);
        advance_chassis();
        feed_room_scan(0.0f, obstacle_x);
        App_Navigation_Poll();
        const float dx = fabsf(robot.x - obstacle_x);
        const float dy = fabsf(robot.y);
        assert(hypotf(dx, fmaxf(0.0f, dy - 0.15f)) >= NAV_BODY_RADIUS_M);
        if (dx < 0.08f && dy > 0.20f) detoured = true;
        if (g_navigation_replans > 0U && g_navigation_state == NAV_RUNNING && mode_out == 1) resumed = true;
        if (drift_injected && g_navigation_state == NAV_RECOVERING && stopped_after_detour == 0U) {
            assert(g_navigation_error == NAV_LOCALIZATION_UNCERTAIN && mode_out == 2);
            stopped_after_detour = clock_us;
        }
        if (stopped_after_detour && g_navigation_state == NAV_RUNNING && mode_out == 1) {
            if (!recovered_after_detour) assert(clock_us - stopped_after_detour <= 1200000U);
            recovered_after_detour = true;
        }
    }
    assert(resumed && detoured && recovered_after_detour && g_navigation_replans >= 2U);
    assert(g_navigation_state == NAV_DONE && hypotf(robot.x - 1.85f, robot.y) <= 0.10f);
    odom_yaw_bias = 0.0f;
    connected = true;
    App_BuildMap_SetSlamEnabled(false);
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
    const int wall_col = BUILD_MAP_WIDTH / 2 + 11;
    const int wall_mid_row = BUILD_MAP_HEIGHT / 2;
    const int wall_half_height_cells = 5;
    for (int y = wall_mid_row - wall_half_height_cells; y <= wall_mid_row + wall_half_height_cells; ++y) {
        g_build_map_cells[y * BUILD_MAP_WIDTH + wall_col].log_odds = 3;
    }
    App_Navigation_Init();
    /* 无路径时按下 START 应被忽略并保持原状态。 */
    App_Navigation_OnRemoteStart(10, 50);
    assert(g_navigation_state == NAV_IDLE && g_navigation_error == NAV_OK);

    command(NAV_USB_PLAN, 1, 0.9f, 0, true);
    assert(g_navigation_state == NAV_IDLE);
    preview(2, 0.9f, 0);
    const float wall_x = BUILD_MAP_ORIGIN_X + ((float)wall_col + 0.5f) * BUILD_MAP_RESOLUTION;
    const float wall_y = BUILD_MAP_ORIGIN_Y + ((float)wall_mid_row + 0.5f) * BUILD_MAP_RESOLUTION;
    const float wall_half_height = (float)wall_half_height_cells * BUILD_MAP_RESOLUTION;
    for (int i = 0; i < g_nav_path.count; ++i) {
        const NavPathPoint point = g_nav_path.points[i];
        const float end_gap = fmaxf(0.0f, fabsf(point.y - wall_y) - wall_half_height);
        assert(hypotf(point.x - wall_x, end_gap) > 0.25f);
    }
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
    reported_state = NAV_IDLE;
    command(NAV_USB_GET_PATH, 0, 0, 0, false);
    assert(reported_state == NAV_RUNNING && reported_error == NAV_OK);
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
    assert(g_navigation_state == NAV_DONE && g_navigation_replans == 0U &&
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
    test_unconfirmed_localization_brakes();
    test_turn_stall_and_status_retry();
    test_blocked_start_detours_offline();
    test_blocked_start_waits_for_clearance_offline();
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
    test_escape_from_start_inflation();
    test_full_speed_with_live_lidar();
    test_collision_recovery(false);
    test_collision_recovery(true);
    test_goal_without_final_heading();
    test_static_clear_evidence();
    test_local_detour_around_cone(0.0f, false);
    test_local_detour_around_cone(1.0f, false);
    test_local_detour_around_cone(1.0f, true);
    test_local_detour_around_cone(0.0f, true);
    test_global_detour(SIDE_OPEN);
    test_global_detour(SIDE_CLEARED_BY_LIDAR);
    test_global_detour(SIDE_BLOCKED);
    test_open_race_route();
    test_corridor_inflation();
    test_zero_replan_near_walls_and_jitter();
    test_competition_moved_obstacles_and_local_avoid();
    test_speckle_and_tiny_obstacle_filtered();
    test_expanded_map_navigation();
    test_short_localization_loss_at_blocked_start();
    test_localization_recovers_without_operator();
    puts("NavFn, USB preview, single-START autonomous recovery and emergency stop tests passed");
}
