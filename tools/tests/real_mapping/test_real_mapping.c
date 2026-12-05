#include "app_buildmap.h"
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
bool Serial_debug_send(const uint8_t *data, uint32_t len) { (void)data; (void)len; return true; }
static uint8_t snapshot[(BUILD_MAP_SNAPSHOT_CELLS + 3U) / 4U + 45U];
static uint32_t snapshot_size;
static uint8_t last_diagnostic[106];
static uint32_t last_diagnostic_size;
static unsigned diagnostics;
static bool tx_available = true;
bool UsbSerial_can_send(uint32_t len) { return tx_available && len <= sizeof(snapshot); }
bool UsbSerial_send(const uint8_t *data, uint32_t len) {
    assert(len <= sizeof(snapshot));
    if (data[4] == 'D') {
        assert((len == 66U && data[5] == 1) || (len == 106U && data[5] == 2));
        memcpy(last_diagnostic, data, len);
        last_diagnostic_size = len;
        diagnostics++;
    } else {
        memcpy(snapshot, data, len);
        snapshot_size = len;
    }
    return true;
}

static void assert_packet_checksum(const uint8_t *packet, uint32_t size)
{
    uint16_t checksum = 0xffffU;
    for (unsigned i = 2; i < size - 2U; ++i) {
        checksum ^= packet[i];
        for (unsigned k = 0; k < 8; ++k) {
            checksum = (uint16_t)((checksum >> 1) ^ ((checksum & 1U) ? 0xa001U : 0U));
        }
    }
    assert(checksum == (uint16_t)(packet[size - 2U] | packet[size - 1U] << 8));
}

bool g_robot_pose_valid;
float g_robot_x, g_robot_y, g_robot_yaw;
volatile bool g_timestamp_ready = true;
static bool pose_available;
static Stm32PoseDef latest_pose;
uint64_t gpt_get_timestamp_us(void) { return 1000000U; }
bool stm32_pose_at(uint64_t time_us, Stm32PoseDef *out) {
    assert(time_us == 1000000U);
    if (!pose_available) return false;
    *out = latest_pose;
    return true;
}

static bool sim_pillar_present = true;
static bool sim_moved_box_present = false;
static bool sim_drop_east_wall = false;

static float ray_room_dist(float x, float y, float ang)
{
    float dx = cosf(ang), dy = sinf(ang), d = 7.0f;
    if (dx > 1e-6f && !sim_drop_east_wall) { float t = ( 2.5f - x) / dx; if (t > 0 && t < d) d = t; }
    if (dx < -1e-6f) { float t = (-2.5f - x) / dx; if (t > 0 && t < d) d = t; }
    if (dy > 1e-6f)  { float t = ( 2.5f - y) / dy; if (t > 0 && t < d) d = t; }
    if (dy < -1e-6f) { float t = (-2.5f - y) / dy; if (t > 0 && t < d) d = t; }
    // 非对称内柱 [-0.4, 0.3] x [-0.2, 0.8]
    if (sim_pillar_present) {
        float p[4] = {-dx, dx, -dy, dy};
        float q[4] = {x - (-0.4f), 0.3f - x, y - (-0.2f), 0.8f - y};
        float tmin = 0.0f, tmax = d;
        int ok = 1;
        for (int k = 0; k < 4; ++k) {
            if (fabsf(p[k]) < 1e-9f) { if (q[k] < 0.0f) { ok = 0; break; } }
            else {
                float t = q[k] / p[k];
                if (p[k] < 0.0f) { if (t > tmin) tmin = t; }
                else { if (t < tmax) tmax = t; }
                if (tmin > tmax) { ok = 0; break; }
            }
        }
        if (ok && tmin > 0.0f && tmin < d) d = tmin;
    }
    // 赛前搬到新位置的障碍物 [0.6, 1.0] x [-1.4, -0.6]
    if (sim_moved_box_present) {
        float p[4] = {-dx, dx, -dy, dy};
        float q[4] = {x - 0.6f, 1.0f - x, y - (-1.4f), -0.6f - y};
        float tmin = 0.0f, tmax = d;
        int ok = 1;
        for (int k = 0; k < 4; ++k) {
            if (fabsf(p[k]) < 1e-9f) { if (q[k] < 0.0f) { ok = 0; break; } }
            else {
                float t = q[k] / p[k];
                if (p[k] < 0.0f) { if (t > tmin) tmin = t; }
                else { if (t < tmax) tmax = t; }
                if (tmin > tmax) { ok = 0; break; }
            }
        }
        if (ok && tmin > 0.0f && tmin < d) d = tmin;
    }
    return d;
}

static void feed_n10_turn(float true_x, float true_y, float true_yaw,
                          float odom_x, float odom_y, float odom_yaw)
{
    const int packs = 24;
    for (int p = 0; p < packs; ++p) {
        OnePointDef pts[POINT_PER_PACK];
        for (int i = 0; i < POINT_PER_PACK; ++i) {
            int idx = p * POINT_PER_PACK + i;
            float ccw = -3.14159265f + (2.0f * 3.14159265f * (float)idx) / (float)(packs * POINT_PER_PACK);
            float dist_m = ray_room_dist(true_x, true_y, true_yaw + ccw);
            float cw_deg = (-ccw) * (180.0f / 3.14159265f);
            while (cw_deg < 0.0f) cw_deg += 360.0f;
            while (cw_deg >= 360.0f) cw_deg -= 360.0f;
            pts[i].angle = (uint16_t)(cw_deg * 100.0f);
            pts[i].distance = (uint16_t)(dist_m * 1000.0f);
        }
        Stm32PoseDef sp = {.timestamp = 1000U, .x = odom_x, .y = odom_y, .yaw = odom_yaw};
        App_BuildMap_OnPoints(pts, POINT_PER_PACK, &sp, gpt_get_timestamp_us());
    }
}

static void test_board_slam_adapter(void)
{
    g_lidar_offset_x_m = 0.0f;
    g_lidar_offset_y_m = 0.0f;
    g_lidar_yaw_rad = 0.0f;
    g_timestamp_ready = true;
    pose_available = true;

    App_BuildMap_Init();
    App_BuildMap_SetSlamEnabled(true);
    diagnostics = 0;

    // 第 1 圈建立参考，第 2~3 圈真车微动而里程计故意多报 8 cm + 0.06 rad 误差
    feed_n10_turn(-1.2f, -1.0f, 0.0f, -1.2f, -1.0f, 0.0f);
    assert(diagnostics == 1U && (last_diagnostic[7] & 1U));
    feed_n10_turn(-1.1f, -1.0f, 0.0f, -1.02f, -0.94f, 0.06f);
    feed_n10_turn(-1.0f, -1.0f, 0.0f, -0.92f, -0.94f, 0.06f);
    assert(g_slam_scans >= 3U && g_build_map_frames >= 3U && g_slam_last_score > 0.5f);
    assert(diagnostics == g_build_map_frames && last_diagnostic[6] == 1);
    assert((last_diagnostic[7] & 26U) == 26U && !(last_diagnostic[7] & 1U));
    assert_packet_checksum(last_diagnostic, last_diagnostic_size);
    uint32_t event_id, scan_id, revision, snapshot_id;
    uint64_t board_us;
    float values[8];
    memcpy(&event_id, last_diagnostic + 8, sizeof(event_id));
    memcpy(&board_us, last_diagnostic + 12, sizeof(board_us));
    memcpy(&scan_id, last_diagnostic + 20, sizeof(scan_id));
    memcpy(&revision, last_diagnostic + 24, sizeof(revision));
    memcpy(&snapshot_id, last_diagnostic + 28, sizeof(snapshot_id));
    memcpy(values, last_diagnostic + 32, sizeof(values));
    assert(event_id == diagnostics && scan_id == g_build_map_frames);
    assert(revision == 0U && snapshot_id == 0U && board_us == gpt_get_timestamp_us());
    assert(values[6] == g_slam_last_score && values[7] > 0.0f);
    assert(fabsf(values[3] - 0.2f) < 0.04f);

    latest_pose = (Stm32PoseDef){.x = -0.92f, .y = -0.94f, .yaw = 0.06f};
    Pose est;
    assert(App_BuildMap_GetRobotPose(&est));
    // map_anchor 锚定在 (-1.2, -1.0)，真车相对移动了 (+0.2, 0.0)
    assert(hypotf(est.x - 0.2f, est.y - 0.0f) < 0.04f);
    assert(fabsf(est.theta) < 0.04f);

    // 验证后台接口安全可调，以及导航纯定位模式绝对冻结地图
    (void)App_BuildMap_BackendHasWork();
    (void)App_BuildMap_BackendStep();
    (void)App_BuildMap_CommitBackend();

    App_BuildMap_SetLocalizationMode(true);
    static Cell frozen_copy[BUILD_MAP_CELLS];
    memcpy(frozen_copy, g_build_map_cells, sizeof(frozen_copy));
    feed_n10_turn(-0.9f, -1.0f, 0.0f, -0.80f, -0.92f, 0.06f);
    assert(!(last_diagnostic[7] & 16U));
    assert(memcmp(frozen_copy, g_build_map_cells, sizeof(frozen_copy)) == 0);
    latest_pose = (Stm32PoseDef){.x = -0.80f, .y = -0.92f, .yaw = 0.06f};
    assert(App_BuildMap_GetRobotPose(&est));
    assert(hypotf(est.x - 0.3f, est.y - 0.0f) < 0.04f);

    // 验证导航实时更新模式：定位保持稳定，同时永久擦除搬走的旧障碍、2 帧确认新障碍且抗单帧噪点。
    App_BuildMap_SetNavLiveUpdateMode(false);
    // 多建 2 帧确保内柱与东墙的初始 log_odds 达到稳定占据（>= 1.5）
    feed_n10_turn(-0.9f, -1.0f, 0.0f, -0.80f, -0.92f, 0.06f);
    feed_n10_turn(-0.9f, -1.0f, 0.0f, -0.80f, -0.92f, 0.06f);
    App_BuildMap_SetNavLiveUpdateMode(true);

    // 地图原点锚定在 (-1.2, -1.0)：旧内柱 [-0.4, 0.3] x [-0.2, 0.8] -> 地图坐标 [0.80, 1.50] x [0.80, 1.80]
    const int px0 = (int)floorf((0.76f - BUILD_MAP_ORIGIN_X) / BUILD_MAP_RESOLUTION);
    const int px1 = (int)floorf((1.54f - BUILD_MAP_ORIGIN_X) / BUILD_MAP_RESOLUTION);
    const int py0 = (int)floorf((0.76f - BUILD_MAP_ORIGIN_Y) / BUILD_MAP_RESOLUTION);
    const int py1 = (int)floorf((1.84f - BUILD_MAP_ORIGIN_Y) / BUILD_MAP_RESOLUTION);
    int pillar_idx = -1;
    float pillar_max_log = -10.0f;
    for (int gy = py0; gy <= py1; ++gy) {
        for (int gx = px0; gx <= px1; ++gx) {
            const int idx = gy * BUILD_MAP_WIDTH + gx;
            if (g_build_map_cells[idx].observed && g_build_map_cells[idx].log_odds > pillar_max_log) {
                pillar_max_log = g_build_map_cells[idx].log_odds;
                pillar_idx = idx;
            }
        }
    }
    assert(pillar_idx >= 0 && pillar_max_log >= 1.5f);

    // 新搬入障碍物左侧面真值 x=0.60, y=-1.0 -> 地图坐标 x=+1.80, y=0.0（恰在栅格边界，允许 ±1 格定位舍入）
    const int new_gx = (int)floorf((1.80f - BUILD_MAP_ORIGIN_X) / BUILD_MAP_RESOLUTION);
    const int new_gy = (int)floorf((0.00f - BUILD_MAP_ORIGIN_Y) / BUILD_MAP_RESOLUTION);
    for (int dx = -1; dx <= 1; ++dx) {
        const int idx = new_gy * BUILD_MAP_WIDTH + (new_gx + dx);
        assert(g_build_map_cells[idx].observed && g_build_map_cells[idx].log_odds < 0.0f);
    }

    const uint32_t rev_before = g_build_map_obstacle_revision;
    sim_pillar_present = false;
    sim_moved_box_present = true;

    // 第 1 帧扫描：新障碍物首次命中保持 < 0（既不触发规划障碍，也不在 PC 快照上产生单帧黑点噪点）
    feed_n10_turn(-0.9f, -1.0f, 0.0f, -0.80f, -0.92f, 0.06f);
    int new_idx = -1;
    for (int dx = -1; dx <= 1; ++dx) {
        const int idx = new_gy * BUILD_MAP_WIDTH + (new_gx + dx);
        assert(g_build_map_cells[idx].log_odds < 0.0f);
        if (g_build_map_cells[idx].log_odds > -0.5f) {
            new_idx = idx;
        }
    }
    assert(new_idx >= 0);

    // 第 2 帧扫描：升至 (0, 1.5)，仍未达到规划占据阈值
    feed_n10_turn(-0.9f, -1.0f, 0.0f, -0.80f, -0.92f, 0.06f);
    assert(g_build_map_cells[new_idx].log_odds > 0.0f && g_build_map_cells[new_idx].log_odds < 1.5f);

    // 第 3 帧扫描：连续 3 帧高置信平稳命中后正式确认写入主地图（>= 1.5）
    feed_n10_turn(-0.9f, -1.0f, 0.0f, -0.80f, -0.92f, 0.06f);
    assert(g_build_map_cells[new_idx].log_odds >= 1.5f);

    // 急转弯帧（单圈角变化 > 0.10 rad）即使匹配成功也必须跳过写主地图，防止旋转拖尾涂脏地图
    static Cell before_spin[BUILD_MAP_CELLS];
    memcpy(before_spin, g_build_map_cells, sizeof(before_spin));
    feed_n10_turn(-0.9f, -1.0f, 0.25f, -0.80f, -0.92f, 0.31f);
    assert(memcmp(before_spin, g_build_map_cells, sizeof(before_spin)) == 0);
    // 回到平稳朝向后继续正常清障
    feed_n10_turn(-0.9f, -1.0f, 0.0f, -0.80f, -0.92f, 0.06f);

    // 连续再扫 4 帧：被搬走的旧内柱被永久彻底清除（log_odds < 0，规划与 PC 快照同步消失）
    for (int k = 0; k < 4; ++k) {
        feed_n10_turn(-0.9f, -1.0f, 0.0f, -0.80f, -0.92f, 0.06f);
    }
    assert(g_build_map_cells[pillar_idx].log_odds < 0.0f);
    assert(g_build_map_obstacle_revision > rev_before);

    // 定位基准未被破坏，位姿依然准确
    assert(App_BuildMap_GetRobotPose(&est));
    assert(hypotf(est.x - 0.3f, est.y - 0.0f) < 0.04f);

    // 东墙真值 x=2.5 -> 地图坐标 x=+3.70, y=+1.00；单帧漏测不能擦掉真墙
    const int wall_gx = (int)floorf((3.70f - BUILD_MAP_ORIGIN_X) / BUILD_MAP_RESOLUTION);
    const int wall_gy = (int)floorf((1.00f - BUILD_MAP_ORIGIN_Y) / BUILD_MAP_RESOLUTION);
    int wall_idx = -1;
    float wall_max_log = -10.0f;
    for (int dy = -3; dy <= 3; ++dy) {
        for (int dx = -3; dx <= 3; ++dx) {
            const int idx = (wall_gy + dy) * BUILD_MAP_WIDTH + (wall_gx + dx);
            if (g_build_map_cells[idx].observed && g_build_map_cells[idx].log_odds > wall_max_log) {
                wall_max_log = g_build_map_cells[idx].log_odds;
                wall_idx = idx;
            }
        }
    }
    assert(wall_idx >= 0 && wall_max_log >= 1.5f);
    sim_drop_east_wall = true;
    feed_n10_turn(-0.9f, -1.0f, 0.0f, -0.80f, -0.92f, 0.06f);
    assert(g_build_map_cells[wall_idx].log_odds >= 1.5f);

    // 恢复模拟状态并验证导航期急刹打滑跟住、大滑移自动扩窗重定位，以及丢定位切回建图不叠画重影
    sim_drop_east_wall = false;
    sim_pillar_present = true;
    sim_moved_box_present = false;
    App_BuildMap_SetLocalizationMode(true);

    // 1. 急刹打滑 15 cm（轮速里程计冻住不变，真实位置前滑 15 cm）：连续两圈内即高置信跟住不丢定位
    // （第一圈可能夹带前一帧滑移前残余扇区，第二圈为完整滑移后扫描）
    feed_n10_turn(-0.75f, -1.0f, 0.0f, -0.80f, -0.92f, 0.06f);
    feed_n10_turn(-0.75f, -1.0f, 0.0f, -0.80f, -0.92f, 0.06f);
    assert(App_BuildMap_GetRobotPose(&est));
    assert(hypotf(est.x - 0.45f, est.y - 0.0f) < 0.05f);

    // 2. 严重打滑 38 cm + 0.22 rad（超出常规 ±24 cm 窗）：连续失配后必须自动扩窗重定位找回真位姿
    const uint32_t before_relocalization = g_slam_pose_revision;
    const uint64_t now_us = gpt_get_timestamp_us();
    for (int k = 0; k < 5; ++k) {
        feed_n10_turn(-0.37f, -1.0f, 0.22f, -0.80f, -0.92f, 0.06f);
        if (k == 2) {
            assert(g_slam_last_score > 0.65f);
            assert(!App_BuildMap_NavigationPoseReliable(now_us, 0U));
        }
    }
    assert(App_BuildMap_GetRobotPose(&est));
    assert(hypotf(est.x - 0.83f, est.y - 0.0f) < 0.06f);
    assert(fabsf(est.theta - 0.22f) < 0.06f);
    assert(g_slam_pose_revision == before_relocalization + 1U);
    assert(App_BuildMap_NavigationPoseReliable(now_us, now_us - 1U));
    assert(!App_BuildMap_NavigationPoseReliable(now_us, now_us));
    assert(!App_BuildMap_NavigationPoseReliable(now_us + 800000U, 0U));

    // 3. 极端绑架态（旋转 1.4 rad 彻底失配，score < 0.25）下切回建图态，严禁把错位扫描叠画进主地图
    App_BuildMap_ResetScanAccum();
    App_BuildMap_SetNavLiveUpdateMode(false);
    static Cell before_ghost[BUILD_MAP_CELLS];
    memcpy(before_ghost, g_build_map_cells, sizeof(before_ghost));
    feed_n10_turn(-0.37f, -1.0f, 1.62f, -0.80f, -0.92f, 0.06f);
    assert(memcmp(before_ghost, g_build_map_cells, sizeof(before_ghost)) == 0);

    App_BuildMap_ResetScanAccum();
    App_BuildMap_SetLocalizationMode(true);
    const uint32_t before_wide_fix = g_slam_pose_revision;
    bool saw_unreliable = false, saw_uncommitted_candidate = false;
    for (int k = 0; k < 22 && g_slam_pose_revision == before_wide_fix; ++k) {
        feed_n10_turn(0.48f, -1.0f, 0.91f, -0.80f, -0.92f, 0.06f);
        if (!App_BuildMap_NavigationPoseReliable(gpt_get_timestamp_us(), 0U)) {
            saw_unreliable = true;
            if (g_slam_last_score >= 0.76f) saw_uncommitted_candidate = true;
        }
    }
    assert(saw_unreliable && saw_uncommitted_candidate && g_slam_pose_revision == before_wide_fix + 1U);
    assert(App_BuildMap_GetRobotPose(&est));
    assert(hypotf(est.x - 1.68f, est.y) < 0.08f && fabsf(est.theta - 0.91f) < 0.08f);
    assert(memcmp(before_ghost, g_build_map_cells, sizeof(before_ghost)) == 0);

    /* 导航停车后按区搜索旧窗口之外的位置和航向，确认后才改变地图到里程计的变换。 */
    App_BuildMap_ResetScanAccum();
    App_BuildMap_SetNavRecoveryMode();
    const uint32_t before_sweep = g_slam_pose_revision;
    for (int k = 0; k < 110 && g_slam_pose_revision == before_sweep; ++k) {
        App_BuildMap_SetNavRecoveryMode();
        feed_n10_turn(-1.45f, -1.0f, -0.48f, -0.80f, -0.92f, 0.06f);
        if (k == 20) assert(!App_BuildMap_NavigationPoseReliable(now_us, 0U));
    }
    assert(g_slam_pose_revision == before_sweep + 1U);
    assert(App_BuildMap_GetRobotPose(&est));
    assert(hypotf(est.x + 0.25f, est.y) < 0.09f && fabsf(est.theta + 0.48f) < 0.07f);
    assert(App_BuildMap_NavigationPoseReliable(now_us, 0U));
    assert(memcmp(before_ghost, g_build_map_cells, sizeof(before_ghost)) == 0);

    /* 急停后新障碍物仍在，航向误差超出正常跟踪门限，但位姿仍在停车点附近。 */
    App_BuildMap_SetNavLiveUpdateMode(true);
    App_BuildMap_ResetScanAccum();
    sim_moved_box_present = true;
    const float stopped_yaw = -0.33f;
    for (int k = 0; k < 3; ++k) {
        feed_n10_turn(-1.45f, -1.0f, stopped_yaw, -0.80f, -0.92f, 0.06f);
    }
    assert(!App_BuildMap_NavigationPoseReliable(now_us, 0U));
    App_BuildMap_SetNavRecoveryMode();
    App_BuildMap_ResetScanAccum();
    feed_n10_turn(-1.45f, -1.0f, stopped_yaw, -0.80f, -0.92f, 0.06f);
    assert(!App_BuildMap_NavigationPoseReliable(now_us, 0U));
    assert(last_diagnostic_size == 106U && last_diagnostic[5] == 2);
    assert_packet_checksum(last_diagnostic, last_diagnostic_size);
    assert(last_diagnostic[96] == SLAM_MATCH_NEAR_SEARCH);
    assert(last_diagnostic[97] == SLAM_DECISION_WAIT_CONFIRM);
    float candidate[3];
    memcpy(candidate, last_diagnostic + 64, sizeof(candidate));
    assert(hypotf(candidate[0] + 0.25f, candidate[1]) < 0.09f && fabsf(candidate[2] - stopped_yaw) < 0.05f);
    feed_n10_turn(-1.45f, -1.0f, stopped_yaw, -0.80f, -0.92f, 0.06f);
    assert(last_diagnostic[96] == SLAM_MATCH_NEAR_CONFIRM);
    assert(last_diagnostic[97] == SLAM_DECISION_ACCEPTED);
    assert(App_BuildMap_NavigationPoseReliable(now_us, 0U));
    assert(App_BuildMap_GetRobotPose(&est));
    assert(hypotf(est.x + 0.25f, est.y) < 0.09f && fabsf(est.theta - stopped_yaw) < 0.05f);
    assert(memcmp(before_ghost, g_build_map_cells, sizeof(before_ghost)) == 0);

    /* 连续航向偏差超出旧的近点搜索范围，不能等到几十圈分区扫描才复核。 */
    App_BuildMap_SetNavLiveUpdateMode(true);
    App_BuildMap_ResetScanAccum();
    const float shifted_yaw = stopped_yaw + 0.31f;
    for (int k = 0; k < 3; ++k) {
        feed_n10_turn(-1.45f, -1.0f, shifted_yaw, -0.80f, -0.92f, 0.06f);
    }
    assert(!App_BuildMap_NavigationPoseReliable(now_us, 0U));
    assert(last_diagnostic[96] == SLAM_MATCH_TRACKING && last_diagnostic[97] == SLAM_DECISION_YAW);
    assert(last_diagnostic[7] & 2U); /* 匹配器有候选，前端拒绝候选的原因是航向偏差。 */
    App_BuildMap_SetNavRecoveryMode();
    App_BuildMap_ResetScanAccum();
    feed_n10_turn(-1.45f, -1.0f, shifted_yaw + 1.40f, -0.80f, -0.92f, 0.06f);
    assert(last_diagnostic[96] == SLAM_MATCH_NEAR_SEARCH);
    assert(last_diagnostic[97] != SLAM_DECISION_WAIT_CONFIRM && last_diagnostic[97] != SLAM_DECISION_ACCEPTED);
    App_BuildMap_ResetScanAccum();
    feed_n10_turn(-1.45f, -1.0f, shifted_yaw, -0.80f, -0.92f, 0.06f);
    assert(last_diagnostic[96] == SLAM_MATCH_SECTOR && last_diagnostic[97] == SLAM_DECISION_WAIT_CONFIRM);
    assert(!App_BuildMap_NavigationPoseReliable(now_us, 0U));
    feed_n10_turn(-1.45f, -1.0f, shifted_yaw, -0.80f, -0.92f, 0.06f);
    assert(last_diagnostic[96] == SLAM_MATCH_NEAR_CONFIRM && last_diagnostic[97] == SLAM_DECISION_ACCEPTED);
    assert(App_BuildMap_NavigationPoseReliable(now_us, 0U) && App_BuildMap_GetRobotPose(&est));
    assert(hypotf(est.x + 0.25f, est.y) < 0.09f && fabsf(est.theta - shifted_yaw) < 0.05f);
    assert(memcmp(before_ghost, g_build_map_cells, sizeof(before_ghost)) == 0);
    sim_moved_box_present = false;

    /* 只有航向明显偏差时先比对停车点周围八个航向区，再用独立一圈复核。 */
    App_BuildMap_ResetScanAccum();
    const float turn_yaw = shifted_yaw + 0.76f;
    const uint32_t before_local_fix = g_slam_pose_revision;
    bool queued_local_confirmation = false;
    for (unsigned k = 0U; k < 15U && g_slam_pose_revision == before_local_fix; ++k) {
        feed_n10_turn(-1.45f, -1.0f, turn_yaw, -0.80f, -0.92f, 0.06f);
        if (last_diagnostic[96] == SLAM_MATCH_SECTOR && last_diagnostic[100] == SLAM_DECISION_WAIT_CONFIRM) {
            assert(!App_BuildMap_NavigationPoseReliable(now_us, 0U));
            queued_local_confirmation = true;
        }
    }
    assert(queued_local_confirmation && g_slam_pose_revision == before_local_fix + 1U);
    assert(last_diagnostic[96] == SLAM_MATCH_WIDE_CONFIRM && last_diagnostic[97] == SLAM_DECISION_ACCEPTED);
    assert(App_BuildMap_GetRobotPose(&est));
    assert(hypotf(est.x + 0.25f, est.y) < 0.09f && fabsf(est.theta - turn_yaw) < 0.05f);
    assert(memcmp(before_ghost, g_build_map_cells, sizeof(before_ghost)) == 0);
}

int main(void)
{
    OnePointDef point = {0, 500};
    const unsigned center_x = BUILD_MAP_WIDTH / 2U;
    const unsigned center_y = BUILD_MAP_HEIGHT / 2U;
    const unsigned center_row = center_y * BUILD_MAP_WIDTH;
    const unsigned hit_col = center_x + 12U;
    const unsigned hit_index = center_row + hit_col;
    App_BuildMap_Init();
    App_BuildMap_SetSlamEnabled(false);
    Pose robot = {9, 9, 9};
    assert(!App_BuildMap_GetRobotPose(&robot) && robot.x == 9);
    assert(g_build_map.c.width == 450 && g_build_map.c.height == 450);
    assert(g_build_map.c.resolution > 0.0399f && g_build_map.c.resolution < 0.0401f);
    assert(g_build_map.c.origin_x == -9.0f && g_build_map.c.origin_y == -9.0f);
    App_BuildMap_OnPoints(&point, 1, NULL, gpt_get_timestamp_us());
    assert(g_build_map_skipped_no_pose == 1 && g_build_map_frames == 0);
    g_robot_pose_valid = true;
    Stm32PoseDef pose = {0};
    App_BuildMap_OnPoints(&point, 1, &pose, gpt_get_timestamp_us());
    assert(g_build_map_frames == 1);
    assert(g_build_map_cells[hit_index].observed);
    assert(g_build_map_cells[hit_index].log_odds > 0);
    assert(g_build_map_cells[center_row + center_x + 6U].log_odds < 0);
    /* A hit in the expanded band is recorded as occupied at the original resolution. */
    const OnePointDef far_hit = {0, 8020};
    App_BuildMap_OnPoints(&far_hit, 1, &pose, gpt_get_timestamp_us());
    assert(g_build_map_cells[center_row + center_x + 200U].log_odds > 0.0f);
    /* A return past +9 m clears the ray up to the boundary without fabricating a wall. */
    const OnePointDef outside = {0, 10000};
    App_BuildMap_OnPoints(&outside, 1, &pose, gpt_get_timestamp_us());
    const Cell edge = g_build_map_cells[center_row + BUILD_MAP_WIDTH - 1U];
    assert(edge.observed && edge.log_odds < 0);

    /* Fixed obstacle at world +X: as the vehicle turns 90 degrees left,
     * a clockwise-positive N10 angle advances from 0 to 90 degrees. */
    App_BuildMap_Init();
    OnePointDef wall = {0, 500};
    App_BuildMap_OnPoints(&wall, 1, &pose, gpt_get_timestamp_us());
    pose.yaw = 1.57079632679f;
    wall.angle = 9000;
    App_BuildMap_OnPoints(&wall, 1, &pose, gpt_get_timestamp_us());
    assert(g_build_map_frames == 2);
    assert(g_build_map_cells[hit_index].log_odds > 1.6f);
    for (unsigned y = center_y; y < center_y + 4U; ++y) {
        for (unsigned x = hit_col; x < hit_col + 4U; ++x) {
            g_build_map_cells[y * BUILD_MAP_WIDTH + x].observed = 1;
            g_build_map_cells[y * BUILD_MAP_WIDTH + x].log_odds = 1;
        }
    }
    const unsigned noise_x = hit_col + 16U;
    for (unsigned y = center_y; y <= center_y + 1U; ++y) {
        for (unsigned x = noise_x; x <= noise_x + 1U; ++x) {
            g_build_map_cells[y * BUILD_MAP_WIDTH + x] = (Cell){.observed = 1, .log_odds = 3.0f};
        }
    }
    g_build_map_cells[BUILD_MAP_CELLS - 1U].observed = 1;
    g_build_map_cells[BUILD_MAP_CELLS - 1U].log_odds = -1;
    App_BuildMap_PublishSnapshot();
    assert(snapshot_size == 12702 && snapshot[4] == 'M' && snapshot[5] == 10);
    const uint8_t *metadata = snapshot + snapshot_size - 22U;
    assert(metadata[-1] == 1U); /* Last cell followed by three zero padding pairs. */
    uint32_t snapshot_id, revision, dropped;
    uint64_t board_us;
    memcpy(&snapshot_id, metadata, sizeof(snapshot_id));
    memcpy(&board_us, metadata + 4, sizeof(board_us));
    memcpy(&revision, metadata + 12, sizeof(revision));
    memcpy(&dropped, metadata + 16, sizeof(dropped));
    assert(snapshot_id == 1U && board_us == gpt_get_timestamp_us() && revision == 0U && dropped == 0U);
    assert_packet_checksum(snapshot, snapshot_size);
    /* Backpressure skips morphology too, leaving the shared scratch untouched. */
    tx_available=false; g_build_map.marks[0]=0x7b;
    App_BuildMap_PublishSnapshot(); assert(g_build_map.marks[0]==0x7b);
    tx_available=true;

    unsigned snap_index = (center_y / BUILD_MAP_SNAPSHOT_STEP) * BUILD_MAP_SNAPSHOT_WIDTH +
                          hit_col / BUILD_MAP_SNAPSHOT_STEP;
    assert(((snapshot[23 + snap_index / 4U] >> ((snap_index % 4U) * 2U)) & 3U) == 2U);
    /* 2×2 噪点跨过降采样格边界，应从四个快照格消失且保留原观测。 */
    for (unsigned y = center_y; y <= center_y + 1U; ++y) {
        for (unsigned x = noise_x; x <= noise_x + 1U; ++x) {
            const unsigned i = (y / 2U) * BUILD_MAP_SNAPSHOT_WIDTH + x / 2U;
            assert(((snapshot[23 + i / 4U] >> ((i % 4U) * 2U)) & 3U) == 1U);
            assert(g_build_map_cells[y * BUILD_MAP_WIDTH + x].log_odds > 2.0f);
        }
    }
    /* A snapshot reuses marks; the next map update must clear them again. */
    float previous = g_build_map_cells[hit_index].log_odds;
    App_BuildMap_OnPoints(&wall, 1, &pose, gpt_get_timestamp_us());
    assert(g_build_map_cells[hit_index].log_odds > previous);

    Cell cells[49] = {0}; uint8_t marks[49], closed[49], scratch[49]; Map map;
    MapConfig cfg = {7, 7, 1, 0, 0, -.4f, .85f, -4, 4};
    assert(map_init(&map, &cfg, cells, marks, 49) == 0);
    cells[3*7+2].observed = cells[3*7+4].observed = 1;
    cells[3*7+2].log_odds = cells[3*7+4].log_odds = 1;
    assert(map_close_obstacles(&map, closed, scratch, 49) == 0);
    assert(closed[3*7+2] && closed[3*7+3] && closed[3*7+4]);
    assert(!cells[3*7+3].observed); /* closing does not alter evidence */
    map_reset(&map);
    cells[3*7+3].observed = 1; cells[3*7+3].log_odds = 1;
    assert(map_close_obstacles(&map, closed, scratch, 49) == 0);
    for (int i = 0; i < 49; ++i) assert(closed[i] == (i == 3*7+3));
    map_reset(&map);
    for (int y=2; y<4; ++y) for (int x=2; x<4; ++x) {
        cells[y*7+x].observed=1; cells[y*7+x].log_odds=1;
    }
    assert(map_close_obstacles(&map, closed, scratch, 49) == 0);
    for (int y=0; y<7; ++y) for (int x=0; x<7; ++x)
        assert(closed[y*7+x] == (x>=2 && x<4 && y>=2 && y<4));

    /* Sparse writeback preserves occupied-over-free priority and clipping. */
    map_reset(&map); memset(marks,0xff,sizeof(marks));
    Ray sparse[]={{0,2,1},{0,3,1},{3.14159265f,10,1},{0.78539816f,2,1}};
    assert(map_update(&map,(Pose){3.5f,3.5f,0},sparse,4,123)==0);
    assert(cells[3*7+5].log_odds==cfg.occupied_delta);
    assert(cells[3*7+4].log_odds==cfg.free_delta);
    assert(cells[3*7+0].log_odds==cfg.free_delta); /* clipped end is free */
    assert(cells[4*7+4].log_odds==cfg.occupied_delta);
    assert(!cells[0].observed && cells[3*7+5].last_frame==123);
    Cell saved[49]; memcpy(saved,cells,sizeof(saved));
    assert(map_update(&map,(Pose){3.5f,3.5f,0},NULL,0,124)==0);
    assert(memcmp(saved,cells,sizeof(saved))==0);

    uint8_t classified[400] = {0}, visited[400]; uint32_t queue[400];
    for (int i = 2; i < 18; ++i) classified[i*20+i] = 1;
    for (int y = 2; y < 5; ++y) for (int x = 14; x < 17; ++x) classified[y*20+x] = 1;
    assert(map_classify_walls(classified, 20, 20, 0.08f, visited, queue, 400) == 0);
    assert(classified[10*20+10] == 2); /* Diagonal long wall stays occupied. */
    assert(classified[3*20+15] == 1); /* Compact object remains an obstacle. */

    /* The shared wall classifier still accepts grids with indices above UINT16_MAX. */
    enum { LARGE_WIDTH = 300, LARGE_HEIGHT = 300, LARGE_CELLS = LARGE_WIDTH * LARGE_HEIGHT };
    static uint8_t large_mask[LARGE_CELLS], large_visited[LARGE_CELLS];
    static uint32_t large_queue[LARGE_CELLS];
    for (int xx=10;xx<290;xx++) large_mask[290*LARGE_WIDTH+xx]=1;
    assert(map_classify_walls(large_mask,LARGE_WIDTH,LARGE_HEIGHT,BUILD_MAP_RESOLUTION,large_visited,large_queue,LARGE_CELLS)==0);
    assert(large_mask[290*LARGE_WIDTH+280]==2 && large_queue[0]>UINT16_MAX);

    /* MCU can start while STM32 odometry is already far from its origin. */
    App_BuildMap_Init();
    pose = (Stm32PoseDef){.x = 7.0f, .y = -5.0f, .yaw = 0};
    g_lidar_offset_x_m = 0.5f;
    App_BuildMap_OnPoints(&point, 1, &pose, gpt_get_timestamp_us());
    assert(g_build_map_cells[hit_index].log_odds > 0);
    App_BuildMap_PublishSnapshot();
    float x, y;
    memcpy(&x, snapshot + 10, 4); memcpy(&y, snapshot + 14, 4);
    assert(x == 0.0f && y == 0.0f);
    assert(!App_BuildMap_GetRobotPose(NULL));
    assert(!App_BuildMap_GetRobotPose(&robot));
    latest_pose = (Stm32PoseDef){.x = 8.0f, .y = -3.0f, .yaw = 1.0f};
    pose_available = true;
    assert(App_BuildMap_GetRobotPose(&robot));
    assert(robot.x == 0.5f && robot.y == 2.0f && robot.theta == 1.0f);
    g_timestamp_ready = false;
    assert(!App_BuildMap_GetRobotPose(&robot));
    test_board_slam_adapter();
    puts("real mapping adapter tests passed");
}
