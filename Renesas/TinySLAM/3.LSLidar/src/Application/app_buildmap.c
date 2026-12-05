/**
 * @file app_buildmap.c
 * @brief 板端建图与纯 C99 2D SLAM 适配层，将全部大数组集中布局到片外 SDRAM。
 */
#include "app_buildmap.h"
#include "usb_serial.h"
#include "stm32_data_process.h"
#include "gpt.h"
#include "nav_costmap.h"
#include <float.h>
#include <math.h>
#include <string.h>

#define MAP_WIDTH BUILD_MAP_WIDTH
#define MAP_HEIGHT BUILD_MAP_HEIGHT
#define DEGREE_001_TO_RAD (0.017453292519943295f / 100.0f)

#define SLAM_BOARD_MAX_KEYFRAMES 384U
#define SLAM_BOARD_MAX_EDGES (SLAM_BOARD_MAX_KEYFRAMES * 3U)
#define SLAM_BOARD_MAX_PENDING 64U
#define SLAM_BOARD_SDRAM_ADDR 0x68000000UL
#define SLAM_BOARD_SDRAM_LIMIT (28UL * 1024UL * 1024UL)

/** @brief 集中放置于片外 SDRAM（0x68000000）的大地图、规划与后台工作区。 */
typedef struct {
    Cell front_cells[BUILD_MAP_CELLS]; /**< 首字段保持 0x68000000，兼容既有调试读取习惯。 */
    Cell back_cells[BUILD_MAP_CELLS];
    Cell loop_cells[BUILD_MAP_CELLS];
    uint8_t back_marks[BUILD_MAP_CELLS];
    uint8_t loop_marks[BUILD_MAP_CELLS];
    uint8_t loop_lik_fine[BUILD_MAP_CELLS];
    uint8_t loop_lik_coarse[BUILD_MAP_CELLS];
    uint8_t plan_costs[BUILD_MAP_CELLS];
    uint8_t plan_marks[BUILD_MAP_CELLS];
    float plan_potential[BUILD_MAP_CELLS];
    uint32_t snapshot_wall_queue[BUILD_MAP_SNAPSHOT_CELLS]; /**< 专供地图快照墙面分类使用，避免与异步规划竞争。 */
    SlamKeyframe keyframes[SLAM_BOARD_MAX_KEYFRAMES];
    Pose opt_poses[SLAM_BOARD_MAX_KEYFRAMES];
    SlamGraphEdge edges[SLAM_BOARD_MAX_EDGES];
    SlamGraphEdge opt_edges[SLAM_BOARD_MAX_EDGES];
    float diag_inv[SLAM_BOARD_MAX_KEYFRAMES * 9U];
    float grad[SLAM_BOARD_MAX_KEYFRAMES * 3U];
    float delta[SLAM_BOARD_MAX_KEYFRAMES * 3U];
    float pcg_r[SLAM_BOARD_MAX_KEYFRAMES * 3U];
    float pcg_z[SLAM_BOARD_MAX_KEYFRAMES * 3U];
    float pcg_p[SLAM_BOARD_MAX_KEYFRAMES * 3U];
    float pcg_ap[SLAM_BOARD_MAX_KEYFRAMES * 3U];
    Pose trial_poses[SLAM_BOARD_MAX_KEYFRAMES];
    SlamScan pending_scans[SLAM_BOARD_MAX_PENDING];
    Ray back_rays[SLAM_MAX_SCAN_POINTS];
    SlamEngine engine;
} SlamSdramPool;

/** @brief 放置于片内高速 SRAM 的前端缓冲区，供 CSM 匹配使用。 */
typedef struct {
    uint8_t front_marks[BUILD_MAP_CELLS];
    uint8_t front_lik_fine[BUILD_MAP_CELLS];
    uint8_t front_lik_coarse[BUILD_MAP_CELLS];
    Ray front_rays[SLAM_MAX_SCAN_POINTS];
    SlamScan front_scan;
    SlamScanAccum accum;
} SlamFastSramPool;

typedef char slam_sdram_pool_size_check[(sizeof(SlamSdramPool) <= SLAM_BOARD_SDRAM_LIMIT) ? 1 : -1];
typedef char slam_snapshot_dim_check[
    (BUILD_MAP_WIDTH == BUILD_MAP_SNAPSHOT_WIDTH * BUILD_MAP_SNAPSHOT_STEP &&
     BUILD_MAP_HEIGHT == BUILD_MAP_SNAPSHOT_HEIGHT * BUILD_MAP_SNAPSHOT_STEP) ? 1 : -1];

#if defined(__arm__)
static SlamSdramPool *const s_sdram_pool = (SlamSdramPool *)SLAM_BOARD_SDRAM_ADDR;
#else
static SlamSdramPool s_host_sdram_pool;
static SlamSdramPool *const s_sdram_pool = &s_host_sdram_pool;
#endif
static SlamFastSramPool s_fast_sram;

Map g_build_map;
Cell *g_build_map_cells = NULL;
uint8_t *g_build_map_obstacles = NULL;
static uint8_t snap_obs[BUILD_MAP_SNAPSHOT_CELLS];
static uint8_t snap_scratch[BUILD_MAP_SNAPSHOT_CELLS];
static uint8_t snap_seen_bits[(BUILD_MAP_SNAPSHOT_CELLS + 7U) / 8U];

static Pose last_map_pose;
static uint32_t map_revision;
static uint64_t map_swap_us;
static uint32_t diagnostic_event_id, diagnostic_dropped;
static bool have_map_pose;
static bool have_map_anchor;
static float map_anchor_x, map_anchor_y;
uint32_t g_build_map_frames;
uint32_t g_build_map_skipped_no_pose;
uint32_t g_build_map_stream_dropped;
bool g_build_map_send_raw_rays = false;
uint32_t g_build_map_snapshots_sent;
volatile uint32_t g_build_map_obstacle_revision;
uint32_t g_slam_scans;
uint32_t g_slam_pose_revision;
static uint64_t last_slam_scan_us, last_accepted_fix_us;
static uint64_t nav_pose_conflict_since_us;
#define NAV_POSE_CONFLICT_US 550000U
#define NAV_POSE_SCAN_GAP_US 300000U
uint32_t g_slam_keyframes;
uint32_t g_slam_loop_closures;
float g_slam_last_score;
uint32_t g_slam_frontend_us;
uint32_t g_slam_snapshot_us;
/* 安装位置和角度默认不补偿。 */
float g_lidar_offset_x_m = 0.0f, g_lidar_offset_y_m = 0.0f, g_lidar_yaw_rad = 0.0f;
/* N10 reports clockwise-positive angles; the map uses counterclockwise-positive. */
float g_lidar_angle_sign = -1.0f;
static bool map_ready;
static bool slam_enabled = true;
static AppBuildMapRayObserver ray_observer;
static void *ray_observer_ctx;

static void record_map_swap(void)
{
    map_swap_us = g_timestamp_ready ? gpt_get_timestamp_us() : 0U;
    map_revision++;
    g_build_map_obstacle_revision++;
}

static bool send_map_packet(uint8_t *packet, unsigned payload_size)
{
    static const uint16_t crc_table[16] = {
        0x0000, 0xcc01, 0xd801, 0x1400, 0xf001, 0x3c00, 0x2800, 0xe401,
        0xa001, 0x6c00, 0x7800, 0xb401, 0x5000, 0x9c01, 0x8801, 0x4400
    };
    packet[0] = 0xa5; packet[1] = 0x5a;
    packet[2] = (uint8_t)payload_size; packet[3] = (uint8_t)(payload_size >> 8);
    uint16_t crc = 0xffffU;
    for (unsigned i = 2; i < 4U + payload_size; ++i) {
        crc ^= packet[i];
        crc = (uint16_t)((crc >> 4) ^ crc_table[crc & 15U]);
        crc = (uint16_t)((crc >> 4) ^ crc_table[crc & 15U]);
    }
    packet[4 + payload_size] = (uint8_t)crc;
    packet[5 + payload_size] = (uint8_t)(crc >> 8);
    return UsbSerial_send(packet, payload_size + 6U);
}

enum {
    SLAM_LOG_MATCH = 1, SLAM_LOG_LOOP_COMMIT = 2,
    SLAM_LOG_BOOTSTRAP = 1, SLAM_LOG_VALID = 2, SLAM_LOG_DEGENERATE = 4,
    SLAM_LOG_ACCEPTED = 8, SLAM_LOG_MAPPING = 16
};

static void send_slam_diagnostic(uint8_t event, uint8_t flags, uint64_t time_us,
                                 Pose before, Pose after, const SlamMatchResult *match, const SlamMatchTrace *trace)
{
    enum { BASE_PAYLOAD_SIZE = 60, TRACE_PAYLOAD_SIZE = 100 };
    const uint16_t payload_size = trace ? TRACE_PAYLOAD_SIZE : BASE_PAYLOAD_SIZE;
    uint8_t packet[TRACE_PAYLOAD_SIZE + 6];
    packet[4] = 'D'; packet[5] = trace ? 2U : 1U; packet[6] = event; packet[7] = flags;
    const uint32_t event_id = ++diagnostic_event_id;
    memcpy(packet + 8, &event_id, 4);
    memcpy(packet + 12, &time_us, 8);
    memcpy(packet + 20, &g_build_map_frames, 4);
    memcpy(packet + 24, &map_revision, 4);
    memcpy(packet + 28, &g_build_map_snapshots_sent, 4);
    const float values[] = {before.x, before.y, before.theta, after.x, after.y, after.theta,
                            match->score, match->hit_ratio};
    memcpy(packet + 32, values, sizeof(values));
    if (trace) {
        const float trace_values[] = {match->pose.x, match->pose.y, match->pose.theta,
                                      trace->prior_score, trace->prior_hit_ratio, trace->ray_score,
                                      trace->sweep_best_score, trace->sweep_alternate_score};
        memcpy(packet + 64, trace_values, sizeof(trace_values));
        packet[96] = (uint8_t)trace->stage;
        packet[97] = (uint8_t)trace->decision;
        memcpy(packet + 98, &trace->sweep_slot, 2);
        packet[100] = (uint8_t)trace->sweep_decision;
        memset(packet + 101, 0, 3);
    }
    if (!UsbSerial_can_send(payload_size + 6U) || !send_map_packet(packet, payload_size)) {
        diagnostic_dropped++;
    }
}

/** @brief 同步前台地图句柄、Cell 指针与调试观测统计。 */
static void sync_front_view(void)
{
    const Map *front = Slam_GetFrontMap(&s_sdram_pool->engine);
    if (front) {
        g_build_map = *front;
        g_build_map_cells = front->cells;
    }
    g_slam_scans = s_sdram_pool->engine.stats.scans_processed;
    g_slam_keyframes = s_sdram_pool->engine.stats.keyframe_count;
    g_slam_loop_closures = s_sdram_pool->engine.stats.loop_closures;
    g_slam_last_score = s_sdram_pool->engine.stats.last_match.score;
}

void App_BuildMap_BorrowPlanBuffers(BuildMapPlanBuffers *buffers)
{
    *buffers = (BuildMapPlanBuffers){
        s_sdram_pool->plan_costs,
        s_sdram_pool->plan_marks,
        s_sdram_pool->plan_potential
    };
}

static inline unsigned encode_snapshot_val(uint8_t obstacle, bool observed)
{
    if (obstacle) {
        return (obstacle == 2U) ? 3U : 2U;
    }
    return observed ? 1U : 0U;
}

static bool snapshot_cell_occupied(const Cell *cell, int x, int y, int noise_span_cells)
{
    return cell->observed && cell->log_odds > 0.0f &&
           !map_cell_is_small_obstacle(&g_build_map, x, y, FLT_MIN, noise_span_cells);
}

/* Authoritative binary snapshot (v10: 225x225 grid and v9 diagnostic metadata).
 * 0=unknown, 1=free, 2=obstacle, 3=wall candidate. */
void App_BuildMap_PublishSnapshot(void)
{
    enum {
        SW = BUILD_MAP_SNAPSHOT_WIDTH,
        SH = BUILD_MAP_SNAPSHOT_HEIGHT,
        HEADER_SIZE = 19,
        CELLS_SIZE = (BUILD_MAP_SNAPSHOT_CELLS + 3) / 4,
        DIAGNOSTIC_SIZE = 20,
        PAYLOAD_SIZE = HEADER_SIZE + CELLS_SIZE + DIAGNOSTIC_SIZE
    };
    static uint8_t packet[4 + PAYLOAD_SIZE + 2];
    /* Do not spend a full-grid pass preparing a snapshot USB cannot accept. */
    if (!map_ready || !g_build_map_cells || !UsbSerial_can_send(sizeof(packet))) return;
    uint64_t t0 = g_timestamp_ready ? gpt_get_timestamp_us() : 0U;

    /* Pass 1: 顺序读片外 SDRAM，以 2×2 降采样并跳过未观测格的 log_odds。 */
    memset(snap_seen_bits, 0, sizeof(snap_seen_bits));
    const Cell *cells = g_build_map_cells;
    const int noise_span_cells = (int)(NAV_BODY_RADIUS_M / g_build_map.c.resolution);
    for (unsigned sy = 0; sy < SH; ++sy) {
        const Cell *row0 = &cells[(sy * 2U) * MAP_WIDTH];
        const Cell *row1 = &cells[(sy * 2U + 1U) * MAP_WIDTH];
        const unsigned sbase = sy * SW;
        for (unsigned sx = 0; sx < SW; ++sx) {
            const int x0 = (int)sx * 2;
            const uint8_t o00 = row0[x0].observed;
            const uint8_t o01 = row0[x0 + 1].observed;
            const uint8_t o10 = row1[x0].observed;
            const uint8_t o11 = row1[x0 + 1].observed;
            const unsigned si = sbase + sx;
            if ((uint8_t)(o00 | o01 | o10 | o11) == 0U) {
                snap_obs[si] = 0U;
                continue;
            }
            snap_seen_bits[si >> 3U] |= (uint8_t)(1U << (si & 7U));
            /* 去噪先于降采样，避免同一个小斑点跨过快照格边界后变成大障碍。 */
            const int y0 = (int)sy * 2;
            const bool occ = snapshot_cell_occupied(&row0[x0], x0, y0, noise_span_cells) ||
                             snapshot_cell_occupied(&row0[x0 + 1], x0 + 1, y0, noise_span_cells) ||
                             snapshot_cell_occupied(&row1[x0], x0, y0 + 1, noise_span_cells) ||
                             snapshot_cell_occupied(&row1[x0 + 1], x0 + 1, y0 + 1, noise_span_cells);
            snap_obs[si] = occ ? 1U : 0U;
        }
    }

    /* Pass 2: 在片内 SRAM 执行 2×2 膨胀和腐蚀。 */
    for (unsigned y = 0; y < SH; ++y) {
        const uint8_t *cur = &snap_obs[y * SW];
        const uint8_t *prev = (y > 0U) ? &snap_obs[(y - 1U) * SW] : NULL;
        uint8_t *dst = &snap_scratch[y * SW];
        dst[0] = (uint8_t)(cur[0] | (prev ? prev[0] : 0U));
        for (unsigned x = 1; x < SW; ++x) {
            uint8_t value = (uint8_t)(cur[x] | cur[x - 1U]);
            if (prev) value = (uint8_t)(value | prev[x] | prev[x - 1U]);
            dst[x] = value ? 1U : 0U;
        }
    }
    for (unsigned y = 0; y < SH; ++y) {
        const uint8_t *cur = &snap_scratch[y * SW];
        const uint8_t *next = (y + 1U < SH) ? &snap_scratch[(y + 1U) * SW] : NULL;
        uint8_t *dst = &snap_obs[y * SW];
        for (unsigned x = 0; x + 1U < SW; ++x) {
            uint8_t value = (uint8_t)(cur[x] & cur[x + 1U]);
            if (next) value = (uint8_t)(value & next[x] & next[x + 1U]);
            dst[x] = value;
        }
        uint8_t edge = cur[SW - 1U];
        if (next) edge = (uint8_t)(edge & next[SW - 1U]);
        dst[SW - 1U] = edge;
    }

    if (map_classify_walls(snap_obs, SW, SH,
                           g_build_map.c.resolution * (float)BUILD_MAP_SNAPSHOT_STEP,
                           snap_scratch, s_sdram_pool->snapshot_wall_queue,
                           BUILD_MAP_SNAPSHOT_CELLS)) {
        return;
    }

    /* Pass 3: 从片内 SRAM 打包压缩，不再重复跨总线读取片外 SDRAM。 */
    packet[4] = 'M'; packet[5] = 10;
    memcpy(packet + 6, &g_build_map_frames, 4);
    memcpy(packet + 10, &last_map_pose.x, 4);
    memcpy(packet + 14, &last_map_pose.y, 4);
    memcpy(packet + 18, &last_map_pose.theta, 4);
    packet[22] = have_map_pose ? 1U : 0U;
    uint8_t *packed = packet + 4U + HEADER_SIZE;
    memset(packed, 0, CELLS_SIZE);
    for (unsigned i = 0; i < BUILD_MAP_SNAPSHOT_CELLS; ++i) {
        const bool observed = (snap_seen_bits[i >> 3U] & (1U << (i & 7U))) != 0U;
        const unsigned value = encode_snapshot_val(snap_obs[i], observed);
        packed[i >> 2U] |= (uint8_t)(value << ((i & 3U) * 2U));
    }
    uint8_t *metadata = packed + CELLS_SIZE;
    const uint32_t snapshot_id = g_build_map_snapshots_sent + 1U;
    memcpy(metadata, &snapshot_id, 4);
    memcpy(metadata + 4, &t0, 8);
    memcpy(metadata + 12, &map_revision, 4);
    memcpy(metadata + 16, &diagnostic_dropped, 4);
    if (send_map_packet(packet, PAYLOAD_SIZE)) {
        g_build_map_snapshots_sent++;
    } else {
        g_build_map_stream_dropped++;
    }
    if (g_timestamp_ready) {
        g_slam_snapshot_us = (uint32_t)(gpt_get_timestamp_us() - t0);
    }
}

/** @brief 发送与板端地图更新完全相同的位姿和射线，供电脑重放。 */
static void App_BuildMap_Send(const Pose *pose, const Ray *rays, uint8_t count)
{
    uint8_t data[4 + 4 + 12 + 1 + POINT_PER_PACK * 8 + 2];
    uint16_t payload = (uint16_t)(17U + 8U * count);
    data[0] = 0xa5; data[1] = 0x5a;
    data[2] = (uint8_t)payload; data[3] = (uint8_t)(payload >> 8);
    memcpy(data + 4, &g_build_map_frames, 4);
    memcpy(data + 8, &pose->x, 4); memcpy(data + 12, &pose->y, 4);
    memcpy(data + 16, &pose->theta, 4); data[20] = count;
    for (uint8_t i = 0; i < count; ++i) {
        memcpy(data + 21 + i * 8, &rays[i].angle, 4);
        memcpy(data + 25 + i * 8, &rays[i].distance, 4);
    }
    uint16_t crc = 0xffffU;
    for (uint16_t i = 2; i < 4U + payload; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1U) ? 0xa001U : 0U));
    }
    data[4 + payload] = (uint8_t)crc; data[5 + payload] = (uint8_t)(crc >> 8);
    if (!UsbSerial_send(data, (uint32_t)payload + 6U)) g_build_map_stream_dropped++;
}

void App_BuildMap_Init(void)
{
    const MapConfig cfg = {
        MAP_WIDTH, MAP_HEIGHT, BUILD_MAP_RESOLUTION,
        BUILD_MAP_ORIGIN_X, BUILD_MAP_ORIGIN_Y,
        -0.40f, 0.85f, -4.0f, 4.0f
    };

    g_build_map_frames = 0;
    g_build_map_skipped_no_pose = 0;
    g_build_map_stream_dropped = 0;
    g_build_map_snapshots_sent = 0;
    g_build_map_obstacle_revision = 0;
    map_revision = 0;
    map_swap_us = 0;
    diagnostic_event_id = diagnostic_dropped = 0;
    g_slam_scans = 0;
    g_slam_pose_revision = 0;
    last_slam_scan_us = last_accepted_fix_us = nav_pose_conflict_since_us = 0;
    g_slam_keyframes = 0;
    g_slam_loop_closures = 0;
    g_slam_last_score = 0.0f;
    g_slam_frontend_us = 0;
    g_slam_snapshot_us = 0;
    have_map_pose = false;
    have_map_anchor = false;
    map_anchor_x = map_anchor_y = 0.0f;
    last_map_pose = (Pose){0};
    SlamSdramPool *pool = s_sdram_pool;
    SlamFastSramPool *fast = &s_fast_sram;
    g_build_map_obstacles = pool->plan_costs;
    memset(pool->plan_costs, 0, sizeof(pool->plan_costs));
    memset(pool->plan_marks, 0, sizeof(pool->plan_marks));
    memset(snap_obs, 0, sizeof(snap_obs));
    memset(snap_scratch, 0, sizeof(snap_scratch));
    memset(snap_seen_bits, 0, sizeof(snap_seen_bits));
    SlamWorkspace ws = {
        .front_cells = pool->front_cells,
        .front_marks = fast->front_marks,
        .back_cells = pool->back_cells,
        .back_marks = pool->back_marks,
        .front_lik_fine = fast->front_lik_fine,
        .front_lik_coarse = fast->front_lik_coarse,
        .loop_cells = pool->loop_cells,
        .loop_marks = pool->loop_marks,
        .loop_lik_fine = pool->loop_lik_fine,
        .loop_lik_coarse = pool->loop_lik_coarse,
        .cell_capacity = BUILD_MAP_CELLS,
        .keyframes = pool->keyframes,
        .max_keyframes = SLAM_BOARD_MAX_KEYFRAMES,
        .opt_poses = pool->opt_poses,
        .edges = pool->edges,
        .opt_edges = pool->opt_edges,
        .max_edges = SLAM_BOARD_MAX_EDGES,
        .graph_ws = {
            .diag_inv = pool->diag_inv,
            .grad = pool->grad,
            .delta = pool->delta,
            .pcg_r = pool->pcg_r,
            .pcg_z = pool->pcg_z,
            .pcg_p = pool->pcg_p,
            .pcg_ap = pool->pcg_ap,
            .trial_poses = pool->trial_poses,
            .max_nodes = SLAM_BOARD_MAX_KEYFRAMES
        },
        .pending_scans = pool->pending_scans,
        .max_pending_scans = SLAM_BOARD_MAX_PENDING,
        .front_rays = fast->front_rays,
        .back_rays = pool->back_rays,
        .on_map_swap = record_map_swap
    };

    SlamConfig slam_cfg = Slam_DefaultConfig(&cfg);
    SlamScanAccumConfig acc_cfg = SlamScanAccum_DefaultConfig();
    acc_cfg.min_range_m = 0.08f;
    acc_cfg.max_range_m = 8.0f;

    map_ready = Slam_Init(&pool->engine, &slam_cfg, &ws) &&
                SlamScanAccum_Init(&fast->accum, &acc_cfg);
    if (map_ready) {
        sync_front_view();
    } else {
        g_build_map_cells = pool->front_cells;
    }
}

void App_BuildMap_SetSlamEnabled(bool enabled)
{
    if (enabled && !slam_enabled) last_slam_scan_us = last_accepted_fix_us = nav_pose_conflict_since_us = 0;
    slam_enabled = enabled;
    if (enabled && map_ready) {
        SlamScanAccum_Reset(&s_fast_sram.accum);
    }
}

void App_BuildMap_SetLocalizationMode(bool localization_only)
{
    if (!map_ready) return;
    Slam_SetMode(&s_sdram_pool->engine,
                 localization_only ? SLAM_MODE_LOCALIZATION : SLAM_MODE_MAPPING);
}

void App_BuildMap_SetNavLiveUpdateMode(bool enabled)
{
    if (!map_ready) return;
    Slam_SetMode(&s_sdram_pool->engine,
                 enabled ? SLAM_MODE_NAV_UPDATE : SLAM_MODE_MAPPING);
}

void App_BuildMap_SetNavRecoveryMode(void)
{
    if (map_ready) Slam_SetMode(&s_sdram_pool->engine, SLAM_MODE_NAV_RECOVERY);
}

void App_BuildMap_ResetScanAccum(void)
{
    if (!map_ready) return;
    SlamScanAccum_Reset(&s_fast_sram.accum);
}

void App_BuildMap_SetRayObserver(AppBuildMapRayObserver observer, void *ctx)
{
    ray_observer = observer;
    ray_observer_ctx = ctx;
}

bool App_BuildMap_BackendHasWork(void)
{
    if (!map_ready || !slam_enabled) return false;
    return Slam_BackendHasWork(&s_sdram_pool->engine);
}

bool App_BuildMap_BackendStep(void)
{
    if (!map_ready || !slam_enabled) return false;
    return Slam_BackendStep(&s_sdram_pool->engine);
}

bool App_BuildMap_CommitBackend(void)
{
    if (!map_ready || !slam_enabled) return false;
    SlamEngine *engine = &s_sdram_pool->engine;
    if (engine->mode != SLAM_MODE_MAPPING || !engine->backend_ready_to_commit) {
        return false;
    }
    /* Compare the same odometry pose under the old and new map transforms. */
    const Pose odom = s_fast_sram.front_scan.odom_pose;
    Pose before = engine->last_pose;
    (void)Slam_OdomToMapPose(engine, odom, &before);
    if (!Slam_CommitBackend(engine)) return false;
    sync_front_view();
    last_map_pose = engine->last_pose;
    Pose after = last_map_pose;
    (void)Slam_OdomToMapPose(engine, odom, &after);
    send_slam_diagnostic(SLAM_LOG_LOOP_COMMIT, SLAM_LOG_MAPPING, map_swap_us,
                         before, after, &engine->stats.last_loop, NULL);
    return true;
}

bool App_BuildMap_GetRobotPose(Pose *pose)
{
    Stm32PoseDef sample;
    if (pose == NULL || !map_ready || !have_map_pose || !g_timestamp_ready ||
        !stm32_pose_at(gpt_get_timestamp_us(), &sample) ||
        !isfinite(sample.x) || !isfinite(sample.y) || !isfinite(sample.yaw)) {
        return false;
    }

    Pose odom_pose = {sample.x - map_anchor_x, sample.y - map_anchor_y, sample.yaw};
    if (slam_enabled && s_sdram_pool->engine.initialized) {
        return Slam_OdomToMapPose(&s_sdram_pool->engine, odom_pose, pose);
    }
    *pose = odom_pose;
    return true;
}

bool App_BuildMap_NavigationPoseReliable(uint64_t now_us, uint64_t confirmed_after_us)
{
    const uint64_t max_scan_age_us = 750000U;
    if (!slam_enabled) return true;
    if (!map_ready || last_accepted_fix_us == 0U || now_us < last_slam_scan_us ||
        now_us - last_slam_scan_us > max_scan_age_us ||
        s_sdram_pool->engine.nav_lost_frames >= SLAM_NAV_LOST_FRAMES) return false;
    return confirmed_after_us == 0U || last_accepted_fix_us > confirmed_after_us;
}

bool App_BuildMap_NavigationPoseContradicted(uint64_t now_us)
{
    return slam_enabled && nav_pose_conflict_since_us != 0U &&
           last_slam_scan_us - nav_pose_conflict_since_us >= NAV_POSE_CONFLICT_US &&
           now_us >= last_slam_scan_us && now_us - last_slam_scan_us <= NAV_POSE_SCAN_GAP_US;
}

/** @brief 区分持续且有实测证据的错位与少帧/短时失配。 */
static void observe_navigation_pose_conflict(const SlamEngine *engine, bool accepted, uint64_t scan_us)
{
    const SlamMatchTrace *trace = &engine->stats.last_match_trace;
    const SlamMatchResult *match = &engine->stats.last_match;
    const bool poor_alignment = trace->prior_score < 0.32f && trace->prior_hit_ratio < 0.35f;
    const bool better_heading = trace->decision == SLAM_DECISION_YAW && match->valid && !match->degenerate &&
                                match->score >= 0.72f && match->hit_ratio >= 0.76f &&
                                match->score >= trace->prior_score + 0.12f;
    if (accepted || engine->mode == SLAM_MODE_MAPPING || !(poor_alignment || better_heading)) {
        nav_pose_conflict_since_us = 0U;
    } else if (nav_pose_conflict_since_us == 0U || scan_us < last_slam_scan_us ||
               scan_us - last_slam_scan_us > NAV_POSE_SCAN_GAP_US) {
        nav_pose_conflict_since_us = scan_us;
    }
}

/** @brief 修正地图坐标后用同一整圈雷达重建局部避障证据。 */
static void notify_corrected_scan(const SlamScan *scan, Pose corrected, uint64_t observed_at_us)
{
    if (!ray_observer) return;
    Ray batch[POINT_PER_PACK];
    unsigned count = 0U;
    for (uint16_t i = 0U; i < scan->ray_count; ++i) {
        const SlamCompactRay *ray = &scan->rays[i];
        batch[count++] = (Ray){ray->angle, ray->distance, ray->hit};
        if (count == POINT_PER_PACK || i + 1U == scan->ray_count) {
            ray_observer(corrected, batch, (int)count, observed_at_us, ray_observer_ctx);
            count = 0U;
        }
    }
}

void App_BuildMap_OnPoints(const OnePointDef *points, uint16_t count, const Stm32PoseDef *sample,
                           uint64_t observed_at_us)
{
    if (!map_ready || points == NULL) return;
    if (sample == NULL) { g_build_map_skipped_no_pose++; return; }
    if (count > POINT_PER_PACK) count = POINT_PER_PACK;

    const float c = cosf(sample->yaw), s = sinf(sample->yaw);
    Pose pose = {sample->x + c * g_lidar_offset_x_m - s * g_lidar_offset_y_m,
                 sample->y + s * g_lidar_offset_x_m + c * g_lidar_offset_y_m,
                 sample->yaw + g_lidar_yaw_rad};
    Ray rays[POINT_PER_PACK];
    int valid = 0;
    for (uint16_t i = 0; i < count; i++) {
        if (points[i].distance == 0 || points[i].distance == UINT16_MAX) continue;
        rays[valid].angle = g_lidar_angle_sign * (float)points[i].angle * DEGREE_001_TO_RAD;
        rays[valid].distance = (float)points[i].distance * 0.001f;
        rays[valid].hit = 1;
        valid++;
    }
    if (!valid || !Slam_PoseFinite(pose)) return;

    if (!have_map_anchor) {
        map_anchor_x = pose.x;
        map_anchor_y = pose.y;
        have_map_anchor = true;
    }
    pose.x -= map_anchor_x;
    pose.y -= map_anchor_y;

    if (!slam_enabled) {
        if (map_update(&g_build_map, pose, rays, valid, g_build_map_frames + 1U) == 0) {
            g_build_map_frames++;
            last_map_pose = pose;
            have_map_pose = true;
            if (ray_observer) {
                ray_observer(pose, rays, valid, observed_at_us, ray_observer_ctx);
            }
            if (g_build_map_send_raw_rays) {
                App_BuildMap_Send(&pose, rays, (uint8_t)valid);
            }
        }
        return;
    }

    // 导航/定位期继续用雷达匹配刷新 map_T_odom 反馈；先通知避障层再跑前端匹配，
    // 防止前端匹配耗时把本拍实时雷达包拖成“过期”导致 NAV_WAIT_LIDAR 死锁。
    Pose send_pose = pose;
    if (s_sdram_pool->engine.initialized) {
        Slam_OdomToMapPose(&s_sdram_pool->engine, pose, &send_pose);
    }
    have_map_pose = true;
    last_map_pose = send_pose;

    if (ray_observer) {
        ray_observer(send_pose, rays, valid, observed_at_us, ray_observer_ctx);
    }

    if (SlamScanAccum_PushPacket(&s_fast_sram.accum, rays, valid, pose,
                                 &s_fast_sram.front_scan)) {
        SlamEngine *engine = &s_sdram_pool->engine;
        Pose predicted = s_fast_sram.front_scan.odom_pose;
        const bool initialized = Slam_OdomToMapPose(engine, predicted, &predicted);
        const uint32_t accepted_before = engine->stats.frontend_accepted;
        const uint32_t nav_changes_before = engine->stats.nav_obstacles_added + engine->stats.nav_obstacles_cleared;
        Pose corrected = pose;
        uint64_t t0 = g_timestamp_ready ? gpt_get_timestamp_us() : 0U;
        bool stepped = Slam_FrontendStep(engine, &s_fast_sram.front_scan, &corrected);
        if (g_timestamp_ready) {
            g_slam_frontend_us = (uint32_t)(gpt_get_timestamp_us() - t0);
        }
        if (stepped) {
            const bool accepted = engine->stats.frontend_accepted != accepted_before;
            observe_navigation_pose_conflict(engine, accepted, observed_at_us);
            last_slam_scan_us = observed_at_us;
            bool pose_revised = false;
            if (accepted) {
                last_accepted_fix_us = observed_at_us;
                if (hypotf(corrected.x - predicted.x, corrected.y - predicted.y) > 0.15f ||
                    fabsf(Slam_NormalizeAngle(corrected.theta - predicted.theta)) > 0.10f) {
                    g_slam_pose_revision++;
                    pose_revised = true;
                }
            }
            if (engine->stats.nav_obstacles_added + engine->stats.nav_obstacles_cleared != nav_changes_before) {
                g_build_map_obstacle_revision++;
            }
            sync_front_view();
            if (pose_revised) notify_corrected_scan(&s_fast_sram.front_scan, corrected, observed_at_us);
            last_map_pose = corrected;
            send_pose = corrected;
            g_build_map_frames++;
            const SlamMatchResult *match = &engine->stats.last_match;
            uint8_t flags = engine->mode == SLAM_MODE_MAPPING ? SLAM_LOG_MAPPING : 0;
            if (!initialized) flags |= SLAM_LOG_BOOTSTRAP;
            if (match->valid) flags |= SLAM_LOG_VALID;
            if (match->degenerate) flags |= SLAM_LOG_DEGENERATE;
            if (accepted) flags |= SLAM_LOG_ACCEPTED;
            const SlamMatchTrace *trace = engine->mode == SLAM_MODE_MAPPING ? NULL : &engine->stats.last_match_trace;
            send_slam_diagnostic(SLAM_LOG_MATCH, flags, t0, predicted, corrected, match, trace);
        }
    }
    if (g_build_map_send_raw_rays) {
        App_BuildMap_Send(&send_pose, rays, (uint8_t)valid);
    }
}
