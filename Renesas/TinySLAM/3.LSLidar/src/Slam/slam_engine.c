/**
 * @file slam_engine.c
 * @brief 前后台解耦的纯 C99 2D SLAM 引擎实现。
 */
#include "slam_engine.h"
#include <string.h>

#define RECOVERY_HEADING_SECTORS 8U
#define RECOVERY_INNER_TILES 9U
#define RECOVERY_SCORE 0.76f
#define RECOVERY_NEAR_PERIOD 4U
#define RECOVERY_NEAR_WINDOW_M 0.44f
#define RECOVERY_NEAR_WINDOW_RAD 0.42f
#define RECOVERY_LOCAL_YAW_MAX_RAD 1.5707963f
#define RECOVERY_LOCAL_SCORE 0.80f
#define RECOVERY_LOCAL_SCORE_MARGIN 0.08f

static const int8_t recovery_tiles[][2] = {
    {0, 0}, {1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {-1, 1}, {1, -1}, {-1, -1},
    {2, 0}, {-2, 0}, {0, 2}, {0, -2}, {2, 1}, {2, -1}, {-2, 1}, {-2, -1},
    {1, 2}, {-1, 2}, {1, -2}, {-1, -2}, {2, 2}, {2, -2}, {-2, 2}, {-2, -2},
};

static void reset_recovery_scores(SlamEngine *engine)
{
    engine->nav_recovery_best_score = 0.0f;
    engine->nav_recovery_alternate_score = 0.0f;
}

static void reset_recovery_sweep(SlamEngine *engine)
{
    engine->nav_recovery_slot = 0U;
    engine->nav_last_near_probe_scan = engine->stats.scans_processed - RECOVERY_NEAR_PERIOD;
    reset_recovery_scores(engine);
}

/* 每次只搜索一个平移和航向窗口，把宽域搜索分散到停车后的多圈雷达上。 */
static void recovery_search_window(const SlamEngine *engine, Pose *center, SlamMatcherConfig *cfg)
{
    const unsigned slot = engine->nav_recovery_slot;
    const int8_t *tile = recovery_tiles[slot / RECOVERY_HEADING_SECTORS];
    const unsigned sector = slot % RECOVERY_HEADING_SECTORS;
    const int heading = (int)((sector + 1U) / 2U) * ((sector & 1U) ? 1 : -1);
    center->x += 1.40f * tile[0];
    center->y += 1.40f * tile[1];
    center->theta = Slam_NormalizeAngle(center->theta + 0.78539816f * (float)heading);
    cfg->linear_search_window_m = 0.76f;
    cfg->angular_search_window_rad = 0.42f;
    cfg->angular_step_rad = 0.035f;
    cfg->min_score = 0.62f;
    cfg->min_hit_ratio = 0.68f;
}

static bool distinct_recovery_pose(Pose a, Pose b)
{
    return hypotf(a.x - b.x, a.y - b.y) > 0.35f ||
           fabsf(Slam_NormalizeAngle(a.theta - b.theta)) > 0.20f;
}

static bool recovery_pose_on_free_cell(const Map *map, Pose pose)
{
    const int x = (int)floorf((pose.x - map->c.origin_x) / map->c.resolution);
    const int y = (int)floorf((pose.y - map->c.origin_y) / map->c.resolution);
    if (x < 0 || y < 0 || x >= map->c.width || y >= map->c.height) return false;
    const Cell *cell = &map->cells[y * map->c.width + x];
    return cell->observed && cell->log_odds < 0.0f;
}

/* 端点重合也可能是另一条相似走廊，激光到达端点前不应穿过已有实墙。 */
static float recovery_scan_score(const Map *map, const SlamScan *scan, const SlamMatchResult *match)
{
    const unsigned stride = (scan->ray_count + 47U) / 48U;
    unsigned rays = 0U, through_wall = 0U;
    for (unsigned i = 0; i < scan->ray_count; i += stride) {
        const SlamCompactRay *ray = &scan->rays[i];
        if (ray->distance < 0.45f) continue;
        const float angle = match->pose.theta + ray->angle;
        const float dx = cosf(angle), dy = sinf(angle);
        ++rays;
        for (float t = 0.20f; t < ray->distance - 0.18f; t += 0.06f) {
            const int x = (int)floorf((match->pose.x + t * dx - map->c.origin_x) / map->c.resolution);
            const int y = (int)floorf((match->pose.y + t * dy - map->c.origin_y) / map->c.resolution);
            if (x < 0 || y < 0 || x >= map->c.width || y >= map->c.height) break;
            const Cell *cell = &map->cells[y * map->c.width + x];
            if (cell->observed && cell->log_odds >= 1.5f) {
                ++through_wall;
                break;
            }
        }
    }
    return rays > 0U ? match->score - 0.30f * (float)through_wall / (float)rays : 0.0f;
}

/* 小幅打滑可在里程计附近复核，即使两个好位姿的得分相差不到扩窗要求的 0.15。 */
static SlamMatchDecision confirm_near_recovery(SlamEngine *engine, const SlamScan *scan,
                                               const SlamMatchResult *match, Pose predicted,
                                               Pose search_center, float prior_score, bool confirming_near,
                                               SlamMatchTrace *trace)
{
    const float distance = hypotf(match->pose.x - predicted.x, match->pose.y - predicted.y);
    const float yaw_error = fabsf(Slam_NormalizeAngle(match->pose.theta - predicted.theta));
    if (distance > RECOVERY_NEAR_WINDOW_M) return SLAM_DECISION_DISTANCE;
    if (yaw_error > RECOVERY_NEAR_WINDOW_RAD) return SLAM_DECISION_YAW;
    const bool larger_correction = distance > 0.20f || yaw_error > 0.20f;
    if (larger_correction && match->score < 0.74f) return SLAM_DECISION_SCORE;
    if (larger_correction && match->hit_ratio < 0.78f) return SLAM_DECISION_HIT_RATIO;
    if (match->score + 0.02f < prior_score) return SLAM_DECISION_PRIOR;
    if (!recovery_pose_on_free_cell(&engine->front_map, match->pose)) return SLAM_DECISION_CELL;
    trace->ray_score = recovery_scan_score(&engine->front_map, scan, match);
    if (trace->ray_score < (larger_correction ? 0.70f : 0.68f)) return SLAM_DECISION_RAYS;

    /* 不一致的下一圈只否决候选，把机会让给分区搜索。 */
    if (confirming_near) {
        if (hypotf(match->pose.x - search_center.x, match->pose.y - search_center.y) > 0.06f)
            return SLAM_DECISION_CONFIRM_DISTANCE;
        if (fabsf(Slam_NormalizeAngle(match->pose.theta - search_center.theta)) > 0.04f)
            return SLAM_DECISION_CONFIRM_YAW;
        return SLAM_DECISION_ACCEPTED;
    }
    engine->nav_near_transform = Slam_ComputeMapToOdom(match->pose, scan->odom_pose);
    engine->nav_has_near_candidate = true;
    return SLAM_DECISION_WAIT_CONFIRM;
}

static SlamMatchDecision confirm_wide_recovery(SlamEngine *engine, const SlamScan *scan,
                                               const SlamMatchResult *match, Pose search_center,
                                               float prior_score, bool confirming, SlamMatchTrace *trace)
{
    if (!recovery_pose_on_free_cell(&engine->front_map, match->pose)) return SLAM_DECISION_CELL;
    trace->ray_score = recovery_scan_score(&engine->front_map, scan, match);
    if (trace->ray_score < RECOVERY_SCORE) return SLAM_DECISION_RAYS;
    if (match->score < prior_score + 0.15f) return SLAM_DECISION_PRIOR;
    if (confirming) {
        if (hypotf(match->pose.x - search_center.x, match->pose.y - search_center.y) > 0.10f)
            return SLAM_DECISION_CONFIRM_DISTANCE;
        if (fabsf(Slam_NormalizeAngle(match->pose.theta - search_center.theta)) > 0.08f)
            return SLAM_DECISION_CONFIRM_YAW;
        return SLAM_DECISION_ACCEPTED;
    }
    engine->nav_relocation_transform = Slam_ComputeMapToOdom(match->pose, scan->odom_pose);
    engine->nav_has_relocation_candidate = true;
    return SLAM_DECISION_WAIT_CONFIRM;
}

static void finish_recovery_slot(SlamEngine *engine, const SlamScan *scan, Pose predicted,
                                 const SlamMatchResult *match, SlamMatchTrace *trace)
{
    if (trace->decision == SLAM_DECISION_SECTOR_CANDIDATE) {
        const float score = trace->ray_score;
        if (score > engine->nav_recovery_best_score) {
            if (engine->nav_recovery_best_score > 0.0f &&
                distinct_recovery_pose(match->pose, engine->nav_recovery_best_pose)) {
                engine->nav_recovery_alternate_score = engine->nav_recovery_best_score;
            }
            engine->nav_recovery_best_score = score;
            engine->nav_recovery_best_pose = match->pose;
            engine->nav_recovery_best_transform = Slam_ComputeMapToOdom(match->pose, scan->odom_pose);
            engine->nav_recovery_best_hit_ratio = match->hit_ratio;
        } else if (score > engine->nav_recovery_alternate_score &&
                   distinct_recovery_pose(match->pose, engine->nav_recovery_best_pose)) {
            engine->nav_recovery_alternate_score = score;
        }
    }
    const unsigned next = ++engine->nav_recovery_slot;
    const unsigned end = RECOVERY_HEADING_SECTORS * (sizeof(recovery_tiles) / sizeof(recovery_tiles[0]));
    /* 停车点周围已对比一整圈航向。仅有明显占优且位置接近里程计的候选可提前复核。 */
    if (next == RECOVERY_HEADING_SECTORS && !engine->nav_has_near_candidate &&
        engine->nav_recovery_best_score >= RECOVERY_LOCAL_SCORE &&
        engine->nav_recovery_best_hit_ratio >= RECOVERY_LOCAL_SCORE &&
        engine->nav_recovery_best_score >= engine->nav_recovery_alternate_score + RECOVERY_LOCAL_SCORE_MARGIN) {
        const Pose best = Slam_ApplyMapToOdom(engine->nav_recovery_best_transform, scan->odom_pose);
        if (hypotf(best.x - predicted.x, best.y - predicted.y) <= RECOVERY_NEAR_WINDOW_M &&
            fabsf(Slam_NormalizeAngle(best.theta - predicted.theta)) <= RECOVERY_LOCAL_YAW_MAX_RAD) {
            engine->nav_relocation_transform = engine->nav_recovery_best_transform;
            engine->nav_has_relocation_candidate = true;
            trace->sweep_best_score = engine->nav_recovery_best_score;
            trace->sweep_alternate_score = engine->nav_recovery_alternate_score;
            trace->sweep_decision = SLAM_DECISION_WAIT_CONFIRM;
        }
        /* 下一圈复核失败时继续扫外围，保留已取得的候选供后续对比。 */
    }
    if (next != RECOVERY_INNER_TILES * RECOVERY_HEADING_SECTORS && next != end) return;

    /* 冻结地图时对比相隔较远的候选，避免相似走廊里随便选一个高分位姿。 */
    trace->sweep_best_score = engine->nav_recovery_best_score;
    trace->sweep_alternate_score = engine->nav_recovery_alternate_score;
    if (engine->nav_recovery_best_score < RECOVERY_SCORE) {
        trace->sweep_decision = SLAM_DECISION_SCORE;
    } else if (engine->nav_recovery_best_score < engine->nav_recovery_alternate_score + 0.045f) {
        trace->sweep_decision = SLAM_DECISION_AMBIGUOUS;
    } else if (!engine->nav_has_near_candidate) {
        engine->nav_relocation_transform = engine->nav_recovery_best_transform;
        engine->nav_has_relocation_candidate = true;
        trace->sweep_decision = SLAM_DECISION_WAIT_CONFIRM;
        reset_recovery_scores(engine);
    }
    if (next == end) reset_recovery_sweep(engine);
}

SlamConfig Slam_DefaultConfig(const MapConfig *map_cfg)
{
    SlamConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    if (map_cfg) {
        cfg.map_cfg = *map_cfg;
    } else {
        cfg.map_cfg = (MapConfig){300, 300, 0.04f, -6.0f, -6.0f, -0.40f, 0.85f, -4.0f, 4.0f};
    }
    cfg.frontend_cfg = SlamMatcher_DefaultFrontendConfig();
    cfg.loop_cfg = SlamMatcher_DefaultLoopConfig();
    cfg.graph_cfg = SlamPoseGraph_DefaultConfig();
    cfg.kf_min_dist_m = 0.25f;
    cfg.kf_min_angle_rad = 0.26f; // 约 15°
    cfg.loop_min_kf_gap = 24U;
    cfg.loop_search_radius_m = 1.6f;
    cfg.loop_chain_half_size = 3U;
    cfg.loop_cooldown_kfs = 20U;
    cfg.odom_info_xy = 40.0f;
    cfg.odom_info_theta = 80.0f;
    cfg.loop_info_xy = 120.0f;
    cfg.loop_info_theta = 200.0f;
    cfg.enable_loop_closure = true;
    return cfg;
}

/**
 * @brief 将 SlamScan 转换为 map_update 所需的 Ray 数组并更新目标栅格，返回包围盒。
 * @note ray_buf 由调用方从外部工作区传入，避免在 MCU 任务栈上开辟大数组。
 */
static bool insert_scan_into_map(Map *map, Pose pose, const SlamScan *scan, uint32_t frame,
                                 Ray *ray_buf,
                                 int *out_min_x, int *out_min_y, int *out_max_x, int *out_max_y)
{
    if (!ray_buf) return false;
    int n = (int)scan->ray_count;
    if (n > (int)SLAM_MAX_SCAN_POINTS) n = (int)SLAM_MAX_SCAN_POINTS;

    const float inv_res = 1.0f / map->c.resolution;
    int gx0 = (int)floorf((pose.x - map->c.origin_x) * inv_res);
    int gy0 = (int)floorf((pose.y - map->c.origin_y) * inv_res);
    int min_x = gx0, max_x = gx0, min_y = gy0, max_y = gy0;

    for (int i = 0; i < n; ++i) {
        ray_buf[i].angle = scan->rays[i].angle;
        ray_buf[i].distance = scan->rays[i].distance;
        ray_buf[i].hit = (int)scan->rays[i].hit;
        float a = pose.theta + ray_buf[i].angle;
        int ex = (int)floorf((pose.x + ray_buf[i].distance * cosf(a) - map->c.origin_x) * inv_res);
        int ey = (int)floorf((pose.y + ray_buf[i].distance * sinf(a) - map->c.origin_y) * inv_res);
        if (ex < min_x) min_x = ex;
        if (ex > max_x) max_x = ex;
        if (ey < min_y) min_y = ey;
        if (ey > max_y) max_y = ey;
    }

    if (map_update(map, pose, ray_buf, n, frame) != 0) return false;
    if (out_min_x) *out_min_x = min_x;
    if (out_min_y) *out_min_y = min_y;
    if (out_max_x) *out_max_x = max_x;
    if (out_max_y) *out_max_y = max_y;
    return true;
}

bool Slam_Init(SlamEngine *engine, const SlamConfig *cfg, const SlamWorkspace *ws)
{
    if (!engine || !cfg || !ws) return false;
    size_t needed = (size_t)cfg->map_cfg.width * (size_t)cfg->map_cfg.height;
    if (cfg->map_cfg.width <= 0 || cfg->map_cfg.height <= 0 || ws->cell_capacity < needed ||
        !ws->front_cells || !ws->front_marks || !ws->back_cells || !ws->back_marks ||
        !ws->front_lik_fine || !ws->front_lik_coarse ||
        !ws->loop_cells || !ws->loop_marks || !ws->loop_lik_fine || !ws->loop_lik_coarse ||
        !ws->keyframes || ws->max_keyframes < 2U || !ws->opt_poses ||
        !ws->edges || !ws->opt_edges || ws->max_edges < 2U ||
        ws->graph_ws.max_nodes < ws->max_keyframes ||
        !ws->front_rays || !ws->back_rays) {
        return false;
    }

    memset(engine, 0, sizeof(*engine));
    engine->cfg = *cfg;
    engine->ws = *ws;
    engine->mode = SLAM_MODE_MAPPING;

    if (map_init(&engine->front_map, &cfg->map_cfg, ws->front_cells, ws->front_marks,
                 (int)ws->cell_capacity) != 0 ||
        map_init(&engine->back_map, &cfg->map_cfg, ws->back_cells, ws->back_marks,
                 (int)ws->cell_capacity) != 0 ||
        map_init(&engine->loop_map, &cfg->map_cfg, ws->loop_cells, ws->loop_marks,
                 (int)ws->cell_capacity) != 0) {
        return false;
    }
    if (!SlamMatcherGrid_Init(&engine->front_grid, &cfg->map_cfg,
                              ws->front_lik_fine, ws->front_lik_coarse, ws->cell_capacity) ||
        !SlamMatcherGrid_Init(&engine->loop_grid, &cfg->map_cfg,
                              ws->loop_lik_fine, ws->loop_lik_coarse, ws->cell_capacity)) {
        return false;
    }

    Slam_Reset(engine);
    return true;
}

void Slam_Reset(SlamEngine *engine)
{
    if (!engine) return;
    map_reset(&engine->front_map);
    map_reset(&engine->back_map);
    map_reset(&engine->loop_map);
    size_t n = (size_t)engine->cfg.map_cfg.width * (size_t)engine->cfg.map_cfg.height;
    memset(engine->front_grid.fine, 0, n);
    memset(engine->front_grid.coarse_max, 0, n);
    memset(engine->loop_grid.fine, 0, n);
    memset(engine->loop_grid.coarse_max, 0, n);

    engine->map_to_odom = (Pose){0.0f, 0.0f, 0.0f};
    engine->last_pose = (Pose){0.0f, 0.0f, 0.0f};
    engine->last_kf_pose = (Pose){0.0f, 0.0f, 0.0f};
    engine->initialized = false;
    engine->kf_count = 0U;
    engine->edge_count = 0U;
    engine->last_checked_kf = 0U;
    engine->last_loop_kf = 0U;
    engine->backend_kf_snapshot = 0U;
    engine->has_pending_loop_edge = false;
    memset(&engine->pending_loop_edge, 0, sizeof(engine->pending_loop_edge));
    engine->has_loop_verify = false;
    engine->loop_verify_kf = 0U;
    engine->loop_verify_history_kf = 0U;
    engine->loop_verify_transform = (Pose){0.0f, 0.0f, 0.0f};
    engine->backend_busy = false;
    engine->backend_ready_to_commit = false;
    engine->front_grid_stale = false;
    engine->nav_lost_frames = 0U;
    engine->nav_has_relocation_candidate = false;
    engine->nav_has_near_candidate = false;
    engine->pending_count = 0U;
    engine->pending_overflow = false;
    memset(&engine->stats, 0, sizeof(engine->stats));
    reset_recovery_sweep(engine);
}

void Slam_SetMode(SlamEngine *engine, SlamMode mode)
{
    if (!engine) return;
    if (mode != SLAM_MODE_MAPPING && engine->mode == SLAM_MODE_MAPPING) {
        /* 离开建图态时作废尚未提交的旧后端结果，防止后续切回建图时把旧地图覆盖上来。 */
        engine->backend_ready_to_commit = false;
        engine->has_pending_loop_edge = false;
        engine->has_loop_verify = false;
        engine->pending_count = 0U;
        engine->pending_overflow = false;
    }
    if (mode == SLAM_MODE_MAPPING && engine->mode != SLAM_MODE_MAPPING && engine->front_grid_stale) {
        SlamMatcherGrid_BuildFromMap(&engine->front_grid, &engine->front_map, 0.0f);
        engine->front_grid_stale = false;
    }
    if (engine->mode != mode) {
        engine->nav_has_relocation_candidate = false;
        engine->nav_has_near_candidate = false;
        reset_recovery_sweep(engine);
    }
    engine->mode = mode;
}

bool Slam_OdomToMapPose(const SlamEngine *engine, Pose odom_pose, Pose *out_map_pose)
{
    if (!engine || !out_map_pose || !engine->initialized || !Slam_PoseFinite(odom_pose)) {
        return false;
    }
    *out_map_pose = Slam_ApplyMapToOdom(engine->map_to_odom, odom_pose);
    return true;
}

bool Slam_FrontendStep(SlamEngine *engine, const SlamScan *scan, Pose *out_map_pose)
{
    if (!engine || !scan || scan->ray_count == 0U || !Slam_PoseFinite(scan->odom_pose)) {
        return false;
    }

    // 安全吸收后台轻量回环（未触发全图重绘）产出的闭环约束边，保持 ws.edges 仅由前台写入
    if (!engine->backend_busy && !engine->backend_ready_to_commit && engine->has_pending_loop_edge) {
        if (engine->edge_count < engine->ws.max_edges) {
            engine->ws.edges[engine->edge_count++] = engine->pending_loop_edge;
        }
        engine->has_pending_loop_edge = false;
    }

    const Pose prev_pose = engine->last_pose;
    Pose pred = scan->odom_pose;
    Pose corrected;
    bool match_accepted = false;
    SlamMatchResult match;
    memset(&match, 0, sizeof(match));
    SlamMatchTrace trace = {.decision = SLAM_DECISION_BOOTSTRAP, .sweep_slot = UINT16_MAX,
                            .prior_score = NAN, .prior_hit_ratio = NAN, .ray_score = NAN,
                            .sweep_best_score = NAN, .sweep_alternate_score = NAN};
    if (!engine->initialized) {
        // 首帧直接以里程计位姿建立地图参考系
        corrected = scan->odom_pose;
        engine->map_to_odom = (Pose){0.0f, 0.0f, 0.0f};
        engine->initialized = true;
    } else {
        pred = Slam_ApplyMapToOdom(engine->map_to_odom, scan->odom_pose);
        SlamMatcherConfig active_cfg = engine->cfg.frontend_cfg;
        const bool tracking_lost = engine->nav_lost_frames >= SLAM_NAV_LOST_FRAMES;
        const bool stationary = hypotf(pred.x - prev_pose.x, pred.y - prev_pose.y) <= 0.025f &&
                                fabsf(Slam_NormalizeAngle(pred.theta - prev_pose.theta)) <= 0.05f;
        if (!stationary) {
            engine->nav_has_relocation_candidate = false;
            engine->nav_has_near_candidate = false;
            reset_recovery_sweep(engine);
        }
        const bool confirming = engine->nav_has_relocation_candidate;
        float prior_score = 0.0f, prior_hit = 0.0f;
        const bool recovering = engine->mode == SLAM_MODE_NAV_RECOVERY && tracking_lost;
        const bool confirming_near = engine->nav_has_near_candidate;
        const bool near_probe = recovering && stationary && !confirming &&
                                (confirming_near || engine->stats.scans_processed -
                                 engine->nav_last_near_probe_scan >= RECOVERY_NEAR_PERIOD);
        bool prior_evaluated = recovering;
        if (prior_evaluated) {
            SlamMatcher_EvaluateScore(&engine->front_grid, scan, pred, &prior_score, &prior_hit);
        }
        const bool sweeping = recovering && stationary && !confirming && !near_probe;
        const bool wide_search = (engine->mode == SLAM_MODE_LOCALIZATION || engine->mode == SLAM_MODE_NAV_RECOVERY) &&
                                 stationary && !recovering &&
                                 engine->nav_lost_frames % 9U == 8U;
        const bool wide_relocation = wide_search || confirming;
        const bool relocalizing = sweeping || wide_relocation ||
                                  (tracking_lost && !recovering && engine->mode != SLAM_MODE_NAV_UPDATE &&
                                   engine->nav_lost_frames % 3U == 2U);
        Pose search_center = pred;
        if (relocalizing) {
            active_cfg.linear_search_window_m = 0.64f;
            active_cfg.angular_search_window_rad = 0.45f;
            active_cfg.angular_step_rad = 0.035f;
            active_cfg.translation_prior_weight = 0.02f;
            active_cfg.rotation_prior_weight = 0.02f;
            active_cfg.min_score = 0.65f;
            active_cfg.min_hit_ratio = 0.65f;
        } else if (engine->mode != SLAM_MODE_MAPPING) {
            /* 收窄正常导航的航向窗口，抑制急刹点头或遮挡引起的伪匹配。 */
            active_cfg.linear_search_window_m = fminf(active_cfg.linear_search_window_m, 0.24f);
            active_cfg.angular_search_window_rad = fminf(active_cfg.angular_search_window_rad, 0.10f);
            active_cfg.translation_prior_weight = fmaxf(active_cfg.translation_prior_weight, 0.22f);
            active_cfg.rotation_prior_weight = fmaxf(active_cfg.rotation_prior_weight, 0.18f);
            active_cfg.min_score = fmaxf(active_cfg.min_score, 0.45f);
            active_cfg.min_hit_ratio = fmaxf(active_cfg.min_hit_ratio, 0.45f);
        }
        if (near_probe) {
            trace.stage = confirming_near ? SLAM_MATCH_NEAR_CONFIRM : SLAM_MATCH_NEAR_SEARCH;
            engine->nav_last_near_probe_scan = engine->stats.scans_processed;
            active_cfg.linear_search_window_m = RECOVERY_NEAR_WINDOW_M;
            active_cfg.angular_search_window_rad = RECOVERY_NEAR_WINDOW_RAD;
            active_cfg.angular_step_rad = 0.035f;
            active_cfg.min_score = 0.72f;
            active_cfg.min_hit_ratio = 0.76f;
            if (confirming_near) {
                search_center = Slam_ApplyMapToOdom(engine->nav_near_transform, scan->odom_pose);
                active_cfg.linear_search_window_m = 0.10f;
                active_cfg.angular_search_window_rad = 0.08f;
                active_cfg.angular_step_rad = 0.025f;
            }
        } else if (sweeping) {
            trace.stage = SLAM_MATCH_SECTOR;
            trace.sweep_slot = engine->nav_recovery_slot;
            recovery_search_window(engine, &search_center, &active_cfg);
        } else if (wide_relocation) {
            trace.stage = confirming ? SLAM_MATCH_WIDE_CONFIRM : SLAM_MATCH_WIDE_SEARCH;
            /* 仅在地图冻结、车已停下且连续失配时扩窗，下一帧在候选附近复核。 */
            active_cfg.linear_search_window_m = 1.20f;
            active_cfg.angular_search_window_rad = 0.75f;
            active_cfg.angular_step_rad = 0.035f;
            active_cfg.min_score = 0.76f;
            active_cfg.min_hit_ratio = 0.76f;
            if (confirming) {
                search_center = Slam_ApplyMapToOdom(engine->nav_relocation_transform, scan->odom_pose);
                active_cfg.linear_search_window_m = 0.12f;
                active_cfg.angular_search_window_rad = 0.10f;
                active_cfg.angular_step_rad = 0.025f;
            }
        } else if (relocalizing) {
            trace.stage = SLAM_MATCH_EXPANDED_TRACKING;
        }
        bool ran = SlamMatcher_Match(&engine->front_grid, scan, search_center,
                                     &active_cfg, &match);
        engine->stats.last_match = match;
        engine->nav_has_relocation_candidate = false;
        engine->nav_has_near_candidate = false;

        corrected = pred;
        if (!ran) {
            trace.decision = SLAM_DECISION_NO_CANDIDATE;
        } else if (match.degenerate) {
            trace.decision = SLAM_DECISION_DEGENERATE;
        } else if (!match.valid) {
            trace.decision = match.score < active_cfg.min_score ? SLAM_DECISION_SCORE : SLAM_DECISION_HIT_RATIO;
        } else {
            const float corr_dist = hypotf(match.pose.x - pred.x, match.pose.y - pred.y);
            const float corr_yaw = fabsf(Slam_NormalizeAngle(match.pose.theta - pred.theta));
            trace.decision = SLAM_DECISION_ACCEPTED;
            if (near_probe) {
                trace.decision = confirm_near_recovery(engine, scan, &match, pred, search_center,
                                                       prior_score, confirming_near, &trace);
            } else if (sweeping) {
                /* 扫到里程计附近的高置信候选时，下一圈就可以确认，不必等整轮分区搜索。 */
                if (corr_dist <= RECOVERY_NEAR_WINDOW_M && corr_yaw <= RECOVERY_NEAR_WINDOW_RAD &&
                    match.score >= 0.74f && match.hit_ratio >= 0.78f && match.score + 0.02f >= prior_score) {
                    trace.decision = confirm_near_recovery(engine, scan, &match, pred, search_center,
                                                           prior_score, false, &trace);
                } else if (recovery_pose_on_free_cell(&engine->front_map, match.pose)) {
                    trace.ray_score = recovery_scan_score(&engine->front_map, scan, &match);
                    trace.decision = trace.ray_score >= active_cfg.min_score ? SLAM_DECISION_SECTOR_CANDIDATE
                                                                           : SLAM_DECISION_RAYS;
                } else {
                    trace.decision = SLAM_DECISION_CELL;
                }
            } else if (wide_relocation) {
                if (!prior_evaluated) SlamMatcher_EvaluateScore(&engine->front_grid, scan, pred, &prior_score, &prior_hit);
                prior_evaluated = true;
                trace.decision = confirm_wide_recovery(engine, scan, &match, search_center,
                                                       prior_score, confirming, &trace);
            } else if (!relocalizing && engine->mode != SLAM_MODE_MAPPING) {
                if (tracking_lost) {
                    /* 短暂遮挡消失后允许在行驶中重新锁定原位姿，较大的跳变留给停车重定位。 */
                    if (engine->mode != SLAM_MODE_NAV_UPDATE) trace.decision = SLAM_DECISION_STOP_REQUIRED;
                    else if (corr_dist > 0.07f) trace.decision = SLAM_DECISION_DISTANCE;
                    else if (corr_yaw > 0.035f) trace.decision = SLAM_DECISION_YAW;
                    else if (match.score < 0.78f) trace.decision = SLAM_DECISION_SCORE;
                    else if (match.hit_ratio < 0.78f) trace.decision = SLAM_DECISION_HIT_RATIO;
                } else if (corr_yaw > 0.06f) {
                    /* 单帧航向修正超过 3.4° 而 IMU 未见转动：判为急刹点头/遮挡造成的伪匹配，拒绝。 */
                    trace.decision = SLAM_DECISION_YAW;
                } else if (corr_dist > 0.10f) {
                    SlamMatcher_EvaluateScore(&engine->front_grid, scan, pred, &prior_score, &prior_hit);
                    prior_evaluated = true;
                    const bool high_lock = (match.score >= 0.72f && match.hit_ratio >= 0.72f &&
                                            match.score + 0.01f >= prior_score);
                    const bool skid_recovery = (match.score >= 0.60f && match.hit_ratio >= 0.60f &&
                                                match.score >= prior_score + 0.05f);
                    if (!high_lock && !skid_recovery) {
                        if (match.score < 0.60f) trace.decision = SLAM_DECISION_SCORE;
                        else if (match.hit_ratio < 0.60f) trace.decision = SLAM_DECISION_HIT_RATIO;
                        else trace.decision = SLAM_DECISION_PRIOR;
                    }
                }
            } else if (engine->mode == SLAM_MODE_MAPPING && (corr_dist > 0.18f || corr_yaw > 0.18f) &&
                       (match.score < 0.60f || match.hit_ratio < 0.60f)) {
                trace.decision = match.score < 0.60f ? SLAM_DECISION_SCORE : SLAM_DECISION_HIT_RATIO;
            }

            if (trace.decision == SLAM_DECISION_ACCEPTED) {
                if (!relocalizing && engine->mode != SLAM_MODE_MAPPING &&
                    match.score < 0.72f && corr_dist <= 0.10f && corr_yaw <= 0.10f) {
                    const float alpha = 0.55f;
                    corrected.x = pred.x + alpha * (match.pose.x - pred.x);
                    corrected.y = pred.y + alpha * (match.pose.y - pred.y);
                    corrected.theta = Slam_NormalizeAngle(
                        pred.theta + alpha * Slam_NormalizeAngle(match.pose.theta - pred.theta));
                } else {
                    corrected = match.pose;
                }
                engine->map_to_odom = Slam_ComputeMapToOdom(corrected, scan->odom_pose);
                engine->stats.frontend_accepted++;
                engine->nav_lost_frames = 0U;
                reset_recovery_sweep(engine);
                match_accepted = true;
            }
        }
        if (sweeping) finish_recovery_slot(engine, scan, pred, &match, &trace);
        if (!match_accepted) {
            engine->stats.frontend_fallback++;
            /* 导航实际保留的是 pred，拒绝的高分候选不能证明当前位置可靠。 */
            if (!prior_evaluated) {
                SlamMatcher_EvaluateScore(&engine->front_grid, scan, pred, &prior_score, &prior_hit);
                prior_evaluated = true;
            }
            const bool mismatched = prior_score < 0.45f || prior_hit < 0.45f ||
                                    (ran && match.valid && !match.degenerate &&
                                     match.score >= 0.65f && match.score > prior_score + 0.14f);
            if (tracking_lost || mismatched) {
                engine->nav_lost_frames = engine->nav_lost_frames < 60000U
                                              ? engine->nav_lost_frames + 1U : SLAM_NAV_LOST_FRAMES;
            } else {
                engine->nav_lost_frames = 0U;
            }
        }
        if (prior_evaluated) {
            trace.prior_score = prior_score;
            trace.prior_hit_ratio = prior_hit;
        }
    }

    engine->stats.last_match_trace = trace;
    engine->stats.scans_processed++;
    engine->last_pose = corrected;
    if (out_map_pose) *out_map_pose = corrected;

    if (engine->mode == SLAM_MODE_LOCALIZATION || engine->mode == SLAM_MODE_NAV_RECOVERY) {
        return true; // 纯定位态：严格冻结地图，仅输出修正位姿
    }
    if (engine->mode == SLAM_MODE_NAV_UPDATE) {
        /* 导航实时更新态：仅在高置信、低速平稳且无位姿跳变帧更新主地图，避免高速行驶墙体微漂把主地图涂花。 */
        const float corr_dist = hypotf(corrected.x - pred.x, corrected.y - pred.y);
        const float corr_yaw = fabsf(Slam_NormalizeAngle(corrected.theta - pred.theta));
        const float step_dist = hypotf(corrected.x - prev_pose.x, corrected.y - prev_pose.y);
        const float step_yaw = fabsf(Slam_NormalizeAngle(corrected.theta - prev_pose.theta));
        const bool high_conf = match_accepted &&
                               match.score >= 0.78f &&
                               match.hit_ratio >= 0.78f &&
                               corr_dist <= 0.05f &&
                               corr_yaw <= 0.05f &&
                               step_dist <= 0.06f &&
                               step_yaw <= 0.08f;
        if (high_conf && engine->ws.front_rays) {
            int n = (int)scan->ray_count;
            if (n > (int)SLAM_MAX_SCAN_POINTS) n = (int)SLAM_MAX_SCAN_POINTS;
            for (int i = 0; i < n; ++i) {
                engine->ws.front_rays[i].angle = scan->rays[i].angle;
                engine->ws.front_rays[i].distance = scan->rays[i].distance;
                engine->ws.front_rays[i].hit = (int)scan->rays[i].hit;
            }
            uint32_t added = 0U, cleared = 0U;
            if (map_update_nav(&engine->front_map, corrected, engine->ws.front_rays, n,
                               engine->stats.scans_processed, NULL, &added, &cleared) == 0) {
                engine->front_grid_stale = true;
                engine->stats.nav_obstacles_added += added;
                engine->stats.nav_obstacles_cleared += cleared;
            }
        }
        return true;
    }

    // 建图态保护：已有稳定地图后若当前处于严重丢定位失配态（score < 0.25），严禁把错位扫描叠写进主地图。
    if (engine->stats.scans_processed > 5U && !match_accepted && match.score < 0.25f) {
        return true;
    }

    // 建图态：写入 Front Map 并增量刷新似然场脏区
    int min_x = 0, min_y = 0, max_x = 0, max_y = 0;
    if (insert_scan_into_map(&engine->front_map, corrected, scan,
                             engine->stats.scans_processed, engine->ws.front_rays,
                             &min_x, &min_y, &max_x, &max_y)) {
        SlamMatcherGrid_UpdateRegion(&engine->front_grid, &engine->front_map, 0.0f,
                                     min_x, min_y, max_x, max_y);
    }

    // 若后台正在异步优化，则暂存本帧及其前台精修位姿供提交后增量补画
    if (engine->backend_busy && engine->ws.pending_scans) {
        if (engine->pending_count < engine->ws.max_pending_scans) {
            uint16_t p_idx = engine->pending_count++;
            engine->ws.pending_scans[p_idx] = *scan;
            if (p_idx < SLAM_ENGINE_PENDING_META_CAP) {
                engine->pending_poses[p_idx] = corrected;
                engine->pending_frames[p_idx] = engine->stats.scans_processed;
            }
        } else {
            engine->pending_overflow = true;
        }
    }

    // 关键帧判定：首帧或位移/转角达到阈值
    bool need_kf = (engine->kf_count == 0U);
    if (!need_kf) {
        float dist = hypotf(corrected.x - engine->last_kf_pose.x,
                            corrected.y - engine->last_kf_pose.y);
        float dth = fabsf(Slam_NormalizeAngle(corrected.theta - engine->last_kf_pose.theta));
        need_kf = (dist >= engine->cfg.kf_min_dist_m) || (dth >= engine->cfg.kf_min_angle_rad);
    }

    if (need_kf && engine->kf_count < engine->ws.max_keyframes) {
        uint16_t idx = engine->kf_count++;
        SlamKeyframe *kf = &engine->ws.keyframes[idx];
        kf->frame_id = engine->stats.scans_processed;
        kf->odom_pose = scan->odom_pose;
        kf->pose = corrected;
        kf->scan = *scan;
        engine->last_kf_pose = corrected;
        engine->stats.keyframe_count = engine->kf_count;

        // 添加相邻关键帧的顺序约束边
        if (idx > 0U && engine->edge_count < engine->ws.max_edges) {
            SlamGraphEdge *e = &engine->ws.edges[engine->edge_count++];
            e->from = (uint16_t)(idx - 1U);
            e->to = idx;
            e->measurement = Slam_PoseRelative(engine->ws.keyframes[idx - 1U].pose, corrected);
            e->info_xy = engine->cfg.odom_info_xy;
            e->info_theta = engine->cfg.odom_info_theta;
            e->is_loop = 0U;
        }
    }
    return true;
}

bool Slam_BackendHasWork(const SlamEngine *engine)
{
    if (!engine || !engine->cfg.enable_loop_closure ||
        engine->mode != SLAM_MODE_MAPPING || engine->backend_ready_to_commit) {
        return false;
    }
    uint16_t n_kf = engine->kf_count;
    return (n_kf > engine->cfg.loop_min_kf_gap) &&
           (n_kf > (uint16_t)(engine->last_checked_kf + 1U));
}

bool Slam_BackendStep(SlamEngine *engine)
{
    if (!Slam_BackendHasWork(engine)) {
        return false;
    }

    // 先开启增量帧录制再快照边数与关键帧数，避免快照到 backend_busy 置位之间漏录增量帧
    engine->pending_count = 0U;
    engine->pending_overflow = false;
    engine->backend_busy = true;

    // 先快照边数再快照关键帧数，保证 opt_edges 引用的节点都在 n_kf 范围内
    uint16_t n_edges = engine->edge_count;
    uint16_t n_kf = engine->kf_count;
    uint16_t curr_idx = (uint16_t)(n_kf - 1U);
    engine->last_checked_kf = curr_idx;

    // 冷却期内跳过，避免连续每帧都重复全图重绘
    if (engine->stats.loop_closures > 0U &&
        curr_idx < engine->last_loop_kf + engine->cfg.loop_cooldown_kfs) {
        engine->backend_busy = false;
        engine->pending_count = 0U;
        engine->pending_overflow = false;
        return false;
    }

    // 在历史关键帧中寻找空间最近的候选节点
    const SlamKeyframe *curr_kf = &engine->ws.keyframes[curr_idx];
    int best_cand = -1;
    float best_dist = engine->cfg.loop_search_radius_m;
    uint16_t max_hist = (uint16_t)(curr_idx - engine->cfg.loop_min_kf_gap);

    for (uint16_t k = 0; k <= max_hist; ++k) {
        const SlamKeyframe *hk = &engine->ws.keyframes[k];
        float d = hypotf(curr_kf->pose.x - hk->pose.x, curr_kf->pose.y - hk->pose.y);
        if (d < best_dist) {
            best_dist = d;
            best_cand = (int)k;
        }
    }
    if (best_cand < 0 || n_edges >= engine->ws.max_edges) {
        engine->has_loop_verify = false;
        engine->backend_busy = false;
        engine->pending_count = 0U;
        engine->pending_overflow = false;
        return false;
    }

    engine->stats.loop_candidates++;

    // 用候选节点前后局部链拼出干净的局部参考子图（Karto 思路）
    int half = (int)engine->cfg.loop_chain_half_size;
    int lo = best_cand - half;
    if (lo < 0) lo = 0;
    int hi = best_cand + half;
    if (hi > (int)max_hist) hi = (int)max_hist;

    map_reset(&engine->loop_map);
    int bmin_x = engine->loop_map.c.width, bmin_y = engine->loop_map.c.height;
    int bmax_x = -1, bmax_y = -1;
    for (int k = lo; k <= hi; ++k) {
        int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
        if (insert_scan_into_map(&engine->loop_map, engine->ws.keyframes[k].pose,
                                 &engine->ws.keyframes[k].scan, (uint32_t)(k + 1),
                                 engine->ws.back_rays,
                                 &x0, &y0, &x1, &y1)) {
            if (x0 < bmin_x) bmin_x = x0;
            if (y0 < bmin_y) bmin_y = y0;
            if (x1 > bmax_x) bmax_x = x1;
            if (y1 > bmax_y) bmax_y = y1;
        }
    }
    size_t grid_n = (size_t)engine->loop_grid.width * (size_t)engine->loop_grid.height;
    memset(engine->loop_grid.fine, 0, grid_n);
    memset(engine->loop_grid.coarse_max, 0, grid_n);
    SlamMatcherGrid_UpdateRegion(&engine->loop_grid, &engine->loop_map, 0.0f,
                                 bmin_x, bmin_y, bmax_x, bmax_y);

    // 大窗口分支定界匹配 + 精修 + 退化验真
    SlamMatchResult loop_match;
    memset(&loop_match, 0, sizeof(loop_match));
    bool matched = SlamMatcher_Match(&engine->loop_grid, &curr_kf->scan, curr_kf->pose,
                                     &engine->cfg.loop_cfg, &loop_match);
    engine->stats.last_loop = loop_match;

    if (!matched || !loop_match.valid || loop_match.degenerate) {
        engine->has_loop_verify = false;
        engine->backend_busy = false;
        engine->pending_count = 0U;
        engine->pending_overflow = false;
        return false;
    }

    // 过滤极端误匹配；对微小死区误差仅记录轻量回环边、不触发全图重绘与换图抖动；
    // 对会触发全图重绘的显著回环一律要求连续两帧一致性复核，防止相似走廊单帧误回环。
    Pose corr = Slam_PoseRelative(curr_kf->pose, loop_match.pose);
    const float corr_d = hypotf(corr.x, corr.y);
    const float corr_th = fabsf(corr.theta);
    if (corr_d > 0.75f || corr_th > 0.28f) {
        engine->has_loop_verify = false;
        engine->backend_busy = false;
        engine->pending_count = 0U;
        engine->pending_overflow = false;
        return false;
    }

    SlamGraphEdge loop_edge;
    loop_edge.from = (uint16_t)best_cand;
    loop_edge.to = curr_idx;
    loop_edge.measurement = Slam_PoseRelative(engine->ws.keyframes[best_cand].pose, loop_match.pose);
    loop_edge.info_xy = engine->cfg.loop_info_xy;
    loop_edge.info_theta = engine->cfg.loop_info_theta;
    loop_edge.is_loop = 1U;

    if (corr_d < 0.08f && corr_th < 0.05f) {
        engine->has_loop_verify = false;
        if (!engine->has_pending_loop_edge) {
            engine->pending_loop_edge = loop_edge;
            engine->has_pending_loop_edge = true;
        }
        engine->last_loop_kf = curr_idx;
        engine->stats.loop_closures++;
        engine->backend_busy = false;
        engine->pending_count = 0U;
        engine->pending_overflow = false;
        return false;
    }
    {
        Pose predicted = Slam_PoseCompose(engine->loop_verify_transform, curr_kf->pose);
        int history_delta = best_cand - (int)engine->loop_verify_history_kf;
        bool consistent = engine->has_loop_verify &&
                          curr_idx > engine->loop_verify_kf &&
                          curr_idx - engine->loop_verify_kf <= 3 &&
                          history_delta >= -half && history_delta <= half &&
                          hypotf(loop_match.pose.x - predicted.x,
                                 loop_match.pose.y - predicted.y) < 0.10f &&
                          fabsf(Slam_NormalizeAngle(loop_match.pose.theta - predicted.theta)) < 0.08f;
        if (!consistent) {
            engine->has_loop_verify = true;
            engine->loop_verify_kf = curr_idx;
            engine->loop_verify_history_kf = (uint16_t)best_cand;
            engine->loop_verify_transform = Slam_ComputeMapToOdom(loop_match.pose, curr_kf->pose);
            engine->backend_busy = false;
            engine->pending_count = 0U;
            engine->pending_overflow = false;
            return false;
        }
    }
    engine->has_loop_verify = false;

    // 拷贝快照边到后台独占 opt_edges 并追加回环边，绝不直接改写前台 ws.edges
    if (n_edges > 0U) {
        memcpy(engine->ws.opt_edges, engine->ws.edges, (size_t)n_edges * sizeof(SlamGraphEdge));
    }
    engine->ws.opt_edges[n_edges] = loop_edge;

    for (uint16_t i = 0; i < n_kf; ++i) engine->ws.opt_poses[i] = engine->ws.keyframes[i].pose;
    if (!SlamPoseGraph_Optimize(engine->ws.opt_poses, n_kf, engine->ws.opt_edges,
                                (uint16_t)(n_edges + 1U), &engine->cfg.graph_cfg,
                                &engine->ws.graph_ws, NULL)) {
        engine->backend_busy = false;
        engine->pending_count = 0U;
        engine->pending_overflow = false;
        return false;
    }

    // 若图优化后的全轨迹最大修正量仍处于死区内，仅提交回环边，跳过无意义的清空重绘与换图
    float max_opt_dxy = 0.0f;
    float max_opt_dth = 0.0f;
    for (uint16_t i = 0; i < n_kf; ++i) {
        float dxy = hypotf(engine->ws.opt_poses[i].x - engine->ws.keyframes[i].pose.x,
                           engine->ws.opt_poses[i].y - engine->ws.keyframes[i].pose.y);
        float dth = fabsf(Slam_NormalizeAngle(engine->ws.opt_poses[i].theta -
                                              engine->ws.keyframes[i].pose.theta));
        if (dxy > max_opt_dxy) max_opt_dxy = dxy;
        if (dth > max_opt_dth) max_opt_dth = dth;
    }
    if (max_opt_dxy < 0.06f && max_opt_dth < 0.04f) {
        if (!engine->has_pending_loop_edge) {
            engine->pending_loop_edge = loop_edge;
            engine->has_pending_loop_edge = true;
        }
        engine->last_loop_kf = curr_idx;
        engine->stats.loop_closures++;
        engine->backend_busy = false;
        engine->pending_count = 0U;
        engine->pending_overflow = false;
        return false;
    }

    // 在独立 Back Map 上按优化后的全部关键帧位姿清空重绘
    map_reset(&engine->back_map);
    for (uint16_t i = 0; i < n_kf; ++i) {
        insert_scan_into_map(&engine->back_map, engine->ws.opt_poses[i],
                             &engine->ws.keyframes[i].scan, (uint32_t)(i + 1U),
                             engine->ws.back_rays,
                             NULL, NULL, NULL, NULL);
    }

    if (engine->mode != SLAM_MODE_MAPPING) {
        engine->backend_busy = false;
        engine->pending_count = 0U;
        engine->pending_overflow = false;
        return false;
    }

    engine->pending_loop_edge = loop_edge;
    engine->has_pending_loop_edge = true;
    engine->backend_kf_snapshot = n_kf;
    engine->last_loop_kf = curr_idx;
    engine->stats.loop_closures++;
    engine->stats.map_regenerations++;
    engine->backend_ready_to_commit = true;
    return true;
}

bool Slam_CommitBackend(SlamEngine *engine)
{
    if (!engine || !engine->backend_ready_to_commit) return false;

    // 1. 原子交换 Front Map 与 Back Map 的栅格缓冲指针
    Cell *tmp_cells = engine->front_map.cells;
    engine->front_map.cells = engine->back_map.cells;
    engine->back_map.cells = tmp_cells;
    if (engine->ws.on_map_swap) engine->ws.on_map_swap();

    // 2. 提交回环边并按相对增量 loop_delta 同步更新 map_T_odom、后续关键帧与当前位姿，
    //    绝不用旧关键帧 odom_pose 覆写 map_T_odom（避免丢失后台耗时期间的前台纠偏导致位姿倒带跳变）。
    if (engine->has_pending_loop_edge && engine->edge_count < engine->ws.max_edges) {
        engine->ws.edges[engine->edge_count++] = engine->pending_loop_edge;
    }
    engine->has_pending_loop_edge = false;

    uint16_t n_opt = engine->backend_kf_snapshot;
    Pose loop_delta = {0.0f, 0.0f, 0.0f};
    uint32_t last_opt_frame = 0U;
    if (n_opt > 0U && n_opt <= engine->kf_count) {
        const Pose old_last_pose = engine->ws.keyframes[n_opt - 1U].pose;
        const Pose new_last_pose = engine->ws.opt_poses[n_opt - 1U];
        last_opt_frame = engine->ws.keyframes[n_opt - 1U].frame_id;
        loop_delta = Slam_ComputeMapToOdom(new_last_pose, old_last_pose);
    }

    for (uint16_t i = 0; i < n_opt && i < engine->kf_count; ++i) {
        engine->ws.keyframes[i].pose = engine->ws.opt_poses[i];
    }
    if (n_opt > 0U && n_opt <= engine->kf_count) {
        engine->map_to_odom = Slam_PoseCompose(loop_delta, engine->map_to_odom);
        engine->last_pose = Slam_PoseCompose(loop_delta, engine->last_pose);
        // 若后台运行期间前台新增了关键帧，直接左乘 loop_delta 保留其前台扫描匹配精度
        for (uint16_t i = n_opt; i < engine->kf_count; ++i) {
            engine->ws.keyframes[i].pose =
                Slam_PoseCompose(loop_delta, engine->ws.keyframes[i].pose);
        }
        engine->last_kf_pose = engine->ws.keyframes[engine->kf_count - 1U].pose;
    }

    // 3. 补画后台优化期间新到达的增量扫描帧（基于前台精修位姿左乘 loop_delta）
    for (uint16_t i = 0; i < engine->pending_count; ++i) {
        const SlamScan *ps = &engine->ws.pending_scans[i];
        Pose p;
        if (i < SLAM_ENGINE_PENDING_META_CAP) {
            if (engine->pending_frames[i] <= last_opt_frame) {
                continue;
            }
            p = Slam_PoseCompose(loop_delta, engine->pending_poses[i]);
        } else {
            p = Slam_ApplyMapToOdom(engine->map_to_odom, ps->odom_pose);
        }
        insert_scan_into_map(&engine->front_map, p, ps, engine->stats.scans_processed,
                             engine->ws.front_rays,
                             NULL, NULL, NULL, NULL);
    }
    // 若极端情况下 pending_scans 溢出，用后台期间新增的关键帧兜底补画，避免新探索区域缺失
    if (engine->pending_overflow && n_opt > 0U && n_opt < engine->kf_count) {
        for (uint16_t i = n_opt; i < engine->kf_count; ++i) {
            insert_scan_into_map(&engine->front_map, engine->ws.keyframes[i].pose,
                                 &engine->ws.keyframes[i].scan, engine->stats.scans_processed,
                                 engine->ws.front_rays,
                                 NULL, NULL, NULL, NULL);
        }
    }

    // 4. 按重绘后的 Front Map 重建似然查找表
    SlamMatcherGrid_BuildFromMap(&engine->front_grid, &engine->front_map, 0.0f);

    engine->pending_count = 0U;
    engine->pending_overflow = false;
    engine->backend_busy = false;
    engine->backend_ready_to_commit = false;
    return true;
}
