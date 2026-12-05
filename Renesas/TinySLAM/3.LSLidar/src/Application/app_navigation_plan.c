/** @file app_navigation_plan.c
 *  @brief 为 NavFn 准备车载工作区，整合滚动局部动态障碍层并校验车体足迹。
 */
#include "app_navigation_plan.h"
#include "app_buildmap.h"
#include "nav_path_smoother.h"
#include <math.h>
#include <string.h>

NavVelocityProfile g_nav_profile;
NavVelocityProfileConfig g_nav_vel_config;
NavLocalMap g_nav_local_map;
NavLocalMapConfig g_nav_local_map_cfg;
bool g_nav_dynamic_avoid_enabled = true;
static NavPathPoint smooth_orig[NAV_PATH_MAX_POINTS];

static void ensure_vel_config(void)
{
    if (g_nav_vel_config.max_linear_vel_mps <= 0.0f) {
        NavVelocityProfile_DefaultConfig(&g_nav_vel_config);
    }
}

static void ensure_local_map_ready(void)
{
    if (g_nav_local_map_cfg.resolution <= 0.0f) {
        NavLocalMap_DefaultConfig(&g_nav_local_map_cfg);
    }
    const float res = (g_build_map.c.resolution > 0.0f) ? g_build_map.c.resolution : BUILD_MAP_RESOLUTION;
    const float ox = (g_build_map.c.width > 0) ? g_build_map.c.origin_x : BUILD_MAP_ORIGIN_X;
    const float oy = (g_build_map.c.height > 0) ? g_build_map.c.origin_y : BUILD_MAP_ORIGIN_Y;
    g_nav_local_map_cfg.resolution = res;
    if (!g_nav_local_map.initialized) {
        NavLocalMap_Init(&g_nav_local_map, ox, oy, &g_nav_local_map_cfg);
    }
}

#define OCCUPIED_LOG_ODDS 1.5f /**< 与原有底盘障碍检查一致。 */
#define NAVFN_QUEUE_SIZE 10000U /**< 与参考 NavFn 的 PRIORITYBUFSIZE 一致。 */

/** @brief 三个优先级队列各占 40 KB，仅由 CPU 访问。 */
#if defined(__arm__)
__attribute__((section(".dtcm_noinit")))
#endif
static uint32_t queues[3][NAVFN_QUEUE_SIZE];

static bool is_static_cleared(int gx, int gy, void *ctx)
{
    return NavLocalMap_IsStaticCleared(ctx, gx, gy);
}

static NavFootprint check_static_footprint(float x, float y, bool include_local, bool known_only)
{
    const Map *map = &g_build_map;
    float gx = (x - map->c.origin_x) / map->c.resolution;
    float gy = (y - map->c.origin_y) / map->c.resolution;
    if (!map->cells || !isfinite(gx) || !isfinite(gy) || gx < 0 || gy < 0 ||
        gx >= map->c.width || gy >= map->c.height) return NAV_FOOTPRINT_OUTSIDE;

    int cx = (int)gx, cy = (int)gy;
    const Cell *center = &map->cells[cy * map->c.width + cx];
    if (known_only && (!center->observed || !isfinite(center->log_odds))) return NAV_FOOTPRINT_BLOCKED;
    const float radius_cells = NAV_BODY_RADIUS_M / map->c.resolution;
    const float radius_sq = radius_cells * radius_cells;
    int r = (int)ceilf(radius_cells);
    if (cx - r < 0 || cy - r < 0 || cx + r >= map->c.width || cy + r >= map->c.height)
        return NAV_FOOTPRINT_OUTSIDE;
    for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
            if (dx * dx + dy * dy > radius_sq) continue;
            const int ix = cx + dx, iy = cy + dy;
            const Cell *cell = &map->cells[iy * map->c.width + ix];
            if (cell->observed && cell->log_odds >= OCCUPIED_LOG_ODDS &&
                (!include_local || !NavLocalMap_IsStaticCleared(&g_nav_local_map, ix, iy))) {
                return NAV_FOOTPRINT_BLOCKED;
            }
        }
    }
    return NAV_FOOTPRINT_CLEAR;
}

static NavLocalStaticState query_static_cell(int gx, int gy, void *ctx)
{
    (void)ctx;
    const Map *map = &g_build_map;
    if (!map->cells || gx < 0 || gy < 0 || gx >= map->c.width || gy >= map->c.height) {
        return NAV_LOCAL_STATIC_OUTSIDE;
    }
    const Cell *cell = &map->cells[gy * map->c.width + gx];
    if (cell->observed && cell->log_odds >= OCCUPIED_LOG_ODDS) {
        return NAV_LOCAL_STATIC_OCCUPIED;
    }
    return NAV_LOCAL_STATIC_FREE;
}

void App_NavigationPlan_ResetLocalMap(void)
{
    g_nav_local_map.initialized = false;
    ensure_local_map_ready();
    NavLocalMap_Reset(&g_nav_local_map);
}

void App_NavigationPlan_ClearLocalDynamic(void)
{
    ensure_local_map_ready();
    NavLocalMap_ClearDynamic(&g_nav_local_map);
}

void App_NavigationPlan_SyncLocalMap(Pose pose, uint32_t now_ms, bool force_static)
{
    ensure_local_map_ready();
    NavLocalMap_SyncStatic(&g_nav_local_map, pose, query_static_cell, NULL, force_static);
    NavLocalMap_RebuildDynamic(&g_nav_local_map, now_ms);
}

void App_NavigationPlan_OnLidarRays(Pose pose, const Ray *rays, int count, uint32_t now_ms)
{
    ensure_local_map_ready();
    NavLocalMap_SyncStatic(&g_nav_local_map, pose, query_static_cell, NULL, false);
    NavLocalMap_UpdateRays(&g_nav_local_map, pose, rays, count, now_ms);
}

uint8_t App_NavigationPlan_QueryFusedCost(float x, float y)
{
    if (g_nav_dynamic_avoid_enabled) {
        bool in_window = false;
        const uint8_t cost = NavLocalMap_GetFusedCost(&g_nav_local_map, x, y, &in_window);
        if (in_window) return cost;
    }
    const NavFootprint fp = check_static_footprint(x, y, g_nav_dynamic_avoid_enabled, false);
    if (fp == NAV_FOOTPRINT_OUTSIDE) return NAV_COST_UNKNOWN;
    if (fp == NAV_FOOTPRINT_BLOCKED) return NAV_COST_INSCRIBED;
    return NAV_COST_FREE;
}

uint8_t App_NavigationPlan_QueryDynamicCost(float x, float y)
{
    if (!g_nav_dynamic_avoid_enabled || !g_nav_local_map.initialized) return NAV_COST_FREE;
    return NavLocalMap_GetDynamicCost(&g_nav_local_map, x, y);
}

static NavFootprint check_footprint(float x, float y, bool include_local, bool known_only)
{
    const NavFootprint fp = check_static_footprint(x, y, include_local, known_only);
    if (fp != NAV_FOOTPRINT_CLEAR) return fp;
    if (include_local &&
        NavLocalMap_GetDynamicCost(&g_nav_local_map, x, y) >= NAV_COST_INSCRIBED) {
        return NAV_FOOTPRINT_BLOCKED;
    }
    return NAV_FOOTPRINT_CLEAR;
}

NavFootprint App_NavigationPlan_CheckFootprint(float x, float y)
{
    return check_footprint(x, y, g_nav_dynamic_avoid_enabled, false);
}

static NavFootprint check_segment(float x, float y, float to_x, float to_y, bool include_local, bool known_only)
{
    NavFootprint check = check_footprint(x, y, include_local, known_only);
    if (check != NAV_FOOTPRINT_CLEAR) return check;
    check = check_footprint(to_x, to_y, include_local, known_only);
    if (check != NAV_FOOTPRINT_CLEAR) return check;
    float dx = to_x - x, dy = to_y - y;
    unsigned samples = (unsigned)ceilf(hypotf(dx, dy) / (BUILD_MAP_RESOLUTION * 0.5f));
    for (unsigned i = 1; i < samples; ++i) {
        float t = (float)i / (float)samples;
        check = check_footprint(x + t * dx, y + t * dy, include_local, known_only);
        if (check != NAV_FOOTPRINT_CLEAR) return check;
    }
    return NAV_FOOTPRINT_CLEAR;
}

NavFootprint App_NavigationPlan_CheckSegment(float x, float y, float to_x, float to_y)
{
    return check_segment(x, y, to_x, to_y, g_nav_dynamic_avoid_enabled, false);
}

NavFootprint App_NavigationPlan_CheckKnownSegment(float x, float y, float to_x, float to_y)
{
    bool from_local, to_local;
    NavLocalMap_GetFusedCost(&g_nav_local_map, x, y, &from_local);
    NavLocalMap_GetFusedCost(&g_nav_local_map, to_x, to_y, &to_local);
    if (!from_local || !to_local) return NAV_FOOTPRINT_BLOCKED;
    return check_segment(x, y, to_x, to_y, true, true);
}

/** @brief 检查路径各段，包括精确起终点（支持静态单层或融合层模式）。 */
static NavFootprint path_clear_mode(const NavPath *path, bool include_local)
{
    NavFootprint check = check_footprint(path->points[0].x, path->points[0].y, include_local, false);
    for (int i = 1; i < path->count; ++i) {
        if (check != NAV_FOOTPRINT_CLEAR) break;
        const NavPathPoint *a = &path->points[i - 1], *b = &path->points[i];
        check = check_segment(a->x, a->y, b->x, b->y, include_local, false);
    }
    return check;
}

NavPlanResult App_NavigationPlan_CreateWithLocal(float x, float y, bool include_local, NavPath *path)
{
    if (!path) return NAV_PLAN_INVALID_INPUT;
    path->count = 0;
    include_local = include_local && g_nav_dynamic_avoid_enabled;

    static float line[BUILD_MAP_WIDTH], breakpoints[BUILD_MAP_WIDTH + 1];
    static int sites[BUILD_MAP_WIDTH];
    static uint8_t lut[1002]; /**< 全局代价地图的距离膨胀查表空间。 */
    const NavCostmapConfig costs = {
        .occupied_log_odds = OCCUPIED_LOG_ODDS,
        .inscribed_radius_m = NAV_BODY_RADIUS_M,
        .inflation_radius_m = NAV_BODY_RADIUS_M + NAV_OBSTACLE_MARGIN_M,
        .cost_scaling_factor = 10.0f,
        .limit_inflation_to_radius = true,
        .is_cleared = include_local ? is_static_cleared : NULL,
        .clear_ctx = &g_nav_local_map
    };
    const NavFnConfig config = {.allow_unknown = false};
    Pose start;
    if (!App_BuildMap_GetRobotPose(&start)) return NAV_PLAN_NO_POSE;

    BuildMapPlanBuffers buffers;
    App_BuildMap_BorrowPlanBuffers(&buffers);
    NavInflationWorkspace inflation_ws = {
        buffers.potential, BUILD_MAP_CELLS, line, sites, breakpoints,
        BUILD_MAP_WIDTH, lut, sizeof(lut)
    };
    NavFnWorkspace navfn_ws = {
        buffers.potential, buffers.pending, BUILD_MAP_CELLS,
        {queues[0], queues[1], queues[2]}, NAVFN_QUEUE_SIZE
    };

    NavCostmap costmap_view;
    if (!NavCostmap_Build(&g_build_map, &costs, buffers.costs, BUILD_MAP_CELLS,
                          &inflation_ws, &costmap_view)) {
        return NAV_PLAN_COSTMAP_ERROR;
    }
    if (include_local) {
        NavLocalMap_OverlayOnCostmap(&g_nav_local_map, buffers.costs,
                                     costmap_view.width, costmap_view.height,
                                     costmap_view.resolution,
                                     costmap_view.origin_x, costmap_view.origin_y);
    }

    NavPlanResult result = NavFn_Plan(&costmap_view, start, (Pose){x, y, 0.0f},
                                      &config, &navfn_ws, path);
    if (result != NAV_PLAN_OK) return result;

    NavPathSmootherConfig smooth_cfg;
    NavPathSmoother_DefaultConfig(&smooth_cfg);
    const bool smoothed = NavPathSmoother_Smooth(
        path, &costmap_view, &smooth_cfg, smooth_orig, NAV_PATH_MAX_POINTS);

    NavFootprint check = path_clear_mode(path, include_local);
    if (check != NAV_FOOTPRINT_CLEAR && smoothed && path->count > 0) {
        /* 若平滑后任何微段触发足迹碰障，回退到原始无碰撞 NavFn 折线。 */
        memcpy(path->points, smooth_orig, (size_t)path->count * sizeof(NavPathPoint));
        check = path_clear_mode(path, include_local);
    }
    if (check != NAV_FOOTPRINT_CLEAR) {
        path->count = 0;
        return check == NAV_FOOTPRINT_OUTSIDE ? NAV_PLAN_OUTSIDE_MAP : NAV_PLAN_ENDPOINT_BLOCKED;
    }
    if (path->count > 1) {
        NavPathPoint *last = &path->points[path->count - 1];
        const NavPathPoint *previous = last - 1;
        last->theta = atan2f(last->y - previous->y, last->x - previous->x);
    }

    ensure_vel_config();
    /* 障碍代价用于选路和校核足迹，已选路线按曲率生成速度，前方净空由在线跟踪检查。 */
    if (!NavVelocityProfile_Build(path, NULL, &g_nav_vel_config, &g_nav_profile)) {
        path->count = 0;
        return NAV_PLAN_INVALID_INPUT;
    }
    return NAV_PLAN_OK;
}

NavPlanResult App_NavigationPlan_Create(float x, float y, NavPath *path)
{
    return App_NavigationPlan_CreateWithLocal(x, y, false, path);
}
