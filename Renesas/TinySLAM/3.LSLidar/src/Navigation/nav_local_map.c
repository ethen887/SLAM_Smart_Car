/**
 * @file nav_local_map.c
 * @brief 滚动局部动态代价地图实现（射线清除 + 连击确认 + 时间衰减 + 预计算膨胀核）。
 */
#include "nav_local_map.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum {
    RECENT_HIT_TIMEOUT_MS = 250,
    STATIC_CLEAR_CONFIRMATIONS = 3,
    STATIC_CLEAR_INTERVAL_MS = 80,
    STATIC_CLEAR_TIMEOUT_MS = 3000
};

void NavLocalMap_DefaultConfig(NavLocalMapConfig *cfg)
{
    if (!cfg) return;
    cfg->resolution = 0.04f;
    cfg->min_range_m = 0.14f;
    cfg->max_range_m = 2.30f;
    cfg->inscribed_radius_m = NAV_BODY_RADIUS_M;
    cfg->inflation_radius_m = NAV_BODY_RADIUS_M + NAV_OBSTACLE_MARGIN_M;
    cfg->cost_scaling_factor = 10.0f;
    cfg->hit_increment = 90U;
    cfg->clear_decrement = 55U;
    cfg->confirm_threshold = 120U;
    cfg->decay_ms = 2000U;
    cfg->recenter_cells = 6;
}

static int local_cell(float world, float global_origin, float resolution, int window_origin)
{
    return (int)floorf((world - global_origin) / resolution) - window_origin;
}

static bool world_to_local(const NavLocalMap *lm, float x, float y, int *out_lx, int *out_ly)
{
    if (!lm || !lm->initialized || !lm->has_origin || !isfinite(x) || !isfinite(y)) {
        return false;
    }
    const int lx = local_cell(x, lm->global_origin_x, lm->cfg.resolution, lm->origin_gx);
    const int ly = local_cell(y, lm->global_origin_y, lm->cfg.resolution, lm->origin_gy);
    if (lx < 0 || lx >= NAV_LOCAL_MAP_SIZE || ly < 0 || ly >= NAV_LOCAL_MAP_SIZE) {
        return false;
    }
    *out_lx = lx;
    *out_ly = ly;
    return true;
}

static void build_kernel(NavLocalMap *lm)
{
    const float res = lm->cfg.resolution;
    int r = (int)ceilf(lm->cfg.inflation_radius_m / res);
    if (r < 0) r = 0;
    if (r > NAV_LOCAL_MAP_MAX_KERNEL_R) r = NAV_LOCAL_MAP_MAX_KERNEL_R;
    lm->kernel_r = r;

    const int side = 2 * r + 1;
    for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
            const int kidx = (dy + r) * side + (dx + r);
            if (dx == 0 && dy == 0) {
                lm->kernel[kidx] = NAV_COST_LETHAL;
                continue;
            }
            const float dist = hypotf((float)dx, (float)dy) * res;
            if (dist > lm->cfg.inflation_radius_m) {
                lm->kernel[kidx] = NAV_COST_FREE;
            } else if (dist <= lm->cfg.inscribed_radius_m) {
                lm->kernel[kidx] = NAV_COST_INSCRIBED;
            } else {
                const float c = (float)(NAV_COST_INSCRIBED - 1) *
                                expf(-lm->cfg.cost_scaling_factor *
                                     (dist - lm->cfg.inscribed_radius_m));
                lm->kernel[kidx] = (c >= 1.0f) ? (uint8_t)c : NAV_COST_FREE;
            }
        }
    }
}

static void stamp_kernel(uint8_t *grid, int cx, int cy, const NavLocalMap *lm, bool preserve_unknown)
{
    const int r = lm->kernel_r;
    const int side = 2 * r + 1;
    int y0 = cy - r;
    int y1 = cy + r;
    int x0 = cx - r;
    int x1 = cx + r;
    if (y0 < 0) y0 = 0;
    if (y1 >= NAV_LOCAL_MAP_SIZE) y1 = NAV_LOCAL_MAP_SIZE - 1;
    if (x0 < 0) x0 = 0;
    if (x1 >= NAV_LOCAL_MAP_SIZE) x1 = NAV_LOCAL_MAP_SIZE - 1;

    for (int ly = y0; ly <= y1; ++ly) {
        const int ky = ly - cy + r;
        const int row_base = ly * NAV_LOCAL_MAP_SIZE;
        const int krow_base = ky * side;
        for (int lx = x0; lx <= x1; ++lx) {
            const uint8_t kc = lm->kernel[krow_base + (lx - cx + r)];
            if (kc == NAV_COST_FREE) continue;
            uint8_t *dst = &grid[row_base + lx];
            if (preserve_unknown && *dst == NAV_COST_UNKNOWN) continue;
            if (kc > *dst) *dst = kc;
        }
    }
}

static void shift_dynamic_window(NavLocalMap *lm, int dx, int dy)
{
    if (dx == 0 && dy == 0) return;
    if (abs(dx) >= NAV_LOCAL_MAP_SIZE || abs(dy) >= NAV_LOCAL_MAP_SIZE) {
        NavLocalMap_ClearDynamic(lm);
        return;
    }

    const int y_start = (dy >= 0) ? 0 : (NAV_LOCAL_MAP_SIZE - 1);
    const int y_end = (dy >= 0) ? NAV_LOCAL_MAP_SIZE : -1;
    const int y_step = (dy >= 0) ? 1 : -1;
    const int x_start = (dx >= 0) ? 0 : (NAV_LOCAL_MAP_SIZE - 1);
    const int x_end = (dx >= 0) ? NAV_LOCAL_MAP_SIZE : -1;
    const int x_step = (dx >= 0) ? 1 : -1;

    for (int ny = y_start; ny != y_end; ny += y_step) {
        const int oy = ny + dy;
        const int nbase = ny * NAV_LOCAL_MAP_SIZE;
        if (oy < 0 || oy >= NAV_LOCAL_MAP_SIZE) {
            memset(&lm->hit_conf[nbase], 0, NAV_LOCAL_MAP_SIZE);
            memset(&lm->clear_count[nbase], 0, NAV_LOCAL_MAP_SIZE);
            continue;
        }
        const int obase = oy * NAV_LOCAL_MAP_SIZE;
        for (int nx = x_start; nx != x_end; nx += x_step) {
            const int ox = nx + dx;
            if (ox >= 0 && ox < NAV_LOCAL_MAP_SIZE) {
                lm->hit_conf[nbase + nx] = lm->hit_conf[obase + ox];
                lm->last_hit_ms[nbase + nx] = lm->last_hit_ms[obase + ox];
                lm->clear_count[nbase + nx] = lm->clear_count[obase + ox];
                lm->last_clear_ms[nbase + nx] = lm->last_clear_ms[obase + ox];
            } else {
                lm->hit_conf[nbase + nx] = 0U;
                lm->clear_count[nbase + nx] = 0U;
            }
        }
    }
    lm->dyn_dirty = true;
}

bool NavLocalMap_Init(NavLocalMap *lm, float global_origin_x, float global_origin_y,
                      const NavLocalMapConfig *cfg)
{
    if (!lm || !isfinite(global_origin_x) || !isfinite(global_origin_y)) return false;

    NavLocalMapConfig local_cfg;
    if (cfg) {
        local_cfg = *cfg;
    } else {
        NavLocalMap_DefaultConfig(&local_cfg);
    }

    if (!isfinite(local_cfg.resolution) || local_cfg.resolution <= 0.0f ||
        !isfinite(local_cfg.min_range_m) || local_cfg.min_range_m < 0.0f ||
        !isfinite(local_cfg.max_range_m) || local_cfg.max_range_m <= local_cfg.min_range_m ||
        !isfinite(local_cfg.inscribed_radius_m) || local_cfg.inscribed_radius_m < 0.0f ||
        !isfinite(local_cfg.inflation_radius_m) ||
        local_cfg.inflation_radius_m < local_cfg.inscribed_radius_m ||
        !isfinite(local_cfg.cost_scaling_factor) || local_cfg.cost_scaling_factor < 0.0f ||
        local_cfg.recenter_cells < 1) {
        return false;
    }

    memset(lm, 0, sizeof(*lm));
    lm->cfg = local_cfg;
    lm->global_origin_x = global_origin_x;
    lm->global_origin_y = global_origin_y;
    lm->initialized = true;
    build_kernel(lm);
    return true;
}

void NavLocalMap_Reset(NavLocalMap *lm)
{
    if (!lm || !lm->initialized) return;
    lm->origin_gx = 0;
    lm->origin_gy = 0;
    lm->has_origin = false;
    lm->last_rebuild_ms = 0U;
    NavLocalMap_ClearDynamic(lm);
    lm->static_dirty = false;
    memset(lm->static_cost, 0, sizeof(lm->static_cost));
}

void NavLocalMap_ClearDynamic(NavLocalMap *lm)
{
    if (!lm || !lm->initialized) return;
    lm->has_lidar_update = false;
    memset(lm->hit_conf, 0, sizeof(lm->hit_conf));
    memset(lm->last_hit_ms, 0, sizeof(lm->last_hit_ms));
    memset(lm->clear_count, 0, sizeof(lm->clear_count));
    memset(lm->last_clear_ms, 0, sizeof(lm->last_clear_ms));
    memset(lm->dyn_cost, 0, sizeof(lm->dyn_cost));
    lm->dyn_dirty = false;
    lm->static_dirty = lm->has_origin;
}

bool NavLocalMap_IsStaticCleared(const NavLocalMap *lm, int gx, int gy)
{
    if (!lm || !lm->initialized || !lm->has_origin) return false;
    const int lx = gx - lm->origin_gx, ly = gy - lm->origin_gy;
    return lx >= 0 && lx < NAV_LOCAL_MAP_SIZE && ly >= 0 && ly < NAV_LOCAL_MAP_SIZE &&
           lm->clear_count[ly * NAV_LOCAL_MAP_SIZE + lx] >= STATIC_CLEAR_CONFIRMATIONS;
}

static void rebuild_static_cost(NavLocalMap *lm)
{
    lm->static_dirty = false;
    memset(lm->static_cost, NAV_COST_FREE, sizeof(lm->static_cost));
    const NavLocalStaticQueryFn query = lm->static_query;
    void *const ctx = lm->static_ctx;
    if (!query) return;

    /* 1. 标出局部窗口内越界格（保持 UNKNOWN，不被膨胀覆盖）。 */
    for (int ly = 0; ly < NAV_LOCAL_MAP_SIZE; ++ly) {
        const int gy = lm->origin_gy + ly;
        const int base = ly * NAV_LOCAL_MAP_SIZE;
        for (int lx = 0; lx < NAV_LOCAL_MAP_SIZE; ++lx) {
            if (query(lm->origin_gx + lx, gy, ctx) == NAV_LOCAL_STATIC_OUTSIDE) {
                lm->static_cost[base + lx] = NAV_COST_UNKNOWN;
            }
        }
    }

    /* 2. 扫描范围扩展 kernel_r 格，避免窗外紧贴边界的静态墙丢失膨胀阴影。 */
    const int pad = lm->kernel_r;
    for (int ly = -pad; ly < NAV_LOCAL_MAP_SIZE + pad; ++ly) {
        const int gy = lm->origin_gy + ly;
        for (int lx = -pad; lx < NAV_LOCAL_MAP_SIZE + pad; ++lx) {
            const int gx = lm->origin_gx + lx;
            if (query(gx, gy, ctx) == NAV_LOCAL_STATIC_OCCUPIED &&
                !NavLocalMap_IsStaticCleared(lm, gx, gy)) {
                stamp_kernel(lm->static_cost, lx, ly, lm, true);
            }
        }
    }
}

void NavLocalMap_SyncStatic(NavLocalMap *lm, Pose pose,
                            NavLocalStaticQueryFn query, void *ctx, bool force_full)
{
    if (!lm || !lm->initialized || !isfinite(pose.x) || !isfinite(pose.y)) return;

    const int robot_gx = (int)floorf((pose.x - lm->global_origin_x) / lm->cfg.resolution);
    const int robot_gy = (int)floorf((pose.y - lm->global_origin_y) / lm->cfg.resolution);
    const int target_gx = robot_gx - (NAV_LOCAL_MAP_SIZE / 2);
    const int target_gy = robot_gy - (NAV_LOCAL_MAP_SIZE / 2);
    const bool recenter = !lm->has_origin ||
                          abs(target_gx - lm->origin_gx) >= lm->cfg.recenter_cells ||
                          abs(target_gy - lm->origin_gy) >= lm->cfg.recenter_cells;
    if (!recenter && !force_full) return;

    if (lm->has_origin && recenter) {
        shift_dynamic_window(lm, target_gx - lm->origin_gx, target_gy - lm->origin_gy);
    }
    if (recenter) {
        lm->origin_gx = target_gx;
        lm->origin_gy = target_gy;
    }
    lm->has_origin = true;
    lm->dyn_dirty = true;
    lm->static_query = query;
    lm->static_ctx = ctx;
    rebuild_static_cost(lm);
}

static void observe_static_clear(NavLocalMap *lm, int lx, int ly, int idx, uint16_t now_ms)
{
    uint8_t *count = &lm->clear_count[idx];
    if (!lm->static_query || (*count == 0U && lm->static_cost[idx] < NAV_COST_INSCRIBED) ||
        lm->static_query(lm->origin_gx + lx, lm->origin_gy + ly, lm->static_ctx) !=
            NAV_LOCAL_STATIC_OCCUPIED) return;

    const uint16_t age = (uint16_t)(now_ms - lm->last_clear_ms[idx]);
    if (*count > 0U && age < STATIC_CLEAR_INTERVAL_MS) return;
    if (age >= STATIC_CLEAR_TIMEOUT_MS) {
        if (*count >= STATIC_CLEAR_CONFIRMATIONS) lm->static_dirty = true;
        *count = 0U;
    }
    lm->last_clear_ms[idx] = now_ms;
    if (*count < STATIC_CLEAR_CONFIRMATIONS && ++*count == STATIC_CLEAR_CONFIRMATIONS) {
        lm->static_dirty = true;
        lm->clearance_revision++;
    }
}

static void raytrace_clear(NavLocalMap *lm, int x0, int y0, int x1, int y1, uint16_t now_ms)
{
    int dx = abs(x1 - x0);
    int sx = (x0 < x1) ? 1 : -1;
    int dy = -abs(y1 - y0);
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;
    const uint8_t dec = lm->cfg.clear_decrement;

    for (int steps = 0; steps <= 2 * NAV_LOCAL_MAP_SIZE; ++steps) {
        if (x0 >= 0 && x0 < NAV_LOCAL_MAP_SIZE && y0 >= 0 && y0 < NAV_LOCAL_MAP_SIZE) {
            const int idx = y0 * NAV_LOCAL_MAP_SIZE + x0;
            observe_static_clear(lm, x0, y0, idx, now_ms);
            if (lm->hit_conf[idx] > 0U &&
                (uint16_t)(now_ms - lm->last_hit_ms[idx]) >= RECENT_HIT_TIMEOUT_MS) {
                const uint8_t old_conf = lm->hit_conf[idx];
                lm->hit_conf[idx] = (old_conf > dec) ? (uint8_t)(old_conf - dec) : 0U;
                if (old_conf >= lm->cfg.confirm_threshold && lm->hit_conf[idx] < lm->cfg.confirm_threshold) {
                    lm->clearance_revision++;
                }
                lm->dyn_dirty = true;
            }
        }
        if (x0 == x1 && y0 == y1) break;
        const int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

void NavLocalMap_UpdateRays(NavLocalMap *lm, Pose pose, const Ray *rays, int count, uint32_t now_ms)
{
    if (!lm || !lm->initialized || !lm->has_origin || !rays || count <= 0) return;
    if (!isfinite(pose.x) || !isfinite(pose.y) || !isfinite(pose.theta)) return;

    const float res = lm->cfg.resolution;
    const uint16_t ts16 = (uint16_t)now_ms;

    for (int i = 0; i < count; ++i) {
        const float dist = rays[i].distance;
        const float ang = rays[i].angle;
        if (!isfinite(dist) || !isfinite(ang) || dist < lm->cfg.min_range_m) continue;
        lm->has_lidar_update = true;
        lm->last_lidar_update_ms = now_ms;

        const float world_a = pose.theta + ang;
        const float ca = cosf(world_a);
        const float sa = sinf(world_a);

        float clear_dist = dist - 0.06f;
        if (clear_dist > lm->cfg.max_range_m) clear_dist = lm->cfg.max_range_m;
        if (clear_dist > lm->cfg.min_range_m) {
            const int sx = local_cell(pose.x + lm->cfg.min_range_m * ca,
                                      lm->global_origin_x, res, lm->origin_gx);
            const int sy = local_cell(pose.y + lm->cfg.min_range_m * sa,
                                      lm->global_origin_y, res, lm->origin_gy);
            const int ex = local_cell(pose.x + clear_dist * ca, lm->global_origin_x, res, lm->origin_gx);
            const int ey = local_cell(pose.y + clear_dist * sa, lm->global_origin_y, res, lm->origin_gy);
            raytrace_clear(lm, sx, sy, ex, ey, ts16);
        }

        if (rays[i].hit != 0 && dist <= lm->cfg.max_range_m) {
            int hx, hy;
            if (world_to_local(lm, pose.x + dist * ca, pose.y + dist * sa, &hx, &hy)) {
                const int idx = hy * NAV_LOCAL_MAP_SIZE + hx;
                if (lm->clear_count[idx] >= STATIC_CLEAR_CONFIRMATIONS) lm->static_dirty = true;
                lm->clear_count[idx] = 0U;
                const unsigned sum = (unsigned)lm->hit_conf[idx] + (unsigned)lm->cfg.hit_increment;
                lm->hit_conf[idx] = (sum > 255U) ? 255U : (uint8_t)sum;
                lm->last_hit_ms[idx] = ts16;
                lm->dyn_dirty = true;
            }
        }
    }
}

static bool is_adjacent_to_static_lethal(const NavLocalMap *lm, int lx, int ly)
{
    /* 2 格（8 cm）内的命中视为静态墙体本身的定位抖动，不再重复膨胀，避免墙面被动态层假性加厚。 */
    for (int dy = -2; dy <= 2; ++dy) {
        const int ny = ly + dy;
        if (ny < 0 || ny >= NAV_LOCAL_MAP_SIZE) continue;
        const int row = ny * NAV_LOCAL_MAP_SIZE;
        for (int dx = -2; dx <= 2; ++dx) {
            const int nx = lx + dx;
            if (nx < 0 || nx >= NAV_LOCAL_MAP_SIZE) continue;
            if (lm->static_cost[row + nx] == NAV_COST_LETHAL) return true;
        }
    }
    return false;
}

static inline bool dyn_bit_get(const uint8_t *bits, int idx)
{
    return (bits[idx >> 3] & (uint8_t)(1U << (idx & 7))) != 0U;
}

static inline void dyn_bit_set(uint8_t *bits, int idx)
{
    bits[idx >> 3] |= (uint8_t)(1U << (idx & 7));
}

static int count_dyn_support_neighbors(const NavLocalMap *lm, const uint8_t *active_bits,
                                       int lx, int ly, int *first_nx, int *first_ny)
{
    int count = 0;
    for (int dy = -1; dy <= 1; ++dy) {
        const int ny = ly + dy;
        if (ny < 0 || ny >= NAV_LOCAL_MAP_SIZE) continue;
        const int row = ny * NAV_LOCAL_MAP_SIZE;
        for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) continue;
            const int nx = lx + dx;
            if (nx < 0 || nx >= NAV_LOCAL_MAP_SIZE) continue;
            const int nidx = row + nx;
            if (!dyn_bit_get(active_bits, nidx) && lm->static_cost[nidx] != NAV_COST_LETHAL) continue;
            if (count == 0 && first_nx && first_ny) {
                *first_nx = nx;
                *first_ny = ny;
            }
            if (++count >= 2) return count;
        }
    }
    return count;
}

/** @brief 过滤 4~8 cm 孤立雷达飞点/碎点：仅对 8-连通格数 >= 3（含贴靠静态墙的连续凸起）的真实动态障碍膨胀。 */
static bool dyn_cell_supported(const NavLocalMap *lm, const uint8_t *active_bits, int lx, int ly)
{
    int nx = 0, ny = 0;
    const int deg = count_dyn_support_neighbors(lm, active_bits, lx, ly, &nx, &ny);
    if (deg >= 2) return true;
    return deg == 1 && count_dyn_support_neighbors(lm, active_bits, nx, ny, NULL, NULL) >= 2;
}

void NavLocalMap_RebuildDynamic(NavLocalMap *lm, uint32_t now_ms)
{
    if (!lm || !lm->initialized || !lm->has_origin) return;
    if (!lm->dyn_dirty && !lm->static_dirty && (uint32_t)(now_ms - lm->last_rebuild_ms) < 100U) return;

    memset(lm->dyn_cost, NAV_COST_FREE, sizeof(lm->dyn_cost));
    const uint16_t ts16 = (uint16_t)now_ms;

    for (int idx = 0; idx < NAV_LOCAL_MAP_CELLS; ++idx) {
        if (lm->clear_count[idx] > 0U &&
            (uint16_t)(ts16 - lm->last_clear_ms[idx]) >= STATIC_CLEAR_TIMEOUT_MS) {
            if (lm->clear_count[idx] >= STATIC_CLEAR_CONFIRMATIONS) lm->static_dirty = true;
            lm->clear_count[idx] = 0U;
        }
    }
    if (lm->static_dirty) rebuild_static_cost(lm);

    /* 第一遍：筛选未过期、非贴墙单帧抖动的候选动态命中格写入 2 KB 位图（置于对象内避免占用任务栈）。 */
    uint8_t *const active_bits = lm->active_bits;
    memset(active_bits, 0, sizeof(lm->active_bits));
    for (int ly = 0; ly < NAV_LOCAL_MAP_SIZE; ++ly) {
        const int base = ly * NAV_LOCAL_MAP_SIZE;
        for (int lx = 0; lx < NAV_LOCAL_MAP_SIZE; ++lx) {
            const int idx = base + lx;
            const uint8_t conf = lm->hit_conf[idx];
            if (conf == 0U) continue;
            const uint16_t age = (uint16_t)(ts16 - lm->last_hit_ms[idx]);
            if (age >= lm->cfg.decay_ms) {
                lm->hit_conf[idx] = 0U;
                continue;
            }
            const bool confirmed = conf >= lm->cfg.confirm_threshold;
            const bool recent_open = age < RECENT_HIT_TIMEOUT_MS;
            if ((confirmed || recent_open) && lm->static_cost[idx] < NAV_COST_LETHAL &&
                !is_adjacent_to_static_lethal(lm, lx, ly)) {
                dyn_bit_set(active_bits, idx);
            }
        }
    }

    /* 第二遍：剔除 1~2 格（4~8 cm）孤立飞点和小杂点，仅对有效尺寸障碍执行膨胀。 */
    for (int ly = 0; ly < NAV_LOCAL_MAP_SIZE; ++ly) {
        const int base = ly * NAV_LOCAL_MAP_SIZE;
        for (int lx = 0; lx < NAV_LOCAL_MAP_SIZE; ++lx) {
            const int idx = base + lx;
            if (!dyn_bit_get(active_bits, idx)) continue;
            if (dyn_cell_supported(lm, active_bits, lx, ly)) {
                stamp_kernel(lm->dyn_cost, lx, ly, lm, false);
            }
        }
    }

    lm->dyn_dirty = false;
    lm->last_rebuild_ms = now_ms;
}

uint8_t NavLocalMap_GetDynamicCost(const NavLocalMap *lm, float x, float y)
{
    int lx = 0, ly = 0;
    if (!world_to_local(lm, x, y, &lx, &ly)) return NAV_COST_FREE;
    return lm->dyn_cost[ly * NAV_LOCAL_MAP_SIZE + lx];
}

bool NavLocalMap_HasConfirmedObstacle(const NavLocalMap *lm, float x, float y)
{
    int lx, ly;
    if (!world_to_local(lm, x, y, &lx, &ly)) return false;
    const int idx = ly * NAV_LOCAL_MAP_SIZE + lx;
    if (lm->static_cost[idx] == NAV_COST_UNKNOWN) return false;
    if (lm->static_cost[idx] >= NAV_COST_INSCRIBED) return true;
    if (lm->dyn_cost[idx] < NAV_COST_INSCRIBED) return false;

    const int radius = lm->kernel_r;
    const int side = 2 * radius + 1;
    for (int dy = -radius; dy <= radius; ++dy) {
        const int y_cell = ly + dy;
        if (y_cell < 0 || y_cell >= NAV_LOCAL_MAP_SIZE) continue;
        for (int dx = -radius; dx <= radius; ++dx) {
            const int x_cell = lx + dx;
            if (x_cell < 0 || x_cell >= NAV_LOCAL_MAP_SIZE) continue;
            if (lm->kernel[(dy + radius) * side + dx + radius] >= NAV_COST_INSCRIBED &&
                lm->hit_conf[y_cell * NAV_LOCAL_MAP_SIZE + x_cell] >= lm->cfg.confirm_threshold) return true;
        }
    }
    return false;
}

uint8_t NavLocalMap_GetFusedCost(const NavLocalMap *lm, float x, float y, bool *in_window)
{
    int lx = 0, ly = 0;
    if (!world_to_local(lm, x, y, &lx, &ly)) {
        if (in_window) *in_window = false;
        return NAV_COST_FREE;
    }
    if (in_window) *in_window = true;
    const int idx = ly * NAV_LOCAL_MAP_SIZE + lx;
    const uint8_t s = lm->static_cost[idx];
    if (s == NAV_COST_UNKNOWN) return NAV_COST_UNKNOWN;
    const uint8_t d = lm->dyn_cost[idx];
    return (d > s) ? d : s;
}

void NavLocalMap_OverlayOnCostmap(const NavLocalMap *lm, uint8_t *costs,
                                  int width, int height, float resolution,
                                  float origin_x, float origin_y)
{
    if (!lm || !lm->initialized || !lm->has_origin || !costs ||
        width <= 0 || height <= 0 || !isfinite(resolution) || resolution <= 0.0f) {
        return;
    }

    const bool exact_grid = (fabsf(resolution - lm->cfg.resolution) < 1e-6f) &&
                            (fabsf(origin_x - lm->global_origin_x) < 1e-5f) &&
                            (fabsf(origin_y - lm->global_origin_y) < 1e-5f);
    const float local_res = lm->cfg.resolution;

    for (int ly = 0; ly < NAV_LOCAL_MAP_SIZE; ++ly) {
        const int lbase = ly * NAV_LOCAL_MAP_SIZE;
        for (int lx = 0; lx < NAV_LOCAL_MAP_SIZE; ++lx) {
            const uint8_t dc = lm->dyn_cost[lbase + lx];
            if (dc == NAV_COST_FREE) continue;

            int gx = 0, gy = 0;
            if (exact_grid) {
                gx = lm->origin_gx + lx;
                gy = lm->origin_gy + ly;
            } else {
                const float wx = lm->global_origin_x + ((float)(lm->origin_gx + lx) + 0.5f) * local_res;
                const float wy = lm->global_origin_y + ((float)(lm->origin_gy + ly) + 0.5f) * local_res;
                gx = (int)floorf((wx - origin_x) / resolution);
                gy = (int)floorf((wy - origin_y) / resolution);
            }
            if (gx < 0 || gx >= width || gy < 0 || gy >= height) continue;

            const int gidx = gy * width + gx;
            const uint8_t gc = costs[gidx];
            if ((gc != NAV_COST_UNKNOWN && dc > gc) ||
                (gc == NAV_COST_UNKNOWN && dc >= NAV_COST_INSCRIBED)) {
                costs[gidx] = dc;
            }
        }
    }
}
