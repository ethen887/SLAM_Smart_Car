/**
 * @file map_core.c
 * @brief 二维概率栅格地图（Log-Odds）更新、闭运算与墙面分类实现。
 */
#include "map_core.h"
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

int map_init(Map *map, const MapConfig *cfg, Cell *cells, uint8_t *marks, int capacity)
{
    if (!map || !cfg || !cells || !marks || cfg->width <= 0 || cfg->height <= 0 ||
        cfg->width > 10000 || cfg->height > 10000 || capacity < cfg->width * cfg->height ||
        !isfinite(cfg->resolution) || cfg->resolution <= 0.0f ||
        !isfinite(cfg->origin_x) || !isfinite(cfg->origin_y) ||
        !isfinite(cfg->free_delta) || !isfinite(cfg->occupied_delta) ||
        !isfinite(cfg->min_log) || !isfinite(cfg->max_log) || cfg->min_log > cfg->max_log) {
        return -1;
    }
    map->c = *cfg;
    map->cells = cells;
    map->marks = marks;
    map_reset(map);
    return 0;
}

void map_reset(Map *map)
{
    if (!map || !map->cells || !map->marks) return;
    size_t count = (size_t)map->c.width * (size_t)map->c.height;
    memset(map->cells, 0, count * sizeof(Cell));
    memset(map->marks, 0, count);
}

bool map_cell_is_small_obstacle(const Map *map, int x, int y, float occupied_threshold, int max_span_cells)
{
    /* 工作区只需装下小斑点。超过工作区或跨度时即可保留，车载 4 cm 栅格只需容纳 4 格。 */
    struct { int x, y; } pending[16] = {{x, y}};
    if (max_span_cells < 1 || x < 0 || y < 0 || x >= map->c.width || y >= map->c.height) return false;
    const Cell *start = &map->cells[y * map->c.width + x];
    if (!start->observed || !(start->log_odds >= occupied_threshold)) return false;

    int min_x = x, max_x = x, min_y = y, max_y = y;
    unsigned tail = 1U;
    for (unsigned head = 0U; head < tail; ++head) {
        for (int ny = pending[head].y - 1; ny <= pending[head].y + 1; ++ny) {
            if (ny < 0 || ny >= map->c.height) continue;
            for (int nx = pending[head].x - 1; nx <= pending[head].x + 1; ++nx) {
                if (nx < 0 || nx >= map->c.width) continue;
                const Cell *cell = &map->cells[ny * map->c.width + nx];
                if (!cell->observed || !(cell->log_odds >= occupied_threshold)) continue;
                unsigned i = 0U;
                while (i < tail && (pending[i].x != nx || pending[i].y != ny)) ++i;
                if (i < tail) continue;

                if (nx < min_x) min_x = nx;
                if (nx > max_x) max_x = nx;
                if (ny < min_y) min_y = ny;
                if (ny > max_y) max_y = ny;
                if (max_x - min_x >= max_span_cells || max_y - min_y >= max_span_cells ||
                    tail == sizeof(pending) / sizeof(pending[0])) return false;
                pending[tail].x = nx;
                pending[tail++].y = ny;
            }
        }
    }
    return true;
}

/**
 * @brief 使用 Liang-Barsky 算法将连续栅格坐标中的射线裁剪到地图边界内。
 * @return 1 表示线段与地图相交；0 表示完全在地图外。
 */
static int clip_segment(float *x0, float *y0, float *x1, float *y1, float w, float h)
{
    float dx = *x1 - *x0, dy = *y1 - *y0, t0 = 0.0f, t1 = 1.0f;
    float p[4] = {-dx, dx, -dy, dy};
    float q[4] = {*x0, w - 0.0001f - *x0, *y0, h - 0.0001f - *y0};
    for (int i = 0; i < 4; i++) {
        if (fabsf(p[i]) < 1e-12f) {
            if (q[i] < 0.0f) return 0;
        } else {
            float t = q[i] / p[i];
            if (p[i] < 0.0f) {
                if (t > t1) return 0;
                if (t > t0) t0 = t;
            } else {
                if (t < t0) return 0;
                if (t < t1) t1 = t;
            }
        }
    }
    float x = *x0, y = *y0;
    *x0 = x + t0 * dx;
    *y0 = y + t0 * dy;
    *x1 = x + t1 * dx;
    *y1 = y + t1 * dy;
    return 1;
}

int map_update(Map *map, Pose pose, const Ray *rays, int count, uint32_t frame)
{
    if (!map || !map->cells || !map->marks || count < 0 || (!rays && count) ||
        !isfinite(pose.x) || !isfinite(pose.y) || !isfinite(pose.theta)) {
        return -1;
    }
    MapConfig cfg = map->c;
    memset(map->marks, 0, (size_t)cfg.width * (size_t)cfg.height);
    int min_x = cfg.width, min_y = cfg.height, max_x = -1, max_y = -1;

    for (int i = 0; i < count; i++) {
        Ray ray = rays[i];
        if (!isfinite(ray.angle) || !isfinite(ray.distance) || ray.distance <= 0.0f) continue;
        float angle = pose.theta + ray.angle;
        float x0 = (pose.x - cfg.origin_x) / cfg.resolution;
        float y0 = (pose.y - cfg.origin_y) / cfg.resolution;
        float x1 = (pose.x + ray.distance * cosf(angle) - cfg.origin_x) / cfg.resolution;
        float y1 = (pose.y + ray.distance * sinf(angle) - cfg.origin_y) / cfg.resolution;
        int hit = ray.hit && x1 >= 0.0f && x1 <= (float)cfg.width &&
                  y1 >= 0.0f && y1 <= (float)cfg.height;
        if (!clip_segment(&x0, &y0, &x1, &y1, (float)cfg.width, (float)cfg.height)) continue;

        // 钳制裁剪后的端点，防止浮点微负值越界
        x0 = fmaxf(0.0f, fminf(x0, (float)cfg.width - 0.0001f));
        y0 = fmaxf(0.0f, fminf(y0, (float)cfg.height - 0.0001f));
        x1 = fmaxf(0.0f, fminf(x1, (float)cfg.width - 0.0001f));
        y1 = fmaxf(0.0f, fminf(y1, (float)cfg.height - 0.0001f));

        int x = (int)floorf(x0), y = (int)floorf(y0);
        int ex = (int)floorf(x1), ey = (int)floorf(y1);
        if (x < min_x) min_x = x;
        if (ex < min_x) min_x = ex;
        if (x > max_x) max_x = x;
        if (ex > max_x) max_x = ex;
        if (y < min_y) min_y = y;
        if (ey < min_y) min_y = ey;
        if (y > max_y) max_y = y;
        if (ey > max_y) max_y = ey;

        // Bresenham 光线遍历，同格命中优先覆盖空闲
        int dx = abs(ex - x), sx = x < ex ? 1 : -1;
        int dy = -abs(ey - y), sy = y < ey ? 1 : -1, err = dx + dy;
        for (;;) {
            int index = y * cfg.width + x;
            uint8_t evidence = (x == ex && y == ey && hit) ? 2U : 1U;
            if (map->marks[index] < evidence) map->marks[index] = evidence;
            if (x == ex && y == ey) break;
            int twice_error = 2 * err;
            if (twice_error >= dy) { err += dy; x += sx; }
            if (twice_error <= dx) { err += dx; y += sy; }
        }
    }

    // 仅遍历射线包围盒写回 Log-Odds
    for (int y = min_y; y <= max_y; y++) {
        for (int x = min_x; x <= max_x; x++) {
            int i = y * cfg.width + x;
            if (!map->marks[i]) continue;
            Cell *cell = &map->cells[i];
            cell->log_odds += (map->marks[i] == 2U) ? cfg.occupied_delta : cfg.free_delta;
            if (cell->log_odds < cfg.min_log) cell->log_odds = cfg.min_log;
            if (cell->log_odds > cfg.max_log) cell->log_odds = cfg.max_log;
            cell->last_frame = frame;
            __atomic_thread_fence(__ATOMIC_RELEASE);
            cell->observed = 1U;
        }
    }
    return 0;
}

void map_nav_update_default_config(MapNavUpdateConfig *out)
{
    if (!out) return;
    *out = (MapNavUpdateConfig){
        .min_range_m = 0.14f,
        .max_range_m = 4.50f,
        .clear_margin_m = 0.06f,
        .free_delta = -0.70f,
        .hit_delta = 0.95f,
        .first_hit_log_odds = -0.25f,
        .min_log = -2.0f,
        .max_log = 3.0f,
        .occupied_threshold = 1.5f
    };
}

int map_update_nav(Map *map, Pose pose, const Ray *rays, int count, uint32_t frame,
                   const MapNavUpdateConfig *cfg,
                   uint32_t *out_occupied_added, uint32_t *out_occupied_cleared)
{
    if (out_occupied_added) *out_occupied_added = 0U;
    if (out_occupied_cleared) *out_occupied_cleared = 0U;
    if (!map || !map->cells || !map->marks || count < 0 || (!rays && count) ||
        !isfinite(pose.x) || !isfinite(pose.y) || !isfinite(pose.theta)) {
        return -1;
    }

    MapNavUpdateConfig nav_cfg;
    if (cfg) {
        nav_cfg = *cfg;
    } else {
        map_nav_update_default_config(&nav_cfg);
    }
    if (!isfinite(nav_cfg.min_range_m) || nav_cfg.min_range_m < 0.0f ||
        !isfinite(nav_cfg.max_range_m) || nav_cfg.max_range_m <= nav_cfg.min_range_m ||
        !isfinite(nav_cfg.clear_margin_m) || nav_cfg.clear_margin_m < 0.0f ||
        !isfinite(nav_cfg.free_delta) || nav_cfg.free_delta >= 0.0f ||
        !isfinite(nav_cfg.hit_delta) || nav_cfg.hit_delta <= 0.0f ||
        !isfinite(nav_cfg.first_hit_log_odds) ||
        !isfinite(nav_cfg.min_log) || !isfinite(nav_cfg.max_log) || nav_cfg.min_log > nav_cfg.max_log ||
        !isfinite(nav_cfg.occupied_threshold)) {
        return -1;
    }

    const MapConfig mcfg = map->c;
    const float inv_res = 1.0f / mcfg.resolution;
    memset(map->marks, 0, (size_t)mcfg.width * (size_t)mcfg.height);
    int min_x = mcfg.width, min_y = mcfg.height, max_x = -1, max_y = -1;

    for (int i = 0; i < count; ++i) {
        const Ray ray = rays[i];
        if (!isfinite(ray.angle) || !isfinite(ray.distance) || ray.distance < nav_cfg.min_range_m) continue;

        const float angle = pose.theta + ray.angle;
        const float ca = cosf(angle);
        const float sa = sinf(angle);

        /* 1. 射线清除：命中点前预留 clear_margin_m，避免斜射擦坏真实墙面边角。 */
        float clear_dist = ray.hit ? (ray.distance - nav_cfg.clear_margin_m) : ray.distance;
        if (clear_dist > nav_cfg.max_range_m) clear_dist = nav_cfg.max_range_m;
        if (clear_dist > nav_cfg.min_range_m) {
            float x0 = (pose.x + nav_cfg.min_range_m * ca - mcfg.origin_x) * inv_res;
            float y0 = (pose.y + nav_cfg.min_range_m * sa - mcfg.origin_y) * inv_res;
            float x1 = (pose.x + clear_dist * ca - mcfg.origin_x) * inv_res;
            float y1 = (pose.y + clear_dist * sa - mcfg.origin_y) * inv_res;
            if (clip_segment(&x0, &y0, &x1, &y1, (float)mcfg.width, (float)mcfg.height)) {
                x0 = fmaxf(0.0f, fminf(x0, (float)mcfg.width - 0.0001f));
                y0 = fmaxf(0.0f, fminf(y0, (float)mcfg.height - 0.0001f));
                x1 = fmaxf(0.0f, fminf(x1, (float)mcfg.width - 0.0001f));
                y1 = fmaxf(0.0f, fminf(y1, (float)mcfg.height - 0.0001f));

                int x = (int)floorf(x0), y = (int)floorf(y0);
                int ex = (int)floorf(x1), ey = (int)floorf(y1);
                if (x < min_x) min_x = x;
                if (ex < min_x) min_x = ex;
                if (x > max_x) max_x = x;
                if (ex > max_x) max_x = ex;
                if (y < min_y) min_y = y;
                if (ey < min_y) min_y = ey;
                if (y > max_y) max_y = y;
                if (ey > max_y) max_y = ey;

                /* Amanatides-Woo 浮点精确 DDA 射线遍历：保留起终点亚栅格偏移，避免浅角射线提前跳行遗漏清障。 */
                const float rdx = x1 - x0;
                const float rdy = y1 - y0;
                const int sx = (ex > x) ? 1 : ((ex < x) ? -1 : 0);
                const int sy = (ey > y) ? 1 : ((ey < y) ? -1 : 0);
                const float t_delta_x = (sx != 0 && fabsf(rdx) > 1e-6f) ? fabsf(1.0f / rdx) : INFINITY;
                const float t_delta_y = (sy != 0 && fabsf(rdy) > 1e-6f) ? fabsf(1.0f / rdy) : INFINITY;
                const float next_bx = (sx > 0) ? (float)(x + 1) : (float)x;
                const float next_by = (sy > 0) ? (float)(y + 1) : (float)y;
                float t_max_x = (sx != 0 && fabsf(rdx) > 1e-6f) ? fabsf((next_bx - x0) / rdx) : INFINITY;
                float t_max_y = (sy != 0 && fabsf(rdy) > 1e-6f) ? fabsf((next_by - y0) / rdy) : INFINITY;
                for (;;) {
                    const int index = y * mcfg.width + x;
                    if (map->marks[index] < 1U) map->marks[index] = 1U;
                    const bool can_x = (x != ex);
                    const bool can_y = (y != ey);
                    if (!can_x && !can_y) break;
                    if (can_x && (!can_y || t_max_x < t_max_y)) {
                        x += sx;
                        t_max_x += t_delta_x;
                    } else {
                        y += sy;
                        t_max_y += t_delta_y;
                    }
                }
            }
        }

        /* 2. 障碍命中：同帧内命中优先覆盖空闲。 */
        if (ray.hit != 0 && ray.distance <= nav_cfg.max_range_m) {
            const float hx_f = (pose.x + ray.distance * ca - mcfg.origin_x) * inv_res;
            const float hy_f = (pose.y + ray.distance * sa - mcfg.origin_y) * inv_res;
            if (hx_f >= 0.0f && hx_f < (float)mcfg.width && hy_f >= 0.0f && hy_f < (float)mcfg.height) {
                const int hx = (int)floorf(hx_f);
                const int hy = (int)floorf(hy_f);
                if (hx < min_x) min_x = hx;
                if (hx > max_x) max_x = hx;
                if (hy < min_y) min_y = hy;
                if (hy > max_y) max_y = hy;
                map->marks[hy * mcfg.width + hx] = 2U;
            }
        }
    }

    uint32_t added = 0U, cleared = 0U;
    for (int y = min_y; y <= max_y; ++y) {
        for (int x = min_x; x <= max_x; ++x) {
            const int i = y * mcfg.width + x;
            const uint8_t mark = map->marks[i];
            if (!mark) continue;

            Cell *cell = &map->cells[i];
            const bool was_occ = cell->observed && isfinite(cell->log_odds) &&
                                 cell->log_odds >= nav_cfg.occupied_threshold;
            if (mark == 2U) {
                if (!cell->observed || !isfinite(cell->log_odds) || cell->log_odds < nav_cfg.first_hit_log_odds) {
                    cell->log_odds = nav_cfg.first_hit_log_odds;
                } else {
                    const float prev = cell->log_odds;
                    const float cap = fmaxf(prev, nav_cfg.max_log);
                    cell->log_odds = fminf(cap, prev + nav_cfg.hit_delta);
                }
            } else {
                if (!cell->observed || !isfinite(cell->log_odds)) {
                    cell->log_odds = nav_cfg.free_delta;
                } else {
                    if (cell->log_odds > nav_cfg.max_log) cell->log_odds = nav_cfg.max_log;
                    cell->log_odds += nav_cfg.free_delta;
                }
                if (cell->log_odds < nav_cfg.min_log) cell->log_odds = nav_cfg.min_log;
            }
            cell->last_frame = frame;
            __atomic_thread_fence(__ATOMIC_RELEASE);
            cell->observed = 1U;

            const bool now_occ = cell->log_odds >= nav_cfg.occupied_threshold;
            if (!was_occ && now_occ) ++added;
            else if (was_occ && !now_occ) ++cleared;
        }
    }

    if (out_occupied_added) *out_occupied_added = added;
    if (out_occupied_cleared) *out_occupied_cleared = cleared;
    return 0;
}

int map_copy(const Map *map, Cell *out, int count)
{
    if (!map || !map->cells || !out || count < map->c.width * map->c.height) return -1;
    memcpy(out, map->cells, (size_t)map->c.width * (size_t)map->c.height * sizeof(Cell));
    return 0;
}

int map_close_obstacles(const Map *map, uint8_t *out, uint8_t *scratch, int capacity)
{
    if (!map) return -1;
    return map_close_cells(map->cells, map->c.width, map->c.height, out, scratch, capacity);
}

int map_close_cells(const Cell *cells, int w, int h, uint8_t *out, uint8_t *scratch, int capacity)
{
    if (!cells || !out || !scratch || out == scratch || w <= 0 || h <= 0 ||
        w > 10000 || h > 10000 || capacity < w * h) {
        return -1;
    }
    // 先单遍顺序提取片外 SDRAM 二值占据掩码到片内 SRAM，避免后续形态学多次跨总线读取
    const int total = w * h;
    for (int i = 0; i < total; ++i) {
        out[i] = (cells[i].observed && cells[i].log_odds > 0.0f) ? 1U : 0U;
    }
    // 2x2 膨胀（out -> scratch）
    for (int y = 0; y < h; ++y) {
        const uint8_t *cur = &out[y * w];
        const uint8_t *prev = (y > 0) ? &out[(y - 1) * w] : NULL;
        uint8_t *dst = &scratch[y * w];
        dst[0] = (uint8_t)(cur[0] | (prev ? prev[0] : 0U));
        for (int x = 1; x < w; ++x) {
            uint8_t value = (uint8_t)(cur[x] | cur[x - 1]);
            if (prev) value = (uint8_t)(value | prev[x] | prev[x - 1]);
            dst[x] = value ? 1U : 0U;
        }
    }
    // 2x2 腐蚀（scratch -> out，边界外忽略，保留边缘）
    for (int y = 0; y < h; ++y) {
        const uint8_t *cur = &scratch[y * w];
        const uint8_t *next = (y + 1 < h) ? &scratch[(y + 1) * w] : NULL;
        uint8_t *dst = &out[y * w];
        for (int x = 0; x + 1 < w; ++x) {
            uint8_t value = (uint8_t)(cur[x] & cur[x + 1]);
            if (next) value = (uint8_t)(value & next[x] & next[x + 1]);
            dst[x] = value;
        }
        uint8_t edge = cur[w - 1];
        if (next) edge &= next[w - 1];
        dst[w - 1] = edge;
    }
    return 0;
}

int map_classify_walls(uint8_t *mask, int w, int h, float resolution,
                       uint8_t *visited, uint32_t *queue, int capacity)
{
    if (!mask || !visited || !queue || w <= 0 || h <= 0 || w > 10000 || h > 10000 ||
        capacity < w * h || !isfinite(resolution) || resolution <= 0.0f) {
        return -1;
    }
    memset(visited, 0, (size_t)w * (size_t)h);
    for (int start = 0; start < w * h; ++start) {
        if (!mask[start] || visited[start]) continue;
        int head = 0, count = 0;
        queue[count++] = (uint32_t)start;
        visited[start] = 1;
        float sx = 0.0f, sy = 0.0f, sxx = 0.0f, syy = 0.0f, sxy = 0.0f;
        while (head < count) {
            int i = (int)queue[head++], x = i % w, y = i / w;
            float fx = (float)x, fy = (float)y;
            sx += fx; sy += fy; sxx += fx * fx; syy += fy * fy; sxy += fx * fy;
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    int xx = x + dx, yy = y + dy;
                    if (xx < 0 || xx >= w || yy < 0 || yy >= h) continue;
                    int j = yy * w + xx;
                    if (mask[j] && !visited[j]) {
                        visited[j] = 1;
                        queue[count++] = (uint32_t)j;
                    }
                }
            }
        }
        if (count < 5) continue;
        float n = (float)count, mx = sx / n, my = sy / n;
        float xx = sxx / n - mx * mx, yy = syy / n - my * my, xy = sxy / n - mx * my;
        float disc = sqrtf((xx - yy) * (xx - yy) + 4.0f * xy * xy);
        float major = (xx + yy + disc) * 0.5f, minor = (xx + yy - disc) * 0.5f;
        float angle = 0.5f * atan2f(2.0f * xy, xx - yy), c = cosf(angle), s = sinf(angle);
        float lo = 1e30f, hi = -1e30f;
        for (int k = 0; k < count; ++k) {
            int i = (int)queue[k];
            float projection = (float)(i % w) * c + (float)(i / w) * s;
            if (projection < lo) lo = projection;
            if (projection > hi) hi = projection;
        }
        if ((hi - lo + 1.0f) * resolution >= 1.2f && major >= 9.0f * fmaxf(minor, 0.25f)) {
            for (int k = 0; k < count; ++k) mask[queue[k]] = 2;
        }
    }
    return 0;
}
