/**
 * @file nav_tracker.c
 * @brief 速度自适应 RPP 路径跟踪、动态窗口平滑与圆弧防撞实现。
 */
#include "nav_tracker.h"
#include <math.h>
#include <stddef.h>

#define NAV_TERMINAL_APPROACH_M 0.25f

void NavTracker_DefaultConfig(NavTrackerConfig *cfg)
{
    if (!cfg) return;
    cfg->lookahead_time_s = 0.50f;
    cfg->min_lookahead_m = 0.16f;
    cfg->max_lookahead_m = 0.60f;
    cfg->max_linear_vel_mps = NAV_DEFAULT_CRUISE_LINEAR_MPS;
    cfg->min_passage_vel_mps = NAV_DEFAULT_PASSAGE_LINEAR_MPS;
    cfg->min_approach_vel_mps = 0.08f;
    cfg->max_angular_vel_rps = NAV_DEFAULT_ANGULAR_RPS;
    cfg->wheel_track_m = 0.15f;
    cfg->max_wheel_linear_mps = NAV_CHASSIS_MAX_LINEAR_MPS;
    cfg->max_accel_mps2 = NAV_DEFAULT_ACCEL_MPS2;
    cfg->max_decel_mps2 = NAV_DEFAULT_DECEL_MPS2;
    cfg->max_angular_accel_rps2 = 12.0f;
    cfg->max_lateral_accel_mps2 = NAV_DEFAULT_LATERAL_ACCEL_MPS2;
    cfg->rotate_enter_rad = 1.15f;
    cfg->rotate_exit_rad = 0.22f;
    cfg->rotate_angular_vel_rps = 1.60f;
    cfg->goal_tolerance_m = 0.08f;
    cfg->safety_margin_m = NAV_BRAKE_MARGIN_M;
    cfg->reaction_time_s = NAV_BRAKE_REACTION_S;
    cfg->braking_decel_mps2 = NAV_BRAKE_DECEL_MPS2;
    cfg->max_collision_check_m = NAV_BRAKE_LOOKAHEAD_M;
}

void NavTracker_Reset(NavTracker *tracker)
{
    if (!tracker) return;
    tracker->last_v = 0.0f;
    tracker->last_w = 0.0f;
    tracker->rotating_to_path = false;
}

static float clampf(float val, float lo, float hi)
{
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

/** @brief 从当前游标向后在局部窗口内寻找距离车体最近的路径点（单调前移）。 */
static unsigned find_nearest_index(const NavPath *path, const NavVelocityProfile *profile,
                                   Pose pose, unsigned start_idx)
{
    const unsigned n = (unsigned)path->count;
    if (start_idx >= n) return n - 1U;
    const float s0 = profile->s_m[start_idx];
    unsigned best_idx = start_idx;
    float best_d2 = 1e30f;

    for (unsigned i = start_idx; i < n; ++i) {
        if (i > start_idx && (profile->s_m[i] - s0) > 1.0f) break;
        const float dx = path->points[i].x - pose.x;
        const float dy = path->points[i].y - pose.y;
        const float d2 = dx * dx + dy * dy;
        if (d2 <= best_d2) {
            best_d2 = d2;
            best_idx = i;
        }
    }
    return best_idx;
}

bool NavTracker_AtGoal(const NavPath *path, const NavVelocityProfile *profile,
                       Pose pose, unsigned target, float tolerance_m)
{
    if (!path || !profile || path->count <= 0 || profile->count != path->count ||
        target >= (unsigned)path->count) {
        return false;
    }
    const unsigned last = (unsigned)path->count - 1U;
    const NavPathPoint *goal = &path->points[last];
    return profile->s_m[last] - profile->s_m[target] <= 0.15f &&
           hypotf(goal->x - pose.x, goal->y - pose.y) <= tolerance_m;
}

/** @brief 计算半径为 ld 的圆与前向路径段的精确交点，若全在圈内则取终点。 */
static void find_lookahead_point(const NavPath *path, Pose pose, unsigned start_idx,
                                 float ld, float *out_x, float *out_y)
{
    const unsigned n = (unsigned)path->count;
    const float ld2 = ld * ld;

    for (unsigned i = start_idx; i + 1U < n; ++i) {
        const float ax = path->points[i].x - pose.x;
        const float ay = path->points[i].y - pose.y;
        const float bx = path->points[i + 1U].x - pose.x;
        const float by = path->points[i + 1U].y - pose.y;
        const float da2 = ax * ax + ay * ay;
        const float db2 = bx * bx + by * by;
        if (db2 < ld2 && da2 < ld2) continue;

        const float dx = bx - ax;
        const float dy = by - ay;
        const float a = dx * dx + dy * dy;
        if (a < 1e-8f) continue;

        const float b = 2.0f * (ax * dx + ay * dy);
        const float c = da2 - ld2;
        float disc = b * b - 4.0f * a * c;
        if (disc >= 0.0f) {
            float sq = sqrtf(disc);
            float t1 = (-b - sq) / (2.0f * a);
            float t2 = (-b + sq) / (2.0f * a);
            float t = -1.0f;
            if (t2 >= 0.0f && t2 <= 1.0f) t = t2;
            else if (t1 >= 0.0f && t1 <= 1.0f) t = t1;
            if (t >= 0.0f) {
                *out_x = path->points[i].x + t * dx;
                *out_y = path->points[i].y + t * dy;
                return;
            }
        }
        if (db2 >= ld2) {
            *out_x = path->points[i + 1U].x;
            *out_y = path->points[i + 1U].y;
            return;
        }
    }

    *out_x = path->points[n - 1U].x;
    *out_y = path->points[n - 1U].y;
}

/** @brief 计算无超调的原地旋转角速度指令并受角加速度限幅。 */
static float compute_rotate_w(float angle_err, float last_w, float dt,
                              const NavTrackerConfig *cfg)
{
    const float sign = (angle_err >= 0.0f) ? 1.0f : -1.0f;
    const float rot_decel = fmaxf(1.5f, 0.5f * cfg->max_angular_accel_rps2);
    const float stop_cap = sqrtf(2.0f * rot_decel * fabsf(angle_err));
    float w_raw = sign * fminf(cfg->rotate_angular_vel_rps, fmaxf(0.35f, stop_cap));
    w_raw = clampf(w_raw, -cfg->max_angular_vel_rps, cfg->max_angular_vel_rps);
    const float dw = cfg->max_angular_accel_rps2 * dt;
    return clampf(w_raw, last_w - dw, last_w + dw);
}

/** @brief 对碰障子段做二分细化，返回段内无碰撞的可用距离。 */
static float segment_free_distance(float x0, float y0, float x1, float y1, float seg_len,
                                   NavTrackSegmentCheck check_segment, void *ctx,
                                   NavTrackClearance *out_clr)
{
    const NavTrackClearance clr = check_segment(x0, y0, x1, y1, ctx);
    if (clr == NAV_TRACK_CLEAR) return INFINITY;
    if (out_clr) *out_clr = clr;
    float lo = 0.0f, hi = 1.0f;
    for (unsigned b = 0U; b < 4U; ++b) {
        const float mid = 0.5f * (lo + hi);
        if (check_segment(x0, y0, x0 + mid * (x1 - x0), y0 + mid * (y1 - y0), ctx) == NAV_TRACK_CLEAR) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return lo * seg_len;
}

/** @brief 按 <= 0.10 m 步长检查一段折线，返回首次碰障前的累计可用距离。 */
static float polyline_step_free(float x0, float y0, float x1, float y1, float max_dist,
                                NavTrackSegmentCheck check_segment, void *ctx,
                                NavTrackClearance *out_clr, float *out_len)
{
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float full_len = hypotf(dx, dy);
    const float seg_len = fminf(full_len, max_dist);
    if (out_len) *out_len = seg_len;
    if (full_len < 1e-5f || seg_len < 1e-5f) return INFINITY;

    const float scale = seg_len / full_len;
    const float ex = x0 + dx * scale;
    const float ey = y0 + dy * scale;
    const int steps = (int)fmaxf(1.0f, ceilf(seg_len / 0.10f));
    const float sub_len = seg_len / (float)steps;
    float cx = x0, cy = y0;
    for (int s = 0; s < steps; ++s) {
        const float t = (float)(s + 1) / (float)steps;
        const float nx = x0 + (ex - x0) * t;
        const float ny = y0 + (ey - y0) * t;
        const float hit_d = segment_free_distance(cx, cy, nx, ny, sub_len, check_segment, ctx, out_clr);
        if (isfinite(hit_d)) return (float)s * sub_len + hit_d;
        cx = nx;
        cy = ny;
    }
    return INFINITY;
}

/** @brief 沿实际规划路径走廊检查前方 d_total 内的无碰撞距离，避免直道进弯时直线捅穿外墙误急刹。 */
static float path_free_distance(Pose pose, const NavPath *path, unsigned nearest, float d_total,
                                NavTrackSegmentCheck check_segment, void *ctx,
                                NavTrackClearance *out_clr)
{
    const NavTrackClearance here = check_segment(pose.x, pose.y, pose.x, pose.y, ctx);
    if (here != NAV_TRACK_CLEAR) {
        if (out_clr) *out_clr = here;
        return 0.0f;
    }

    const unsigned n = (unsigned)path->count;
    float traveled = 0.0f;
    float sx = path->points[nearest].x;
    float sy = path->points[nearest].y;
    unsigned seg_start = nearest;

    /* 若车体已略微越过 nearest 指向下一路点，则先投影到 [nearest, nearest+1]，避免回拉误判。 */
    if (nearest + 1U < n) {
        const float vx = path->points[nearest + 1U].x - sx;
        const float vy = path->points[nearest + 1U].y - sy;
        const float v2 = vx * vx + vy * vy;
        if (v2 > 1e-6f) {
            const float proj_t = ((pose.x - sx) * vx + (pose.y - sy) * vy) / v2;
            if (proj_t > 0.0f) {
                const float clamped_t = fminf(1.0f, proj_t);
                sx += clamped_t * vx;
                sy += clamped_t * vy;
            }
        }
    }

    float step_len = 0.0f;
    float hit_d = polyline_step_free(pose.x, pose.y, sx, sy, d_total, check_segment, ctx, out_clr, &step_len);
    if (isfinite(hit_d)) return hit_d;
    traveled += step_len;

    float cx = sx, cy = sy;
    for (unsigned i = seg_start; i + 1U < n && traveled < d_total; ++i) {
        const float nx = path->points[i + 1U].x;
        const float ny = path->points[i + 1U].y;
        hit_d = polyline_step_free(cx, cy, nx, ny, d_total - traveled, check_segment, ctx, out_clr, &step_len);
        if (isfinite(hit_d)) return traveled + hit_d;
        traveled += step_len;
        cx = nx;
        cy = ny;
    }
    return INFINITY;
}

/** @brief 仅在前瞻胡萝卜距离内的短圆弧上检查当前 (v, w) 轨迹是否会切弯或偏出擦墙。 */
static float short_arc_free_distance(Pose pose, float v, float w, float arc_limit,
                                     NavTrackSegmentCheck check_segment, void *ctx,
                                     NavTrackClearance *out_clr)
{
    if (arc_limit <= 0.02f) return INFINITY;
    const int arc_steps = (int)fmaxf(3.0f, ceilf(arc_limit / 0.10f));
    const float step_d = arc_limit / (float)arc_steps;
    const float step_yaw = v > 0.01f ? w * step_d / v : 0.0f;
    float cx = pose.x, cy = pose.y, cth = pose.theta;
    for (int s = 0; s < arc_steps; ++s) {
        const float mid_th = cth + 0.5f * step_yaw;
        const float nx = cx + step_d * cosf(mid_th);
        const float ny = cy + step_d * sinf(mid_th);
        const float hit_d = segment_free_distance(cx, cy, nx, ny, step_d, check_segment, ctx, out_clr);
        if (isfinite(hit_d)) return (float)s * step_d + hit_d;
        cx = nx;
        cy = ny;
        cth += step_yaw;
    }
    return INFINITY;
}

/** @brief 融合“沿实际路径制动距离检查”与“短距车身圆弧检查”，消除进弯和走廊纠偏误急刹并平滑预减速。 */
static NavTrackStatus regulate_arc_clearance(Pose pose, float previous_v, float measured_v,
                                             const NavPath *path, unsigned nearest,
                                             float dist_limit, float ld, float dt, float passage_floor,
                                             const NavTrackerConfig *cfg,
                                             NavTrackSegmentCheck check_segment, void *ctx,
                                             float *v, float *w)
{
    const float speed = fmaxf(fmaxf(*v, previous_v), measured_v);
    if (!check_segment || speed <= 0.01f) return NAV_TRACK_DRIVE;
    const float reaction_dist = cfg->safety_margin_m + cfg->reaction_time_s * speed;
    const float braking_factor = 2.0f * fminf(cfg->braking_decel_mps2, cfg->max_decel_mps2);
    const float stop_dist = speed * speed / braking_factor + reaction_dist;
    if (stop_dist > cfg->max_collision_check_m) return NAV_TRACK_BLOCKED;
    const float preview_dist = fminf(0.40f * speed, 0.30f);
    const float d_total = fminf(cfg->max_collision_check_m,
                                fmaxf(stop_dist, fminf(stop_dist + preview_dist, dist_limit)));
    if (d_total <= 0.02f) return NAV_TRACK_DRIVE;

    /* 1. 沿规划路径全制动距离+预减速区间检查真实前方障碍。 */
    NavTrackClearance path_clr = NAV_TRACK_CLEAR;
    const float path_free = path_free_distance(pose, path, nearest, d_total, check_segment, ctx, &path_clr);
    if (path_free <= stop_dist) {
        return path_clr == NAV_TRACK_HIT_BOUNDARY ? NAV_TRACK_OUTSIDE : NAV_TRACK_BLOCKED;
    }

    /* 2. 短距离车身瞬时圆弧检查（上限对齐前瞻距离 ld，防止切内弯或侧偏擦墙，绝不外推捅穿弯道外墙）。 */
    const float arc_limit = fminf(stop_dist, fmaxf(0.32f, ld + 0.12f));
    NavTrackClearance arc_clr = NAV_TRACK_CLEAR;
    const float arc_free = short_arc_free_distance(pose, *v, *w, arc_limit, check_segment, ctx, &arc_clr);
    if (arc_free <= arc_limit) {
        return arc_clr == NAV_TRACK_HIT_BOUNDARY ? NAV_TRACK_OUTSIDE : NAV_TRACK_BLOCKED;
    }

    /* 3. 路径预减速区（stop_dist < path_free <= d_total）：按减速斜坡平滑收速，不出现单拍骤降顿挫。 */
    if (isfinite(path_free)) {
        const float available_dist = fmaxf(0.0f, path_free - reaction_dist - preview_dist);
        const float target_v = fmaxf(sqrtf(braking_factor * available_dist),
                                     fminf(*v, passage_floor));
        const float smooth_floor = fmaxf(0.0f, *v - fmaxf(cfg->max_decel_mps2, cfg->braking_decel_mps2) * 1.5f * dt);
        const float desired_v = fmaxf(target_v, smooth_floor);
        if (*v > 0.01f && desired_v < *v) {
            *w *= desired_v / *v;
            *v = desired_v;
        }
    }
    return NAV_TRACK_DRIVE;
}

void NavTracker_Step(NavTracker *tracker, const NavPath *path,
                     const NavVelocityProfile *profile, Pose pose, float measured_v, float dt,
                     unsigned *io_target, NavTrackSegmentCheck check_segment,
                     void *check_ctx, const NavTrackerConfig *cfg,
                     NavTrackOutput *out)
{
    if (!out) return;
    out->status = NAV_TRACK_BLOCKED;
    out->v = 0.0f;
    out->w = 0.0f;
    out->profile_v = 0.0f;

    if (!tracker || !path || !profile || !io_target || path->count <= 0 ||
        profile->count != path->count || !isfinite(pose.x) || !isfinite(pose.y) ||
        !isfinite(pose.theta)) {
        return;
    }

    NavTrackerConfig local_cfg;
    if (cfg) {
        local_cfg = *cfg;
    } else {
        NavTracker_DefaultConfig(&local_cfg);
    }

    if (!isfinite(dt) || dt <= 0.0f) dt = 0.02f;
    dt = clampf(dt, 0.005f, 0.10f);

    const unsigned nearest = find_nearest_index(path, profile, pose, *io_target);
    *io_target = nearest;

    const unsigned n = (unsigned)path->count;
    const NavPathPoint *goal = &path->points[n - 1U];
    const float remaining_s = profile->s_m[n - 1U] - profile->s_m[nearest];
    const float goal_distance = hypotf(goal->x - pose.x, goal->y - pose.y);
    const bool near_goal = remaining_s <= NAV_TERMINAL_APPROACH_M &&
                           goal_distance <= NAV_TERMINAL_APPROACH_M;

    // 1. 路线末段只按目标位置判定到达。
    if (NavTracker_AtGoal(path, profile, pose, nearest, local_cfg.goal_tolerance_m)) {
        *io_target = n;
        NavTracker_Reset(tracker);
        out->status = NAV_TRACK_GOAL_REACHED;
        return;
    }

    // 2. 查询速度曲线（取当前点与前方 8 cm 预览点较小值）
    unsigned preview_idx = nearest;
    while (preview_idx + 1U < n && (profile->s_m[preview_idx] - profile->s_m[nearest]) < 0.08f) {
        ++preview_idx;
    }
    float v_prof = fminf(profile->v_limit[nearest], profile->v_limit[preview_idx]);
    v_prof = fmaxf(v_prof, local_cfg.min_approach_vel_mps);
    if (near_goal) {
        const float stop_distance = fmaxf(0.0f, goal_distance - local_cfg.goal_tolerance_m);
        const float approach_cap = sqrtf(2.0f * local_cfg.max_decel_mps2 * stop_distance);
        v_prof = fminf(v_prof, fmaxf(local_cfg.min_approach_vel_mps, approach_cap));
    }
    out->profile_v = v_prof;

    // 3. 速度与曲率双自适应前瞻点搜索（RPP：直道大前瞻防蛇行，急弯自动收紧防切内角擦墙）
    const float ref_v = fmaxf(fabsf(tracker->last_v), v_prof);
    const float path_kappa = fmaxf(profile->kappa[nearest], profile->kappa[preview_idx]);
    const float ld = clampf(ref_v * local_cfg.lookahead_time_s / (1.0f + 0.35f * path_kappa),
                            local_cfg.min_lookahead_m, local_cfg.max_lookahead_m);
    float lx = goal->x, ly = goal->y;
    find_lookahead_point(path, pose, nearest, ld, &lx, &ly);

    const float c = cosf(pose.theta);
    const float s = sinf(pose.theta);
    const float dx = lx - pose.x;
    const float dy = ly - pose.y;
    const float xr = c * dx + s * dy;
    const float yr = -s * dx + c * dy;
    const float alpha = atan2f(yr, xr);
    const float d2 = xr * xr + yr * yr;
    const float goal_forward = c * (goal->x - pose.x) + s * (goal->y - pose.y);
    const bool forward_approach = near_goal && xr > 0.0f && goal_forward > 0.0f &&
                                  (!check_segment || check_segment(pose.x, pose.y, goal->x, goal->y,
                                                                   check_ctx) == NAV_TRACK_CLEAR);

    // 4. 大偏差原地对准滞回控制；常规弯道不断行、连续差速过弯
    if (forward_approach) {
        tracker->rotating_to_path = false;
    } else if (!tracker->rotating_to_path) {
        if (fabsf(alpha) > local_cfg.rotate_enter_rad ||
            (tracker->last_v < 0.08f && fabsf(alpha) > 0.70f)) {
            tracker->rotating_to_path = true;
        }
    } else if (fabsf(alpha) <= local_cfg.rotate_exit_rad) {
        tracker->rotating_to_path = false;
    }

    float v_out = 0.0f;
    float w_out = 0.0f;
    float passage_floor = 0.0f;
    const float half_track = 0.5f * local_cfg.wheel_track_m;
    if (tracker->rotating_to_path) {
        v_out = fmaxf(0.0f, tracker->last_v - local_cfg.max_decel_mps2 * dt);
        w_out = compute_rotate_w(alpha, tracker->last_w, dt, &local_cfg);
    } else {
        const float kappa_pp = (d2 > 1e-4f) ? (2.0f * yr / d2) : 0.0f;
        const float ak = fabsf(kappa_pp);
        float target_cap = local_cfg.max_linear_vel_mps;
        if (ak > 1e-4f) {
            target_cap = fminf(target_cap, sqrtf(local_cfg.max_lateral_accel_mps2 / ak));
            target_cap = fminf(target_cap, local_cfg.max_angular_vel_rps / ak);
            target_cap = fminf(target_cap, local_cfg.max_wheel_linear_mps / (1.0f + half_track * ak));
        }
        float v_cmd = fminf(v_prof, target_cap);
        const float preferred_floor = remaining_s > NAV_TERMINAL_APPROACH_M
                                          ? local_cfg.min_passage_vel_mps : local_cfg.min_approach_vel_mps;
        passage_floor = fminf(preferred_floor, v_cmd);
        if (fabsf(alpha) > 0.35f) {
            v_cmd = fmaxf(passage_floor, v_cmd * fmaxf(0.50f, cosf(alpha)));
        }

        /* 曲率限速作为减速目标，线速度按加减速斜率逼近。 */
        const float v_min_step = tracker->last_v - local_cfg.max_decel_mps2 * dt;
        const float v_max_step = fmaxf(tracker->last_v + local_cfg.max_accel_mps2 * dt, passage_floor);
        v_out = clampf(v_cmd, v_min_step, v_max_step);

        float w_raw = clampf(v_out * kappa_pp,
                             -local_cfg.max_angular_vel_rps,
                             local_cfg.max_angular_vel_rps);
        const bool reducing_spin = (fabsf(w_raw) < fabsf(tracker->last_w)) ||
                                   (w_raw * tracker->last_w < 0.0f);
        const float dw_base = local_cfg.max_angular_accel_rps2 * dt;
        const float dw = reducing_spin ? (2.5f * dw_base) : dw_base;
        w_out = clampf(w_raw, tracker->last_w - dw, tracker->last_w + dw);
    }

    /* 用实际速度和外轮余量约束本周期角速度，再检查最终指令的停车圆弧。 */
    v_out = clampf(v_out, 0.0f, fminf(local_cfg.max_linear_vel_mps, local_cfg.max_wheel_linear_mps));
    float angular_cap = local_cfg.max_angular_vel_rps;
    const float lateral_speed = fmaxf(v_out, fabsf(measured_v));
    if (lateral_speed > 0.01f) {
        angular_cap = fminf(angular_cap, local_cfg.max_lateral_accel_mps2 / lateral_speed);
    }
    if (half_track > 1e-5f) {
        angular_cap = fminf(angular_cap, (local_cfg.max_wheel_linear_mps - v_out) / half_track);
    }
    w_out = clampf(w_out, -angular_cap, angular_cap);

    // 5. 沿规划路径制动检查 + 短距车身圆弧防撞检查
    const NavTrackStatus clr = regulate_arc_clearance(
        pose, tracker->last_v, measured_v, path, nearest, remaining_s + 0.02f, ld, dt, passage_floor, &local_cfg,
        check_segment, check_ctx, &v_out, &w_out);
    if (clr == NAV_TRACK_BLOCKED && !forward_approach &&
        tracker->last_v <= 0.02f && fabsf(measured_v) <= 0.04f &&
        fabsf(alpha) > local_cfg.rotate_exit_rad && check_segment &&
        check_segment(pose.x, pose.y, pose.x, pose.y, check_ctx) == NAV_TRACK_CLEAR) {
        /* 停稳后若前进圆弧受阻，先在安全足迹内转向路径，再重新检查前进。 */
        tracker->rotating_to_path = true;
        tracker->last_v = 0.0f;
        tracker->last_w = compute_rotate_w(alpha, tracker->last_w, dt, &local_cfg);
        out->status = NAV_TRACK_DRIVE;
        out->v = 0.0f;
        out->w = tracker->last_w;
        return;
    }
    if (clr != NAV_TRACK_DRIVE) {
        NavTracker_Reset(tracker);
        out->status = clr;
        out->v = 0.0f;
        out->w = 0.0f;
        return;
    }

    tracker->last_v = v_out;
    tracker->last_w = w_out;
    out->status = NAV_TRACK_DRIVE;
    out->v = v_out;
    out->w = w_out;
}
