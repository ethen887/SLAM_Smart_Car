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
    cfg->lookahead_time_s = 0.45f;
    cfg->min_lookahead_m = 0.16f;
    cfg->max_lookahead_m = 0.50f;
    cfg->max_linear_vel_mps = NAV_DEFAULT_CRUISE_LINEAR_MPS;
    cfg->min_passage_vel_mps = NAV_DEFAULT_PASSAGE_LINEAR_MPS;
    cfg->min_approach_vel_mps = 0.08f;
    cfg->max_angular_vel_rps = NAV_CHASSIS_MAX_ANGULAR_RPS;
    cfg->wheel_track_m = 0.15f;
    cfg->max_wheel_linear_mps = NAV_CHASSIS_MAX_LINEAR_MPS;
    cfg->max_accel_mps2 = NAV_DEFAULT_ACCEL_MPS2;
    cfg->max_decel_mps2 = NAV_DEFAULT_DECEL_MPS2;
    cfg->max_angular_accel_rps2 = 12.0f;
    cfg->max_lateral_accel_mps2 = NAV_DEFAULT_LATERAL_ACCEL_MPS2;
    cfg->rotate_enter_rad = 1.15f;
    cfg->rotate_exit_rad = 0.22f;
    cfg->rotate_angular_vel_rps = 3.50f;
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

/** @brief 沿已选路线确认前瞻范围内是否有障碍，最后一段只检查落在范围内的部分。 */
static bool route_obstructed(const NavPath *path, const NavVelocityProfile *profile, unsigned nearest,
                             float distance, NavTrackSegmentCheck check_segment, void *ctx)
{
    const float end_s = profile->s_m[nearest] + distance;
    for (unsigned i = nearest; i + 1U < (unsigned)path->count && profile->s_m[i] < end_s; ++i) {
        const NavPathPoint a = path->points[i], b = path->points[i + 1U];
        const float length = profile->s_m[i + 1U] - profile->s_m[i];
        const float remaining = end_s - profile->s_m[i];
        const float t = length > remaining ? remaining / length : 1.0f;
        if (check_segment(a.x, a.y, a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), ctx) != NAV_TRACK_CLEAR) {
            return true;
        }
    }
    return false;
}

/** @brief 停车包络内直接制动，包络外按实际路线与当前转向预减速。 */
static NavTrackStatus regulate_arc_clearance(Pose pose, float previous_v, float measured_v,
                                             const NavPath *path, const NavVelocityProfile *profile,
                                             unsigned nearest, float dist_limit, float passage_floor,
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

    const int arc_steps = (int)fmaxf(4.0f, ceilf(d_total / 0.10f));
    const float step_d = d_total / (float)arc_steps;
    const float step_yaw = *v > 0.01f ? *w * step_d / *v : 0.0f;
    float cx = pose.x, cy = pose.y, cth = pose.theta;

    for (int s = 0; s < arc_steps; ++s) {
        const float mid_th = cth + 0.5f * step_yaw;
        const float nx = cx + step_d * cosf(mid_th);
        const float ny = cy + step_d * sinf(mid_th);
        const NavTrackClearance clr = check_segment(cx, cy, nx, ny, ctx);
        if (clr != NAV_TRACK_CLEAR) {
            /* 细化最后一段，避免把整段长度计入已被障碍占用的距离。 */
            float lo = 0.0f, hi = 1.0f;
            for (unsigned i = 0U; i < 3U; ++i) {
                const float t = 0.5f * (lo + hi);
                if (check_segment(cx, cy, cx + t * (nx - cx), cy + t * (ny - cy), ctx) == NAV_TRACK_CLEAR) {
                    lo = t;
                } else {
                    hi = t;
                }
            }
            const float free_dist = ((float)s + lo) * step_d;
            if (free_dist <= stop_dist) {
                return clr == NAV_TRACK_HIT_BOUNDARY ? NAV_TRACK_OUTSIDE : NAV_TRACK_BLOCKED;
            }
            /* 长距离预减速由前方路线确认。等曲率外推仍保留短反应余量。 */
            const bool forward_blocked = route_obstructed(path, profile, nearest, d_total, check_segment, ctx);
            const float extra_dist = forward_blocked ? preview_dist : fminf(preview_dist, cfg->reaction_time_s * speed);
            const float available_dist = fmaxf(0.0f, free_dist - reaction_dist - extra_dist);
            /* 只有预减速区允许保留通行速度，其停车包络已经通过上方检查。 */
            const float desired_v = fmaxf(sqrtf(braking_factor * available_dist),
                                          fminf(*v, passage_floor));
            if (*v > 0.01f && desired_v < *v) {
                *w *= desired_v / *v;
                *v = desired_v;
            }
            return NAV_TRACK_DRIVE;
        }
        cx = nx;
        cy = ny;
        cth += step_yaw;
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

    // 3. 速度自适应前瞻点搜索（RPP）
    const float ref_v = fmaxf(fabsf(tracker->last_v), v_prof);
    const float ld = clampf(ref_v * local_cfg.lookahead_time_s,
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

    // 5. 随制动距离自适应延伸的圆弧碰撞检查
    const NavTrackStatus clr = regulate_arc_clearance(
        pose, tracker->last_v, measured_v, path, profile, nearest, remaining_s + 0.02f, passage_floor, &local_cfg,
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
