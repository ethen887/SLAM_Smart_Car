/**
 * @file nav_local_avoid.c
 * @brief 轻量级局部绕行轨迹采样 + 碰障沿历史安全路径倒车 + 停稳重扫重规划实现。
 */
#include "nav_local_avoid.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

void NavLocalAvoid_DefaultConfig(NavLocalAvoidConfig *cfg)
{
    if (!cfg) return;
    cfg->corridor_lookahead_m = 1.10f;
    cfg->rejoin_lookahead_m = 0.95f;
    cfg->max_rejoin_search_m = 1.80f;
    cfg->avoid_max_linear_mps = 0.34f;
    cfg->avoid_min_linear_mps = 0.14f;
    cfg->max_angular_vel_rps = 2.00f;
    cfg->wheel_track_m = 0.15f;
    cfg->max_wheel_linear_mps = 0.65f;
    cfg->max_accel_mps2 = 0.65f;
    cfg->max_decel_mps2 = 0.65f;
    cfg->aeb_decel_mps2 = 1.20f;
    cfg->max_angular_accel_rps2 = 4.50f;
    cfg->return_dist_m = 0.18f;
    cfg->return_yaw_rad = 0.45f;
    cfg->clear_confirm_s = 0.25f;
    cfg->wait_before_replan_s = 0.80f;
    cfg->detour_stuck_timeout_s = 3.00f;
    cfg->replan_cooldown_s = 2.00f;
    cfg->max_replan_attempts = 3U;
    cfg->trail_spacing_m = 0.06f;
    cfg->backup_speed_mps = 0.18f;
    cfg->backup_min_dist_m = 0.32f;
    cfg->backup_max_dist_m = 0.55f;
    cfg->backup_max_time_s = 2.80f;
    cfg->scan_settle_s = 0.45f;
    cfg->stall_timeout_s = 0.65f;
    cfg->progress_reset_m = 0.60f;
}

void NavLocalAvoid_Reset(NavLocalAvoid *avoid)
{
    if (!avoid) return;
    memset(avoid, 0, sizeof(*avoid));
    avoid->mode = NAV_AVOID_PASS_THROUGH;
}

static void push_trail_point(NavLocalAvoid *avoid, float x, float y, float min_spacing)
{
    if (!avoid || !isfinite(x) || !isfinite(y)) return;
    if (avoid->trail_count > 0U) {
        const NavAvoidPoint *tail = &avoid->trail[avoid->trail_count - 1U];
        if (hypotf(x - tail->x, y - tail->y) < min_spacing) {
            return;
        }
    }
    if (avoid->trail_count >= NAV_AVOID_TRAIL_MAX) {
        memmove(&avoid->trail[0], &avoid->trail[1],
                (size_t)(NAV_AVOID_TRAIL_MAX - 1) * sizeof(NavAvoidPoint));
        avoid->trail_count = NAV_AVOID_TRAIL_MAX - 1U;
    }
    avoid->trail[avoid->trail_count].x = x;
    avoid->trail[avoid->trail_count].y = y;
    avoid->trail_count++;
}

void NavLocalAvoid_RecordSafePose(NavLocalAvoid *avoid, Pose pose)
{
    push_trail_point(avoid, pose.x, pose.y, 0.06f);
}

static float clampf(float val, float lo, float hi)
{
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

static float wrap_angle(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}

static uint8_t query_cost(NavAvoidCostFn fn, void *ctx, float x, float y)
{
    return fn ? fn(x, y, ctx) : NAV_COST_FREE;
}

/** @brief 切换到沿历史安全路径倒车退出状态。 */
static void enter_backup(NavLocalAvoid *avoid, Pose pose)
{
    avoid->mode = NAV_AVOID_BACKUP;
    avoid->side_bias = 0;
    avoid->clear_timer_s = 0.0f;
    avoid->wait_timer_s = 0.0f;
    avoid->stuck_timer_s = 0.0f;
    avoid->backup_origin_x = pose.x;
    avoid->backup_origin_y = pose.y;
    avoid->backup_traveled_m = 0.0f;
    avoid->backup_timer_s = 0.0f;
    avoid->scan_timer_s = 0.0f;
    avoid->stall_ref_x = pose.x;
    avoid->stall_ref_y = pose.y;
    avoid->stall_timer_s = 0.0f;
    avoid->stall_ref_valid = true;
    avoid->rev_last_v = 0.0f;
    avoid->rev_last_w = 0.0f;
}

/** @brief 沿全局路径在局部 window 内推进最近路点游标，并输出距路径的最近距离。 */
static unsigned advance_nearest(const NavPath *path, const NavVelocityProfile *profile,
                                Pose pose, unsigned start_idx, float *out_dist)
{
    const unsigned n = (unsigned)path->count;
    if (start_idx >= n) start_idx = n - 1U;
    const float s0 = profile->s_m[start_idx];
    unsigned best_idx = start_idx;
    float best_d2 = 1e30f;

    for (unsigned i = start_idx; i < n; ++i) {
        if (i > start_idx && (profile->s_m[i] - s0) > 1.20f) break;
        const float dx = path->points[i].x - pose.x;
        const float dy = path->points[i].y - pose.y;
        const float d2 = dx * dx + dy * dy;
        if (d2 <= best_d2) {
            best_d2 = d2;
            best_idx = i;
        }
    }
    if (out_dist) *out_dist = sqrtf(best_d2);
    return best_idx;
}

/** @brief 检查前方局部路径走廊是否被动态/新增障碍阻挡（含长线段中点加密采样）。 */
static bool corridor_has_dynamic_obstacle(const NavPath *path, const NavVelocityProfile *profile,
                                          unsigned nearest, float corridor_len,
                                          NavAvoidCostFn dyn_fn, void *dyn_ctx)
{
    if (!dyn_fn) return false;
    const unsigned n = (unsigned)path->count;
    const float s0 = profile->s_m[nearest];

    for (unsigned i = nearest; i < n; ++i) {
        if (i > nearest && (profile->s_m[i] - s0) > corridor_len) break;
        const float px = path->points[i].x;
        const float py = path->points[i].y;
        if (query_cost(dyn_fn, dyn_ctx, px, py) >= NAV_COST_INSCRIBED) {
            return true;
        }
        if (i + 1U < n) {
            const float mid_dist = 0.5f * (profile->s_m[i] + profile->s_m[i + 1U]) - s0;
            const float nx = path->points[i + 1U].x;
            const float ny = path->points[i + 1U].y;
            if (mid_dist <= corridor_len && hypotf(nx - px, ny - py) > 0.06f) {
                const float mx = 0.5f * (px + nx);
                const float my = 0.5f * (py + ny);
                if (query_cost(dyn_fn, dyn_ctx, mx, my) >= NAV_COST_INSCRIBED) {
                    return true;
                }
            }
        }
    }
    return false;
}

/** @brief 在全局路径前方寻找尽量靠近 rejoin_m 且本身无碰撞的回归点。 */
static void find_rejoin_point(const NavPath *path, const NavVelocityProfile *profile,
                              unsigned nearest, float rejoin_m, float max_search_m,
                              NavAvoidCostFn fused_fn, void *fused_ctx,
                              float *out_x, float *out_y)
{
    const unsigned n = (unsigned)path->count;
    const float s0 = profile->s_m[nearest];
    unsigned cand = nearest;

    while (cand + 1U < n && (profile->s_m[cand] - s0) < rejoin_m) {
        ++cand;
    }

    unsigned best = cand;
    for (unsigned i = cand; i < n; ++i) {
        if ((profile->s_m[i] - s0) > max_search_m) break;
        if (query_cost(fused_fn, fused_ctx, path->points[i].x, path->points[i].y) <
            NAV_COST_INSCRIBED) {
            best = i;
            break;
        }
        best = i;
    }

    *out_x = path->points[best].x;
    *out_y = path->points[best].y;
}

static bool short_arc_safe(Pose pose, float v, float w, float max_decel,
                           NavAvoidCostFn fused_fn, void *fused_ctx)
{
    if (!fused_fn || v <= 0.02f) return true;
    const float t_horizon = fminf(v / fmaxf(max_decel, 0.20f) + 0.12f, 0.40f);
    const float step_dt = t_horizon / 5.0f;
    const float step_d = v * step_dt;
    float cx = pose.x, cy = pose.y, cth = pose.theta;

    for (int s = 0; s < 5; ++s) {
        const float mid_th = cth + 0.5f * w * step_dt;
        cx += step_d * cosf(mid_th);
        cy += step_d * sinf(mid_th);
        cth += w * step_dt;
        if (query_cost(fused_fn, fused_ctx, cx, cy) >= NAV_COST_INSCRIBED) {
            return false;
        }
    }
    return true;
}

static void limit_and_clamp_cmd(float target_v, float target_w, float last_v, float last_w,
                                float dt, const NavLocalAvoidConfig *cfg,
                                float *out_v, float *out_w)
{
    const float v_lo = fmaxf(0.0f, last_v - cfg->max_decel_mps2 * dt);
    const float v_hi = fminf(cfg->avoid_max_linear_mps, last_v + cfg->max_accel_mps2 * dt);
    float v_cmd = clampf(target_v, v_lo, v_hi);

    const bool reducing_spin = (fabsf(target_w) < fabsf(last_w)) || (target_w * last_w < 0.0f);
    const float dw_base = cfg->max_angular_accel_rps2 * dt;
    const float dw = reducing_spin ? (2.5f * dw_base) : dw_base;
    float w_cmd = clampf(target_w, last_w - dw, last_w + dw);
    w_cmd = clampf(w_cmd, -cfg->max_angular_vel_rps, cfg->max_angular_vel_rps);

    const float half_track = 0.5f * cfg->wheel_track_m;
    const float wheel_req = v_cmd + half_track * fabsf(w_cmd);
    if (wheel_req > cfg->max_wheel_linear_mps && wheel_req > 1e-5f) {
        const float scale = cfg->max_wheel_linear_mps / wheel_req;
        v_cmd *= scale;
        w_cmd *= scale;
    }

    *out_v = v_cmd;
    *out_w = w_cmd;
}

/** @brief 生成候选圆弧并按 DWB 多目标代价打分，寻找安全且倾向于回归原路径的绕行速度。 */
static bool select_detour_cmd(NavLocalAvoid *avoid, Pose pose, float rx, float ry,
                              float v_ref, float last_v, float last_w, float dt,
                              NavAvoidCostFn fused_fn, void *fused_ctx,
                              const NavLocalAvoidConfig *cfg,
                              float *out_v, float *out_w)
{
    static const float w_samples[11] = {
        0.0f, 0.35f, -0.35f, 0.70f, -0.70f,
        1.05f, -1.05f, 1.45f, -1.45f, 1.85f, -1.85f
    };
    enum { ROLLOUT_STEPS = 14 };

    const float v_fast = clampf(v_ref, cfg->avoid_min_linear_mps, cfg->avoid_max_linear_mps);
    const float v_tiers[2] = {v_fast, cfg->avoid_min_linear_mps};
    const int tier_count = (v_fast > cfg->avoid_min_linear_mps + 0.03f) ? 2 : 1;
    const float half_track = 0.5f * cfg->wheel_track_m;
    const float v_denom = fmaxf(cfg->avoid_max_linear_mps, 0.05f);

    bool found = false;
    float best_cost = 1e30f;
    float best_v = 0.0f;
    float best_w = 0.0f;

    for (int vi = 0; vi < tier_count; ++vi) {
        for (int wi = 0; wi < 11; ++wi) {
            float wc = clampf(w_samples[wi], -cfg->max_angular_vel_rps, cfg->max_angular_vel_rps);
            float vc = v_tiers[vi];
            const float wheel_req = vc + half_track * fabsf(wc);
            if (wheel_req > cfg->max_wheel_linear_mps && wheel_req > 1e-5f) {
                vc = fmaxf(0.0f, cfg->max_wheel_linear_mps - half_track * fabsf(wc));
                if (vc < 0.06f) continue;
            }

            const float d_horizon = clampf(vc * 1.4f + 0.30f, 0.35f, 0.90f);
            const float step_d = d_horizon / (float)ROLLOUT_STEPS;
            const float step_dt = step_d / vc;
            const float dth = wc * step_dt;

            float cx = pose.x, cy = pose.y, cth = pose.theta;
            float max_c = 0.0f;
            float sum_c = 0.0f;
            bool collided = false;

            for (int s = 0; s < ROLLOUT_STEPS; ++s) {
                const float mid_th = cth + 0.5f * dth;
                cx += step_d * cosf(mid_th);
                cy += step_d * sinf(mid_th);
                cth += dth;

                const uint8_t c = query_cost(fused_fn, fused_ctx, cx, cy);
                if (c >= NAV_COST_INSCRIBED) {
                    collided = true;
                    break;
                }
                const float fc = (float)c;
                if (fc > max_c) max_c = fc;
                sum_c += fc;
            }
            if (collided) continue;

            const float avg_c = sum_c / (float)ROLLOUT_STEPS;
            const float dx_g = rx - cx;
            const float dy_g = ry - cy;
            const float dist_g = hypotf(dx_g, dy_g);
            const float target_heading = (dist_g > 0.05f) ? atan2f(dy_g, dx_g) : cth;
            const float yaw_err = fabsf(wrap_angle(cth - target_heading));

            float score = 1.6f * (max_c / 252.0f) + 0.8f * (avg_c / 252.0f);
            score += 2.2f * dist_g;
            score += 0.65f * yaw_err;
            score += 0.55f * (1.0f - vc / v_denom);
            score += 0.18f * fabsf(wc - last_w);
            if (avoid->side_bias != 0 && (wc * (float)avoid->side_bias) < -0.15f) {
                score += 0.45f;
            }

            if (!found || score < best_cost) {
                found = true;
                best_cost = score;
                best_v = vc;
                best_w = wc;
            }
        }
    }

    if (!found) return false;

    if (best_w > 0.20f) avoid->side_bias = 1;
    else if (best_w < -0.20f) avoid->side_bias = -1;

    float v_lim = 0.0f, w_lim = 0.0f;
    limit_and_clamp_cmd(best_v, best_w, last_v, last_w, dt, cfg, &v_lim, &w_lim);
    if (!short_arc_safe(pose, v_lim, w_lim, cfg->max_decel_mps2, fused_fn, fused_ctx)) {
        v_lim = fmaxf(0.0f, last_v - cfg->aeb_decel_mps2 * dt);
    }

    *out_v = v_lim;
    *out_w = w_lim;
    return true;
}

/** @brief 检查车体正后方 22~30 cm 倒车包络，避免倒车撞墙，同时不被前方障碍误触发。 */
static bool rear_backup_safe(Pose pose, float v_rev, float w_rev,
                             NavAvoidCostFn fused_fn, void *fused_ctx)
{
    if (!fused_fn || v_rev >= -0.02f) return true;
    static const float rear_dists[2] = {0.22f, 0.30f};
    const float speed = -v_rev;

    for (int i = 0; i < 2; ++i) {
        const float dt_sim = rear_dists[i] / fmaxf(speed, 0.10f);
        const float mid_th = pose.theta + 0.5f * w_rev * dt_sim;
        const float px = pose.x - rear_dists[i] * cosf(mid_th);
        const float py = pose.y - rear_dists[i] * sinf(mid_th);
        const uint8_t c = query_cost(fused_fn, fused_ctx, px, py);
        if (c >= NAV_COST_INSCRIBED && c != NAV_COST_UNKNOWN) {
            return false;
        }
    }
    return true;
}

/** @brief 沿历史安全路径逆序选取倒车引导目标并生成受限倒车指令。 */
static void step_backup(NavLocalAvoid *avoid, Pose pose, float last_v, float dt,
                        uint8_t pose_cost, NavAvoidCostFn fused_fn, void *fused_ctx,
                        const NavLocalAvoidConfig *cfg, NavAvoidOutput *out)
{
    /* 若刚从前行撞停，先快速把正向余速刹到零再切倒车挡。 */
    if (last_v > 0.04f) {
        const float v_stop = fmaxf(0.0f, last_v - cfg->aeb_decel_mps2 * dt);
        out->action = NAV_AVOID_ACTION_BRAKE;
        out->mode = NAV_AVOID_BACKUP;
        out->v = v_stop;
        out->w = 0.0f;
        return;
    }

    avoid->backup_traveled_m = hypotf(pose.x - avoid->backup_origin_x, pose.y - avoid->backup_origin_y);
    avoid->backup_timer_s += dt;

    /* 倒车物理堵转检测（防止车尾也顶到墙后空转轮子）。 */
    if (fabsf(avoid->rev_last_v) >= 0.08f) {
        if (!avoid->stall_ref_valid) {
            avoid->stall_ref_x = pose.x;
            avoid->stall_ref_y = pose.y;
            avoid->stall_ref_valid = true;
            avoid->stall_timer_s = 0.0f;
        } else if (hypotf(pose.x - avoid->stall_ref_x, pose.y - avoid->stall_ref_y) >= 0.025f) {
            avoid->stall_ref_x = pose.x;
            avoid->stall_ref_y = pose.y;
            avoid->stall_timer_s = 0.0f;
        } else {
            avoid->stall_timer_s += dt;
        }
    } else {
        avoid->stall_ref_valid = false;
        avoid->stall_timer_s = 0.0f;
    }

    const bool escaped_enough = (avoid->backup_traveled_m >= cfg->backup_min_dist_m) && (pose_cost < 180U);
    const bool hit_stroke_limit = (avoid->backup_traveled_m >= cfg->backup_max_dist_m);
    const bool timed_out = (avoid->backup_timer_s >= cfg->backup_max_time_s);
    const bool rear_stalled = (avoid->backup_timer_s >= 0.40f) && (avoid->stall_timer_s >= 0.60f);

    if (escaped_enough || hit_stroke_limit || timed_out || rear_stalled) {
        avoid->mode = NAV_AVOID_SCAN;
        avoid->scan_timer_s = 0.0f;
        avoid->rev_last_v = 0.0f;
        avoid->rev_last_w = 0.0f;
        out->action = NAV_AVOID_ACTION_BRAKE;
        out->mode = NAV_AVOID_SCAN;
        out->v = 0.0f;
        out->w = 0.0f;
        return;
    }

    /* 从尾部弹出已到达或已被新障碍占用的历史点，沿安全轨迹回退。 */
    while (avoid->trail_count > 1U) {
        const NavAvoidPoint *tail = &avoid->trail[avoid->trail_count - 1U];
        const float dist = hypotf(tail->x - pose.x, tail->y - pose.y);
        const bool tail_blocked = query_cost(fused_fn, fused_ctx, tail->x, tail->y) >= NAV_COST_INSCRIBED;
        if (dist < 0.10f || (tail_blocked && avoid->trail_count > 2U)) {
            avoid->trail_count--;
        } else {
            break;
        }
    }

    float bx = pose.x - 0.35f * cosf(pose.theta);
    float by = pose.y - 0.35f * sinf(pose.theta);
    if (avoid->trail_count > 0U) {
        bx = avoid->trail[0].x;
        by = avoid->trail[0].y;
        for (int i = (int)avoid->trail_count - 1; i >= 0; --i) {
            const float px = avoid->trail[i].x;
            const float py = avoid->trail[i].y;
            if (hypotf(px - pose.x, py - pose.y) >= 0.16f) {
                bx = px;
                by = py;
                break;
            }
        }
    }

    const float c = cosf(pose.theta);
    const float s = sinf(pose.theta);
    const float dx = bx - pose.x;
    const float dy = by - pose.y;
    const float xr = c * dx + s * dy;
    const float yr = -s * dx + c * dy;
    /* 令车尾 (-X) 对准 (bx, by)：点在左后方(yr>0, xr<0) 时需要车头右转 (w<0)。 */
    const float alpha_rear = atan2f(-yr, -xr);
    const float w_target = clampf(1.6f * alpha_rear, -1.20f, 1.20f);
    const float v_mag = cfg->backup_speed_mps * fmaxf(0.45f, cosf(clampf(alpha_rear, -1.2f, 1.2f)));
    const float v_target = -v_mag;

    const float dv = cfg->max_accel_mps2 * dt;
    const float dw = cfg->max_angular_accel_rps2 * dt;
    float v_out = clampf(v_target, avoid->rev_last_v - dv, avoid->rev_last_v + cfg->max_decel_mps2 * dt);
    v_out = clampf(v_out, -cfg->backup_speed_mps, 0.0f);
    float w_out = clampf(w_target, avoid->rev_last_w - dw, avoid->rev_last_w + dw);

    const float half_track = 0.5f * cfg->wheel_track_m;
    const float wheel_req = fabsf(v_out) + half_track * fabsf(w_out);
    if (wheel_req > cfg->max_wheel_linear_mps && wheel_req > 1e-5f) {
        const float scale = cfg->max_wheel_linear_mps / wheel_req;
        v_out *= scale;
        w_out *= scale;
    }

    if (!rear_backup_safe(pose, v_out, w_out, fused_fn, fused_ctx)) {
        avoid->mode = NAV_AVOID_SCAN;
        avoid->scan_timer_s = 0.0f;
        avoid->rev_last_v = 0.0f;
        avoid->rev_last_w = 0.0f;
        out->action = NAV_AVOID_ACTION_BRAKE;
        out->mode = NAV_AVOID_SCAN;
        out->v = 0.0f;
        out->w = 0.0f;
        return;
    }

    avoid->rev_last_v = v_out;
    avoid->rev_last_w = w_out;
    out->action = NAV_AVOID_ACTION_DRIVE;
    out->mode = NAV_AVOID_BACKUP;
    out->v = v_out;
    out->w = w_out;
}

void NavLocalAvoid_Step(NavLocalAvoid *avoid, const NavPath *path,
                        const NavVelocityProfile *profile, Pose pose,
                        float last_v, float last_w, float dt,
                        bool tracker_blocked, unsigned *io_target,
                        NavAvoidCostFn fused_cost_fn, void *fused_ctx,
                        NavAvoidCostFn dyn_cost_fn, void *dyn_ctx,
                        const NavLocalAvoidConfig *cfg, NavAvoidOutput *out)
{
    if (!out) return;
    out->action = NAV_AVOID_ACTION_BLOCKED;
    out->mode = NAV_AVOID_WAIT;
    out->v = 0.0f;
    out->w = 0.0f;

    if (!avoid || !path || !profile || !io_target || path->count <= 0 ||
        profile->count != path->count || !isfinite(pose.x) || !isfinite(pose.y) ||
        !isfinite(pose.theta)) {
        return;
    }

    NavLocalAvoidConfig local_cfg;
    if (cfg) {
        local_cfg = *cfg;
    } else {
        NavLocalAvoid_DefaultConfig(&local_cfg);
    }

    if (!isfinite(dt) || dt <= 0.0f) dt = 0.02f;
    dt = clampf(dt, 0.005f, 0.10f);

    avoid->last_pose = pose;
    avoid->has_last_pose = true;

    if (avoid->replan_cooldown_timer_s > 0.0f) {
        avoid->replan_cooldown_timer_s = fmaxf(0.0f, avoid->replan_cooldown_timer_s - dt);
    }

    float dist_to_path = 0.0f;
    const unsigned nearest = advance_nearest(path, profile, pose, *io_target, &dist_to_path);
    *io_target = nearest;
    avoid->current_s_m = profile->s_m[nearest];

    const uint8_t pose_cost = query_cost(fused_cost_fn, fused_ctx, pose.x, pose.y);
    const bool inside_obstacle = (pose_cost >= NAV_COST_INSCRIBED) && (pose_cost != NAV_COST_UNKNOWN);
    const bool has_safe_trail = (avoid->trail_count >= 2U);

    /* 在正常前进或绕行态持续采集近期安全足迹，并监控物理堵转卡死。 */
    if (avoid->mode == NAV_AVOID_PASS_THROUGH || avoid->mode == NAV_AVOID_DETOUR) {
        if (pose_cost < NAV_COST_INSCRIBED) {
            push_trail_point(avoid, pose.x, pose.y, local_cfg.trail_spacing_m);
        }
        if (avoid->replan_attempts > 0U &&
            avoid->current_s_m > avoid->last_replan_progress_s + local_cfg.progress_reset_m) {
            avoid->replan_attempts = 0U;
        }
        if (last_v >= 0.08f) {
            if (!avoid->stall_ref_valid) {
                avoid->stall_ref_x = pose.x;
                avoid->stall_ref_y = pose.y;
                avoid->stall_ref_valid = true;
                avoid->stall_timer_s = 0.0f;
            } else if (hypotf(pose.x - avoid->stall_ref_x, pose.y - avoid->stall_ref_y) >= 0.03f) {
                avoid->stall_ref_x = pose.x;
                avoid->stall_ref_y = pose.y;
                avoid->stall_timer_s = 0.0f;
            } else {
                avoid->stall_timer_s += dt;
            }
        } else {
            avoid->stall_ref_valid = false;
            avoid->stall_timer_s = 0.0f;
        }

        if ((inside_obstacle && avoid->trail_count >= 2U) ||
            avoid->stall_timer_s >= local_cfg.stall_timeout_s) {
            enter_backup(avoid, pose);
        }
    }

    if (avoid->mode == NAV_AVOID_BACKUP) {
        step_backup(avoid, pose, last_v, dt, pose_cost, fused_cost_fn, fused_ctx, &local_cfg, out);
        return;
    }

    if (avoid->mode == NAV_AVOID_SCAN) {
        avoid->scan_timer_s += dt;
        out->mode = NAV_AVOID_SCAN;
        out->v = 0.0f;
        out->w = 0.0f;
        if (avoid->scan_timer_s >= local_cfg.scan_settle_s) {
            if (avoid->replan_attempts >= local_cfg.max_replan_attempts) {
                out->action = NAV_AVOID_ACTION_BLOCKED;
                return;
            }
            out->action = NAV_AVOID_ACTION_REPLAN;
            return;
        }
        out->action = NAV_AVOID_ACTION_BRAKE;
        return;
    }

    /* 低速时仅让近处障碍触发绕行，高速时按制动距离提前接管。 */
    const float speed = fmaxf(0.0f, last_v);
    const float stop_dist = speed * speed / (2.0f * local_cfg.max_decel_mps2) + 0.15f * speed;
    const float lookahead = fminf(local_cfg.corridor_lookahead_m, fmaxf(0.30f, stop_dist));
    const bool dyn_blocked = corridor_has_dynamic_obstacle(
        path, profile, nearest, lookahead, dyn_cost_fn, dyn_ctx);

    if (avoid->mode == NAV_AVOID_PASS_THROUGH) {
        if (!dyn_blocked && !tracker_blocked) {
            out->action = NAV_AVOID_ACTION_PASS_THROUGH;
            out->mode = NAV_AVOID_PASS_THROUGH;
            return;
        }
        avoid->mode = NAV_AVOID_DETOUR;
        avoid->clear_timer_s = 0.0f;
        avoid->wait_timer_s = 0.0f;
        avoid->stuck_timer_s = 0.0f;
        avoid->best_progress_s = profile->s_m[nearest];
    }

    const float v_brake = fmaxf(0.0f, last_v - local_cfg.aeb_decel_mps2 * dt);
    const float dw_brake = 2.5f * local_cfg.max_angular_accel_rps2 * dt;
    const float w_brake = clampf(0.0f, last_w - dw_brake, last_w + dw_brake);

    /* 高速巡航遇障时先减到绕行速度，再跟随低速候选轨迹。 */
    if (last_v > local_cfg.avoid_max_linear_mps) {
        out->action = NAV_AVOID_ACTION_BRAKE;
        out->mode = avoid->mode;
        out->v = v_brake;
        out->w = w_brake;
        return;
    }

    float rx = pose.x, ry = pose.y;
    find_rejoin_point(path, profile, nearest, local_cfg.rejoin_lookahead_m,
                      local_cfg.max_rejoin_search_m, fused_cost_fn, fused_ctx, &rx, &ry);

    const float v_ref = profile->v_limit[nearest];

    if (avoid->mode == NAV_AVOID_DETOUR) {
        const float yaw_err = fabsf(wrap_angle(path->points[nearest].theta - pose.theta));
        if (!dyn_blocked && !tracker_blocked &&
            dist_to_path <= local_cfg.return_dist_m &&
            yaw_err <= local_cfg.return_yaw_rad) {
            avoid->clear_timer_s += dt;
            if (avoid->clear_timer_s >= local_cfg.clear_confirm_s) {
                avoid->mode = NAV_AVOID_PASS_THROUGH;
                avoid->side_bias = 0;
                avoid->clear_timer_s = 0.0f;
                avoid->stuck_timer_s = 0.0f;
                out->action = NAV_AVOID_ACTION_PASS_THROUGH;
                out->mode = NAV_AVOID_PASS_THROUGH;
                return;
            }
        } else {
            avoid->clear_timer_s = 0.0f;
        }

        if (profile->s_m[nearest] > avoid->best_progress_s + 0.20f) {
            avoid->best_progress_s = profile->s_m[nearest];
            avoid->stuck_timer_s = 0.0f;
        } else {
            avoid->stuck_timer_s += dt;
        }

        if (avoid->stuck_timer_s >= local_cfg.detour_stuck_timeout_s) {
            if (has_safe_trail) {
                enter_backup(avoid, pose);
                step_backup(avoid, pose, last_v, dt, pose_cost, fused_cost_fn, fused_ctx, &local_cfg, out);
                return;
            }
            avoid->mode = NAV_AVOID_WAIT;
            avoid->wait_timer_s = local_cfg.wait_before_replan_s;
            avoid->clear_timer_s = 0.0f;
        } else {
            float dv = 0.0f, dw = 0.0f;
            if (select_detour_cmd(avoid, pose, rx, ry, v_ref, last_v, last_w, dt,
                                  fused_cost_fn, fused_ctx, &local_cfg, &dv, &dw)) {
                out->action = NAV_AVOID_ACTION_DRIVE;
                out->mode = NAV_AVOID_DETOUR;
                out->v = dv;
                out->w = dw;
                return;
            }
            avoid->mode = NAV_AVOID_WAIT;
            avoid->wait_timer_s = 0.0f;
            avoid->clear_timer_s = 0.0f;
        }
    }

    /* NAV_AVOID_WAIT：先急刹让行；若让开则恢复直通/绕行，否则退一步重扫重规划。 */
    if (!dyn_blocked && !tracker_blocked &&
        short_arc_safe(pose, local_cfg.avoid_min_linear_mps, 0.0f,
                       local_cfg.max_decel_mps2, fused_cost_fn, fused_ctx)) {
        avoid->clear_timer_s += dt;
        if (avoid->clear_timer_s >= 0.20f) {
            avoid->mode = NAV_AVOID_PASS_THROUGH;
            avoid->side_bias = 0;
            avoid->wait_timer_s = 0.0f;
            avoid->stuck_timer_s = 0.0f;
            avoid->clear_timer_s = 0.0f;
            out->action = NAV_AVOID_ACTION_PASS_THROUGH;
            out->mode = NAV_AVOID_PASS_THROUGH;
            return;
        }
    } else if (!tracker_blocked && avoid->wait_timer_s >= 0.15f &&
               avoid->stuck_timer_s < local_cfg.detour_stuck_timeout_s) {
        float dv = 0.0f, dw = 0.0f;
        if (select_detour_cmd(avoid, pose, rx, ry, v_ref, last_v, last_w, dt,
                              fused_cost_fn, fused_ctx, &local_cfg, &dv, &dw)) {
            avoid->mode = NAV_AVOID_DETOUR;
            avoid->wait_timer_s = 0.0f;
            avoid->clear_timer_s = 0.0f;
            out->action = NAV_AVOID_ACTION_DRIVE;
            out->mode = NAV_AVOID_DETOUR;
            out->v = dv;
            out->w = dw;
            return;
        }
        avoid->clear_timer_s = 0.0f;
    } else {
        avoid->clear_timer_s = 0.0f;
    }

    avoid->wait_timer_s += dt;
    if (v_brake <= 0.02f && avoid->wait_timer_s >= local_cfg.wait_before_replan_s) {
        if (avoid->replan_attempts >= local_cfg.max_replan_attempts) {
            out->action = NAV_AVOID_ACTION_BLOCKED;
            out->mode = NAV_AVOID_WAIT;
            out->v = 0.0f;
            out->w = 0.0f;
            return;
        }
        /* 若已走过一段安全路径但当前卡在障碍近邻，先沿安全路径倒车退出再重扫重规划。 */
        if (has_safe_trail &&
            (pose_cost >= 180U || tracker_blocked ||
             avoid->stuck_timer_s >= local_cfg.detour_stuck_timeout_s)) {
            enter_backup(avoid, pose);
            step_backup(avoid, pose, 0.0f, dt, pose_cost, fused_cost_fn, fused_ctx, &local_cfg, out);
            return;
        }
        if (avoid->replan_cooldown_timer_s <= 0.0f) {
            out->action = NAV_AVOID_ACTION_REPLAN;
            out->mode = NAV_AVOID_WAIT;
            out->v = 0.0f;
            out->w = 0.0f;
            return;
        }
    }

    out->action = NAV_AVOID_ACTION_BRAKE;
    out->mode = NAV_AVOID_WAIT;
    out->v = v_brake;
    out->w = w_brake;
}

void NavLocalAvoid_NotifyReplan(NavLocalAvoid *avoid, bool succeeded)
{
    if (!avoid) return;
    avoid->wait_timer_s = 0.0f;
    avoid->stuck_timer_s = 0.0f;
    avoid->clear_timer_s = 0.0f;
    avoid->scan_timer_s = 0.0f;
    avoid->stall_timer_s = 0.0f;
    avoid->stall_ref_valid = false;
    avoid->side_bias = 0;

    if (succeeded) {
        avoid->replan_attempts++;
        avoid->replan_cooldown_timer_s = 2.00f;
        avoid->last_replan_progress_s = avoid->current_s_m;
        avoid->mode = NAV_AVOID_PASS_THROUGH;
    } else {
        avoid->replan_attempts++;
        if (avoid->trail_count >= 2U && avoid->has_last_pose) {
            avoid->replan_cooldown_timer_s = 0.50f;
            enter_backup(avoid, avoid->last_pose);
        } else {
            avoid->replan_cooldown_timer_s = 2.00f;
            avoid->mode = NAV_AVOID_WAIT;
        }
    }
}
