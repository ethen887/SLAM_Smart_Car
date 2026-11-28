/**
 * @file nav_local_avoid.c
 * @brief 轻量级局部绕行轨迹采样 + DWB 多 Critic 打分 + 让行重规划状态机实现。
 */
#include "nav_local_avoid.h"
#include <math.h>
#include <stddef.h>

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
}

void NavLocalAvoid_Reset(NavLocalAvoid *avoid)
{
    if (!avoid) return;
    avoid->mode = NAV_AVOID_PASS_THROUGH;
    avoid->side_bias = 0;
    avoid->clear_timer_s = 0.0f;
    avoid->wait_timer_s = 0.0f;
    avoid->stuck_timer_s = 0.0f;
    avoid->replan_cooldown_timer_s = 0.0f;
    avoid->best_progress_s = 0.0f;
    avoid->replan_attempts = 0U;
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
            const float nx = path->points[i + 1U].x;
            const float ny = path->points[i + 1U].y;
            if (hypotf(nx - px, ny - py) > 0.06f) {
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
    if (query_cost(fused_fn, fused_ctx, pose.x, pose.y) >= NAV_COST_INSCRIBED) return false;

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

    if (avoid->replan_cooldown_timer_s > 0.0f) {
        avoid->replan_cooldown_timer_s = fmaxf(0.0f, avoid->replan_cooldown_timer_s - dt);
    }

    float dist_to_path = 0.0f;
    const unsigned nearest = advance_nearest(path, profile, pose, *io_target, &dist_to_path);
    *io_target = nearest;

    const bool dyn_blocked = corridor_has_dynamic_obstacle(
        path, profile, nearest, local_cfg.corridor_lookahead_m, dyn_cost_fn, dyn_ctx);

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

    /* NAV_AVOID_WAIT：先按急刹减速度停稳让行；若道路恢复/绕行重现可行弧则自动恢复，否则请求重规划。 */
    const float v_brake = fmaxf(0.0f, last_v - local_cfg.aeb_decel_mps2 * dt);
    const float dw_brake = 2.5f * local_cfg.max_angular_accel_rps2 * dt;
    const float w_brake = clampf(0.0f, last_w - dw_brake, last_w + dw_brake);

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
    avoid->replan_attempts++;
    avoid->replan_cooldown_timer_s = 2.00f;
    avoid->wait_timer_s = 0.0f;
    avoid->stuck_timer_s = 0.0f;
    avoid->clear_timer_s = 0.0f;
    avoid->side_bias = 0;
    if (succeeded) {
        avoid->mode = NAV_AVOID_PASS_THROUGH;
    }
}
