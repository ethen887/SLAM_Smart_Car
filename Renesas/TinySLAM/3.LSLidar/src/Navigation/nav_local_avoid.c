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
    cfg->avoid_max_linear_mps = 0.50f;
    cfg->avoid_min_linear_mps = NAV_DEFAULT_PASSAGE_LINEAR_MPS;
    cfg->max_angular_vel_rps = NAV_DEFAULT_ANGULAR_RPS;
    cfg->wheel_track_m = 0.15f;
    cfg->max_wheel_linear_mps = NAV_CHASSIS_MAX_LINEAR_MPS;
    cfg->max_accel_mps2 = NAV_DEFAULT_ACCEL_MPS2;
    cfg->max_decel_mps2 = NAV_DEFAULT_DECEL_MPS2;
    cfg->max_angular_accel_rps2 = 12.0f;
    cfg->return_dist_m = 0.18f;
    cfg->return_yaw_rad = 0.45f;
    cfg->clear_confirm_s = 0.12f;
    cfg->wait_before_replan_s = 0.80f;
    cfg->detour_stuck_timeout_s = 3.00f;
    cfg->replan_cooldown_s = 2.00f;
    cfg->max_replan_attempts = 3U;
    cfg->trail_spacing_m = 0.06f;
    cfg->backup_speed_mps = 0.18f;
    cfg->backup_settle_s = 0.16f;
    cfg->backup_min_dist_m = 0.32f;
    cfg->backup_max_dist_m = 0.55f;
    cfg->backup_max_time_s = 2.80f;
    cfg->route_replan_settle_s = 0.12f;
    cfg->scan_settle_s = 0.45f;
    cfg->stall_timeout_s = 0.65f;
    cfg->progress_reset_m = 0.60f;
    cfg->prefer_local_detour = false;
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
    avoid->backup_settle_timer_s = 0.0f;
    avoid->recovery_checked = true;
    avoid->route_replan = false;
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

/** @brief 按栅格尺度检查前方路径走廊，包括落在前瞻范围内的部分线段。 */
static float corridor_first_blocked(const NavPath *path, const NavVelocityProfile *profile,
                                    unsigned nearest, float corridor_len,
                                    NavAvoidCostFn fused_fn, void *fused_ctx)
{
    const unsigned n = (unsigned)path->count;
    const float s0 = profile->s_m[nearest];

    for (unsigned i = nearest; i < n; ++i) {
        const float remaining = corridor_len - (profile->s_m[i] - s0);
        if (remaining < 0.0f) break;
        const float px = path->points[i].x;
        const float py = path->points[i].y;
        if (query_cost(fused_fn, fused_ctx, px, py) >= NAV_COST_INSCRIBED) {
            return profile->s_m[i];
        }
        if (i + 1U < n) {
            const float length = profile->s_m[i + 1U] - profile->s_m[i];
            const float limit = fminf(length, remaining);
            const unsigned samples = (unsigned)ceilf(limit / 0.04f);
            for (unsigned j = 1; j <= samples; ++j) {
                const float t = (limit / length) * ((float)j / (float)samples);
                const float x = px + (path->points[i + 1U].x - px) * t;
                const float y = py + (path->points[i + 1U].y - py) * t;
                if (query_cost(fused_fn, fused_ctx, x, y) >= NAV_COST_INSCRIBED) {
                    return profile->s_m[i] + t * length;
                }
            }
        }
    }
    return INFINITY;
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

static bool short_arc_safe(Pose pose, float v, float w, float measured_v, float max_decel,
                           NavAvoidCostFn fused_fn, void *fused_ctx)
{
    const float speed = fmaxf(v, measured_v);
    if (!fused_fn || speed <= 0.01f) return true;
    const float decel = fminf(max_decel, NAV_BRAKE_DECEL_MPS2);
    const float distance = speed * speed / (2.0f * decel) + speed * NAV_BRAKE_REACTION_S + NAV_BRAKE_MARGIN_M;
    if (distance > NAV_BRAKE_LOOKAHEAD_M) return false;
    const unsigned steps = (unsigned)ceilf(distance / 0.02f);
    const float step_d = distance / (float)steps;
    const float step_yaw = v > 0.01f ? w * step_d / v : 0.0f;
    float cx = pose.x, cy = pose.y, cth = pose.theta;

    for (unsigned i = 0; i < steps; ++i) {
        const float mid_th = cth + 0.5f * step_yaw;
        cx += step_d * cosf(mid_th);
        cy += step_d * sinf(mid_th);
        cth += step_yaw;
        if (query_cost(fused_fn, fused_ctx, cx, cy) >= NAV_COST_INSCRIBED) {
            return false;
        }
    }

    /* 同时校核突发急刹（角速度归零）时的直行滑行制动包络，防止绕障切角刹停时惯性滑入障碍。 */
    const float straight_stop = speed * speed / (2.0f * decel) + speed * 0.06f + 0.02f;
    const unsigned straight_steps = (unsigned)ceilf(straight_stop / 0.02f);
    const float ux = cosf(pose.theta), uy = sinf(pose.theta);
    for (unsigned i = 1U; i <= straight_steps; ++i) {
        const float d = straight_stop * ((float)i / (float)straight_steps);
        if (query_cost(fused_fn, fused_ctx, pose.x + d * ux, pose.y + d * uy) >= NAV_COST_INSCRIBED) {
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
    const float launch_v = fminf(target_v, cfg->avoid_min_linear_mps);
    const float v_hi = fmaxf(v_lo,
                             fminf(cfg->avoid_max_linear_mps,
                                   fmaxf(last_v + cfg->max_accel_mps2 * dt, launch_v)));
    float v_cmd = clampf(target_v, v_lo, v_hi);

    const bool reducing_spin = (fabsf(target_w) < fabsf(last_w)) || (target_w * last_w < 0.0f);
    const float dw_base = cfg->max_angular_accel_rps2 * dt;
    const float dw = reducing_spin ? (2.5f * dw_base) : dw_base;
    float w_cmd = clampf(target_w, last_w - dw, last_w + dw);
    w_cmd = clampf(w_cmd, -cfg->max_angular_vel_rps, cfg->max_angular_vel_rps);

    /* 低速起步切入急转圆弧时按实际角速度比例同步线速度，保持安全转弯半径不外飘撞障。 */
    if (last_v < cfg->avoid_min_linear_mps && fabsf(target_w) > 0.45f && fabsf(w_cmd) < fabsf(target_w)) {
        const float ratio = fabsf(w_cmd) / fabsf(target_w);
        v_cmd = fmaxf(v_lo, fminf(v_cmd, target_v * ratio));
    }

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
                              float v_ref, float last_v, float last_w, float measured_v, float dt,
                              NavAvoidCostFn fused_fn, void *fused_ctx,
                              const NavLocalAvoidConfig *cfg,
                              float *out_v, float *out_w)
{
    static const float w_samples[11] = {
        0.0f, 0.45f, -0.45f, 0.90f, -0.90f,
        1.50f, -1.50f, 2.20f, -2.20f, 3.20f, -3.20f
    };
    enum { ROLLOUT_STEPS = 35 };
    const float sim_dt = 0.04f;
    const float max_rollout_turn_rad = 1.5707963f;

    const float v_fast = clampf(v_ref, cfg->avoid_min_linear_mps, cfg->avoid_max_linear_mps);
    float v_tiers[3];
    int tier_count = 0;
    v_tiers[tier_count++] = v_fast;
    if (v_fast > cfg->avoid_min_linear_mps + 0.12f) {
        v_tiers[tier_count++] = 0.5f * (v_fast + cfg->avoid_min_linear_mps);
    }
    if (v_fast > cfg->avoid_min_linear_mps + 0.03f) {
        v_tiers[tier_count++] = cfg->avoid_min_linear_mps;
    }
    const float half_track = 0.5f * cfg->wheel_track_m;
    const float v_denom = fmaxf(cfg->avoid_max_linear_mps, 0.05f);
    const float current_v = fmaxf(last_v, measured_v);

    bool found = false;
    bool best_touches_unobserved = true;
    float best_cost = 1e30f;
    float best_target_w = 0.0f;

    for (int vi = 0; vi < tier_count; ++vi) {
        for (int wi = 0; wi < 11; ++wi) {
            float wc = clampf(w_samples[wi], -cfg->max_angular_vel_rps, cfg->max_angular_vel_rps);
            float vc = v_tiers[vi];
            const float wheel_req = vc + half_track * fabsf(wc);
            if (wheel_req > cfg->max_wheel_linear_mps && wheel_req > 1e-5f) {
                vc = fmaxf(0.0f, cfg->max_wheel_linear_mps - half_track * fabsf(wc));
                if (vc < 0.06f) continue;
            }

            /* 本拍实际执行指令必须先通过短距停车包络校核。 */
            float v_lim, w_lim;
            limit_and_clamp_cmd(vc, wc, last_v, last_w, dt, cfg, &v_lim, &w_lim);
            if (v_lim < 0.01f) continue;
            if (!short_arc_safe(pose, v_lim, w_lim, current_v,
                                cfg->max_decel_mps2, fused_fn, fused_ctx)) continue;

            /* 沿真实加减速/角加速斜坡按固定时间步前向推演（1.4 s），低速档补齐至少 0.55 m 净空前瞻。 */
            float cx = pose.x, cy = pose.y, cth = pose.theta;
            float sim_v = v_lim, sim_w = w_lim;
            float turned = 0.0f;
            float traveled = 0.0f;
            float max_c = 0.0f;
            float sum_c = 0.0f;
            int cost_samples = 0;
            float min_dist_g = 1e30f;
            float eval_x = cx, eval_y = cy, eval_th = cth;
            bool collided = false;
            bool touches_unobserved = false;

            for (int s = 0; s < ROLLOUT_STEPS; ++s) {
                const float step_t = (s == 0) ? dt : sim_dt;
                if (s > 0) {
                    const float target_w = (turned >= max_rollout_turn_rad) ? 0.0f : wc;
                    limit_and_clamp_cmd(vc, target_w, sim_v, sim_w, sim_dt, cfg, &sim_v, &sim_w);
                }
                const float step_d = sim_v * step_t;
                const float step_dth = sim_w * step_t;
                const float mid_th = cth + 0.5f * step_dth;
                cx += step_d * cosf(mid_th);
                cy += step_d * sinf(mid_th);
                cth += step_dth;
                turned += fabsf(step_dth);
                traveled += step_d;

                const uint8_t c = query_cost(fused_fn, fused_ctx, cx, cy);
                if (c >= NAV_COST_INSCRIBED) {
                    collided = true;
                    break;
                }
                touches_unobserved |= c == NAV_AVOID_COST_UNOBSERVED;
                const float fc = (float)c;
                if (fc > max_c) max_c = fc;
                sum_c += fc;
                ++cost_samples;

                const float d_now = hypotf(rx - cx, ry - cy);
                if (d_now <= min_dist_g) {
                    min_dist_g = d_now;
                    eval_x = cx;
                    eval_y = cy;
                    eval_th = cth;
                }
            }
            if (!collided && traveled < 0.55f) {
                const float ux = cosf(cth), uy = sinf(cth);
                while (traveled < 0.55f) {
                    const float ext_d = fminf(0.03f, 0.55f - traveled);
                    cx += ext_d * ux;
                    cy += ext_d * uy;
                    traveled += ext_d;
                    const uint8_t c = query_cost(fused_fn, fused_ctx, cx, cy);
                    if (c >= NAV_COST_INSCRIBED) {
                        collided = true;
                        break;
                    }
                    touches_unobserved |= c == NAV_AVOID_COST_UNOBSERVED;
                    const float fc = (float)c;
                    if (fc > max_c) max_c = fc;
                    sum_c += fc;
                    ++cost_samples;
                    const float d_now = hypotf(rx - cx, ry - cy);
                    if (d_now <= min_dist_g) {
                        min_dist_g = d_now;
                        eval_x = cx;
                        eval_y = cy;
                        eval_th = cth;
                    }
                }
            }
            if (collided || cost_samples == 0) continue;

            const float avg_c = sum_c / (float)cost_samples;
            const float dx_g = rx - eval_x;
            const float dy_g = ry - eval_y;
            const float dist_g = min_dist_g;
            const float target_heading = (dist_g > 0.05f) ? atan2f(dy_g, dx_g) : eval_th;
            const float yaw_err = fabsf(wrap_angle(eval_th - target_heading));

            float score = 1.6f * (max_c / 252.0f) + 0.8f * (avg_c / 252.0f);
            score += 2.2f * dist_g;
            score += 0.65f * yaw_err;
            score += 0.55f * (1.0f - vc / v_denom);
            score += 0.18f * fabsf(wc - last_w);
            if (avoid->side_bias != 0 && (wc * (float)avoid->side_bias) < -0.15f) {
                score += 0.45f;
            }

            /* 先比较是否全程已观测，同一档内再比较净空和运动代价。 */
            if (!found || (!touches_unobserved && best_touches_unobserved) ||
                (touches_unobserved == best_touches_unobserved && score < best_cost)) {
                found = true;
                best_touches_unobserved = touches_unobserved;
                best_cost = score;
                best_target_w = wc;
                *out_v = v_lim;
                *out_w = w_lim;
            }
        }
    }

    if (!found) return false;

    if (best_target_w > 0.20f) avoid->side_bias = 1;
    else if (best_target_w < -0.20f) avoid->side_bias = -1;

    return true;
}

/** @brief 停稳且正面贴近宽障碍时，在安全足迹内原地转向寻找侧向畅通出口。 */
static bool select_pivot_cmd(NavLocalAvoid *avoid, Pose pose, float rx, float ry,
                             float last_w, float dt,
                             NavAvoidCostFn fused_fn, void *fused_ctx,
                             const NavLocalAvoidConfig *cfg,
                             float *out_v, float *out_w)
{
    static const float deltas[8] = {
        0.45f, -0.45f, 0.85f, -0.85f, 1.25f, -1.25f, 1.65f, -1.65f
    };
    const float req_clear_m = 0.50f;
    const float probe_max_m = 0.85f;
    const float step_m = 0.04f;

    bool found = false;
    bool best_touches_unobserved = true;
    float best_score = 1e30f;
    float best_delta = 0.0f;

    for (int i = 0; i < 8; ++i) {
        const float delta = deltas[i];
        const float th = wrap_angle(pose.theta + delta);
        const float ux = cosf(th), uy = sinf(th);
        float max_c = 0.0f, sum_c = 0.0f;
        int req_steps = 0;
        float free_d = 0.0f;
        bool blocked_req = false;
        bool touches_unobserved = false;

        for (float d = step_m; d <= probe_max_m + 1e-4f; d += step_m) {
            const uint8_t c = query_cost(fused_fn, fused_ctx, pose.x + d * ux, pose.y + d * uy);
            if (c >= NAV_COST_INSCRIBED) {
                if (d <= req_clear_m + 1e-4f) blocked_req = true;
                break;
            }
            free_d = d;
            if (d <= req_clear_m + 1e-4f) {
                touches_unobserved |= c == NAV_AVOID_COST_UNOBSERVED;
                const float fc = (float)c;
                if (fc > max_c) max_c = fc;
                sum_c += fc;
                ++req_steps;
            }
        }
        if (blocked_req || req_steps == 0) continue;

        const float ex = pose.x + req_clear_m * ux;
        const float ey = pose.y + req_clear_m * uy;
        const float dist_g = hypotf(rx - ex, ry - ey);
        const float avg_c = sum_c / (float)req_steps;
        float score = 1.4f * (max_c / 252.0f) + 0.6f * (avg_c / 252.0f);
        score += 1.5f * dist_g + 0.60f * fabsf(delta);
        score -= 0.30f * fmaxf(0.0f, free_d - req_clear_m);
        if (avoid->side_bias != 0 && (delta * (float)avoid->side_bias) < 0.0f) {
            score += 1.20f;
        }
        if (!found || (!touches_unobserved && best_touches_unobserved) ||
            (touches_unobserved == best_touches_unobserved && score < best_score)) {
            found = true;
            best_touches_unobserved = touches_unobserved;
            best_score = score;
            best_delta = delta;
        }
    }
    if (!found) return false;

    avoid->side_bias = (best_delta >= 0.0f) ? 1 : -1;
    const float sign = (best_delta >= 0.0f) ? 1.0f : -1.0f;
    const float max_rot = fminf(1.50f, cfg->max_angular_vel_rps);
    const float w_target = sign * fminf(max_rot, fmaxf(0.55f, 2.2f * fabsf(best_delta)));
    const float dw = cfg->max_angular_accel_rps2 * dt;
    *out_v = 0.0f;
    *out_w = clampf(w_target, last_w - dw, last_w + dw);
    return true;
}

/** @brief 车体已落入膨胀区且没有可用倒车足迹时，全周搜索最短驶出方向：
 *         先原地转向该方向，再以低速前进，沿途不得穿过致命格或未知格。 */
static bool select_escape_cmd(Pose pose, float rx, float ry, float last_w, float dt,
                              NavAvoidCostFn fused_fn, void *fused_ctx,
                              const NavLocalAvoidConfig *cfg, float *out_v, float *out_w)
{
    enum { DIRS = 16 };
    const float max_escape_m = 0.45f;
    const float step_m = 0.03f;
    bool found = false;
    float best_score = 1e30f, best_delta = 0.0f;
    for (int i = 0; i < DIRS; ++i) {
        const float delta = wrap_angle(6.2831853f * (float)i / (float)DIRS);
        const float th = pose.theta + delta;
        const float ux = cosf(th), uy = sinf(th);
        float free_at = -1.0f;
        for (float d = step_m; d <= max_escape_m + 1e-4f; d += step_m) {
            const uint8_t c = query_cost(fused_fn, fused_ctx, pose.x + d * ux, pose.y + d * uy);
            if (c >= NAV_COST_LETHAL) break;
            if (c < NAV_COST_INSCRIBED) { free_at = d; break; }
        }
        if (free_at < 0.0f) continue;
        /* 驶出点之后还要有一段空闲，避免钻进窄缝。 */
        bool room = true;
        for (float d = free_at + step_m; d <= free_at + 0.12f; d += step_m) {
            if (query_cost(fused_fn, fused_ctx, pose.x + d * ux, pose.y + d * uy) >= NAV_COST_INSCRIBED) {
                room = false;
                break;
            }
        }
        if (!room) continue;
        const float ex = pose.x + free_at * ux, ey = pose.y + free_at * uy;
        const float score = 2.0f * free_at + 0.35f * fabsf(delta) + 0.6f * hypotf(rx - ex, ry - ey);
        if (!found || score < best_score) {
            found = true;
            best_score = score;
            best_delta = delta;
        }
    }
    if (!found) return false;
    const float dw = cfg->max_angular_accel_rps2 * dt;
    if (fabsf(best_delta) > 0.30f) {
        const float sign = best_delta >= 0.0f ? 1.0f : -1.0f;
        const float w_target = sign * fminf(1.50f, fmaxf(0.60f, 2.0f * fabsf(best_delta)));
        *out_v = 0.0f;
        *out_w = clampf(w_target, last_w - dw, last_w + dw);
    } else {
        *out_v = fminf(0.10f, cfg->avoid_min_linear_mps);
        *out_w = clampf(2.0f * best_delta, last_w - dw, last_w + dw);
    }
    return true;
}

/** @brief 沿实际倒车圆弧逐段查车尾；贴住前障碍时允许退出起始膨胀区。 */
static bool rear_backup_safe(Pose pose, float curvature, float distance, uint8_t start_cost,
                             NavAvoidCostFn fused_fn, void *fused_ctx)
{
    const unsigned steps = (unsigned)ceilf(distance / 0.02f);
    const float ds = distance / (float)steps;
    const float dtheta = curvature * ds;
    bool clear = start_cost < NAV_COST_INSCRIBED;
    for (unsigned i = 0; i < steps; ++i) {
        const float mid = pose.theta + 0.5f * dtheta;
        pose.x -= ds * cosf(mid);
        pose.y -= ds * sinf(mid);
        pose.theta += dtheta;
        const uint8_t cost = query_cost(fused_fn, fused_ctx, pose.x, pose.y);
        if (cost >= NAV_COST_LETHAL || (clear && cost >= NAV_COST_INSCRIBED)) return false;
        if (cost < NAV_COST_INSCRIBED) clear = true;
        if (!clear) {
            const float rear_x = pose.x - NAV_BODY_RADIUS_M * cosf(pose.theta);
            const float rear_y = pose.y - NAV_BODY_RADIUS_M * sinf(pose.theta);
            for (int side = -1; side <= 1; ++side) {
                const float offset = (float)side * 0.08f;
                if (query_cost(fused_fn, fused_ctx, rear_x - offset * sinf(pose.theta),
                               rear_y + offset * cosf(pose.theta)) >= NAV_COST_LETHAL) return false;
            }
        }
    }
    return clear;
}

static bool backup_point(const NavLocalAvoid *avoid, Pose pose,
                         NavAvoidCostFn fused_fn, void *fused_ctx, NavAvoidPoint *point)
{
    const float c = cosf(pose.theta), s = sinf(pose.theta);
    bool found = false;
    for (int i = (int)avoid->trail_count - 1; i >= 0; --i) {
        const NavAvoidPoint candidate = avoid->trail[i];
        const float dx = candidate.x - pose.x, dy = candidate.y - pose.y;
        const float aft = -dx * c - dy * s;
        const float dist = hypotf(dx, dy);
        if (aft < 0.04f || aft < 0.5f * dist ||
            query_cost(fused_fn, fused_ctx, candidate.x, candidate.y) >= NAV_COST_INSCRIBED) continue;
        *point = candidate;
        found = true;
        if (dist >= 0.16f) break;
    }
    return found;
}

/** @brief 沿历史安全路径逆序选取倒车引导目标并生成受限倒车指令。 */
static void step_backup(NavLocalAvoid *avoid, Pose pose, float measured_v, float dt,
                        uint8_t pose_cost, NavAvoidCostFn fused_fn, void *fused_ctx,
                        const NavLocalAvoidConfig *cfg, NavAvoidOutput *out)
{
    out->action = NAV_AVOID_ACTION_BRAKE;
    out->mode = NAV_AVOID_BACKUP;
    avoid->backup_timer_s += dt;
    if (avoid->backup_settle_timer_s < cfg->backup_settle_s) {
        avoid->backup_settle_timer_s = fabsf(measured_v) <= 0.04f
                                           ? avoid->backup_settle_timer_s + dt : 0.0f;
        if (avoid->backup_timer_s >= cfg->backup_max_time_s) out->action = NAV_AVOID_ACTION_BLOCKED;
        return;
    }

    avoid->backup_traveled_m = hypotf(pose.x - avoid->backup_origin_x, pose.y - avoid->backup_origin_y);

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

    NavAvoidPoint point;
    if (escaped_enough || hit_stroke_limit || timed_out || rear_stalled ||
        !backup_point(avoid, pose, fused_fn, fused_ctx, &point)) {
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

    const float c = cosf(pose.theta);
    const float s = sinf(pose.theta);
    const float dx = point.x - pose.x;
    const float dy = point.y - pose.y;
    const float xr = c * dx + s * dy;
    const float yr = -s * dx + c * dy;
    /* 令车尾 (-X) 对准 (bx, by)：点在左后方(yr>0, xr<0) 时需要车头右转 (w<0)。 */
    const float alpha_rear = atan2f(-yr, -xr);
    const float w_target = clampf(1.6f * alpha_rear, -1.20f, 1.20f);
    const float dist = hypotf(dx, dy);
    const float v_mag = fminf(cfg->backup_speed_mps, dist) * fmaxf(0.45f, cosf(alpha_rear));
    const float v_target = -v_mag;

    const float dv = cfg->max_accel_mps2 * dt;
    const float dw = cfg->max_angular_accel_rps2 * dt;
    float v_out = clampf(v_target, avoid->rev_last_v - dv, avoid->rev_last_v + cfg->max_decel_mps2 * dt);
    v_out = clampf(v_out, -cfg->backup_speed_mps, 0.0f);
    float w_out = clampf(w_target, avoid->rev_last_w - dw, avoid->rev_last_w + dw);
    const float max_backup_turn = -5.0f * v_out;
    w_out = clampf(w_out, -max_backup_turn, max_backup_turn);

    const float half_track = 0.5f * cfg->wheel_track_m;
    const float wheel_req = fabsf(v_out) + half_track * fabsf(w_out);
    if (wheel_req > cfg->max_wheel_linear_mps && wheel_req > 1e-5f) {
        const float scale = cfg->max_wheel_linear_mps / wheel_req;
        v_out *= scale;
        w_out *= scale;
    }

    const float curvature = w_out / fmaxf(-v_out, 0.01f);
    if (!rear_backup_safe(pose, curvature, fminf(dist, 0.24f), pose_cost, fused_fn, fused_ctx)) {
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
                        float last_v, float last_w, float measured_v, float dt,
                        bool tracker_blocked, unsigned *io_target,
                        NavAvoidCostFn fused_cost_fn, void *fused_ctx,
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

    const float yaw_step = avoid->has_last_pose ? wrap_angle(pose.theta - avoid->last_pose.theta) : 0.0f;
    avoid->last_pose = pose;
    avoid->has_last_pose = true;

    if (avoid->replan_cooldown_timer_s > 0.0f) {
        avoid->replan_cooldown_timer_s = fmaxf(0.0f, avoid->replan_cooldown_timer_s - dt);
    }

    float dist_to_path = 0.0f;
    const unsigned nearest = advance_nearest(path, profile, pose, *io_target, &dist_to_path);
    *io_target = nearest;

    const uint8_t pose_cost = query_cost(fused_cost_fn, fused_ctx, pose.x, pose.y);
    const bool inside_obstacle = pose_cost >= NAV_COST_INSCRIBED && pose_cost != NAV_COST_UNKNOWN;

    /* 在正常前进或绕行态持续采集近期安全足迹，并监控物理堵转卡死。 */
    if (avoid->mode == NAV_AVOID_PASS_THROUGH || avoid->mode == NAV_AVOID_DETOUR) {
        if (pose_cost < NAV_COST_INSCRIBED) {
            push_trail_point(avoid, pose.x, pose.y, local_cfg.trail_spacing_m);
        }
        if (avoid->replan_attempts > 0U && profile->s_m[nearest] > local_cfg.progress_reset_m) {
            avoid->replan_attempts = 0U;
        }
        if (last_v >= 0.055f) {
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

    }

    /* 碰障可能发生在已制动的等待或重扫阶段，仍需尝试沿安全轨迹退出。 */
    if (!avoid->recovery_checked &&
        (inside_obstacle || avoid->stall_timer_s >= local_cfg.stall_timeout_s)) {
        NavAvoidPoint point;
        if (backup_point(avoid, pose, fused_cost_fn, fused_ctx, &point)) {
            enter_backup(avoid, pose);
        } else if (avoid->mode == NAV_AVOID_PASS_THROUGH || avoid->mode == NAV_AVOID_DETOUR) {
            avoid->mode = NAV_AVOID_WAIT;
            avoid->stuck_timer_s = local_cfg.detour_stuck_timeout_s;
        }
    }

    if (avoid->mode == NAV_AVOID_BACKUP) {
        step_backup(avoid, pose, measured_v, dt, pose_cost, fused_cost_fn, fused_ctx, &local_cfg, out);
        return;
    }

    if (avoid->mode == NAV_AVOID_SCAN) {
        avoid->scan_timer_s = fabsf(measured_v) <= 0.04f ? avoid->scan_timer_s + dt : 0.0f;
        const float settle_s = avoid->route_replan ? local_cfg.route_replan_settle_s : local_cfg.scan_settle_s;
        out->mode = NAV_AVOID_SCAN;
        out->v = 0.0f;
        out->w = 0.0f;
        if (!inside_obstacle) avoid->escaping = false;
        if (inside_obstacle && pose_cost != NAV_COST_UNKNOWN &&
            (avoid->escaping || avoid->scan_timer_s >= settle_s)) {
            /* 不重规划且无倒车足迹时，必须自己驶出膨胀区，否则会永久卡死在重扫态。 */
            float ev = 0.0f, ew = 0.0f;
            float erx = pose.x, ery = pose.y;
            find_rejoin_point(path, profile, nearest, local_cfg.rejoin_lookahead_m,
                              local_cfg.max_rejoin_search_m, fused_cost_fn, fused_ctx, &erx, &ery);
            if (select_escape_cmd(pose, erx, ery, last_w, dt, fused_cost_fn, fused_ctx,
                                  &local_cfg, &ev, &ew)) {
                avoid->escaping = true;
                out->action = NAV_AVOID_ACTION_DRIVE;
                out->v = ev;
                out->w = ew;
                return;
            }
            avoid->escaping = false;
        }
        if (avoid->scan_timer_s >= settle_s && !inside_obstacle) {
            const float scan_blocked_s = corridor_first_blocked(
                path, profile, nearest, local_cfg.corridor_lookahead_m, fused_cost_fn, fused_ctx);
            const bool scan_route_blocked = isfinite(scan_blocked_s);
            if (!scan_route_blocked && !tracker_blocked &&
                short_arc_safe(pose, local_cfg.avoid_min_linear_mps, 0.0f, measured_v,
                               local_cfg.max_decel_mps2, fused_cost_fn, fused_ctx)) {
                avoid->mode = NAV_AVOID_PASS_THROUGH;
                avoid->side_bias = 0;
                avoid->clear_timer_s = 0.0f;
                avoid->wait_timer_s = 0.0f;
                avoid->stuck_timer_s = 0.0f;
                avoid->scan_timer_s = 0.0f;
                avoid->recovery_checked = false;
                avoid->route_replan = false;
                avoid->detour_origin_valid = false;
                out->action = NAV_AVOID_ACTION_PASS_THROUGH;
                out->mode = NAV_AVOID_PASS_THROUGH;
                return;
            }
            /* 已请求全局绕路时保持制动，由上层确认停稳和雷达更新后换路。 */
            if ((!avoid->route_replan || local_cfg.prefer_local_detour) && avoid->replan_cooldown_timer_s <= 0.0f &&
                avoid->replan_attempts < local_cfg.max_replan_attempts) {
                const float scan_blocked_dist = scan_route_blocked
                                                    ? (scan_blocked_s - profile->s_m[nearest])
                                                    : local_cfg.rejoin_lookahead_m;
                const float scan_rejoin_start = scan_route_blocked
                                                    ? fminf(local_cfg.max_rejoin_search_m,
                                                            fmaxf(local_cfg.rejoin_lookahead_m, scan_blocked_dist + 0.40f))
                                                    : local_cfg.rejoin_lookahead_m;
                float srx = pose.x, sry = pose.y;
                find_rejoin_point(path, profile, nearest, scan_rejoin_start,
                                  local_cfg.max_rejoin_search_m, fused_cost_fn, fused_ctx, &srx, &sry);
                float dv = 0.0f, dw = 0.0f;
                if (select_detour_cmd(avoid, pose, srx, sry, profile->v_limit[nearest],
                                      0.0f, 0.0f, measured_v, dt,
                                      fused_cost_fn, fused_ctx, &local_cfg, &dv, &dw) ||
                    select_pivot_cmd(avoid, pose, srx, sry, 0.0f, dt,
                                     fused_cost_fn, fused_ctx, &local_cfg, &dv, &dw)) {
                    avoid->mode = NAV_AVOID_DETOUR;
                    avoid->scan_timer_s = 0.0f;
                    avoid->wait_timer_s = 0.0f;
                    avoid->stuck_timer_s = 0.0f;
                    avoid->clear_timer_s = 0.0f;
                    avoid->route_replan = false;
                    avoid->detour_origin_valid = false;
                    out->action = NAV_AVOID_ACTION_DRIVE;
                    out->mode = NAV_AVOID_DETOUR;
                    out->v = dv;
                    out->w = dw;
                    return;
                }
                avoid->replan_cooldown_timer_s = 0.50f;
            }
        }
        out->action = NAV_AVOID_ACTION_BRAKE;
        return;
    }

    /* 仅在停车距离内前方被障碍挡住或纯跟踪防撞触发时才切入局部动态避障；
     * 其余时间严格直通沿既定路线行驶，绝不主动动态改道。 */
    const float speed = fmaxf(0.0f, fmaxf(last_v, measured_v));
    const float decel = fminf(local_cfg.max_decel_mps2, NAV_BRAKE_DECEL_MPS2);
    const float stop_dist = speed * speed / (2.0f * decel) + NAV_BRAKE_REACTION_S * speed + NAV_BRAKE_MARGIN_M;
    const float stop_lookahead = fminf(NAV_BRAKE_LOOKAHEAD_M, fmaxf(0.30f, stop_dist));
    const float lookahead = avoid->mode == NAV_AVOID_PASS_THROUGH
                                ? stop_lookahead
                                : fmaxf(local_cfg.corridor_lookahead_m, stop_lookahead);
    const float blocked_s = corridor_first_blocked(path, profile, nearest, lookahead, fused_cost_fn, fused_ctx);
    const bool route_blocked = isfinite(blocked_s);
    const float blocked_dist = blocked_s - profile->s_m[nearest];
    const float handoff_margin = 0.04f + 0.03f * speed;
    const float rejoin_start = route_blocked
                                   ? fminf(local_cfg.max_rejoin_search_m,
                                           fmaxf(local_cfg.rejoin_lookahead_m, blocked_dist + 0.40f))
                                   : local_cfg.rejoin_lookahead_m;
    const float v_ref = profile->v_limit[nearest];

    if (avoid->mode == NAV_AVOID_PASS_THROUGH) {
        const bool need_avoid = tracker_blocked ||
                                (route_blocked && blocked_dist <= stop_lookahead + handoff_margin);
        if (!need_avoid) {
            out->action = NAV_AVOID_ACTION_PASS_THROUGH;
            out->mode = NAV_AVOID_PASS_THROUGH;
            return;
        }
        /* 发车即受阻时先比较可达绕路，避免在车头贴近障碍时试探性原地转向。 */
        if (!local_cfg.prefer_local_detour && route_blocked && !inside_obstacle && speed <= 0.04f &&
            profile->s_m[nearest] <= 0.10f && avoid->trail_count <= 1U) {
            avoid->mode = NAV_AVOID_SCAN;
            avoid->route_replan = true;
            avoid->scan_timer_s = 0.0f;
            out->action = NAV_AVOID_ACTION_BRAKE;
            out->mode = NAV_AVOID_SCAN;
            return;
        }
        float rx = pose.x, ry = pose.y;
        find_rejoin_point(path, profile, nearest, rejoin_start,
                          local_cfg.max_rejoin_search_m, fused_cost_fn, fused_ctx, &rx, &ry);
        float dv = 0.0f, dw = 0.0f;
        /* 高速巡航遇障必须先制动减速，只有已处于安全绕行速度区间才可直接切入圆弧绕障。 */
        if (!inside_obstacle && speed <= local_cfg.avoid_max_linear_mps + 0.05f &&
            select_detour_cmd(avoid, pose, rx, ry, v_ref, last_v, last_w, measured_v, dt,
                              fused_cost_fn, fused_ctx, &local_cfg, &dv, &dw)) {
            avoid->mode = NAV_AVOID_DETOUR;
            avoid->wait_timer_s = 0.0f;
            avoid->clear_timer_s = 0.0f;
            avoid->stuck_timer_s = 0.0f;
            avoid->detour_origin_valid = false;
            out->action = NAV_AVOID_ACTION_DRIVE;
            out->mode = NAV_AVOID_DETOUR;
            out->v = dv;
            out->w = dw;
            return;
        }
        avoid->mode = NAV_AVOID_WAIT;
        avoid->wait_timer_s = 0.0f;
        avoid->clear_timer_s = 0.0f;
        out->action = NAV_AVOID_ACTION_BRAKE;
        out->mode = NAV_AVOID_WAIT;
        return;
    }

    float rx = pose.x, ry = pose.y;
    find_rejoin_point(path, profile, nearest, rejoin_start,
                      local_cfg.max_rejoin_search_m, fused_cost_fn, fused_ctx, &rx, &ry);

    if (avoid->mode == NAV_AVOID_DETOUR) {
        if (!avoid->detour_origin_valid) {
            avoid->detour_origin = (Pose){pose.x, pose.y, path->points[nearest].theta};
            avoid->best_lateral_progress_m = 0.0f;
            avoid->best_progress_s = profile->s_m[nearest];
            avoid->turn_without_progress_rad = 0.0f;
            avoid->detour_origin_valid = true;
        }
        const float yaw_err = fabsf(wrap_angle(path->points[nearest].theta - pose.theta));
        if (!route_blocked && !tracker_blocked &&
            dist_to_path <= local_cfg.return_dist_m &&
            yaw_err <= local_cfg.return_yaw_rad) {
            avoid->clear_timer_s += dt;
            if (avoid->clear_timer_s >= local_cfg.clear_confirm_s) {
                avoid->mode = NAV_AVOID_PASS_THROUGH;
                avoid->side_bias = 0;
                avoid->clear_timer_s = 0.0f;
                avoid->stuck_timer_s = 0.0f;
                avoid->detour_origin_valid = false;
                out->action = NAV_AVOID_ACTION_PASS_THROUGH;
                out->mode = NAV_AVOID_PASS_THROUGH;
                return;
            }
        } else {
            avoid->clear_timer_s = 0.0f;
        }

        /* 向旁侧拓展通路也计入进展，明显后退或来回绕圈时保留超时兜底。 */
        const float dx = pose.x - avoid->detour_origin.x;
        const float dy = pose.y - avoid->detour_origin.y;
        const float c = cosf(avoid->detour_origin.theta);
        const float s = sinf(avoid->detour_origin.theta);
        const float lateral = fminf(fabsf(s * dx - c * dy), local_cfg.max_rejoin_search_m);
        const bool extending_detour = c * dx + s * dy >= -local_cfg.return_dist_m &&
                                     lateral > avoid->best_lateral_progress_m + 0.10f;
        const bool advancing = profile->s_m[nearest] > avoid->best_progress_s + 0.20f;
        if (advancing) {
            avoid->best_progress_s = profile->s_m[nearest];
            avoid->turn_without_progress_rad = 0.0f;
        } else {
            avoid->turn_without_progress_rad += yaw_step;
        }
        /* 连续转向约 240° 仍无沿路线进展时，及时制动并从停稳后的位姿重新规划。 */
        if (fabsf(avoid->turn_without_progress_rad) >= 4.2f) {
            avoid->mode = NAV_AVOID_SCAN;
            out->mode = NAV_AVOID_SCAN;
            out->action = NAV_AVOID_ACTION_REPLAN;
            return;
        }
        if (advancing || extending_detour) {
            avoid->best_lateral_progress_m = fmaxf(avoid->best_lateral_progress_m, lateral);
            avoid->stuck_timer_s = 0.0f;
        } else {
            avoid->stuck_timer_s += dt;
        }

        if (avoid->stuck_timer_s >= local_cfg.detour_stuck_timeout_s) {
            avoid->mode = NAV_AVOID_WAIT;
            avoid->wait_timer_s = local_cfg.wait_before_replan_s;
            avoid->clear_timer_s = 0.0f;
            if (avoid->replan_attempts < local_cfg.max_replan_attempts) {
                avoid->replan_attempts++;
            }
            avoid->side_bias = (int8_t)(-avoid->side_bias);
            avoid->replan_cooldown_timer_s = 0.60f;
        } else {
            float dv = 0.0f, dw = 0.0f;
            if (select_detour_cmd(avoid, pose, rx, ry, v_ref, last_v, last_w, measured_v, dt,
                                  fused_cost_fn, fused_ctx, &local_cfg, &dv, &dw) ||
                (!inside_obstacle && last_v <= 0.08f && fabsf(measured_v) <= 0.08f &&
                 select_pivot_cmd(avoid, pose, rx, ry, last_w, dt,
                                  fused_cost_fn, fused_ctx, &local_cfg, &dv, &dw))) {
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

    /* NAV_AVOID_WAIT：先制动停稳，若障碍仍挡路则优先启动局部动态绕障，确实走不出去再进入重扫兜底。 */
    out->action = NAV_AVOID_ACTION_BRAKE;
    out->mode = NAV_AVOID_WAIT;
    if (fabsf(measured_v) > 0.04f) {
        avoid->wait_timer_s = 0.0f;
        return;
    }
    avoid->wait_timer_s += dt;
    avoid->stuck_timer_s += dt;
    if (!route_blocked && !tracker_blocked && !inside_obstacle &&
        avoid->stuck_timer_s < local_cfg.detour_stuck_timeout_s &&
        short_arc_safe(pose, local_cfg.avoid_min_linear_mps, 0.0f, measured_v,
                       local_cfg.max_decel_mps2, fused_cost_fn, fused_ctx)) {
        avoid->clear_timer_s += dt;
        if (avoid->clear_timer_s >= 0.20f) {
            avoid->mode = NAV_AVOID_PASS_THROUGH;
            avoid->side_bias = 0;
            avoid->wait_timer_s = 0.0f;
            avoid->stuck_timer_s = 0.0f;
            avoid->clear_timer_s = 0.0f;
            avoid->detour_origin_valid = false;
            out->action = NAV_AVOID_ACTION_PASS_THROUGH;
            out->mode = NAV_AVOID_PASS_THROUGH;
            return;
        }
    } else if (!inside_obstacle && avoid->wait_timer_s >= 0.15f &&
               avoid->wait_timer_s < local_cfg.wait_before_replan_s &&
               avoid->stuck_timer_s < local_cfg.detour_stuck_timeout_s) {
        float dv = 0.0f, dw = 0.0f;
        if (select_detour_cmd(avoid, pose, rx, ry, v_ref, last_v, last_w, measured_v, dt,
                              fused_cost_fn, fused_ctx, &local_cfg, &dv, &dw) ||
            select_pivot_cmd(avoid, pose, rx, ry, last_w, dt,
                             fused_cost_fn, fused_ctx, &local_cfg, &dv, &dw)) {
            avoid->mode = NAV_AVOID_DETOUR;
            avoid->wait_timer_s = 0.0f;
            avoid->clear_timer_s = 0.0f;
            avoid->detour_origin_valid = false;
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

    if (avoid->wait_timer_s >= local_cfg.wait_before_replan_s) {
        avoid->mode = NAV_AVOID_SCAN;
        avoid->route_replan = route_blocked && !inside_obstacle;
        avoid->scan_timer_s = 0.0f;
    }

    out->mode = avoid->mode;
}

void NavLocalAvoid_NotifyReplan(NavLocalAvoid *avoid, bool succeeded, const NavLocalAvoidConfig *cfg)
{
    if (!avoid) return;
    avoid->wait_timer_s = 0.0f;
    avoid->stuck_timer_s = 0.0f;
    avoid->detour_origin_valid = false;
    avoid->clear_timer_s = 0.0f;
    avoid->scan_timer_s = 0.0f;
    avoid->stall_timer_s = 0.0f;
    avoid->stall_ref_valid = false;
    avoid->side_bias = 0;

    avoid->replan_attempts++;
    avoid->replan_cooldown_timer_s = cfg->replan_cooldown_s;
    if (succeeded) {
        avoid->mode = NAV_AVOID_PASS_THROUGH;
        avoid->recovery_checked = false;
        avoid->route_replan = false;
    } else if (avoid->route_replan) {
        avoid->mode = NAV_AVOID_SCAN;
    } else if (avoid->trail_count >= 2U && avoid->has_last_pose) {
        enter_backup(avoid, avoid->last_pose);
    } else {
        avoid->mode = NAV_AVOID_SCAN;
    }
}
