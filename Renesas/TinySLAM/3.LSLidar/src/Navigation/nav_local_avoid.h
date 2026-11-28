/**
 * @file nav_local_avoid.h
 * @brief 轻量级 DWB 多 Critic 轨迹打分绕障 + 急刹等待让行 + 触发重规划状态机（纯 C99）。
 */
#ifndef NAV_LOCAL_AVOID_H
#define NAV_LOCAL_AVOID_H

#include "nav_costmap.h"
#include "nav_velocity_profile.h"
#include <stdbool.h>
#include <stdint.h>

/** @brief 查询世界坐标 (x, y) 处代价值的回调函数原型，与底层存储解耦。 */
typedef uint8_t (*NavAvoidCostFn)(float x, float y, void *ctx);

/** @brief 动态避障状态机运行阶段（数值便于调试观测）。 */
typedef enum {
    NAV_AVOID_PASS_THROUGH = 0, /**< 走廊畅通，交由高速纯跟踪器直通运行。 */
    NAV_AVOID_DETOUR = 1,       /**< 走廊出现动态/新增障碍，局部轨迹采样绕行。 */
    NAV_AVOID_WAIT = 2          /**< 近距受阻急刹等待让行，超时触发全局重规划。 */
} NavAvoidMode;

/** @brief 单周期避障决策动作指令。 */
typedef enum {
    NAV_AVOID_ACTION_PASS_THROUGH = 0, /**< 保持走原 RPP 路径跟踪。 */
    NAV_AVOID_ACTION_DRIVE = 1,        /**< 使用输出的局部绕行速度 (v, w)。 */
    NAV_AVOID_ACTION_BRAKE = 2,        /**< 平顺 AEB 减速/原地停稳等待。 */
    NAV_AVOID_ACTION_REPLAN = 3,       /**< 让行超时，请求融合局部障碍的重规划。 */
    NAV_AVOID_ACTION_BLOCKED = 4       /**< 多次重规划仍无可行通道，报错停车。 */
} NavAvoidAction;

/** @brief 动态避障控制器参数。 */
typedef struct {
    float corridor_lookahead_m;   /**< 全局路径前向动态障碍检测走廊长度（m）。 */
    float rejoin_lookahead_m;     /**< 绕行回归参考路径的最小前瞻弧长（m）。 */
    float max_rejoin_search_m;    /**< 回归点被占时继续沿路径前搜的最大弧长（m）。 */
    float avoid_max_linear_mps;   /**< 局部绕行最高线速度（m/s）。 */
    float avoid_min_linear_mps;   /**< 局部绕行低速试探档线速度（m/s）。 */
    float max_angular_vel_rps;    /**< 最大角速度约束（rad/s）。 */
    float wheel_track_m;          /**< 左右驱动轮距（m）。 */
    float max_wheel_linear_mps;   /**< 单轮极限线速度约束（m/s）。 */
    float max_accel_mps2;         /**< 线加速度限幅（m/s^2）。 */
    float max_decel_mps2;         /**< 常规线减速度限幅（m/s^2）。 */
    float aeb_decel_mps2;         /**< 紧急避撞 AEB 减速度（m/s^2）。 */
    float max_angular_accel_rps2; /**< 角加速度限幅（rad/s^2）。 */
    float return_dist_m;          /**< 归队允许的最大路径偏离距离（m）。 */
    float return_yaw_rad;         /**< 归队允许的最大路径航向偏差（rad）。 */
    float clear_confirm_s;        /**< 持续畅通多少秒后切换回高速跟踪（s）。 */
    float wait_before_replan_s;   /**< 停稳等待多少秒后触发融合重规划（s）。 */
    float detour_stuck_timeout_s; /**< 绕行无进展超时转等待/重规划时间（s）。 */
    float replan_cooldown_s;      /**< 两次自动重规划之间的最小冷却间隔（s）。 */
    uint8_t max_replan_attempts;  /**< 连续自动重规划最大次数上限。 */
} NavLocalAvoidConfig;

/** @brief 动态避障器运行时状态。 */
typedef struct {
    NavAvoidMode mode;
    int8_t side_bias;               /**< 绕行方向记忆：+1 左绕，-1 右绕，0 中性。 */
    float clear_timer_s;
    float wait_timer_s;
    float stuck_timer_s;
    float replan_cooldown_timer_s;
    float best_progress_s;
    uint8_t replan_attempts;
} NavLocalAvoid;

/** @brief 单周期局部避障输出结果。 */
typedef struct {
    NavAvoidAction action;
    NavAvoidMode mode;
    float v;
    float w;
} NavAvoidOutput;

/**
 * @brief 填充面向赛道临时锥桶/箱子及移动障碍的默认避障参数。
 * @param[out] cfg 待填充配置指针。
 */
void NavLocalAvoid_DefaultConfig(NavLocalAvoidConfig *cfg);

/**
 * @brief 重置避障状态机与方向滞回记忆。
 * @param[out] avoid 状态机实例。
 */
void NavLocalAvoid_Reset(NavLocalAvoid *avoid);

/**
 * @brief 执行一个控制周期的走廊探测、局部候选圆弧打分与让行/重规划状态推进。
 * @param[in,out] avoid 状态机实例。
 * @param[in] path 当前全局路径。
 * @param[in] profile 对应的速度曲线。
 * @param[in] pose 当前车体地图位姿。
 * @param[in] last_v 上一周期实际下发线速度（m/s）。
 * @param[in] last_w 上一周期实际下发角速度（rad/s）。
 * @param[in] dt 控制周期（s）。
 * @param[in] tracker_blocked 本周期纯跟踪圆弧检查是否已经触障。
 * @param[in,out] io_target 路径点游标（在绕行推进期间保持单调前移）。
 * @param[in] fused_cost_fn 静态∪动态融合代价查询回调。
 * @param[in] fused_ctx 融合回调上下文。
 * @param[in] dyn_cost_fn 纯动态代价查询回调，用于判断走廊是否被新增障碍侵入。
 * @param[in] dyn_ctx 动态回调上下文。
 * @param[in] cfg 避障参数；为 NULL 时使用默认参数。
 * @param[out] out 本周期输出动作与速度指令。
 */
void NavLocalAvoid_Step(NavLocalAvoid *avoid, const NavPath *path,
                        const NavVelocityProfile *profile, Pose pose,
                        float last_v, float last_w, float dt,
                        bool tracker_blocked, unsigned *io_target,
                        NavAvoidCostFn fused_cost_fn, void *fused_ctx,
                        NavAvoidCostFn dyn_cost_fn, void *dyn_ctx,
                        const NavLocalAvoidConfig *cfg, NavAvoidOutput *out);

/**
 * @brief 在应用层完成一次局部融合全局重规划后通知避障状态机复位计时器。
 * @param[in,out] avoid 状态机实例。
 * @param[in] succeeded 重规划是否成功生成新路径。
 */
void NavLocalAvoid_NotifyReplan(NavLocalAvoid *avoid, bool succeeded);

#endif
