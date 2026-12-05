/**
 * @file nav_local_avoid.h
 * @brief 轻量级 DWB 多 Critic 轨迹打分绕障 + 碰障回溯倒车重扫重规划状态机（纯 C99）。
 */
#ifndef NAV_LOCAL_AVOID_H
#define NAV_LOCAL_AVOID_H

#include "nav_costmap.h"
#include "nav_velocity_profile.h"
#include <stdbool.h>
#include <stdint.h>

/** @brief 近期安全足迹面包屑容量（48 点 × 0.06 m ≈ 最近 2.8 m 无碰撞历史路径）。 */
#define NAV_AVOID_TRAIL_MAX 48

/** @brief 二维轨迹记忆点（米制地图坐标）。 */
typedef struct {
    float x;
    float y;
} NavAvoidPoint;

/** @brief 地图范围内尚未观测，绕行候选优先避开。 */
#define NAV_AVOID_COST_UNOBSERVED (NAV_COST_INSCRIBED - 1U)

/** @brief 查询碰撞及净空代价，保留 NAV_AVOID_COST_UNOBSERVED 表示未观测。 */
typedef uint8_t (*NavAvoidCostFn)(float x, float y, void *ctx);

/** @brief 动态避障状态机运行阶段（数值便于调试观测）。 */
typedef enum {
    NAV_AVOID_PASS_THROUGH = 0, /**< 走廊畅通，交由高速纯跟踪器直通运行。 */
    NAV_AVOID_DETOUR = 1,       /**< 走廊出现动态/新增障碍，局部轨迹采样绕行。 */
    NAV_AVOID_WAIT = 2,         /**< 近距受阻急刹等待让行。 */
    NAV_AVOID_BACKUP = 3,       /**< 触障/卡死，沿近期安全路径倒车退出障碍区。 */
    NAV_AVOID_SCAN = 4          /**< 停稳重扫雷达，再触发融合重规划。 */
} NavAvoidMode;

/** @brief 单周期避障决策动作指令。 */
typedef enum {
    NAV_AVOID_ACTION_PASS_THROUGH = 0, /**< 保持走原 RPP 路径跟踪。 */
    NAV_AVOID_ACTION_DRIVE = 1,        /**< 使用输出速度 (v, w)（含正向绕行与负向倒车）。 */
    NAV_AVOID_ACTION_BRAKE = 2,        /**< 直接下发底盘制动。 */
    NAV_AVOID_ACTION_REPLAN = 3,       /**< 请求融合局部障碍的全局重规划。 */
    NAV_AVOID_ACTION_BLOCKED = 4       /**< 局部脱困阶段结束，交给应用层制动等待和重规划。 */
} NavAvoidAction;

/** @brief 动态避障控制器参数。 */
typedef struct {
    float corridor_lookahead_m;   /**< 已脱离正常跟踪时用于判断通路是否恢复的前瞻长度（m）。 */
    float rejoin_lookahead_m;     /**< 绕行回归参考路径的最小前瞻弧长（m）。 */
    float max_rejoin_search_m;    /**< 回归点被占时继续沿路径前搜的最大弧长（m）。 */
    float avoid_max_linear_mps;   /**< 局部绕行最高线速度（m/s）。 */
    float avoid_min_linear_mps;   /**< 局部绕行低速试探档线速度（m/s）。 */
    float max_angular_vel_rps;    /**< 最大角速度约束（rad/s）。 */
    float wheel_track_m;          /**< 左右驱动轮距（m）。 */
    float max_wheel_linear_mps;   /**< 单轮极限线速度约束（m/s）。 */
    float max_accel_mps2;         /**< 线加速度限幅（m/s^2）。 */
    float max_decel_mps2;         /**< 常规线减速度限幅（m/s^2）。 */
    float max_angular_accel_rps2; /**< 角加速度限幅（rad/s^2）。 */
    float return_dist_m;          /**< 归队允许的最大路径偏离距离（m）。 */
    float return_yaw_rad;         /**< 归队允许的最大路径航向偏差（rad）。 */
    float clear_confirm_s;        /**< 持续畅通多少秒后切换回高速跟踪（s）。 */
    float wait_before_replan_s;   /**< 停稳等待多少秒后转入重规划/倒车脱困（s）。 */
    float detour_stuck_timeout_s; /**< 绕行无进展超时阈值（s）。 */
    float replan_cooldown_s;      /**< 两次自动重规划之间的最小冷却间隔（s）。 */
    uint8_t max_replan_attempts;  /**< 每轮局部脱困最多重规划次数，之后原地等待新通路。 */
    float trail_spacing_m;        /**< 记录安全轨迹点的空间间隔（m）。 */
    float backup_speed_mps;       /**< 脱困倒车线速度幅值（m/s）。 */
    float backup_settle_s;        /**< 发出制动后进入倒车前的最短等待（s）。 */
    float backup_min_dist_m;      /**< 单次倒车至少退出的安全距离（m）。 */
    float backup_max_dist_m;      /**< 单次倒车最大回退距离上限（m）。 */
    float backup_max_time_s;      /**< 单次倒车最长持续时间上限（s）。 */
    float route_replan_settle_s;  /**< 路线受阻后重规划前的停车确认时间（s）。 */
    float scan_settle_s;          /**< 倒车停稳后静置重扫雷达的时间（s）。 */
    float stall_timeout_s;        /**< 有速度指令但车体几乎不动时判定物理卡死的超时（s）。 */
    float progress_reset_m;       /**< 正常前行超过该距离后清零连续重规划计数（m）。 */
    bool prefer_local_detour;    /**< 短时定位失配时先尝试局部绕行。 */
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
    float turn_without_progress_rad; /**< 离开原路线后未向前推进时的累计转角。 */
    Pose detour_origin;             /**< 绕行起点及该处原路线航向。 */
    float best_lateral_progress_m;  /**< 已计入进展的最大绕行横向位移。 */
    bool detour_origin_valid;
    uint8_t replan_attempts;
    NavAvoidPoint trail[NAV_AVOID_TRAIL_MAX];
    uint16_t trail_count;
    float backup_origin_x;
    float backup_origin_y;
    float backup_traveled_m;
    float backup_timer_s;
    float backup_settle_timer_s;
    bool recovery_checked;         /**< 当前受阻阶段已尝试回退，留给重规划处理。 */
    bool escaping;                  /**< 起步或停车时车体落入膨胀区且无倒车足迹，正在低速驶出膨胀区。 */
    bool route_replan;              /**< 当前制动由前方原路线被占用触发。 */
    float scan_timer_s;
    float stall_ref_x;
    float stall_ref_y;
    float stall_timer_s;
    bool stall_ref_valid;
    float rev_last_v;
    float rev_last_w;
    Pose last_pose;
    bool has_last_pose;
} NavLocalAvoid;

/** @brief 单周期局部避障输出结果。 */
typedef struct {
    NavAvoidAction action;
    NavAvoidMode mode;
    float v;
    float w;
} NavAvoidOutput;

/**
 * @brief 填充面向赛道锥桶、静止/移动障碍及碰障自动倒车脱困的默认避障参数。
 * @param[out] cfg 待填充配置指针。
 */
void NavLocalAvoid_DefaultConfig(NavLocalAvoidConfig *cfg);

/**
 * @brief 重置避障状态机、历史安全轨迹与方向滞回记忆。
 * @param[out] avoid 状态机实例。
 */
void NavLocalAvoid_Reset(NavLocalAvoid *avoid);

/**
 * @brief 在安全位置记录一个历史轨迹面包屑，供后续碰障沿原路回退。
 * @param[in,out] avoid 状态机实例。
 * @param[in] pose 当前已确认无碰撞的地图位姿。
 */
void NavLocalAvoid_RecordSafePose(NavLocalAvoid *avoid, Pose pose);

/**
 * @brief 执行一个控制周期的走廊探测、局部绕行打分及碰障倒车-重扫-重规划状态推进。
 * @param[in,out] avoid 状态机实例。
 * @param[in] path 当前全局路径。
 * @param[in] profile 对应的速度曲线。
 * @param[in] pose 当前车体地图位姿。
 * @param[in] last_v 上一周期正向前行线速度（m/s）。
 * @param[in] last_w 上一周期正向前行角速度（rad/s）。
 * @param[in] measured_v 里程计测得的有符号车体线速度（m/s）。
 * @param[in] dt 控制周期（s）。
 * @param[in] tracker_blocked 本周期全局跟踪圆弧是否受阻，绕行时仅用于判断能否交还控制。
 * @param[in,out] io_target 路径点游标（在绕行推进期间保持单调前移）。
 * @param[in] fused_cost_fn 静态和实时观测的融合代价查询回调。
 * @param[in] fused_ctx 融合回调上下文。
 * @param[in] cfg 避障参数；为 NULL 时使用默认参数。
 * @param[out] out 本周期输出动作与速度指令。
 */
void NavLocalAvoid_Step(NavLocalAvoid *avoid, const NavPath *path,
                        const NavVelocityProfile *profile, Pose pose,
                        float last_v, float last_w, float measured_v, float dt,
                        bool tracker_blocked, unsigned *io_target,
                        NavAvoidCostFn fused_cost_fn, void *fused_ctx,
                        const NavLocalAvoidConfig *cfg, NavAvoidOutput *out);

/**
 * @brief 在应用层完成一次局部融合全局重规划后通知避障状态机。
 * @param[in,out] avoid 状态机实例。
 * @param[in] succeeded 重规划是否成功生成新路径；失败时保持制动等待重试，或沿安全路径后退。
 * @param[in] cfg 用于限制连续重规划的频率。
 */
void NavLocalAvoid_NotifyReplan(NavLocalAvoid *avoid, bool succeeded, const NavLocalAvoidConfig *cfg);

#endif
