/** @file app_navigation_plan.h
 *  @brief 车载规划参数、局部动态代价图适配与底盘足迹检查。
 */
#ifndef APP_NAVIGATION_PLAN_H
#define APP_NAVIGATION_PLAN_H

#include "app_global_plan.h"
#include "nav_local_map.h"
#include "nav_velocity_profile.h"

extern NavVelocityProfile g_nav_profile;        /**< 最近一次规划生成的前/后向速度曲线。 */
extern NavVelocityProfileConfig g_nav_vel_config; /**< 车载竞速速度规划参数（可调参）。 */
extern NavLocalMap g_nav_local_map;             /**< 滚动局部动态代价图。 */
extern NavLocalMapConfig g_nav_local_map_cfg;   /**< 局部动态障碍层参数（可调参）。 */
extern bool g_nav_dynamic_avoid_enabled;        /**< 动态避障总开关（关闭可做 A/B 对比）。 */

/** @brief 地图上的圆形车体足迹检查结果。 */
typedef enum {
    NAV_FOOTPRINT_CLEAR, // 圆形车体足迹范围内均为可通行区域。
    NAV_FOOTPRINT_BLOCKED, // 圆形车体足迹与障碍物发生碰撞
    NAV_FOOTPRINT_OUTSIDE // 圆形车体足迹超出了地图有效范围。
} NavFootprint;

/** @brief 初始化或完全复位滚动局部动态代价图。 */
void App_NavigationPlan_ResetLocalMap(void);

/** @brief 清空局部实时障碍和空闲观测，保留静态地图。 */
void App_NavigationPlan_ClearLocalDynamic(void);

/** @brief 随当前位姿滚动局部窗口并刷新局部动态/静态融合代价。 */
void App_NavigationPlan_SyncLocalMap(Pose pose, uint32_t now_ms, bool force_static);

/** @brief 累积实时雷达射线，控制周期通过 SyncLocalMap 统一刷新膨胀代价。 */
void App_NavigationPlan_OnLidarRays(Pose pose, const Ray *rays, int count, uint32_t now_ms);

/** @brief 查询世界坐标 (x, y) 处静态地图和实时观测的融合代价（0~255）。 */
uint8_t App_NavigationPlan_QueryFusedCost(float x, float y);

/** @brief 查询世界坐标 (x, y) 处的纯动态障碍代价值（0~255）。 */
uint8_t App_NavigationPlan_QueryDynamicCost(float x, float y);

/**
 * @brief 检查地图坐标 (x, y) 处的车体足迹（含已开启的局部动态层），单位为米。
 * @note 未知格的通行策略由规划器处理。此处检查地图边界及已确认的动/静态障碍。
 */
NavFootprint App_NavigationPlan_CheckFootprint(float x, float y);

/** @brief 按半格间距检查两点及之间的车体足迹，坐标单位为米。 */
NavFootprint App_NavigationPlan_CheckSegment(float x, float y, float to_x, float to_y);

/** @brief 检查行驶中接入的线段，要求处于实时窗口内且已经建图观测。 */
NavFootprint App_NavigationPlan_CheckKnownSegment(float x, float y, float to_x, float to_y);

/**
 * @brief 从当前车体位姿规划到地图点 (x, y)，并检查各段足迹。
 * @param[in] x 目标横坐标，单位为米。
 * @param[in] y 目标纵坐标，单位为米。
 * @param[out] path 成功时写入原始路线，失败时点数为零。
 * @return 规划结果。终点航向沿最后一段路径方向。
 * @note 仅在底盘已请求制动时由建图线程调用，工作区与地图发布分时使用。
 */
NavPlanResult App_NavigationPlan_Create(float x, float y, NavPath *path);

/**
 * @brief 从当前车体位姿执行全局规划，可融合局部实时障碍和空闲观测。
 * @param[in] x 目标横坐标，单位为米。
 * @param[in] y 目标纵坐标，单位为米。
 * @param[in] include_local 是否在 NavFn 代价图与足迹校验中使用实时观测。
 * @param[out] path 生成的平滑路径及同步更新的 g_nav_profile。
 * @return 规划结果。
 */
NavPlanResult App_NavigationPlan_CreateWithLocal(float x, float y, bool include_local, NavPath *path);

#endif
