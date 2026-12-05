/**
 * @file nav_local_map.h
 * @brief 以车体为中心的滚动局部代价地图（纯 C99、零动态分配）。
 * @details 在冻结的 SLAM 地图上临时叠加新增障碍和经雷达确认的空闲证据。
 */
#ifndef NAV_LOCAL_MAP_H
#define NAV_LOCAL_MAP_H

#include "nav_costmap.h"
#include <stdbool.h>
#include <stdint.h>

/** @brief 滚动局部窗口边长（128 格 × 0.04 m = 5.12 m）。 */
#define NAV_LOCAL_MAP_SIZE 128

/** @brief 滚动局部窗口总栅格数。 */
#define NAV_LOCAL_MAP_CELLS (NAV_LOCAL_MAP_SIZE * NAV_LOCAL_MAP_SIZE)

/** @brief 局部膨胀核最大半径（格）。 */
#define NAV_LOCAL_MAP_MAX_KERNEL_R 12

/** @brief 全局静态栅格状态，供局部窗口同步静态壁障。 */
typedef enum {
    NAV_LOCAL_STATIC_FREE = 0,     /**< 空闲或未确认占据的可通行栅格。 */
    NAV_LOCAL_STATIC_OCCUPIED = 1, /**< 静态地图确认的障碍物栅格。 */
    NAV_LOCAL_STATIC_OUTSIDE = 2   /**< 超出全局地图范围。 */
} NavLocalStaticState;

/**
 * @brief 按全局整数栅格下标查询静态地图状态的回调函数原型。
 * @param[in] gx 全局栅格列下标。
 * @param[in] gy 全局栅格行下标。
 * @param[in] ctx 调用方上下文。
 * @return 对应栅格的静态状态。
 */
typedef NavLocalStaticState (*NavLocalStaticQueryFn)(int gx, int gy, void *ctx);

/** @brief 滚动局部动态障碍地图参数。 */
typedef struct {
    float resolution;           /**< 栅格分辨率（m/格），须与全局建图一致。 */
    float min_range_m;          /**< 忽略近身车体反射的最小有效测距（m）。 */
    float max_range_m;          /**< 局部写入与射线清除的最大有效距离（m）。 */
    float inscribed_radius_m;   /**< 车体内切半径（m）。 */
    float inflation_radius_m;   /**< 局部障碍膨胀半径（m）。 */
    float cost_scaling_factor;  /**< 内切半径外代价值指数衰减系数（1/m）。 */
    uint8_t hit_increment;      /**< 单次雷达命中增加的占据置信度。 */
    uint8_t clear_decrement;    /**< 单条射线穿过的空闲栅格置信度衰减量。 */
    uint8_t confirm_threshold;  /**< 确认为有效动态障碍的置信度阈值。 */
    uint16_t decay_ms;          /**< 遮挡期记忆保持/超时遗忘时间（ms）。 */
    int recenter_cells;         /**< 触发局部窗口随车滚动平移的步长（格）。 */
} NavLocalMapConfig;

/** @brief 滚动局部代价地图运行时对象，由调用方静态持有。 */
typedef struct {
    NavLocalMapConfig cfg;
    float global_origin_x;
    float global_origin_y;
    int origin_gx;
    int origin_gy;
    bool initialized;
    bool has_origin;
    bool dyn_dirty;
    bool static_dirty;
    bool has_lidar_update;      /**< 窗口已融合至少一条有效雷达射线。 */
    NavLocalStaticQueryFn static_query;
    void *static_ctx;
    uint32_t last_rebuild_ms;
    uint32_t last_lidar_update_ms;
    uint32_t clearance_revision; /**< 有射线证实原占据栅格开始畅通时递增。 */
    int kernel_r;
    uint8_t kernel[(2 * NAV_LOCAL_MAP_MAX_KERNEL_R + 1) * (2 * NAV_LOCAL_MAP_MAX_KERNEL_R + 1)];
    uint8_t hit_conf[NAV_LOCAL_MAP_CELLS];
    uint16_t last_hit_ms[NAV_LOCAL_MAP_CELLS];
    uint8_t clear_count[NAV_LOCAL_MAP_CELLS];
    uint16_t last_clear_ms[NAV_LOCAL_MAP_CELLS];
    uint8_t dyn_cost[NAV_LOCAL_MAP_CELLS];
    uint8_t static_cost[NAV_LOCAL_MAP_CELLS];
    uint8_t active_bits[(NAV_LOCAL_MAP_CELLS + 7) / 8];
} NavLocalMap;

/**
 * @brief 填充适配 N10 雷达与 0.15 m 足迹差速底盘的局部代价图默认参数。
 * @param[out] cfg 待填充的配置指针。
 */
void NavLocalMap_DefaultConfig(NavLocalMapConfig *cfg);

/**
 * @brief 初始化滚动局部代价图并预计算局部膨胀核。
 * @param[out] lm 局部地图实例。
 * @param[in] global_origin_x 全局地图左下角 X 原点（m）。
 * @param[in] global_origin_y 全局地图左下角 Y 原点（m）。
 * @param[in] cfg 配置参数，传 NULL 时采用默认配置。
 * @return 参数有效并初始化成功返回 true。
 */
bool NavLocalMap_Init(NavLocalMap *lm, float global_origin_x, float global_origin_y,
                      const NavLocalMapConfig *cfg);

/**
 * @brief 清空全部局部动/静态缓存并复位窗口锚点。
 * @param[in,out] lm 局部地图实例。
 */
void NavLocalMap_Reset(NavLocalMap *lm);

/**
 * @brief 清除实时命中与空闲证据，恢复窗口的原始静态障碍。
 * @param[in,out] lm 局部地图实例。
 */
void NavLocalMap_ClearDynamic(NavLocalMap *lm);

/**
 * @brief 随车体位姿滚动窗口并同步局部静态膨胀代价。
 * @param[in,out] lm 局部地图实例。
 * @param[in] pose 当前车体地图位姿。
 * @param[in] query 静态地图只读查询回调，可为 NULL。
 * @param[in] ctx 回调上下文。
 * @param[in] force_full 是否强制重新投影静态层。
 */
void NavLocalMap_SyncStatic(NavLocalMap *lm, Pose pose,
                            NavLocalStaticQueryFn query, void *ctx, bool force_full);

/**
 * @brief 用一包或一帧雷达射线执行空闲射线清除与障碍命中累积。
 * @param[in,out] lm 局部地图实例。
 * @param[in] pose 该批射线对应的雷达/车体地图位姿。
 * @param[in] rays 相对车体航向的射线数组。
 * @param[in] count 射线数量。
 * @param[in] now_ms 当前毫秒时间戳。
 */
void NavLocalMap_UpdateRays(NavLocalMap *lm, Pose pose, const Ray *rays, int count, uint32_t now_ms);

/**
 * @brief 执行时间衰减并重算局部动态膨胀代价层（按需或 10 Hz 节流触发）。
 * @param[in,out] lm 局部地图实例。
 * @param[in] now_ms 当前毫秒时间戳。
 */
void NavLocalMap_RebuildDynamic(NavLocalMap *lm, uint32_t now_ms);

/** @brief 查询与全局地图对齐的栅格是否已被实时雷达确认为空闲。 */
bool NavLocalMap_IsStaticCleared(const NavLocalMap *lm, int gx, int gy);

/**
 * @brief 查询世界坐标 (x, y) 处的纯动态膨胀代价值。
 * @param[in] lm 局部地图实例。
 * @param[in] x 世界 X 坐标（m）。
 * @param[in] y 世界 Y 坐标（m）。
 * @return 动态代价值；未命中或超出局部窗口返回 NAV_COST_FREE。
 */
uint8_t NavLocalMap_GetDynamicCost(const NavLocalMap *lm, float x, float y);

/** @brief 查询该处车体是否会与已知静态障碍或重复命中的动态障碍相交。 */
bool NavLocalMap_HasConfirmedObstacle(const NavLocalMap *lm, float x, float y);

/**
 * @brief 查询世界坐标 (x, y) 处的融合代价值（max(static, dynamic)）。
 * @param[in] lm 局部地图实例。
 * @param[in] x 世界 X 坐标（m）。
 * @param[in] y 世界 Y 坐标（m）。
 * @param[out] in_window 是否落在滚动局部窗口内，可为 NULL。
 * @return 窗口内返回融合代价；窗口外返回 NAV_COST_FREE 并置 in_window=false。
 */
uint8_t NavLocalMap_GetFusedCost(const NavLocalMap *lm, float x, float y, bool *in_window);

/**
 * @brief 将当前已确认的局部动态膨胀障碍叠加到全局 NavCostmap 代价数组，供重规划使用。
 * @param[in] lm 局部地图实例。
 * @param[in,out] costs 全局代价数组（仅写局部动态更危险的格，不修改静态地图）。
 * @param[in] width 全局地图宽（格）。
 * @param[in] height 全局地图高（格）。
 * @param[in] resolution 全局地图分辨率（m/格）。
 * @param[in] origin_x 全局地图 X 原点（m）。
 * @param[in] origin_y 全局地图 Y 原点（m）。
 */
void NavLocalMap_OverlayOnCostmap(const NavLocalMap *lm, uint8_t *costs,
                                  int width, int height, float resolution,
                                  float origin_x, float origin_y);

#endif
