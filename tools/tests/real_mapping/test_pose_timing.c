#include "pose_timing.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void test_mapping_waits_for_odom_batch(void)
{
    TimedPose history[6] = {
        {100000, {.x = 0.00f, .yaw = 0.00f}},
        {110000, {.x = 0.01f, .yaw = 0.02f}},
        {120000, {.x = 0.02f, .yaw = 0.04f}},
        {130000, {.x = 0.03f, .yaw = 0.06f}},
        {140000, {.x = 0.04f, .yaw = 0.08f}},
        {150000, {.x = 0.05f, .yaw = 0.10f}},
    };
    Stm32PoseDef pose;
    const uint64_t packet_time = 145000;
    /* Before the next burst, the old path uses the pose from 45 ms earlier. */
    assert(pose_history_at(history, 6, 1, packet_time, 500000, &pose) && pose.x == 0.0f);
    assert(pose_history_bracket(history, 6, 0, packet_time, 30000, &pose) == POSE_LOOKUP_WAIT);
    assert(pose_history_bracket(history, 6, 1, packet_time, 30000, &pose) == POSE_LOOKUP_WAIT);
    assert(pose_history_bracket(history, 6, 6, packet_time, 30000, &pose) == POSE_LOOKUP_READY);
    assert(fabsf(pose.x - 0.045f) < 1e-6f && fabsf(pose.yaw - 0.09f) < 1e-6f);

    history[0] = (TimedPose){200000, {.x = 0.10f}};
    assert(pose_history_bracket(history, 6, 7, 105000, 30000, &pose) == POSE_LOOKUP_UNAVAILABLE);
    assert(pose_history_bracket(history, 6, 7, 170000, 30000, &pose) == POSE_LOOKUP_UNAVAILABLE);
    assert(pose_history_bracket(history, 6, 7, 200000, 30000, &pose) == POSE_LOOKUP_READY);
    assert(pose.x == 0.10f);
}

static void test_navigation_motion_samples(void)
{
    const TimedPose history[] = {
        {100000, {.timestamp = UINT32_MAX - 9U, .x = 0.00f}},
        {110000, {.timestamp = 0U, .x = 0.01f}},
        {120000, {.timestamp = 10U, .x = 0.02f}},
        {120000, {.timestamp = 10U, .x = 0.02f}},
        {300000, {.timestamp = 190U, .x = 0.02f}},
    };
    OdomMotion motion;
    assert(pose_history_motion(history, 5, 1, 100000, 150000, &motion) == ODOM_MOTION_WAIT);
    assert(pose_history_motion(history, 5, 4, 140000, 150000, &motion) == ODOM_MOTION_READY);
    assert(fabsf(motion.linear_mps - 1.0f) < 1e-5f && motion.sample_us == 120000);
    assert(pose_history_motion(history, 5, 4, 271000, 150000, &motion) == ODOM_MOTION_STALE);
    assert(pose_history_motion(history, 5, 5, 310000, 150000, &motion) == ODOM_MOTION_WAIT);
}

static void test_navigation_pose_extrapolation(void)
{
    const TimedPose history[] = {
        {100000, {.x = 0.00f, .y = 0.00f, .yaw = 3.10f}},
        {110000, {.x = 0.01f, .y = 0.00f, .yaw = 3.11f}},
        {120000, {.x = 0.02f, .y = 0.00f, .yaw = 3.12f}},
    };
    Stm32PoseDef pose;
    /* 1.0 m/s 行驶且等待下一个 40 ms DMA 批时，前推 40 ms 应预测到 x=0.06 m，消除 4 cm 锯齿滞后。 */
    assert(pose_history_predict_at(history, 3, 3, 160000, 500000, 60000, &pose));
    assert(fabsf(pose.x - 0.06f) < 1e-5f && fabsf(pose.y) < 1e-5f);
    assert(fabsf(atan2f(sinf(pose.yaw - (-3.1231853f)), cosf(pose.yaw - (-3.1231853f)))) < 1e-3f);
    /* 超出 max_extrap_us 时钳位到 60 ms，避免里程计断联后无限外推。 */
    assert(pose_history_predict_at(history, 3, 3, 250000, 500000, 60000, &pose));
    assert(fabsf(pose.x - 0.08f) < 1e-5f);
    /* 历史区间内仍走精确插值。 */
    assert(pose_history_predict_at(history, 3, 3, 115000, 500000, 60000, &pose));
    assert(fabsf(pose.x - 0.015f) < 1e-5f);
}

int main(void)
{
    assert(stream_time_before_end(1000000, 1152, 115200) == 900000);
    assert(stream_time_before_end(1, 100, 115200) == 0);
    PoseClock clock = {0};
    uint64_t shift;
    bool reset;
    assert(pose_clock_observe(&clock, 1000, 200000, &shift, &reset) == 200000 && !shift && !reset);
    /* A later sample in the same batch reveals 19 ms of queue delay. */
    assert(pose_clock_observe(&clock, 1020, 201000, &shift, &reset) == 201000 && shift == 19000);
    assert(pose_clock_observe(&clock, 1040, 300000, &shift, &reset) == 221000 && !shift);
    assert(pose_clock_observe(&clock, 1, 400000, &shift, &reset) == 400000 && reset);
    clock = (PoseClock){0};
    pose_clock_observe(&clock, UINT32_MAX - 9U, 100000, &shift, &reset);
    assert(pose_clock_observe(&clock, 10, 120000, &shift, &reset) == 120000 && !reset);
    TimedPose history[3] = {
        {100000, {.x = 0, .y = 1, .yaw = 3.12413936f}},
        {200000, {.x = 2, .y = 5, .yaw = -3.12413936f}},
        {300000, {.x = 4, .y = 9, .yaw = -3.0f}},
    };
    Stm32PoseDef pose;
    assert(pose_history_at(history, 3, 3, 150000, 500000, &pose));
    assert(fabsf(pose.x - 1) < 1e-5f && fabsf(pose.y - 3) < 1e-5f);
    assert(fabsf(fabsf(pose.yaw) - 3.14159265f) < 1e-4f);
    assert(pose_history_at(history, 3, 3, 350000, 500000, &pose) && pose.x == 4);
    assert(!pose_history_at(history, 3, 3, 900000, 500000, &pose));
    assert(!pose_history_at(history, 3, 3, 50000, 500000, &pose));
    history[0] = (TimedPose){400000, {.x = 6}};
    assert(pose_history_at(history, 3, 4, 350000, 500000, &pose));
    assert(fabsf(pose.x - 5) < 1e-5f);
    test_mapping_waits_for_odom_batch();
    test_navigation_motion_samples();
    test_navigation_pose_extrapolation();
    puts("pose timing tests passed");
}
