#ifndef POSE_TIMING_H
#define POSE_TIMING_H

#include "link_stm32.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Estimate a position in an 8N1 stream from the DMA block-completion time.
 * This assumes bytes arrived back-to-back; sender and interrupt delays remain. */
static inline uint64_t stream_time_before_end(uint64_t block_end_us, size_t bytes_after, uint32_t baud)
{
    if (baud == 0U) return block_end_us;
    uint64_t elapsed = ((uint64_t) bytes_after * 10000000ULL + baud / 2U) / baud;
    return elapsed < block_end_us ? block_end_us - elapsed : 0U;
}

static inline Stm32PoseDef pose_interpolate(const Stm32PoseDef *a, const Stm32PoseDef *b, float t)
{
    Stm32PoseDef result = *a;
    result.x = a->x + (b->x - a->x) * t;
    result.y = a->y + (b->y - a->y) * t;
    float delta = atan2f(sinf(b->yaw - a->yaw), cosf(b->yaw - a->yaw));
    result.yaw = atan2f(sinf(a->yaw + t * delta), cosf(a->yaw + t * delta));
    return result;
}

typedef struct { uint64_t receive_us; Stm32PoseDef pose; } TimedPose;

typedef enum {
    POSE_LOOKUP_WAIT,
    POSE_LOOKUP_UNAVAILABLE,
    POSE_LOOKUP_READY
} PoseLookupResult;

typedef enum {
    ODOM_MOTION_STALE,
    ODOM_MOTION_WAIT,
    ODOM_MOTION_READY
} OdomMotionStatus;

typedef struct {
    float linear_mps;
    uint64_t sample_us;
} OdomMotion;

typedef struct {
    bool initialized;
    uint32_t base_ms;
    uint32_t previous_ms;
    int64_t offset_us;
} PoseClock;

/* The minimum observed arrival offset estimates the clock offset plus the
 * minimum transport delay. Signed 32-bit deltas handle millisecond wrap. */
static inline uint64_t pose_clock_observe(PoseClock *clock, uint32_t sample_ms,
                                          uint64_t arrival_us, uint64_t *shift_us, bool *reset)
{
    *shift_us = 0;
    *reset = clock->initialized && (int32_t)(sample_ms - clock->previous_ms) < 0;
    if (!clock->initialized || *reset) {
        clock->initialized = true;
        clock->base_ms = sample_ms;
        clock->offset_us = (int64_t)arrival_us;
    }
    clock->previous_ms = sample_ms;
    int64_t relative_us = (int64_t)(int32_t)(sample_ms - clock->base_ms) * 1000;
    int64_t candidate = (int64_t)arrival_us - relative_us;
    if (candidate < clock->offset_us) {
        *shift_us = (uint64_t)(clock->offset_us - candidate);
        clock->offset_us = candidate;
    }
    int64_t mapped = clock->offset_us + relative_us;
    return mapped > 0 ? (uint64_t)mapped : 0U;
}

static inline bool pose_history_at(const TimedPose *history, uint32_t capacity, uint32_t total,
                                   uint64_t time_us, uint64_t max_age_us, Stm32PoseDef *out)
{
    if (!history || !capacity || !out) return false;
    uint32_t count = total < capacity ? total : capacity;
    const TimedPose *after = NULL;
    for (uint32_t i = 0; i < count; ++i) {
        const TimedPose *entry = &history[(total - 1U - i) % capacity];
        if (entry->receive_us <= time_us) {
            if (time_us - entry->receive_us > max_age_us) return false;
            if (after && after->receive_us > entry->receive_us &&
                after->receive_us - entry->receive_us <= max_age_us) {
                float fraction = (float)(time_us - entry->receive_us) /
                                 (float)(after->receive_us - entry->receive_us);
                *out = pose_interpolate(&entry->pose, &after->pose, fraction);
            } else {
                *out = entry->pose;
            }
            return true;
        }
        after = entry;
    }
    return false;
}

/* Use raw samples from the sender, including samples delivered in the same DMA batch.
 * A repeated timestamp cannot be used as evidence that feedback is still updating. */
static inline OdomMotionStatus pose_history_motion(const TimedPose *history, uint32_t capacity,
                                                   uint32_t total, uint64_t now_us,
                                                   uint64_t max_age_us, OdomMotion *out)
{
    const uint32_t count = total < capacity ? total : capacity;
    if (!count) return ODOM_MOTION_STALE;

    const TimedPose *latest = &history[(total - 1U) % capacity];
    if (latest->receive_us > now_us || now_us - latest->receive_us > max_age_us) return ODOM_MOTION_STALE;
    const Stm32PoseDef *current = &latest->pose;
    for (uint32_t i = 1; i < count; ++i) {
        const TimedPose *entry = &history[(total - 1U - i) % capacity];
        if (entry->receive_us > now_us || now_us - entry->receive_us > max_age_us) break;
        const Stm32PoseDef *earlier = &entry->pose;
        const uint32_t elapsed_ms = current->timestamp - earlier->timestamp;
        /* Use at least 20 ms to reduce noise from quantized encoder counts. */
        if (elapsed_ms < 20U) continue;
        if (elapsed_ms > max_age_us / 1000U) break;
        const float dx = current->x - earlier->x, dy = current->y - earlier->y;
        const float v = (dx * cosf(current->yaw) + dy * sinf(current->yaw)) * 1000.0f / (float)elapsed_ms;
        if (!isfinite(v) || !isfinite(earlier->yaw)) break;
        *out = (OdomMotion){.linear_mps = v, .sample_us = latest->receive_us};
        return ODOM_MOTION_READY;
    }
    return ODOM_MOTION_WAIT;
}

/* For mapping, only accept an exact sample or interpolate across a short gap. */
static inline PoseLookupResult pose_history_bracket(const TimedPose *history, uint32_t capacity,
                                                     uint32_t total, uint64_t time_us,
                                                     uint64_t max_gap_us, Stm32PoseDef *out)
{
    uint32_t count = total < capacity ? total : capacity;
    if (count == 0U || history[(total - 1U) % capacity].receive_us < time_us) {
        return POSE_LOOKUP_WAIT;
    }
    const TimedPose *after = NULL;
    for (uint32_t i = 0; i < count; ++i) {
        const TimedPose *before = &history[(total - 1U - i) % capacity];
        if (before->receive_us == time_us) {
            *out = before->pose;
            return POSE_LOOKUP_READY;
        }
        if (before->receive_us < time_us) {
            uint64_t gap = after->receive_us - before->receive_us;
            if (gap > max_gap_us) return POSE_LOOKUP_UNAVAILABLE;
            float fraction = (float)(time_us - before->receive_us) / (float)gap;
            *out = pose_interpolate(&before->pose, &after->pose, fraction);
            return POSE_LOOKUP_READY;
        }
        after = before;
    }
    return POSE_LOOKUP_UNAVAILABLE;
}

#endif
