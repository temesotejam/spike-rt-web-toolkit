#ifndef ROUTE_HEADING_FUSION_H
#define ROUTE_HEADING_FUSION_H
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* Relative heading for route events. Compass/absolute map heading is not used.
 * Fuse increments, never switch absolute heading sources. The encoder serves
 * as the continuous fallback when a calibrated gyro sample is unavailable.
 * The first sample after a gap only establishes a new gyro reference. */
typedef struct {
    float yaw_deg;
    float rate_dps;
    float last_encoder_deg;
    float last_gyro_deg;
    uint32_t last_gyro_us;
    bool last_gyro_valid;
    bool gyro_used;
} route_heading_t;

static inline float route_heading_delta(float a, float b)
{
    return remainderf(a-b, 360.0f);
}

static inline void route_heading_reset(route_heading_t *h)
{
    *h = (route_heading_t){0};
}

static inline void route_heading_update(route_heading_t *h,
    float encoder_deg, float encoder_rate_dps,
    float gyro_deg, float gyro_rate_dps, uint32_t sample_us,
    bool gyro_valid, float weight)
{
    if (!isfinite(encoder_deg) || !isfinite(encoder_rate_dps)) {
        h->last_gyro_valid = false;
        h->gyro_used = false;
        h->rate_dps = 0.0f;
        return;
    }
    const float de = route_heading_delta(encoder_deg,h->last_encoder_deg);
    /* Reject implausible gyro spikes rather than changing route stage. The
     * 360 dps limit is intentionally well above nominal chassis yaw. */
    gyro_valid = gyro_valid && isfinite(gyro_deg) && isfinite(gyro_rate_dps) &&
        fabsf(gyro_rate_dps) <= 360.0f;
    /* If the sample was repeated or there was a long sample gap, do not
     * retroactively add gyro motion already covered by encoder fallback. */
    const uint32_t interval = sample_us-h->last_gyro_us;
    float w = 0.0f;
    float dg = de;
    if (gyro_valid && h->last_gyro_valid && interval > 0U && interval <= 30000U &&
        isfinite(weight)) {
        const float step = route_heading_delta(gyro_deg,h->last_gyro_deg);
        if (isfinite(step) && fabsf(step) <= 1.0f + 360.0f*interval*1e-6f) {
            dg = step;
            w = fmaxf(0.0f,fminf(1.0f,weight));
        } else {
            gyro_valid = false;
        }
    }
    h->yaw_deg += de + w*(dg-de);
    h->rate_dps = w > 0.0f ? encoder_rate_dps + w*(gyro_rate_dps-encoder_rate_dps) : encoder_rate_dps;
    h->last_encoder_deg = encoder_deg;
    /* Repeat samples are invalid as a new reference for the next delta. */
    h->last_gyro_valid = gyro_valid && interval > 0U;
    h->last_gyro_deg = gyro_deg;
    h->last_gyro_us = sample_us;
    h->gyro_used = w > 0.0f;
}
#endif
