#include "fast_log.h"

#include <math.h>

#define FAST_LOG_CAP 3000u          // [design] 3 s at 1 kHz = 24 KB of the 128 KB RAM; one ramp segment + stops

static fast_log_rec_t buf[FAST_LOG_CAP];
static volatile uint32_t count;
static volatile uint32_t target;
static volatile bool armed;

uint32_t fast_log_arm(uint32_t n)
{
    armed = false;                  // stop pushes while the counters change
    if (n > FAST_LOG_CAP) {
        n = FAST_LOG_CAP;
    }
    count = 0u;
    target = n;
    armed = n > 0u;
    return n;
}

int16_t fast_log_10um(float mm)
{
    if (isnan(mm)) {
        return INT16_MIN;
    }
    float v = mm * 100.0f;
    if (v > 32767.0f) {
        return INT16_MAX;
    }
    if (v < -32767.0f) {
        return -32767;
    }
    return (int16_t)lroundf(v);
}

void fast_log_push(uint16_t pot_raw, float x_mm, float xr_mm, float u)
{
    if (!armed) {
        return;
    }
    uint32_t i = count;
    if (i >= target || i >= FAST_LOG_CAP) {
        armed = false;
        return;
    }
    buf[i].pot_raw = pot_raw;
    buf[i].x_10um = fast_log_10um(x_mm);
    buf[i].xr_10um = fast_log_10um(xr_mm);
    float d = isnan(u) ? 0.0f : fminf(fmaxf(u, -1.0f), 1.0f) * 1000.0f;
    buf[i].duty_milli = (int16_t)lroundf(d);
    count = i + 1u;
    if (count >= target) {
        armed = false;
    }
}

bool fast_log_armed(void)
{
    return armed;
}

uint32_t fast_log_count(void)
{
    return count;
}

bool fast_log_get(uint32_t i, fast_log_rec_t *out)
{
    if (out == 0 || i >= count) {
        return false;
    }
    *out = buf[i];
    return true;
}

uint32_t fast_log_capacity(void)
{
    return FAST_LOG_CAP;
}
