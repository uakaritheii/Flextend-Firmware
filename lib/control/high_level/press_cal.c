#include "press_cal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool params_ok(const press_cal_params_t *p)
{
    return p != NULL && isfinite(p->f_min_n) && isfinite(p->f_max_n) && p->f_min_n > 0.0f &&
           p->f_min_n < p->f_max_n && isfinite(p->plateau_frac) && p->plateau_frac > 0.0f &&
           p->plateau_frac < 1.0f && p->min_samples >= 1u && p->min_samples <= PRESS_CAL_MAX_SAMPLES;
}

void press_cal_start(press_cal_t *c, const press_cal_params_t *p)
{
    if (c == NULL) {
        return;
    }
    memset(c, 0, sizeof(*c));
    if (!params_ok(p)) {
        c->bad = true;
        return;
    }
    c->p = *p;
}

void press_cal_add(press_cal_t *c, float f_n)
{
    if (c == NULL || c->bad) {
        return;
    }
    if (!isfinite(f_n)) {
        c->bad = true;                  // a NaN reading spoils the capture: do it again
        return;
    }
    if (c->n < PRESS_CAL_MAX_SAMPLES) {
        c->s[c->n++] = f_n;
    }
}

press_cal_status_t press_cal_result(const press_cal_t *c, float *f_full_n)
{
    if (c == NULL || f_full_n == NULL || c->bad || c->n == 0u) {
        return PRESS_CAL_BAD;
    }
    float peak = c->s[0];
    for (uint32_t i = 1; i < c->n; i++) {
        if (c->s[i] > peak) {
            peak = c->s[i];
        }
    }
    if (peak < c->p.f_min_n) {
        return PRESS_CAL_NO_PRESS;
    }
    float level = c->p.plateau_frac * peak;
    float v[PRESS_CAL_MAX_SAMPLES];
    uint32_t m = 0;
    for (uint32_t i = 0; i < c->n; i++) {
        if (c->s[i] >= level) {
            v[m++] = c->s[i];
        }
    }
    if (m < c->p.min_samples) {
        return PRESS_CAL_TOO_SHORT;
    }
    for (uint32_t i = 1; i < m; i++) {  // insertion sort, <= 64 values, main loop only
        float x = v[i];
        int32_t j = (int32_t)i - 1;
        while (j >= 0 && v[j] > x) {
            v[j + 1] = v[j];
            j--;
        }
        v[j + 1] = x;
    }
    float med = (m % 2u) ? v[m / 2u] : 0.5f * (v[m / 2u - 1u] + v[m / 2u]);
    if (med > c->p.f_max_n) {
        return PRESS_CAL_TOO_HARD;
    }
    if (med < c->p.f_min_n) {
        return PRESS_CAL_NO_PRESS;
    }
    *f_full_n = med;
    return PRESS_CAL_OK;
}
