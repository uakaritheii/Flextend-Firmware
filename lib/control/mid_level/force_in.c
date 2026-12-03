#include "force_in.h"

#include <math.h>
#include <stddef.h>

force_in_fault_t force_in_check(float f_n, bool saturated, const force_in_params_t *p)
{
    if (p == NULL || !isfinite(p->cutoff_n) || p->cutoff_n <= 0.0f) {
        return FORCE_IN_FAULT_BAD_PARAMS;
    }
    if (!isfinite(f_n)) {
        return FORCE_IN_FAULT_NOT_FINITE;
    }
    if (saturated) {
        return FORCE_IN_FAULT_SATURATED;
    }
    // Cutoff on the raw force, touched or not. Guards the input, not the finger (bench disc).
    if (f_n > p->cutoff_n) {
        return FORCE_IN_FAULT_CUTOFF;
    }
    return FORCE_IN_OK;
}

float force_in_shape(float f_n, bool touched, float deadband_n)
{
    if (!touched || !isfinite(f_n) || !isfinite(deadband_n) || deadband_n < 0.0f) {
        return 0.0f;
    }
    float f = f_n - deadband_n;
    return f > 0.0f ? f : 0.0f;
}

bool force_in_idle_ok(float f_n, float max_n)
{
    return isfinite(f_n) && isfinite(max_n) && max_n > 0.0f && fabsf(f_n) < max_n;
}

bool force_in_touched(uint16_t fsr_raw, uint16_t threshold_raw)
{
    return fsr_raw > threshold_raw;
}

void force_in_stale_init(force_in_stale_t *s, uint32_t count)
{
    if (s != NULL) {
        s->last_count = count;
        s->ticks_same = 0;
    }
}

force_in_fault_t force_in_stale_step(force_in_stale_t *s, uint32_t count, uint32_t max_ticks)
{
    if (s == NULL || max_ticks == 0u) {
        return FORCE_IN_FAULT_BAD_PARAMS;
    }
    if (count != s->last_count) {           // != so a counter wrap still counts as a change
        s->last_count = count;
        s->ticks_same = 0;
        return FORCE_IN_OK;
    }
    if (s->ticks_same < max_ticks) {
        s->ticks_same++;
    }
    return s->ticks_same >= max_ticks ? FORCE_IN_FAULT_STALE : FORCE_IN_OK;
}

#if defined(STM32G474xx)
#include "force_sensor.h"
#include "load_cell.h"

float control_get_F(void)
{
    return load_cell_read_newtons();    // push on the disc = positive (C3)
}

bool control_get_F_saturated(void)
{
    return load_cell_is_saturated();
}

uint32_t control_get_F_count(void)
{
    return load_cell_sample_count();
}

bool control_get_F_taring(void)
{
    return load_cell_taring();
}

bool control_get_F_alive(void)
{
    return load_cell_alive();
}

uint16_t control_get_touch_raw(void)
{
    return force_read_raw();
}
#endif
