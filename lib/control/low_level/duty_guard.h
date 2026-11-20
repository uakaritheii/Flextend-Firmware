// Duty guard: a copy of C3's 20 % duty-cycle bucket (actuator.c:25-29), so the control can stop
// before C3's OVERUSE fault, which stops the motor wherever the rod is (finger left flexed).
// Above rest_at: "resting" (admittance ignores force, so the rod goes back to rest).
// Resting ends only below resume_at (hysteresis). Pure C, no HAL: tested on the PC.

#ifndef DUTY_GUARD_H
#define DUTY_GUARD_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t heat;          // same units as C3: +fill_per_ms per ms driving, -1 per ms stopped
    uint32_t fill_per_ms;
    uint32_t heat_max;
    uint32_t rest_at;       // heat >= rest_at  -> resting
    uint32_t resume_at;     // heat <= resume_at -> not resting
    bool resting;
} duty_guard_t;

// Bad params (fill 0, max 0, fractions not 0 <= resume < rest <= 1, NaN) -> always resting.
void duty_guard_init(duty_guard_t *g, uint32_t fill_per_ms, uint32_t heat_max,
                     float rest_frac, float resume_frac);

// One update. dt_ms = ms since the last call, driving = motor duty was non-zero over that time
// (C3 uses its duty BEFORE its own update). Returns true while resting.
bool duty_guard_step(duty_guard_t *g, uint32_t dt_ms, bool driving);

#endif
