// Calibration press (2026-11-25, step 3): one person's full-press force F_full, measured at the start of a
// session like the range profile. Board runs showed presses of 6-17 N against a fixed 2.5 N full scale, so the
// force-to-angle map acted as an on/off switch; F_full per person makes "a comfortable press = full flexion".
// Pure C: the caller feeds one load-cell reading per new sample during the capture window.
//
// Rule [design]: F_full = median of the readings >= PRESS_CAL_PLATEAU_FRAC x peak (the steady part of the
// press, so the rise and release don't pull it down); needs >= min_samples such readings; accepted only
// inside [f_min, f_max].

#ifndef PRESS_CAL_H
#define PRESS_CAL_H

#include <stdbool.h>
#include <stdint.h>

#define PRESS_CAL_MAX_SAMPLES 64u   // [design] 6.4 s at the load cell's 10 readings/s; the window is shorter

typedef enum {
    PRESS_CAL_OK = 0,
    PRESS_CAL_NO_PRESS = 1,     // peak under f_min: nobody pressed (or too lightly)
    PRESS_CAL_TOO_SHORT = 2,    // fewer than min_samples readings on the plateau
    PRESS_CAL_TOO_HARD = 3,     // result above f_max
    PRESS_CAL_BAD = 4,          // bad params, NaN reading, or no samples
} press_cal_status_t;

typedef struct {
    float f_min_n, f_max_n;     // accepted range
    float plateau_frac;         // in (0, 1)
    uint32_t min_samples;       // >= 1
} press_cal_params_t;

typedef struct {
    press_cal_params_t p;
    float s[PRESS_CAL_MAX_SAMPLES];
    uint32_t n;
    bool bad;
} press_cal_t;

void press_cal_start(press_cal_t *c, const press_cal_params_t *p);
void press_cal_add(press_cal_t *c, float f_n);          // extra samples past the buffer are ignored
press_cal_status_t press_cal_result(const press_cal_t *c, float *f_full_n);

#endif
