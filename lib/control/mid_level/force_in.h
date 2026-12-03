// Force input for the admittance layer: the ONE place the control reads force and touch.
// Now (Helen, 2026-11-20): force = C3's load cell (lib/load_cell) on a bench disc, pressed with the
// knuckle; touch = C3's FSR (lib/force_sensor), raw count only (not calibrated as a force).
// When the sensor moves onto the finger, only the board wrappers at the bottom change.
// Sign: press = F > 0 = flex = extend the rod.

#ifndef FORCE_IN_H
#define FORCE_IN_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float cutoff_n;     // force cutoff (SAFE_F_MAX_N)
} force_in_params_t;

typedef enum {
    FORCE_IN_OK = 0,
    FORCE_IN_FAULT_NOT_FINITE = 1,  // NaN or inf
    FORCE_IN_FAULT_SATURATED = 2,   // load cell at the HX711's 24-bit limit (overload or loose wire)
    // 3 unused (was FSR "untrusted", removed 2026-11-20)
    FORCE_IN_FAULT_CUTOFF = 4,      // F > cutoff_n
    FORCE_IN_FAULT_BAD_PARAMS = 5,  // params missing, not finite, or <= 0
    FORCE_IN_FAULT_STALE = 6,       // F stopped updating (force_in_stale_step)
    FORCE_IN_FAULT_TARING = 7,      // load cell re-zeroing while running: offset changing
} force_in_fault_t;

// Pure check of the RAW load-cell force, no hardware. Any result other than FORCE_IN_OK means:
// fault, motor off. Order: bad params, not finite, saturated, cutoff; the first failure is returned.
// F < 0 is not a fault (hand lifted after a tare): force_in_shape() turns it into 0.
force_in_fault_t force_in_check(float f_n, bool saturated, const force_in_params_t *p);

// Force sent to the admittance: touched ? max(0, f_n - deadband_n) : 0.
// Returns 0 (no motion) for a non-finite f_n or deadband_n, or deadband_n < 0.
float force_in_shape(float f_n, bool touched, float deadband_n);

// Idle check before a force mode starts (2026-11-25): true only if f_n is finite and |f_n| < max_n.
// False for a bad max_n (not finite or <= 0). Catches tare drift (and a hand left on the disc)
// before the dead-band is used up: re-tare, then start.
bool force_in_idle_ok(float f_n, float max_n);

// FSR touch: raw count strictly above the threshold.
bool force_in_touched(uint16_t fsr_raw, uint16_t threshold_raw);

// Stale-force check (Helen, 2026-11-20). The load cell's sample count goes up by 1 per reading
// (every ~100 ms). If it hasn't changed for max_ticks calls, the reading is frozen (HX711 stopped,
// wire off). Pure: the caller passes the count.
typedef struct {
    uint32_t last_count;
    uint32_t ticks_same;    // calls since the count last changed
} force_in_stale_t;

void force_in_stale_init(force_in_stale_t *s, uint32_t count);
// Call once per loop tick. FORCE_IN_OK, FORCE_IN_FAULT_STALE, or FORCE_IN_FAULT_BAD_PARAMS
// (s NULL or max_ticks 0).
force_in_fault_t force_in_stale_step(force_in_stale_t *s, uint32_t count, uint32_t max_ticks);

#if defined(STM32G474xx)
// Board only. Thin wrappers around C3's drivers. load_cell_init() and force_init() must run first,
// and load_cell_update() must be called from the main loop (it bit-bangs the HX711).
float control_get_F(void);            // load cell, newtons after tare, new value every ~100 ms
bool control_get_F_saturated(void);
uint32_t control_get_F_count(void);   // +1 per new load-cell reading
bool control_get_F_taring(void);
bool control_get_F_alive(void);       // false if no reading for 500 ms (C3's timeout)
uint16_t control_get_touch_raw(void); // FSR raw count, 50 ms average
#endif

#endif
