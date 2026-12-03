// Fast log (2026-11-25, step 2.3): one record per control tick into a RAM buffer, to tell a real rod
// overshoot from a pot reading that shifts while the motor drives (the hunting question), and to measure
// burst speed. Pure C, no hardware: the control interrupt pushes, the main loop arms and reads.
// Arm from main with the interrupt running: arming writes count = 0 before armed = true, and the
// interrupt only pushes while armed, so a half-armed state is never written into.

#ifndef FAST_LOG_H
#define FAST_LOG_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t pot_raw;       // newest raw ADC count (before the median)
    int16_t x_10um;         // filtered position, 10 um units
    int16_t xr_10um;        // followed (ramped) target, 10 um units
    int16_t duty_milli;     // u x 1000 sent to the driver (0 = off; + = extend)
} fast_log_rec_t;

// Starts a capture of n records (clamped to the buffer size). Returns the n used, 0 if n == 0.
uint32_t fast_log_arm(uint32_t n);
// Called once per tick by the control interrupt. Does nothing unless armed; disarms when full.
void fast_log_push(uint16_t pot_raw, float x_mm, float xr_mm, float u);
bool fast_log_armed(void);
uint32_t fast_log_count(void);          // records captured so far
// Record i (0-based) if i < count, else false. Read only when not armed.
bool fast_log_get(uint32_t i, fast_log_rec_t *out);
uint32_t fast_log_capacity(void);

// mm -> 10 um units, saturating (NaN -> INT16_MIN as a marker). Exposed for the tests.
int16_t fast_log_10um(float mm);

#endif
