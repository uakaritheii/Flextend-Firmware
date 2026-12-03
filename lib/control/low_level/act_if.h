// Actuator interface: a thin layer over C3's P8 driver (lib/actuator).
// u in [-1, 1], + = extend = finger flexes. Positions in mm from the retracted end.
// act_set_output() and C3's actuator_update() must run in one context only.

#ifndef ACT_IF_H
#define ACT_IF_H

#include <stdint.h>
#include "actuator.h"

// Starts C3's driver with C3's own placeholder cal (its soft limits unchanged). Motor off.
// Also the only way out of act_stop().
void act_init(void);

// Pot counts -> mm with the measured two-point calibration in control_params.h. Not clamped.
float act_pos_mm_from_raw(uint16_t raw);

// Pot median filter (2026-11-20): test B and the first board runs showed single-sample spikes up to
// ~1.5 mm while the motor runs. act_pos_mm_update() reads the pot once, keeps the last POT_MEDIAN_N
// readings and returns the median in mm. Call it once per loop tick, from one context only.
// act_pos_filter_reset() fills the window with the current reading (before the loop starts).
#define POT_MEDIAN_N 5      // [design] Helen OK: removes 1-2 sample spikes, ~2 ms delay at 1 kHz
void act_pos_filter_reset(void);
float act_pos_mm_update(void);
uint16_t act_pos_raw_last(void);    // newest raw reading taken by act_pos_mm_update() (fast log, 2026-11-25)
uint16_t act_median5(const uint16_t v[POT_MEDIAN_N]);   // pure, for the tests

// Counts -> mm for any calibration, either wiring direction. NaN if both ends are equal.
float act_counts_to_mm(uint16_t raw, const actuator_cal_t *cal);

// Clamped to [-1, 1], NaN -> 0. No drive further out once the rod (x_mm, the filtered position)
// is at X_CMD_MIN/MAX_MM; NaN x_mm -> no drive. Ignored after act_stop().
void act_set_output(float u, float x_mm);

// Motor off now, latched. Safe from any interrupt or fault handler, even before act_init().
void act_stop(void);

// The register writes behind act_stop() (board only; the PC tests supply a fake).
void act_hw_stop(void);

#endif
