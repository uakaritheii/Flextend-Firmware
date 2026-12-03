// Control core (2026-11-25, step 5): the mid + high level part of one control tick, as pure C, so the PC
// tests run the SAME glue as the board (before, test_checkrun1 copied the order by hand).
// ctrl_loop.c keeps the hardware parts: force checks (stale, taring, saturation, cutoff), duty guard, the PI
// reset on a resistance hold, the PI itself, the driver and the watchdog.
//
// Order inside one step (unchanged from ctrl_loop.c admittance_target(), 2026-11-20):
//   session only: feed last tick's F_cmd -> resistance step (last th_d vs measured) -> on RESIST restart the
//   admittance at the measured angle (out->hold: caller resets the PI to the rod) -> session step -> faults ->
//   th_ref into the admittance -> force allowed?
//   then: shape F (dead-band, touch) -> F_cmd (0 while resting / not allowed) -> admittance step -> th_d.

#ifndef CTRL_CORE_H
#define CTRL_CORE_H

#include <stdbool.h>
#include <stdint.h>
#include "mid_level/adm.h"
#include "high_level/session.h"
#include "high_level/resist.h"

typedef struct {
    adm_t adm;
    session_t ses;
    resist_t res;
    bool last_pressed;      // shaped F > 0 last tick (session press timer)
    float last_f_cmd;       // F used by the admittance last tick (session effort)
    float last_theta_d;     // admittance output last tick (resistance check)
} ctrl_core_t;

typedef enum {
    CTRL_CORE_OK = 0,
    CTRL_CORE_FAULT_ADM = 1,        // admittance bad params / not finite
    CTRL_CORE_FAULT_SESSION = 2,    // session BAD or th_ref refused
    CTRL_CORE_FAULT_RESIST = 3,     // too many resistance events in a row: stop
} ctrl_core_result_t;

typedef struct {
    float f_n;              // load-cell force that PASSED the force checks (finite)
    bool touched;           // FSR gate (true when the gate is off)
    bool rest;              // duty guard resting: F_cmd = 0
    bool session;           // session mode (false = admittance only)
    float meas_rad;         // measured angle from last tick's filtered rod position
    uint32_t heat;          // duty bucket now (session's duty gate)
    float deadband_n;       // F_DEADBAND_N
} ctrl_core_in_t;

typedef struct {
    float theta_d;          // new target angle (valid when CTRL_CORE_OK)
    bool hold;              // a resistance hold started this tick: reset the PI's target to the rod now
} ctrl_core_out_t;

// After adm_init / session_init / resist_init by the caller (fields of c). Sets last_theta_d = adm.theta_d.
void ctrl_core_reset_history(ctrl_core_t *c);

ctrl_core_result_t ctrl_core_step(ctrl_core_t *c, const ctrl_core_in_t *in, ctrl_core_out_t *out);

#endif
