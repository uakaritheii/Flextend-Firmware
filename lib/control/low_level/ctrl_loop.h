// Control loop: pid_pos in a TIM7 interrupt at LOOP_RATE_HZ, with the watchdog, overrun check
// and fault latch. Board only. See README.md in this folder.
// Three modes, chosen at ctrl_start(). Without a reset: position -> admittance (rod settled), admittance ->
// position (hand off, rod held), position or DONE session -> session (see the *_from_* functions below):
//   POSITION:    target rod position from main (ctrl_set_target_mm). Bench, no hand.
//   ADMITTANCE:  load-cell F -> stale/taring/F checks -> shaping (dead-band; FSR touch only if ADM_USE_TOUCH_GATE) -> admittance
//                -> CAD table -> target (main's target ignored).
//   SESSION:     admittance with th_ref moved by high_level/session (automated reps, press turns a return
//                around), clamp = the patient profile. Start refused until ctrl_set_profile() got a ready one.
//                Triggered variant: every rep waits at min for a press. Resistance check (high_level/resist):
//                rod not following th_d -> hold where it is, back to min; 3 in a row -> CTRL_FAULT_RESIST.
// Duty guard resting: admittance/session ignore force and go to rest; position mode freezes the target
// where it is and drops main's target (so a jog with a finger in stops).
// Once started, only the interrupt touches C3's drivers, with ONE exception: main must call
// load_cell_update() every pass (it bit-bangs the HX711; the interrupt only reads the result).

#ifndef CTRL_LOOP_H
#define CTRL_LOOP_H

#include <stdbool.h>
#include <stdint.h>
#include "pid_pos.h"
#include "actuator.h"
#include "mid_level/adm.h"
#include "mid_level/force_in.h"
#include "high_level/profile.h"
#include "high_level/session.h"
#include "high_level/resist.h"

typedef enum {
    CTRL_MODE_POSITION = 0,
    CTRL_MODE_ADMITTANCE = 1,
    CTRL_MODE_SESSION = 2,
} ctrl_mode_t;

typedef enum {
    CTRL_OK = 0,
    CTRL_FAULT_PID = 1,        // see pid_fault
    CTRL_FAULT_ACTUATOR = 2,   // C3's driver fault, see act_fault
    CTRL_FAULT_OVERRUN = 3,    // interrupt longer than one loop period
    CTRL_FAULT_USER_STOP = 4,
    CTRL_FAULT_FORCE = 5,      // stale, taring, not finite, saturated or cutoff: see force_fault
    CTRL_FAULT_ADM = 6,        // admittance: bad params or not finite, see adm_fault
    CTRL_FAULT_CONFIG = 7,     // C3's placeholder cal differs from our copy (control_params.h section 5)
    CTRL_FAULT_SESSION = 8,    // session: bad params or th_ref refused
    CTRL_FAULT_RESIST = 9,     // session: rod resisted RESIST_MAX_IN_A_ROW times without a counted rep
} ctrl_fault_t;

typedef struct {
    ctrl_fault_t fault;
    pid_pos_fault_t pid_fault;
    actuator_fault_t act_fault;
    force_in_fault_t force_fault;
    adm_fault_t adm_fault;
    ctrl_mode_t mode;
    bool running;
    float x_mm, target_mm, u;
    float f_n, f_cmd_n, theta_d_rad;   // admittance mode only (else 0): raw load-cell F, shaped F
    bool touched;                      // FSR touch, admittance mode only (always true with the gate off)
    bool duty_rest;                    // duty guard resting: admittance/session ignore force; position mode freezes the target
    uint32_t duty_heat_pct;            // copy of C3's duty bucket, % of full (C3 faults above 100)
    session_phase_t session_phase;     // session mode only
    uint32_t session_reps;             // reps done (session mode only)
    float session_assist;              // assist-as-needed robot share for the next/current rep, 0..1
    float session_last_assist;         // share the last finished rep used
    float session_last_effort_n;       // last finished rep: mean press force (N)
    float session_last_peak_rad;       // last finished rep: highest measured angle
    uint32_t session_aan_updates;      // finished reps that updated the share (changes -> event line)
    float session_robot_top_rad;       // where the robot drives this rep
    bool session_triggered;            // session waits for a press before each rep
    uint32_t session_resist_total;     // resistance events this session
    bool session_no_count;             // this climb back up is a short turn-around: no rep, no share update
    float theta_ref_rad;               // admittance / session rest angle th_ref (else 0)
    uint32_t cycles_last, cycles_max, cycles_period;   // interrupt time, CPU cycles
} ctrl_status_t;

bool ctrl_init(void);               // motor off, loop not running, force sampling started. False on a fault.
bool ctrl_start(ctrl_mode_t mode);  // starts the watchdog (can't be stopped) and the loop. Admittance:
                                    // false (no fault) while the load cell is taring or not alive, or
                                    // the idle reading |F| >= F_IDLE_MAX_N (re-tare first)
bool ctrl_force_idle_ok(void);      // |F| < F_IDLE_MAX_N now (main loop; for the start checks and messages)
bool ctrl_retare(void);             // start a load-cell tare (disc EMPTY). Refused (false) while a force mode
                                    // runs (taring there is a fault) or, in position mode, while the rod
                                    // moves. Main loop only.
void ctrl_set_target_mm(float x_mm);   // position mode only
bool ctrl_set_profile(const profile_t *p);  // copy a READY profile for session mode; false if not ready or a session runs (not DONE)
bool ctrl_session_from_position(bool triggered);  // running position mode (or a DONE session) -> new session, no reset (keeps
                                            // the duty guard). triggered: each rep waits for a press.
                                            // False (no fault) if no profile, other mode, load cell taring,
                                            // or idle |F| >= F_IDLE_MAX_N
bool ctrl_admittance_from_position(void);   // running position mode, rod settled -> admittance, no reset (keeps
                                            // the duty guard). False (no fault) if other mode, rod moving,
                                            // load cell taring/not alive, or idle |F| >= F_IDLE_MAX_N
bool ctrl_position_from_admittance(void);   // running admittance, hand off (idle |F|) -> position mode holding the
                                            // rod where it is, no reset. False (no fault) if other mode,
                                            // load cell taring/not alive, or idle |F| >= F_IDLE_MAX_N
bool ctrl_set_f_full(float f_n);    // person's full-press force (calibration press) for K and the AAN target;
                                    // false if outside [PRESS_CAL_F_MIN_N, PRESS_CAL_F_MAX_N] or a force mode runs
float ctrl_get_f_full(bool *measured);  // current value (F_FULL_N until measured); measured may be NULL
void ctrl_stop(void);               // motor off, latched. Safe from anywhere.
void ctrl_get_status(ctrl_status_t *out);

#endif
