// Admittance in force units (Helen, 2026-11-20). Pure C, no hardware.
//   M_F th_d'' + B_F th_d' + K_F (th_d - th_ref) = F,   M_F = K/wn^2,  B_F = 2 zeta K/wn
// Semi-implicit Euler at dt; th_d clamped to [theta_min, theta_max] with th_d' = 0 at the clamp
// (anti-windup). Same algorithm as run() in seniorproj/sims/sc45_admittance.py: change both.

#ifndef ADM_H
#define ADM_H

#include <stdbool.h>

typedef struct {
    float k_n_rad;                      // K_F [N/rad], > 0
    float wn_rad_s;                     // natural frequency, > 0
    float zeta;                         // damping ratio, > 0
    float theta_min_rad, theta_max_rad; // th_d clamp, min < max
    float dt_s;                         // > 0
} adm_params_t;

typedef enum {
    ADM_OK = 0,
    ADM_FAULT_BAD_PARAMS = 1,   // missing, not finite, <= 0, or clamp crossed
    ADM_FAULT_NOT_FINITE = 2,   // start angle, F, or th_d not finite
} adm_fault_t;

typedef struct {
    adm_params_t p;
    float m_f, b_f;             // from K, wn, zeta at init
    float theta_ref;            // rest angle (rad)
    float theta_d, omega_d;     // output angle (rad) and its rate (rad/s)
    adm_fault_t fault;
} adm_t;

// th_ref = th_d = theta_start clamped into the range, omega_d = 0: nothing moves at start.
// Returns false and latches a fault on bad params or a non-finite start angle.
bool adm_init(adm_t *st, const adm_params_t *p, float theta_start_rad);

// Move th_ref (session: automated reps). Clamped into [theta_min, theta_max]. False (ref unchanged)
// if not finite or after a fault.
bool adm_set_ref(adm_t *st, float theta_ref_rad);
// One step with force F [N]. Returns th_d. After a fault th_d stays where it was.
float adm_step(adm_t *st, float f_n);

#endif
