#include "ctrl_core.h"

#include <stddef.h>
#include "mid_level/force_in.h"

void ctrl_core_reset_history(ctrl_core_t *c)
{
    if (c == NULL) {
        return;
    }
    c->last_pressed = false;
    c->last_f_cmd = 0.0f;
    c->last_theta_d = c->adm.theta_d;
}

ctrl_core_result_t ctrl_core_step(ctrl_core_t *c, const ctrl_core_in_t *in, ctrl_core_out_t *out)
{
    out->hold = false;
    out->theta_d = c->last_theta_d;
    bool allow = !in->rest;
    if (in->session) {
        session_feed_force(&c->ses, c->last_f_cmd);     // last tick's F used by the admittance (0 while not allowed)
        if (resist_step(&c->res, c->last_theta_d, in->meas_rad)) {   // last tick's command vs where the rod got
            session_resist(&c->ses, in->meas_rad);
            if (c->ses.phase == SESSION_RESIST) {
                // Stop pushing: admittance restarts at the measured angle (th_d = th_ref, rate 0).
                adm_params_t ap = c->adm.p;
                if (!adm_init(&c->adm, &ap, in->meas_rad)) {
                    return CTRL_CORE_FAULT_ADM;
                }
                out->hold = true;
            }
        }
        float th_ref = session_step(&c->ses, c->last_pressed, in->rest, in->meas_rad, in->heat);
        if (c->ses.phase == SESSION_RESIST_STOP) {
            return CTRL_CORE_FAULT_RESIST;              // motor off where it is (P8 holds unpowered)
        }
        if (c->ses.phase == SESSION_BAD || !adm_set_ref(&c->adm, th_ref)) {
            return CTRL_CORE_FAULT_SESSION;
        }
        allow = allow && session_force_allowed(&c->ses);
    }
    float f_shaped = force_in_shape(in->f_n, in->touched, in->deadband_n);
    c->last_pressed = f_shaped > 0.0f;
    float f_cmd = allow ? f_shaped : 0.0f;
    c->last_f_cmd = f_cmd;
    float th = adm_step(&c->adm, f_cmd);
    if (c->adm.fault != ADM_OK) {
        return CTRL_CORE_FAULT_ADM;
    }
    c->last_theta_d = th;
    out->theta_d = th;
    return CTRL_CORE_OK;
}
