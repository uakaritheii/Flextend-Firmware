#include "adm.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float clampf(float v, float lo, float hi)
{
    return v > hi ? hi : (v < lo ? lo : v);
}

static bool pos_finite(float v)
{
    return isfinite(v) && v > 0.0f;
}

static bool params_ok(const adm_params_t *p)
{
    return p != NULL && pos_finite(p->k_n_rad) && pos_finite(p->wn_rad_s) &&
           pos_finite(p->zeta) && pos_finite(p->dt_s) &&
           isfinite(p->theta_min_rad) && isfinite(p->theta_max_rad) &&
           p->theta_min_rad < p->theta_max_rad;
}

bool adm_init(adm_t *st, const adm_params_t *p, float theta_start_rad)
{
    memset(st, 0, sizeof(*st));
    if (!params_ok(p)) {
        st->fault = ADM_FAULT_BAD_PARAMS;
        return false;
    }
    st->p = *p;
    st->m_f = p->k_n_rad / (p->wn_rad_s * p->wn_rad_s);         // [derived] M_F = K/wn^2
    st->b_f = 2.0f * p->zeta * p->k_n_rad / p->wn_rad_s;        // [derived] B_F = 2 zeta sqrt(K M_F)
    if (!isfinite(theta_start_rad)) {
        st->fault = ADM_FAULT_NOT_FINITE;
        return false;
    }
    st->theta_ref = clampf(theta_start_rad, p->theta_min_rad, p->theta_max_rad);
    st->theta_d = st->theta_ref;
    return true;
}

bool adm_set_ref(adm_t *st, float theta_ref_rad)
{
    if (st == NULL || st->fault != ADM_OK || !isfinite(theta_ref_rad)) {
        return false;
    }
    st->theta_ref = clampf(theta_ref_rad, st->p.theta_min_rad, st->p.theta_max_rad);
    return true;
}

float adm_step(adm_t *st, float f_n)
{
    if (st->fault != ADM_OK) {
        return st->theta_d;
    }
    if (!isfinite(f_n)) {
        st->fault = ADM_FAULT_NOT_FINITE;
        return st->theta_d;
    }
    const adm_params_t *p = &st->p;

    float a = (f_n - st->b_f * st->omega_d - p->k_n_rad * (st->theta_d - st->theta_ref)) / st->m_f;
    float w = st->omega_d + p->dt_s * a;        // semi-implicit Euler: new rate first
    float th = st->theta_d + p->dt_s * w;
    if (!isfinite(th) || !isfinite(w)) {
        st->fault = ADM_FAULT_NOT_FINITE;
        return st->theta_d;
    }
    if (th > p->theta_max_rad || th < p->theta_min_rad) {   // clamp + anti-windup
        th = clampf(th, p->theta_min_rad, p->theta_max_rad);
        w = 0.0f;
    }
    st->theta_d = th;
    st->omega_d = w;
    return th;
}
