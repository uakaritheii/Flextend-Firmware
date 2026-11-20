#include "mech.h"

#include <math.h>
#include "control_params.h"

static const float tab_x[MECH_TABLE_N] = MECH_TABLE_X_MM;
static const float tab_th[MECH_TABLE_N] = MECH_TABLE_THETA_DEG;

#define DEG_PER_RAD (180.0f / CTRL_PI)

// y at v, linear between points of a rising table xs; end values held outside.
static float interp(const float *xs, const float *ys, float v)
{
    if (isnan(v)) {
        return NAN;
    }
    if (v <= xs[0]) {
        return ys[0];
    }
    for (int i = 1; i < MECH_TABLE_N; i++) {
        if (v <= xs[i]) {
            float s = (v - xs[i - 1]) / (xs[i] - xs[i - 1]);
            return ys[i - 1] + s * (ys[i] - ys[i - 1]);
        }
    }
    return ys[MECH_TABLE_N - 1];
}

float mech_theta_from_x(float x_mm)
{
    return interp(tab_x, tab_th, x_mm) / DEG_PER_RAD;
}

float mech_x_from_theta(float theta_rad)
{
    return interp(tab_th, tab_x, theta_rad * DEG_PER_RAD);
}
