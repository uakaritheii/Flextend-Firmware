// Mechanism map: rod position x (mm) <-> finger flexion theta (rad), from the Fusion CAD table
// MECH_TABLE_* in control_params.h. Linear interpolation both ways; outside the table the end
// value is held. Pure C. Same as theta_from_x() / x_from_theta() in sims/flextend_params.py.

#ifndef MECH_H
#define MECH_H

float mech_theta_from_x(float x_mm);        // rad. NaN in -> NaN out.
float mech_x_from_theta(float theta_rad);   // mm.  NaN in -> NaN out.

#endif
