#ifndef BALL_RIGID_SCENE_RESTING_CERTIFICATE_H
#define BALL_RIGID_SCENE_RESTING_CERTIFICATE_H
#include <stdbool.h>
/* Finite-window contact certificate, using the SAME 1e-12 m coordinate
 * allowance as the retained impact and final supporting-plane checks.
 * Does not change motion, contact slop, solver budgets or elapsed time. */
bool ball_rigid_scene_resting_continuation_certify(double contact_gap_m,
    double normal_recession_mps,double rotational_surface_bound_mps,
    double remaining_s);
#endif
