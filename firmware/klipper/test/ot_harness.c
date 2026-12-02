// Test harness for kin_opentether.c: builds Klipper `struct move` objects
// and calls the stepper kinematics callback directly (no MCU, no
// itersolve).  Used by tests/test_klipper_kinematics.py.
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "itersolve.h"
#include "trapq.h"

struct move * ot_harness_move_new(void)
{
    struct move *m = malloc(sizeof(*m));
    memset(m, 0, sizeof(*m));
    return m;
}

void ot_harness_move_set(struct move *m, double print_time, double move_t
                         , double start_v, double accel
                         , double sx, double sy, double sz
                         , double rx, double ry, double rz)
{
    m->print_time = print_time;
    m->move_t = move_t;
    m->start_v = start_v;
    m->half_accel = .5 * accel;
    m->start_pos.x = sx; m->start_pos.y = sy; m->start_pos.z = sz;
    m->axes_r.x = rx; m->axes_r.y = ry; m->axes_r.z = rz;
}

double ot_harness_calc(struct stepper_kinematics *sk, struct move *m
                       , double move_time)
{
    return sk->calc_position_cb(sk, m, move_time);
}

// Same as itersolve_calc_position_from_coord (stack move, t = 500)
double ot_harness_calc_coord(struct stepper_kinematics *sk
                             , double x, double y, double z)
{
    struct move m;
    memset(&m, 0, sizeof(m));
    m.start_pos.x = x; m.start_pos.y = y; m.start_pos.z = z;
    m.move_t = 1000.;
    return sk->calc_position_cb(sk, &m, 500.);
}

static double now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

// Benchmark: n_calls evaluations per stepper along move m.
// same_time = 1: all steppers evaluated at the same time (cache hits for
// steppers 2..n); 0: each stepper at its own times (as in Klipper, where
// each stepper's steps are generated in its own thread -> cache misses).
// Returns seconds per call (per stepper evaluation); *sink defeats DCE.
double ot_harness_bench(struct stepper_kinematics **sks, int n_sk
                        , struct move *m, int n_calls, int same_time
                        , double *sink)
{
    double acc = 0., t0 = now();
    int i, k;
    for (i = 0; i < n_calls; i++) {
        double t = m->move_t * (i + .5) / n_calls;
        for (k = 0; k < n_sk; k++) {
            double tk = same_time ? t : t + 1e-7 * (k + 1);
            acc += sks[k]->calc_position_cb(sks[k], m, tk);
        }
    }
    double dt = now() - t0;
    *sink = acc;
    return dt / ((double)n_calls * n_sk);
}
