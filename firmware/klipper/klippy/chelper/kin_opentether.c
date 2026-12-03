// OpenTether stepper kinematics (tether-driven planar CNC pod)
//
// One stepper per line.  All lines of a machine share one
// `struct opentether_shared` (geometry, line model, winch model, yaw map,
// tension-distribution settings and a one-entry result cache).
//
// Per call: pose (x, y from the move, psi from the yaw map) -> state of
// EVERY line -> tension distribution (improved closed form, Pott 2009)
// -> [compliant posts: anchors deflected by the line pulls, line states
// and distribution recomputed, 4 fixed-point passes, exactly as
// statics.commanded_unstretched] -> unstretched length -> payout
// q = (L0 - c) / s -> drum angle (Newton inverse of the drum model) ->
// stepper position = theta * drum_radius.
// The math is the contract in docs/kinematics.md; the golden test
// (tests/test_klipper_kinematics.py) checks it against src/opentether to
// 1e-6 mm.
//
// Threading: Klipper (steppersync.c) generates the steps of each stepper
// in its own background thread, so calc_position runs concurrently for
// different lines.  The configuration is read-only while steps are being
// generated (Python only reconfigures after toolhead.wait_moves()).  The
// result cache is guarded by a mutex that is only ever *try*-locked: a
// thread that finds it busy just computes privately.  Nothing in the hot
// path allocates memory or blocks.
//
// Copyright (C) 2025  OpenTether contributors
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <math.h> // sqrt, atan2
#include <pthread.h> // pthread_mutex_trylock
#include <stddef.h> // offsetof
#include <stdint.h> // uint32_t
#include <stdlib.h> // malloc
#include <string.h> // memset
#include "compiler.h" // __visible
#include "itersolve.h" // struct stepper_kinematics
#include "trapq.h" // move_get_coord

#define OT_MAX_LINES 8
#define OT_MAX_ROWS 5
#define OT_MAX_YAW 4096
#define OT_TAU (2. * M_PI)

// Layout of opentether_eval() output (doubles)
#define OT_EVAL_HDR 8
#define OT_EVAL_PER_LINE 18
#define OT_COMPLIANCE_ITERS 4   // = statics.commanded_unstretched
#define OT_DEFLECT_TOL 1e-12    // mm, anchor change that ends the passes

struct ot_line {
    double ex, ey, ez;          // exit pulley centre (pod frame), z above feet
    double wrap;                // +1 CCW, -1 CW
    double arrival;             // rad, pod frame
    double ax, ay, az;          // anchor point (anchor frame, absolute z)
    double offset, scale;       // c_i, s_i
    int post;                   // post index (lines on one post share it)
};

struct ot_result {
    double x, y, psi;
    int geom_ok;                // all lines have d > r
    int feasible;               // tension distribution within bounds
    int wrap_ok;                // all wrap angles inside [wrap_min, wrap_max]
    double residual;
    double length[OT_MAX_LINES], free_len[OT_MAX_LINES], phi[OT_MAX_LINES];
    double u[OT_MAX_LINES][3], lever[OT_MAX_LINES][3];
    double T[OT_MAX_LINES], L0[OT_MAX_LINES], q[OT_MAX_LINES];
    double theta[OT_MAX_LINES], pos[OT_MAX_LINES];
    double defl[OT_MAX_LINES][2];   // anchor deflection used (xy, mm)
};

struct ot_cache {
    int have;
    uint32_t generation;
    const struct move *m;
    double t, x, y;
    struct ot_result r;
};

struct opentether_shared {
    // machine
    int n_lines, n_rows;
    int rows[OT_MAX_ROWS];
    double EA, internal_length, t_min, t_max, t_ref;
    double exit_radius, wrap_min, wrap_max, stock_z;
    double w_target[OT_MAX_ROWS];
    struct ot_line line[OT_MAX_LINES];
    // post compliance: xy deflection = (sum of -T u_xy on the post) / k
    double anchor_k;            // N/mm per post, 0 = rigid
    int n_posts;
    // winch
    double drum_radius, groove_pitch, fleet_distance, fleet_center_turns;
    double k_drum;              // drum_radius * helix factor
    double fleet_s0_term;       // sqrt(D^2 + s0^2)
    // yaw map
    int yaw_nx, yaw_ny;         // 0 = no map (psi = 0)
    double yaw_x0, yaw_y0, yaw_dx, yaw_dy;
    double yaw[OT_MAX_YAW];
    // bookkeeping
    int configured;
    uint32_t generation;
    pthread_mutex_t lock;
    struct ot_cache cache;
    long n_calls, n_hits, n_geom_err, n_wrap_warn, n_infeasible;
    double last_geom_err[2], last_infeasible[2];   // diagnostics (racy)
};

struct opentether_stepper {
    struct stepper_kinematics sk;
    struct opentether_shared *s;
    int idx;
    int have_valid;
    double last_valid;
};

#define OT_INC(v) __atomic_add_fetch(&(v), 1, __ATOMIC_RELAXED)
#define OT_LOAD(v) __atomic_load_n(&(v), __ATOMIC_RELAXED)

/****************************************************************
 * Helpers
 ****************************************************************/

// Python's (a + pi) % tau - pi  (float modulo takes the sign of the divisor)
static inline double
wrap_pi(double a)
{
    double v = a + M_PI;
    double mod = fmod(v, OT_TAU);
    if (mod) {
        if (mod < 0.)
            mod += OT_TAU;
    } else {
        mod = 0.;
    }
    return mod - M_PI;
}

static double
yaw_lookup(const struct opentether_shared *s, double x, double y)
{
    int nx = s->yaw_nx, ny = s->yaw_ny;
    if (nx < 2 || ny < 2)
        return 0.;
    double fx = (x - s->yaw_x0) / s->yaw_dx, fy = (y - s->yaw_y0) / s->yaw_dy;
    double fxmax = nx - 1 - 1e-9, fymax = ny - 1 - 1e-9;
    if (!(fx >= 0.)) fx = 0.;           // also catches NaN
    if (fx > fxmax) fx = fxmax;
    if (!(fy >= 0.)) fy = 0.;
    if (fy > fymax) fy = fymax;
    int i = (int)fx, j = (int)fy;
    double tx = fx - i, ty = fy - j;
    const double *p = s->yaw;
    return ((1. - ty) * ((1. - tx) * p[j*nx + i] + tx * p[j*nx + i + 1])
            + ty * ((1. - tx) * p[(j+1)*nx + i] + tx * p[(j+1)*nx + i + 1]));
}

static inline double
drum_payout(const struct opentether_shared *s, double theta)
{
    double q = s->k_drum * theta;
    if (s->fleet_distance > 0.) {
        double D = s->fleet_distance;
        double sf = s->groove_pitch * (theta / OT_TAU - s->fleet_center_turns);
        q -= sqrt(D*D + sf*sf) - s->fleet_s0_term;
    }
    return q;
}

// Inverse of drum_payout (Newton, same iteration as kinematics.drum_angle)
static inline double
drum_angle(const struct opentether_shared *s, double payout)
{
    double k = s->k_drum;
    double th = payout / k;
    if (s->fleet_distance <= 0.)
        return th;
    double D = s->fleet_distance, p = s->groove_pitch;
    int it;
    for (it = 0; it < 20; it++) {
        double sf = p * (th / OT_TAU - s->fleet_center_turns);
        double f = drum_payout(s, th) - payout;
        double df = k - sf / sqrt(D*D + sf*sf) * p / OT_TAU;
        double step = f / df;
        th -= step;
        if (fabs(step) < 1e-12)
            break;
    }
    return th;
}

/****************************************************************
 * Small dense linear algebra (n <= 8)
 ****************************************************************/

// Cholesky solve of SPD G (k x k, row-major, leading dim OT_MAX_LINES).
// Returns 0 on success, -1 if a pivot is not clearly positive.
static int
chol_solve(double G[OT_MAX_LINES][OT_MAX_LINES], int k, const double *b
           , double *x)
{
    double L[OT_MAX_LINES][OT_MAX_LINES];
    double dmax = 0.;
    int i, j, l;
    for (i = 0; i < k; i++)
        if (G[i][i] > dmax)
            dmax = G[i][i];
    if (!(dmax > 0.))
        return -1;
    for (j = 0; j < k; j++) {
        double d = G[j][j];
        for (l = 0; l < j; l++)
            d -= L[j][l] * L[j][l];
        if (!(d > 1e-12 * dmax))
            return -1;
        L[j][j] = sqrt(d);
        for (i = j + 1; i < k; i++) {
            double v = G[i][j];
            for (l = 0; l < j; l++)
                v -= L[i][l] * L[j][l];
            L[i][j] = v / L[j][j];
        }
    }
    double y[OT_MAX_LINES];
    for (i = 0; i < k; i++) {
        double v = b[i];
        for (l = 0; l < i; l++)
            v -= L[i][l] * y[l];
        y[i] = v / L[i][i];
    }
    for (i = k - 1; i >= 0; i--) {
        double v = y[i];
        for (l = i + 1; l < k; l++)
            v -= L[l][i] * x[l];
        x[i] = v / L[i][i];
    }
    return 0;
}

// Pseudo-inverse solve x = G^+ b of a symmetric PSD matrix via cyclic
// Jacobi eigen-decomposition (rank-deficient fallback, rarely used).
static void
jacobi_pinv_solve(double G[OT_MAX_LINES][OT_MAX_LINES], int k, const double *b
                  , double *x)
{
    double A[OT_MAX_LINES][OT_MAX_LINES], V[OT_MAX_LINES][OT_MAX_LINES];
    int i, j, l, sweep;
    for (i = 0; i < k; i++)
        for (j = 0; j < k; j++) {
            A[i][j] = G[i][j];
            V[i][j] = i == j ? 1. : 0.;
        }
    for (sweep = 0; sweep < 50; sweep++) {
        double off = 0., diag = 0.;
        for (i = 0; i < k; i++) {
            diag += A[i][i] * A[i][i];
            for (j = i + 1; j < k; j++)
                off += A[i][j] * A[i][j];
        }
        if (off <= 1e-30 * diag || off == 0.)
            break;
        for (i = 0; i < k; i++)
            for (j = i + 1; j < k; j++) {
                if (A[i][j] == 0.)
                    continue;
                double th = (A[j][j] - A[i][i]) / (2. * A[i][j]);
                double t = (th >= 0. ? 1. : -1.) / (fabs(th) + sqrt(th*th+1.));
                double c = 1. / sqrt(t*t + 1.), sn = t * c;
                for (l = 0; l < k; l++) {
                    double ali = A[l][i], alj = A[l][j];
                    A[l][i] = c * ali - sn * alj;
                    A[l][j] = sn * ali + c * alj;
                }
                for (l = 0; l < k; l++) {
                    double ail = A[i][l], ajl = A[j][l];
                    A[i][l] = c * ail - sn * ajl;
                    A[j][l] = sn * ail + c * ajl;
                }
                for (l = 0; l < k; l++) {
                    double vli = V[l][i], vlj = V[l][j];
                    V[l][i] = c * vli - sn * vlj;
                    V[l][j] = sn * vli + c * vlj;
                }
            }
    }
    double emax = 0.;
    for (i = 0; i < k; i++)
        if (fabs(A[i][i]) > emax)
            emax = fabs(A[i][i]);
    for (i = 0; i < k; i++)
        x[i] = 0.;
    for (l = 0; l < k; l++) {
        double e = A[l][l];
        if (!(e > 1e-12 * emax))
            continue;
        double proj = 0.;
        for (i = 0; i < k; i++)
            proj += V[i][l] * b[i];
        proj /= e;
        for (i = 0; i < k; i++)
            x[i] += V[i][l] * proj;
    }
}

// Minimum-norm least-squares solution dx = pinv(A) b for A (m x k) given
// as column pointers into W.  Normal equations on the smaller side.
static void
pinv_apply(const double W[OT_MAX_ROWS][OT_MAX_LINES], int m, const int *cols
           , int k, const double *b, double *dx)
{
    double G[OT_MAX_LINES][OT_MAX_LINES];
    double y[OT_MAX_LINES];
    int i, j, r;
    if (k >= m) {
        // dx = A^T (A A^T)^+ b
        for (i = 0; i < m; i++)
            for (j = i; j < m; j++) {
                double v = 0.;
                for (r = 0; r < k; r++)
                    v += W[i][cols[r]] * W[j][cols[r]];
                G[i][j] = G[j][i] = v;
            }
        if (chol_solve(G, m, b, y))
            jacobi_pinv_solve(G, m, b, y);
        for (r = 0; r < k; r++) {
            double v = 0.;
            for (i = 0; i < m; i++)
                v += W[i][cols[r]] * y[i];
            dx[r] = v;
        }
    } else {
        // dx = (A^T A)^+ A^T b
        double atb[OT_MAX_LINES];
        for (i = 0; i < k; i++) {
            for (j = i; j < k; j++) {
                double v = 0.;
                for (r = 0; r < m; r++)
                    v += W[r][cols[i]] * W[r][cols[j]];
                G[i][j] = G[j][i] = v;
            }
            double v = 0.;
            for (r = 0; r < m; r++)
                v += W[r][cols[i]] * b[r];
            atb[i] = v;
        }
        if (chol_solve(G, k, atb, dx))
            jacobi_pinv_solve(G, k, atb, dx);
    }
}

/****************************************************************
 * Line model and tension distribution
 ****************************************************************/

// Line geometry for pose (x, y, psi) with anchor i at (ax[i], ay[i],
// line.az) (kinematics.line_state).  Fills length, free span, wrap, unit
// vector and lever arm.  Returns 0 if every line has d > r.
static int
ot_geometry(const struct opentether_shared *s, double x, double y
            , double psi, const double *ax, const double *ay
            , struct ot_result *r)
{
    int n = s->n_lines, i;
    double cp = cos(psi), sp = sin(psi), rad = s->exit_radius;
    double zb = s->stock_z;
    r->geom_ok = 1;
    r->wrap_ok = 1;
    for (i = 0; i < n; i++) {
        const struct ot_line *ln = &s->line[i];
        double cx = x + cp * ln->ex - sp * ln->ey;
        double cy = y + sp * ln->ex + cp * ln->ey;
        double cz = zb + ln->ez;
        double vx = ax[i] - cx, vy = ay[i] - cy;
        double d = hypot(vx, vy);
        if (!(d > rad * 1.0001)) {
            r->geom_ok = 0;
            return -1;
        }
        double txy = sqrt(d * d - rad * rad);
        double beta = atan2(vy, vx);
        double alpha = beta - ln->wrap * atan2(txy, rad);
        double phi = wrap_pi(ln->wrap * (alpha - (ln->arrival + psi)));
        double px = cx + rad * cos(alpha), py = cy + rad * sin(alpha);
        double dz = ln->az - cz;
        double fr = sqrt(txy * txy + dz * dz);
        r->u[i][0] = (ax[i] - px) / fr;
        r->u[i][1] = (ay[i] - py) / fr;
        r->u[i][2] = (ln->az - cz) / fr;
        r->lever[i][0] = px - x;
        r->lever[i][1] = py - y;
        r->lever[i][2] = cz - zb;
        r->phi[i] = phi;
        r->free_len[i] = fr;
        r->length[i] = rad * phi + fr;
        if (!(phi >= s->wrap_min && phi <= s->wrap_max))
            r->wrap_ok = 0;
    }
    return 0;
}

// Tension distribution for the line states in r (statics.
// tension_distribution): improved closed form with clamp-worst-and-repeat.
// t_ref <= 0 uses the configured preferred tension.
static void
ot_distribution(const struct opentether_shared *s, double t_ref
                , struct ot_result *r)
{
    int n = s->n_lines, m = s->n_rows, i, j, it;
    // Structure matrix rows (moment rows scaled by 1e-2)
    double W[OT_MAX_ROWS][OT_MAX_LINES], w[OT_MAX_ROWS];
    for (j = 0; j < m; j++) {
        int row = s->rows[j];
        double sc = row < 3 ? 1. : 1e-2;
        w[j] = s->w_target[j] * sc;
        for (i = 0; i < n; i++) {
            const double *u = r->u[i], *l = r->lever[i];
            double v;
            switch (row) {
            case 0: v = u[0]; break;
            case 1: v = u[1]; break;
            case 2: v = u[2]; break;
            case 3: v = l[1] * u[2] - l[2] * u[1]; break;
            case 4: v = l[2] * u[0] - l[0] * u[2]; break;
            default: v = l[0] * u[1] - l[1] * u[0]; break;
            }
            W[j][i] = v * sc;
        }
    }
    double *T = r->T, t_min = s->t_min, t_max = s->t_max;
    if (!(t_ref > 0.))
        t_ref = s->t_ref;
    int fixed[OT_MAX_LINES];
    for (i = 0; i < n; i++) {
        T[i] = t_ref;
        fixed[i] = 0;
    }
    for (it = 0; it < n + 1; it++) {
        int cols[OT_MAX_LINES], nf = 0;
        for (i = 0; i < n; i++)
            if (!fixed[i])
                cols[nf++] = i;
        if (!nf)
            break;
        double b[OT_MAX_ROWS], dx[OT_MAX_LINES];
        for (j = 0; j < m; j++) {
            double v = w[j];
            for (i = 0; i < n; i++)
                v -= W[j][i] * (fixed[i] ? T[i] : t_ref);
            b[j] = v;
        }
        pinv_apply(W, m, cols, nf, b, dx);
        for (i = 0; i < nf; i++)
            T[cols[i]] = t_ref + dx[i];
        int worst = -1;
        double worst_v = 0.;
        for (i = 0; i < n; i++) {
            if (fixed[i])
                continue;
            if (T[i] < t_min - 1e-9 || T[i] > t_max + 1e-9) {
                double v = t_min - T[i] > T[i] - t_max
                    ? t_min - T[i] : T[i] - t_max;
                // Near-ties (e.g. symmetric lo/hi line pairs) go to the
                // lowest index so the result is deterministic and
                // continuous; numpy's argmax resolves them by rounding noise.
                if (worst < 0 || v > worst_v + 1e-9 * (1. + fabs(worst_v))) {
                    worst = i;
                    worst_v = v;
                }
            }
        }
        if (worst < 0)
            break;
        T[worst] = T[worst] < t_min ? t_min : (T[worst] > t_max ? t_max
                                                : T[worst]);
        fixed[worst] = 1;
    }
    double res2 = 0.;
    int inb = 1;
    for (j = 0; j < m; j++) {
        double v = -w[j];
        for (i = 0; i < n; i++)
            v += W[j][i] * T[i];
        res2 += v * v;
    }
    for (i = 0; i < n; i++)
        if (!(T[i] >= t_min - 1e-6 && T[i] <= t_max + 1e-6))
            inb = 0;
    r->residual = sqrt(res2);
    r->feasible = r->residual < 1e-6 && inb;
}

// Post compliance (statics.deflected_anchors): every post moves in xy by
// (sum over its lines of -T_i u_i,xy) / k.  Anchors from the nominal ones.
static void
ot_deflect(const struct opentether_shared *s, const struct ot_result *r
           , const double *T, double *ax, double *ay, double defl[][2])
{
    int n = s->n_lines, i;
    double fx[OT_MAX_LINES], fy[OT_MAX_LINES];
    for (i = 0; i < s->n_posts; i++)
        fx[i] = fy[i] = 0.;
    for (i = 0; i < n; i++) {
        int p = s->line[i].post;
        fx[p] -= T[i] * r->u[i][0];
        fy[p] -= T[i] * r->u[i][1];
    }
    for (i = 0; i < n; i++) {
        int p = s->line[i].post;
        defl[i][0] = fx[p] / s->anchor_k;
        defl[i][1] = fy[p] / s->anchor_k;
        ax[i] = s->line[i].ax + defl[i][0];
        ay[i] = s->line[i].ay + defl[i][1];
    }
}

// Fills r for pose (x, y, psi).  T_given (n values or NULL): use these
// tensions instead of the planned distribution (forward kinematics with
// measured tensions); t_ref <= 0: configured preferred tension.  Mirrors
// statics.commanded_unstretched: distribution at the nominal anchors, then
// OT_COMPLIANCE_ITERS passes of "deflect the posts by the current pulls,
// recompute the line states (and the distribution)".  Returns 0 if the
// geometry is valid.
static int
ot_compute_ex(const struct opentether_shared *s, double x, double y
              , double psi, const double *T_given, double t_ref
              , struct ot_result *r)
{
    int n = s->n_lines, i, it;
    double ax[OT_MAX_LINES], ay[OT_MAX_LINES];
    r->x = x;
    r->y = y;
    r->psi = psi;
    r->feasible = 0;
    r->residual = NAN;
    for (i = 0; i < n; i++) {
        ax[i] = s->line[i].ax;
        ay[i] = s->line[i].ay;
        r->defl[i][0] = r->defl[i][1] = 0.;
    }
    if (ot_geometry(s, x, y, psi, ax, ay, r))
        return -1;
    if (T_given) {
        for (i = 0; i < n; i++)
            r->T[i] = T_given[i];
    } else {
        ot_distribution(s, t_ref, r);
    }
    if (s->anchor_k > 0.) {
        for (it = 0; it < OT_COMPLIANCE_ITERS; it++) {
            double nx[OT_MAX_LINES], ny[OT_MAX_LINES], nd[OT_MAX_LINES][2];
            ot_deflect(s, r, r->T, nx, ny, nd);
            // A pass whose anchors equal the previous ones (to ~2 ulp)
            // recomputes identical line states, so the remaining passes
            // cannot change the result: stop.  In practice the posts lean
            // along the line, which leaves the line directions unchanged,
            // and pass 2 already lands here (about 2.5x cheaper than four
            // full passes, same result to 1e-12 mm).
            double change = 0.;
            for (i = 0; i < n; i++) {
                double dx = fabs(nx[i] - ax[i]), dy = fabs(ny[i] - ay[i]);
                if (dx > change) change = dx;
                if (dy > change) change = dy;
                ax[i] = nx[i];
                ay[i] = ny[i];
                r->defl[i][0] = nd[i][0];
                r->defl[i][1] = nd[i][1];
            }
            if (it > 0 && change <= OT_DEFLECT_TOL)
                break;
            if (ot_geometry(s, x, y, psi, ax, ay, r))
                return -1;
            if (!T_given)
                ot_distribution(s, t_ref, r);
        }
    }
    if (T_given) {
        int inb = 1;
        for (i = 0; i < n; i++)
            if (!(r->T[i] >= s->t_min - 1e-6 && r->T[i] <= s->t_max + 1e-6))
                inb = 0;
        r->feasible = inb;
    }
    // Elastic line -> payout -> drum angle -> stepper position
    for (i = 0; i < n; i++) {
        const struct ot_line *ln = &s->line[i];
        double c, sc;
        __atomic_load(&ln->offset, &c, __ATOMIC_RELAXED);
        sc = ln->scale;
        double L0 = (s->internal_length + r->length[i]) / (1. + r->T[i] / s->EA);
        double q = (L0 - c) / sc;
        double th = drum_angle(s, q);
        r->L0[i] = L0;
        r->q[i] = q;
        r->theta[i] = th;
        r->pos[i] = th * s->drum_radius;
    }
    return 0;
}

static inline int
ot_compute(const struct opentether_shared *s, double x, double y, double psi
           , struct ot_result *r)
{
    return ot_compute_ex(s, x, y, psi, NULL, 0., r);
}

/****************************************************************
 * Stepper kinematics callback
 ****************************************************************/

static double
opentether_stepper_calc_position(struct stepper_kinematics *sk, struct move *m
                                 , double move_time)
{
    struct opentether_stepper *os = container_of(
        sk, struct opentether_stepper, sk);
    struct opentether_shared *s = os->s;
    struct coord c = move_get_coord(m, move_time);
    OT_INC(s->n_calls);
    double pos = 0.;
    int ok = 0, found = 0;
    // Cache key includes the coordinate: itersolve_calc_position_from_coord
    // and the input shaper evaluate stack-allocated moves that reuse the
    // same address with different contents.
    if (pthread_mutex_trylock(&s->lock) == 0) {
        struct ot_cache *ca = &s->cache;
        if (ca->have && ca->m == m && ca->t == move_time && ca->x == c.x
            && ca->y == c.y && ca->generation == s->generation) {
            found = 1;
            ok = ca->r.geom_ok;
            pos = ca->r.pos[os->idx];
            s->n_hits++;
        }
        pthread_mutex_unlock(&s->lock);
    }
    if (!found) {
        struct ot_result r;
        double psi = yaw_lookup(s, c.x, c.y);
        ok = s->configured && ot_compute(s, c.x, c.y, psi, &r) == 0;
        if (ok) {
            pos = r.pos[os->idx];
            if (!r.wrap_ok)
                OT_INC(s->n_wrap_warn);
            if (!r.feasible) {
                OT_INC(s->n_infeasible);
                s->last_infeasible[0] = c.x;
                s->last_infeasible[1] = c.y;
            }
        }
        if (pthread_mutex_trylock(&s->lock) == 0) {
            struct ot_cache *ca = &s->cache;
            ca->have = 1;
            ca->generation = s->generation;
            ca->m = m;
            ca->t = move_time;
            ca->x = c.x;
            ca->y = c.y;
            if (ok)
                ca->r = r;
            else
                ca->r.geom_ok = 0;
            pthread_mutex_unlock(&s->lock);
        }
    }
    if (!ok) {
        OT_INC(s->n_geom_err);
        s->last_geom_err[0] = c.x;
        s->last_geom_err[1] = c.y;
        return os->have_valid ? os->last_valid : sk->commanded_pos;
    }
    os->last_valid = pos;
    os->have_valid = 1;
    return pos;
}

/****************************************************************
 * Python interface
 ****************************************************************/

struct opentether_shared * __visible
opentether_shared_alloc(void)
{
    struct opentether_shared *s = malloc(sizeof(*s));
    if (!s)
        return NULL;
    memset(s, 0, sizeof(*s));
    pthread_mutex_init(&s->lock, NULL);
    return s;
}

static void
bump_generation(struct opentether_shared *s)
{
    pthread_mutex_lock(&s->lock);
    s->generation++;
    s->cache.have = 0;
    s->configured = s->n_lines > 0 && s->k_drum > 0.;
    pthread_mutex_unlock(&s->lock);
}

// Machine-wide parameters.  rows: wrench rows (0..5 = Fx Fy Fz Mx My Mz).
// Only call while no steps are being generated (after wait_moves()).
int __visible
opentether_set_params(struct opentether_shared *s, int n_lines, int n_rows
                      , int *rows, double EA, double internal_length
                      , double t_min, double t_max, double t_ref
                      , double exit_radius, double wrap_min, double wrap_max
                      , double stock_z)
{
    int j;
    if (n_lines < 1 || n_lines > OT_MAX_LINES || n_rows < 1
        || n_rows > OT_MAX_ROWS || !(EA > 0.) || !(exit_radius >= 0.)
        || !(t_min <= t_ref && t_ref <= t_max))
        return -1;
    for (j = 0; j < n_rows; j++)
        if (rows[j] < 0 || rows[j] > 5)
            return -1;
    s->n_lines = n_lines;
    s->n_rows = n_rows;
    for (j = 0; j < n_rows; j++)
        s->rows[j] = rows[j];
    s->EA = EA;
    s->internal_length = internal_length;
    s->t_min = t_min;
    s->t_max = t_max;
    s->t_ref = t_ref;
    s->exit_radius = exit_radius;
    s->wrap_min = wrap_min;
    s->wrap_max = wrap_max;
    s->stock_z = stock_z;
    bump_generation(s);
    return 0;
}

int __visible
opentether_set_winch(struct opentether_shared *s, double drum_radius
                     , double groove_pitch, double fleet_distance
                     , double fleet_center_turns)
{
    if (!(drum_radius > 0.) || !(groove_pitch >= 0.))
        return -1;
    s->drum_radius = drum_radius;
    s->groove_pitch = groove_pitch;
    s->fleet_distance = fleet_distance;
    s->fleet_center_turns = fleet_center_turns;
    double h = groove_pitch / (OT_TAU * drum_radius);
    s->k_drum = drum_radius * sqrt(1. + h * h);
    double s0 = groove_pitch * (-fleet_center_turns);
    s->fleet_s0_term = sqrt(fleet_distance * fleet_distance + s0 * s0);
    bump_generation(s);
    return 0;
}

int __visible
opentether_set_line(struct opentether_shared *s, int i, double ex, double ey
                    , double ez, int wrap, double arrival, double ax
                    , double ay, double az, double offset, double scale)
{
    if (i < 0 || i >= OT_MAX_LINES || (wrap != 1 && wrap != -1)
        || !(scale > 0.))
        return -1;
    struct ot_line *ln = &s->line[i];
    ln->ex = ex;
    ln->ey = ey;
    ln->ez = ez;
    ln->wrap = wrap;
    ln->arrival = arrival;
    ln->ax = ax;
    ln->ay = ay;
    ln->az = az;
    ln->offset = offset;
    ln->scale = scale;
    bump_generation(s);
    return 0;
}

// Post compliance.  post[i] = post index of line i (lines hooked to the
// same post share it, 0 <= post < n), stiffness = N/mm per post in xy
// (machine JSON "anchor_stiffness"); stiffness <= 0 or not finite = rigid.
int __visible
opentether_set_posts(struct opentether_shared *s, int n, int *post
                     , double stiffness)
{
    int i, np = 0;
    if (n != s->n_lines)
        return -1;
    for (i = 0; i < n; i++) {
        if (post[i] < 0 || post[i] >= n)
            return -1;
        if (post[i] + 1 > np)
            np = post[i] + 1;
    }
    for (i = 0; i < n; i++)
        s->line[i].post = post[i];
    s->n_posts = np;
    s->anchor_k = (stiffness > 0. && isfinite(stiffness)) ? stiffness : 0.;
    bump_generation(s);
    return 0;
}

// Change one line offset c_i.  Unlike the other setters this may be called
// while steps are being generated (continuous trim): the value is stored
// atomically, so a concurrent evaluation sees either the old or the new
// offset.  The caller keeps each change to about one microstep.
int __visible
opentether_set_offset(struct opentether_shared *s, int i, double offset)
{
    if (i < 0 || i >= s->n_lines || !isfinite(offset))
        return -1;
    __atomic_store(&s->line[i].offset, &offset, __ATOMIC_RELAXED);
    bump_generation(s);
    return 0;
}

// Yaw map psi[j*nx + i] (rad) on a regular grid.  nx = 0 disables it.
int __visible
opentether_set_yaw_map(struct opentether_shared *s, int nx, int ny, double x0
                       , double y0, double dx, double dy, double *psi)
{
    int k;
    if (nx == 0 || ny == 0) {
        s->yaw_nx = s->yaw_ny = 0;
        bump_generation(s);
        return 0;
    }
    if (nx < 2 || ny < 2 || nx * ny > OT_MAX_YAW || !(dx > 0.) || !(dy > 0.))
        return -1;
    for (k = 0; k < nx * ny; k++)
        s->yaw[k] = psi[k];
    s->yaw_x0 = x0;
    s->yaw_y0 = y0;
    s->yaw_dx = dx;
    s->yaw_dy = dy;
    s->yaw_nx = nx;
    s->yaw_ny = ny;
    bump_generation(s);
    return 0;
}

// Wrench the lines must deliver (in the order of `rows`, N and N*mm)
int __visible
opentether_set_wrench(struct opentether_shared *s, double *w, int n)
{
    int j;
    if (n != s->n_rows)
        return -1;
    for (j = 0; j < n; j++)
        s->w_target[j] = w[j];
    bump_generation(s);
    return 0;
}

struct stepper_kinematics * __visible
opentether_stepper_alloc(struct opentether_shared *s, int line_index)
{
    if (!s || line_index < 0 || line_index >= OT_MAX_LINES)
        return NULL;
    struct opentether_stepper *os = malloc(sizeof(*os));
    if (!os)
        return NULL;
    memset(os, 0, sizeof(*os));
    os->s = s;
    os->idx = line_index;
    os->sk.calc_position_cb = opentether_stepper_calc_position;
    os->sk.active_flags = AF_X | AF_Y;
    return &os->sk;
}

int __visible
opentether_eval_size(int n_lines)
{
    return OT_EVAL_HDR + OT_EVAL_PER_LINE * n_lines;
}

// Evaluate all lines at (x, y, psi) (psi from the yaw map if use_map).
// T (n values or NULL): tensions to use instead of the planned
// distribution (stretch and post deflection, e.g. measured tensions);
// t_ref > 0 plans the distribution around that preferred tension instead
// of the configured one.  Pure: the shared configuration is not changed.
// out: [x, y, psi, geom_ok, feasible, wrap_ok, residual, 0] then per line
// [length, free, wrap, T, L0, q, theta, pos, ux, uy, uz,
//  dl/dx, dl/dy, dl/dpsi, lever_x, lever_y, anchor_dx, anchor_dy].
// The Jacobian treats the anchors as fixed (the post deflection changes
// with the pose by ~T/(k l) relative, far below anything that matters for
// Gauss-Newton).  Returns 0 if valid.
int __visible
opentether_eval_ex(struct opentether_shared *s, double x, double y
                   , double psi, int use_map, double *T, double t_ref
                   , double *out, int out_len)
{
    int n = s->n_lines, i;
    if (out_len < opentether_eval_size(n) || !s->configured)
        return -2;
    struct ot_result r;
    if (use_map)
        psi = yaw_lookup(s, x, y);
    memset(&r, 0, sizeof(r));
    int ret = ot_compute_ex(s, x, y, psi, T, t_ref, &r);
    for (i = 0; i < out_len; i++)
        out[i] = NAN;
    out[0] = x;
    out[1] = y;
    out[2] = psi;
    out[3] = r.geom_ok;
    out[4] = r.feasible;
    out[5] = r.wrap_ok;
    out[6] = r.residual;
    out[7] = 0.;
    if (ret)
        return -1;
    for (i = 0; i < n; i++) {
        double *o = &out[OT_EVAL_HDR + OT_EVAL_PER_LINE * i];
        const double *u = r.u[i], *l = r.lever[i];
        o[0] = r.length[i];
        o[1] = r.free_len[i];
        o[2] = r.phi[i];
        o[3] = r.T[i];
        o[4] = r.L0[i];
        o[5] = r.q[i];
        o[6] = r.theta[i];
        o[7] = r.pos[i];
        o[8] = u[0];
        o[9] = u[1];
        o[10] = u[2];
        o[11] = -u[0];
        o[12] = -u[1];
        o[13] = -(l[0] * u[1] - l[1] * u[0]);
        o[14] = l[0];
        o[15] = l[1];
        o[16] = r.defl[i][0];
        o[17] = r.defl[i][1];
    }
    return 0;
}

int __visible
opentether_eval(struct opentether_shared *s, double x, double y, double psi
                , int use_map, double *out, int out_len)
{
    return opentether_eval_ex(s, x, y, psi, use_map, NULL, 0., out, out_len);
}

double __visible
opentether_yaw(struct opentether_shared *s, double x, double y)
{
    return yaw_lookup(s, x, y);
}

double __visible
opentether_drum_payout(struct opentether_shared *s, double theta)
{
    return drum_payout(s, theta);
}

double __visible
opentether_drum_angle(struct opentether_shared *s, double payout)
{
    return drum_angle(s, payout);
}

// stats: [calls, cache_hits, geometry_errors, wrap_warnings, infeasible,
//         generation]
void __visible
opentether_get_stats(struct opentether_shared *s, long *out)
{
    out[0] = OT_LOAD(s->n_calls);
    out[1] = OT_LOAD(s->n_hits);
    out[2] = OT_LOAD(s->n_geom_err);
    out[3] = OT_LOAD(s->n_wrap_warn);
    out[4] = OT_LOAD(s->n_infeasible);
    out[5] = s->generation;
}

// Pose (x, y) of the most recent invalid-geometry and infeasible
// evaluations: out = [geom_x, geom_y, infeasible_x, infeasible_y]
void __visible
opentether_get_last_errors(struct opentether_shared *s, double *out)
{
    out[0] = s->last_geom_err[0];
    out[1] = s->last_geom_err[1];
    out[2] = s->last_infeasible[0];
    out[3] = s->last_infeasible[1];
}

void __visible
opentether_reset_stats(struct opentether_shared *s)
{
    __atomic_store_n(&s->n_calls, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&s->n_hits, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&s->n_geom_err, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&s->n_wrap_warn, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&s->n_infeasible, 0, __ATOMIC_RELAXED);
}

/* cffi declarations.  firmware/klipper/install.sh copies the block between
   the markers into klippy/chelper/__init__.py (defs_kin_opentether); the
   test harness reads it from here too.
CFFI_DEFS_BEGIN
    struct opentether_shared *opentether_shared_alloc(void);
    int opentether_set_params(struct opentether_shared *s, int n_lines
        , int n_rows, int *rows, double EA, double internal_length
        , double t_min, double t_max, double t_ref, double exit_radius
        , double wrap_min, double wrap_max, double stock_z);
    int opentether_set_winch(struct opentether_shared *s, double drum_radius
        , double groove_pitch, double fleet_distance
        , double fleet_center_turns);
    int opentether_set_line(struct opentether_shared *s, int i, double ex
        , double ey, double ez, int wrap, double arrival, double ax
        , double ay, double az, double offset, double scale);
    int opentether_set_yaw_map(struct opentether_shared *s, int nx, int ny
        , double x0, double y0, double dx, double dy, double *psi);
    int opentether_set_wrench(struct opentether_shared *s, double *w, int n);
    int opentether_set_posts(struct opentether_shared *s, int n, int *post
        , double stiffness);
    int opentether_set_offset(struct opentether_shared *s, int i
        , double offset);
    struct stepper_kinematics *opentether_stepper_alloc(
        struct opentether_shared *s, int line_index);
    int opentether_eval_size(int n_lines);
    int opentether_eval(struct opentether_shared *s, double x, double y
        , double psi, int use_map, double *out, int out_len);
    int opentether_eval_ex(struct opentether_shared *s, double x, double y
        , double psi, int use_map, double *T, double t_ref, double *out
        , int out_len);
    double opentether_yaw(struct opentether_shared *s, double x, double y);
    double opentether_drum_payout(struct opentether_shared *s, double theta);
    double opentether_drum_angle(struct opentether_shared *s, double payout);
    void opentether_get_stats(struct opentether_shared *s, long *out);
    void opentether_get_last_errors(struct opentether_shared *s
        , double *out);
    void opentether_reset_stats(struct opentether_shared *s);
CFFI_DEFS_END
*/
