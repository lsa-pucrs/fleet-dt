#include <vessel3dof/vessel3dof.h>

#include <math.h>
#include <stddef.h>

#define FDT_V3_PI 3.14159265358979323846

static double wrap_pi(double a)
{
    while (a > FDT_V3_PI) {
        a -= 2.0 * FDT_V3_PI;
    }
    while (a <= -FDT_V3_PI) {
        a += 2.0 * FDT_V3_PI;
    }
    return a;
}

int fdt_v3_params_check(const fdt_v3_params_t *p)
{
    if (p == NULL) {
        return -1;
    }
    /* Sylvester's criterion on the matrix of (7). */
    const double det = p->m22 * p->m33 - p->m23 * p->m23;
    if (!(p->m11 > 0.0) || !(p->m22 > 0.0) || !(det > 0.0)) {
        return -1;
    }
    return 0;
}

int fdt_v3_accel(const fdt_v3_params_t *p, const fdt_v3_state_t *s,
                 const fdt_v3_force_t *tau, const fdt_v3_force_t *tau_d,
                 double *du, double *dv, double *dr)
{
    if (s == NULL || du == NULL || dv == NULL || dr == NULL ||
        fdt_v3_params_check(p) < 0) {
        return -1;
    }

    const double u = s->u_mps, v = s->v_mps, r = s->r_rps;
    const double au = fabs(u), av = fabs(v), ar = fabs(r);

    /* Damping, equations (11a) to (11e). */
    const double d11 = -p->Xu - p->Xuu * au - p->Xuuu * u * u;
    const double d22 = -p->Yv - p->Yvv * av - p->Yrv * ar - p->Yvvv * v * v;
    const double d23 = -p->Yr - p->Yvr * av - p->Yrr * ar;
    const double d32 = -p->Nv - p->Nvv * av - p->Nrv * ar;
    const double d33 = -p->Nr - p->Nvr * av - p->Nrr * ar - p->Nrrr * r * r;

    /* Coriolis, equations (12a) to (12d). */
    const double c13 = -p->m22 * v - p->m23 * r;
    const double c23 = p->m11 * u;

    double fx = -(d11 * u) - (c13 * r);
    double fy = -(d22 * v + d23 * r) - (c23 * r);
    double fn = -(d32 * v + d33 * r) - (-c13 * u - c23 * v);

    if (tau != NULL) {
        fx += tau->X_n;
        fy += tau->Y_n;
        fn += tau->N_nm;
    }
    if (tau_d != NULL) {
        fx += tau_d->X_n;
        fy += tau_d->Y_n;
        fn += tau_d->N_nm;
    }

    /* M^-1 of (8), written out for the block structure of (7). */
    const double det = p->m22 * p->m33 - p->m23 * p->m23;
    *du = fx / p->m11;
    *dv = (p->m33 * fy - p->m23 * fn) / det;
    *dr = (p->m22 * fn - p->m23 * fy) / det;
    return 0;
}

/** Time derivative of the whole state: (1) for eta, (5) for nu. */
static int deriv(const fdt_v3_params_t *p, const fdt_v3_state_t *s,
                 const fdt_v3_force_t *tau, const fdt_v3_force_t *tau_d,
                 fdt_v3_state_t *d)
{
    const double c = cos(s->psi_rad), sn = sin(s->psi_rad);
    d->x_m     = c * s->u_mps - sn * s->v_mps;
    d->y_m     = sn * s->u_mps + c * s->v_mps;
    d->psi_rad = s->r_rps;
    return fdt_v3_accel(p, s, tau, tau_d, &d->u_mps, &d->v_mps, &d->r_rps);
}

static fdt_v3_state_t axpy(const fdt_v3_state_t *s, const fdt_v3_state_t *d,
                           double h)
{
    fdt_v3_state_t o;
    o.x_m     = s->x_m + h * d->x_m;
    o.y_m     = s->y_m + h * d->y_m;
    o.psi_rad = s->psi_rad + h * d->psi_rad;
    o.u_mps   = s->u_mps + h * d->u_mps;
    o.v_mps   = s->v_mps + h * d->v_mps;
    o.r_rps   = s->r_rps + h * d->r_rps;
    return o;
}

int fdt_v3_step(const fdt_v3_params_t *p, fdt_v3_state_t *s,
                const fdt_v3_force_t *tau, const fdt_v3_force_t *tau_d,
                double dt_s)
{
    if (s == NULL || !(dt_s > 0.0) || fdt_v3_params_check(p) < 0) {
        return -1;
    }

    fdt_v3_state_t k1, k2, k3, k4, t;
    if (deriv(p, s, tau, tau_d, &k1) < 0) {
        return -1;
    }
    t = axpy(s, &k1, dt_s / 2.0);
    if (deriv(p, &t, tau, tau_d, &k2) < 0) {
        return -1;
    }
    t = axpy(s, &k2, dt_s / 2.0);
    if (deriv(p, &t, tau, tau_d, &k3) < 0) {
        return -1;
    }
    t = axpy(s, &k3, dt_s);
    if (deriv(p, &t, tau, tau_d, &k4) < 0) {
        return -1;
    }

    const double h = dt_s / 6.0;
    s->x_m     += h * (k1.x_m + 2.0 * k2.x_m + 2.0 * k3.x_m + k4.x_m);
    s->y_m     += h * (k1.y_m + 2.0 * k2.y_m + 2.0 * k3.y_m + k4.y_m);
    s->psi_rad += h * (k1.psi_rad + 2.0 * k2.psi_rad + 2.0 * k3.psi_rad +
                       k4.psi_rad);
    s->u_mps   += h * (k1.u_mps + 2.0 * k2.u_mps + 2.0 * k3.u_mps + k4.u_mps);
    s->v_mps   += h * (k1.v_mps + 2.0 * k2.v_mps + 2.0 * k3.v_mps + k4.v_mps);
    s->r_rps   += h * (k1.r_rps + 2.0 * k2.r_rps + 2.0 * k3.r_rps + k4.r_rps);
    s->psi_rad  = wrap_pi(s->psi_rad);
    return 0;
}

int fdt_v3_thrust(const fdt_v3_thruster_t *th, const fdt_actuation_t *a,
                  fdt_v3_force_t *tau)
{
    if (th == NULL || a == NULL || tau == NULL) {
        return -1;
    }
    const double t = th->thrust_max_n * (double)a->throttle_pct / 100.0;
    tau->X_n  = t * cos((double)a->cage_rad);
    tau->Y_n  = t * sin((double)a->cage_rad);
    /* The force acts lever_m aft of the centre of gravity. */
    tau->N_nm = -th->lever_m * tau->Y_n;
    return 0;
}

double fdt_v3_kinetic_energy(const fdt_v3_params_t *p,
                             const fdt_v3_state_t *s)
{
    if (p == NULL || s == NULL) {
        return 0.0;
    }
    const double u = s->u_mps, v = s->v_mps, r = s->r_rps;
    return 0.5 * (p->m11 * u * u + p->m22 * v * v + 2.0 * p->m23 * v * r +
                  p->m33 * r * r);
}
