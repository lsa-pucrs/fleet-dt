#include "anticipation.h"

#include <fleet_dt/geo.h>
#include <fleet_dt/kalman.h>
#include <fleet_dt/predict.h>
#include <fleet_dt/queue.h>

#include <math.h>
#include <string.h>

#define PI      3.14159265358979323846
#define RAD2DEG 57.29577951308232
#define G_MPS2  9.80665

/** Where the simulated boat sails: the site the injector uses. */
#define LAT0 (-30.05)
#define LON0 (-51.17)

/** Horizontal and vertical magnetic field at the site, microtesla. */
#define MAG_H_UT 18.0
#define MAG_Z_UT (-14.0)

/** RK4 sub-steps of the true boat per DT tick. */
#define SUBSTEPS 5

/* ---- pi: this tool's own control law, not the paper's ------------------ */

#define CRUISE_MPS    1.0  /**< Speed the path is sailed at. */
#define LOOKAHEAD_M   3.0  /**< Line-of-sight lookahead distance. */
#define KP_HEADING    2.0  /**< Cage angle per radian of heading error. */
#define KD_HEADING    2.0  /**< Cage angle per rad/s of yaw rate. */
#define CAGE_MAX_RAD  0.5  /**< Cage angle limit. */
#define KP_SPEED      30.0 /**< Throttle percent per m/s of speed error. */
#define CIRCLE_R_M    10.0 /**< Radius of FDT_ANT_CIRCLE. */
#define ACCEPT_M      2.0  /**< A waypoint counts as reached this early. */

/* ---- sensor noise at noise_scale 1: this tool's own figures ------------ */

#define SIG_GPS_POS_M   1.0
#define SIG_GPS_VEL_MPS 0.05
#define SIG_GYRO_RPS    0.005
#define SIG_ACCEL_MPS2  0.05
#define SIG_MAG_UT      0.5

/* ---- disturbance at level 1: this tool's own process ------------------- */

#define DIST_TAU_S   10.0 /**< Correlation time of the force. */
#define DIST_SIG_X_N 1.0
#define DIST_SIG_Y_N 1.0
#define DIST_SIG_N_NM 0.2

static const double WAYPOINTS[][2] = {
    { 0.0, 0.0 }, { 25.0, 0.0 }, { 25.0, 25.0 }, { 50.0, 25.0 },
    { 50.0, 0.0 }, { 75.0, 0.0 }, { 75.0, 25.0 }, { 100.0, 25.0 },
};
#define N_WAYPOINTS (sizeof WAYPOINTS / sizeof WAYPOINTS[0])

/* ---- random numbers: splitmix64, so a seed fixes a run ----------------- */

static uint64_t rng_next(uint64_t *s)
{
    uint64_t z = (*s += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

/** Uniform in (0, 1). */
static double rng_uniform(uint64_t *s)
{
    return ((double)(rng_next(s) >> 11) + 0.5) / 9007199254740992.0;
}

/** Standard normal, Box-Muller. */
static double rng_normal(uint64_t *s)
{
    const double u1 = rng_uniform(s);
    const double u2 = rng_uniform(s);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * PI * u2);
}

static double wrap_pi(double a)
{
    a = fmod(a + PI, 2.0 * PI);
    if (a <= 0.0) {
        a += 2.0 * PI;
    }
    return a - PI;
}

static double clamp(double x, double lo, double hi)
{
    return (x < lo) ? lo : (x > hi) ? hi : x;
}

/* ---- nominal boat ------------------------------------------------------ */

void fdt_ant_nominal(fdt_v3_params_t *p, fdt_v3_thruster_t *th)
{
    /*
     * PROVISIONAL figures for the Tilapia hull of
     * lsa-pucrs/digital-twin-prototype-boat, to be replaced when the drift
     * cases of December 2026 close:
     *  - m11, m22, m33: loaded mass 10.320 kg and yaw inertia 0.4914 kg m^2
     *    (cfd/datasheet/TILAPIA-DATASHEET.md) plus added mass by Muske et
     *    al., ACC 2008, p. 563, eqs. (6)-(8);
     *  - X_|u|u, X_uuu: non-negative least squares on the fixed-hull
     *    resistance at 0.5, 1.0, 1.5, 2.0 m/s (cfd/results.csv); valid from
     *    0 to 2.0 m/s;
     *  - Y_|v|v: the 10 degree drift case at 1.0 m/s (side force 0.929 N);
     *  - N_v: the yaw moment of that case (0.653 N m, bow away from the
     *    stream); the added masses alone give 1.251 N m, and N_v takes the
     *    difference;
     *  - N_|r|r: Klinger et al., arXiv 1702.05314, Table III, with the drag
     *    coefficient that reproduces that drift case (0.391).
     *  - thrust: the datasheet's ESTIMATE of 31.57 N at full throttle, and
     *    the thruster disc 0.289 m aft of the centre of gravity.
     */
    memset(p, 0, sizeof *p);
    p->m11  = 10.836;
    p->m22  = 18.152;
    p->m33  = 1.4289;
    p->Xuu  = -2.666;
    p->Xuuu = -0.3768;
    p->Yvv  = -30.81;
    p->Nv   = 3.445;
    p->Nrr  = -1.9511;

    th->thrust_max_n = 31.57;
    th->lever_m      = 0.289;
}

void fdt_ant_defaults(fdt_ant_run_t *r)
{
    memset(r, 0, sizeof *r);
    r->estimator    = FDT_ANT_NONE;
    r->n            = 8;
    r->degree       = 1;
    r->d            = 2;
    r->path         = FDT_ANT_STRAIGHT;
    r->noise_scale  = 1.0;
    r->warmup_ticks = 80;   /* 10 s: the deepest window (64) is full. */
    r->ticks        = 480;  /* 60 s. */
    r->seed         = 1;
}

/* ---- path geometry ----------------------------------------------------- */

/**
 * Cross-track error (m, positive to starboard of the path) and the course
 * of the path (rad, clockwise from north) at position (x north, y east).
 * @p seg is the waypoint leg in use and advances as legs are completed.
 */
static void path_ref(fdt_ant_path_t path, double x, double y, size_t *seg,
                     double *e, double *chi)
{
    if (path == FDT_ANT_CIRCLE) {
        /* Clockwise about a centre CIRCLE_R_M to port of the start. */
        const double dx = x - 0.0, dy = y - CIRCLE_R_M;
        const double th = atan2(dy, dx);
        *chi = wrap_pi(th + PI / 2.0);
        *e   = CIRCLE_R_M - sqrt(dx * dx + dy * dy);
        return;
    }
    if (path == FDT_ANT_STRAIGHT) {
        *chi = 30.0 / RAD2DEG;
        *e   = -x * sin(*chi) + y * cos(*chi);
        return;
    }
    for (;;) {
        const double *a = WAYPOINTS[*seg];
        const double *b = WAYPOINTS[*seg + 1];
        const double lx = b[0] - a[0], ly = b[1] - a[1];
        const double len = sqrt(lx * lx + ly * ly);
        const double along = ((x - a[0]) * lx + (y - a[1]) * ly) / len;
        if (along > len - ACCEPT_M && *seg + 2 < N_WAYPOINTS) {
            (*seg)++;
            continue;
        }
        *chi = atan2(ly, lx);
        *e   = -(x - a[0]) * sin(*chi) + (y - a[1]) * cos(*chi);
        return;
    }
}

/** Heading the path asks for at cross-track error @p e: line of sight. */
static double los_heading(double e, double chi)
{
    return wrap_pi(chi + atan(-e / LOOKAHEAD_M));
}

/* ---- conversions between the twin's state and the boat model ----------- */

static void state_to_xy(const fdt_state_t *b, double *x, double *y)
{
    double east = 0.0, north = 0.0;
    fdt_geo_offset(LAT0, LON0, (double)b->lat_deg, (double)b->lon_deg,
                   &east, &north);
    *x = north;
    *y = east;
}

static void v3_to_state(const fdt_v3_state_t *s, fdt_state_t *b)
{
    memset(b, 0, sizeof *b);
    b->lat_deg      = (float)(LAT0 + s->x_m / FDT_M_PER_DEG_LAT);
    b->lon_deg      = (float)(LON0 + s->y_m / fdt_geo_m_per_deg_lon(LAT0));
    b->yaw_deg      = (float)(s->psi_rad * RAD2DEG);
    b->surge_mps    = (float)s->u_mps;
    b->sway_mps     = (float)s->v_mps;
    b->yaw_rate_rps = (float)s->r_rps;
}

static void state_to_v3(const fdt_state_t *b, fdt_v3_state_t *s)
{
    state_to_xy(b, &s->x_m, &s->y_m);
    s->psi_rad = (double)b->yaw_deg / RAD2DEG;
    s->u_mps   = (double)b->surge_mps;
    s->v_mps   = (double)b->sway_mps;
    s->r_rps   = (double)b->yaw_rate_rps;
}

/* ---- pi ---------------------------------------------------------------- */

static double feedforward_pct(const fdt_v3_params_t *p,
                              const fdt_v3_thruster_t *th)
{
    const double u = CRUISE_MPS;
    const double drag = -(p->Xu * u + p->Xuu * u * u + p->Xuuu * u * u * u);
    return clamp(100.0 * drag / th->thrust_max_n, 0.0, 100.0);
}

static void control(const fdt_state_t *xhat, fdt_ant_path_t path,
                    size_t *seg, double ff_pct, fdt_actuation_t *a)
{
    double x = 0.0, y = 0.0, e = 0.0, chi = 0.0;
    state_to_xy(xhat, &x, &y);
    path_ref(path, x, y, seg, &e, &chi);

    const double psi_d = los_heading(e, chi);
    const double e_psi = wrap_pi(psi_d - (double)xhat->yaw_deg / RAD2DEG);
    /* A positive cage angle pushes the stern to starboard and turns the bow
     * to port (fdt_v3_thrust), so a turn to starboard needs a negative one. */
    const double cage = -clamp(KP_HEADING * e_psi -
                               KD_HEADING * (double)xhat->yaw_rate_rps,
                               -CAGE_MAX_RAD, CAGE_MAX_RAD);
    const double thr = clamp(ff_pct + KP_SPEED * (CRUISE_MPS -
                                                  (double)xhat->surge_mps),
                             0.0, 100.0);
    a->throttle_pct = (float)thr;
    a->cage_rad     = (float)cage;
}

/* ---- estimators -------------------------------------------------------- */

/** B_k carried d ticks at constant ground velocity and constant yaw rate. */
static void project_cv(const fdt_state_t *b, unsigned d, fdt_state_t *out)
{
    const double t = (double)d * FDT_ANT_DT_S;
    const double psi = (double)b->yaw_deg / RAD2DEG;
    const double vn = b->surge_mps * cos(psi) - b->sway_mps * sin(psi);
    const double ve = b->surge_mps * sin(psi) + b->sway_mps * cos(psi);
    double x = 0.0, y = 0.0;
    state_to_xy(b, &x, &y);

    *out = *b;
    out->lat_deg = (float)(LAT0 + (x + vn * t) / FDT_M_PER_DEG_LAT);
    out->lon_deg = (float)(LON0 + (y + ve * t) /
                           fdt_geo_m_per_deg_lon(LAT0));
    out->yaw_deg = (float)(wrap_pi(psi + (double)b->yaw_rate_rps * t) *
                           RAD2DEG);
}

/* ---- one run ----------------------------------------------------------- */

int fdt_ant_run(const fdt_ant_run_t *run, fdt_ant_result_t *out)
{
    fdt_v3_params_t p;
    fdt_v3_thruster_t th;
    fdt_ant_nominal(&p, &th);
    return fdt_ant_run_with(run, &p, &th, out);
}

int fdt_ant_run_with(const fdt_ant_run_t *run, const fdt_v3_params_t *boat,
                     const fdt_v3_thruster_t *thruster, fdt_ant_result_t *out)
{
    if (run == NULL || out == NULL || boat == NULL || thruster == NULL ||
        fdt_v3_params_check(boat) != 0 || !(thruster->thrust_max_n > 0.0) ||
        run->d > FDT_ANT_MAX_D ||
        run->ticks == 0 || run->noise_scale < 0.0 ||
        run->model_error < 0.0 || run->model_error >= 1.0) {
        return -1;
    }
    if (run->estimator == FDT_ANT_HISTORY &&
        (run->degree > 2 || run->n < run->degree + 1 ||
         run->n > FDT_PREDICT_MAX_N)) {
        return -1;
    }

    uint64_t rng = run->seed * 0x9E3779B97F4A7C15ull + 0x1234567ull;
    const unsigned d = run->d;
    const double ns = run->noise_scale;

    /* The twin's boat and the true boat. */
    const fdt_v3_params_t nom = *boat;
    const fdt_v3_thruster_t th_nom = *thruster;
    fdt_v3_params_t tru = nom;
    fdt_v3_thruster_t th_tru;
    th_tru = th_nom;
    if (run->model_error > 0.0) {
        double *f[] = { &tru.m11, &tru.m22, &tru.m33, &tru.Xuu, &tru.Xuuu,
                        &tru.Yvv, &tru.Nrr, &th_tru.thrust_max_n };
        for (size_t i = 0; i < sizeof f / sizeof f[0]; i++) {
            *f[i] *= 1.0 + run->model_error * (2.0 * rng_uniform(&rng) - 1.0);
        }
    }
    const double ff = feedforward_pct(&nom, &th_nom);

    /* Start on the path, at cruise speed, on the path's course. */
    fdt_v3_state_t x = { 0 };
    size_t seg_true = 0, seg_ctl = 0;
    {
        double e = 0.0, chi = 0.0;
        path_ref(run->path, 0.0, 0.0, &seg_true, &e, &chi);
        x.psi_rad = chi;
        x.u_mps   = CRUISE_MPS;
    }

    fdt_kf_t kf;
    fdt_kf_config_t cfg = fdt_kf_defaults();
    const double floor_s = (ns > 0.01) ? ns : 0.01;
    cfg.gps_pos_sigma = SIG_GPS_POS_M * floor_s;
    cfg.gps_vel_sigma = SIG_GPS_VEL_MPS * floor_s;
    cfg.heading_sigma = atan(SIG_MAG_UT * floor_s / MAG_H_UT) * RAD2DEG;
    if (fdt_kf_init(&kf, FDT_ANT_DT_S, &cfg) != 0) {
        return -1;
    }

    fdt_state_t storage[FDT_PREDICT_MAX_N];
    fdt_queue_t q;
    if (fdt_queue_init(&q, storage, FDT_PREDICT_MAX_N) != 0) {
        return -1;
    }

    /* Rings of the last d+1 estimates and commands, indexed by tick. */
    fdt_state_t     est[FDT_ANT_MAX_D + 1];
    fdt_actuation_t cmd[FDT_ANT_MAX_D + 1];
    const unsigned ring = d + 1;
    const fdt_actuation_t idle = { (float)ff, 0.0f };

    fdt_v3_force_t applied = { 0 };
    fdt_v3_force_t dist = { 0 };
    const double dist_a = exp(-FDT_ANT_DT_S / DIST_TAU_S);
    const double dist_b = sqrt(1.0 - dist_a * dist_a);

    double s_pos = 0.0, s_yaw = 0.0, s_u = 0.0, s_r = 0.0;
    double s_trk = 0.0, s_hdg = 0.0;
    unsigned measured = 0;

    const unsigned total = run->warmup_ticks + run->ticks;
    for (unsigned k = 0; k < total; k++) {
        /* 1. Sensors read the true boat. */
        double du = 0.0, dv = 0.0, dr = 0.0;
        fdt_v3_accel(&tru, &x, &applied, &dist, &du, &dv, &dr);
        const double cpsi = cos(x.psi_rad), spsi = sin(x.psi_rad);
        const double vn = x.u_mps * cpsi - x.v_mps * spsi;
        const double ve = x.u_mps * spsi + x.v_mps * cpsi;

        fdt_input_t in;
        memset(&in, 0, sizeof in);
        in.ax_mps2 = (float)(du - x.v_mps * x.r_rps +
                             SIG_ACCEL_MPS2 * ns * rng_normal(&rng));
        in.ay_mps2 = (float)(dv + x.u_mps * x.r_rps +
                             SIG_ACCEL_MPS2 * ns * rng_normal(&rng));
        in.az_mps2 = (float)(-G_MPS2 + SIG_ACCEL_MPS2 * ns * rng_normal(&rng));
        in.wx_rps  = (float)(SIG_GYRO_RPS * ns * rng_normal(&rng));
        in.wy_rps  = (float)(SIG_GYRO_RPS * ns * rng_normal(&rng));
        in.wz_rps  = (float)(x.r_rps + SIG_GYRO_RPS * ns * rng_normal(&rng));
        in.mx_ut   = (float)(MAG_H_UT * cpsi + SIG_MAG_UT * ns * rng_normal(&rng));
        in.my_ut   = (float)(-MAG_H_UT * spsi + SIG_MAG_UT * ns * rng_normal(&rng));
        in.mz_ut   = (float)(MAG_Z_UT + SIG_MAG_UT * ns * rng_normal(&rng));
        in.gps_lat_deg = (float)(LAT0 + (x.x_m + SIG_GPS_POS_M * ns *
                                         rng_normal(&rng)) / FDT_M_PER_DEG_LAT);
        in.gps_lon_deg = (float)(LON0 + (x.y_m + SIG_GPS_POS_M * ns *
                                         rng_normal(&rng)) /
                                 fdt_geo_m_per_deg_lon(LAT0));
        in.vn_mps = (float)(vn + SIG_GPS_VEL_MPS * ns * rng_normal(&rng));
        in.ve_mps = (float)(ve + SIG_GPS_VEL_MPS * ns * rng_normal(&rng));
        in.vd_mps = (float)(SIG_GPS_VEL_MPS * ns * rng_normal(&rng));

        /* 2. B_k enters the twin's queue. */
        fdt_state_t b;
        fdt_kf_step(&kf, &in, &b);
        fdt_queue_push(&q, &b);

        /* 3. The estimate of the state at tick k + d. */
        fdt_state_t xhat = b;
        switch (run->estimator) {
        case FDT_ANT_HISTORY:
            if (fdt_queue_len(&q) < run->n ||
                fdt_predict(&q, run->n, d, run->degree, &xhat) != 0) {
                xhat = b;
            }
            break;
        case FDT_ANT_KALMAN:
            project_cv(&b, d, &xhat);
            break;
        case FDT_ANT_MODEL: {
            fdt_v3_state_t m;
            state_to_v3(&b, &m);
            for (unsigned j = 0; j < d; j++) {
                /* Tick k + j applies the command of tick k + j - d. */
                const long t = (long)k + (long)j - (long)d;
                const fdt_actuation_t *a = (t >= 0) ? &cmd[(unsigned)t % ring]
                                                    : &idle;
                fdt_v3_force_t tau;
                fdt_v3_thrust(&th_nom, a, &tau);
                fdt_v3_step(&nom, &m, &tau, NULL, FDT_ANT_DT_S);
            }
            v3_to_state(&m, &xhat);
            break;
        }
        case FDT_ANT_NONE:
        default:
            break;
        }

        /* The measures: the estimate made at tick k - d spoke of now. */
        if (k >= run->warmup_ticks && k >= d) {
            const fdt_state_t *e = (d == 0) ? &xhat : &est[(k - d) % ring];
            double ex = 0.0, ey = 0.0, pe = 0.0, chi = 0.0;
            state_to_xy(e, &ex, &ey);
            const double dp2 = (ex - x.x_m) * (ex - x.x_m) +
                               (ey - x.y_m) * (ey - x.y_m);
            const double dyaw = wrap_pi((double)e->yaw_deg / RAD2DEG -
                                        x.psi_rad) * RAD2DEG;
            s_pos += dp2;
            s_yaw += dyaw * dyaw;
            s_u   += ((double)e->surge_mps - x.u_mps) *
                     ((double)e->surge_mps - x.u_mps);
            s_r   += ((double)e->yaw_rate_rps - x.r_rps) *
                     ((double)e->yaw_rate_rps - x.r_rps);

            path_ref(run->path, x.x_m, x.y_m, &seg_true, &pe, &chi);
            const double dh = wrap_pi(x.psi_rad - los_heading(pe, chi)) *
                              RAD2DEG;
            s_trk += pe * pe;
            s_hdg += dh * dh;
            measured++;
        }
        est[k % ring] = xhat;

        /* 4. pi computes the command for the state on arrival. */
        fdt_actuation_t a_k;
        control(&xhat, run->path, &seg_ctl, ff, &a_k);

        /* 5. The boat applies the command that has just arrived. */
        const fdt_actuation_t a_now = (d == 0) ? a_k
                                    : (k >= d) ? cmd[(k - d) % ring] : idle;
        cmd[k % ring] = a_k;
        fdt_v3_thrust(&th_tru, &a_now, &applied);

        if (run->disturbance) {
            dist.X_n  = dist_a * dist.X_n +
                        dist_b * DIST_SIG_X_N * rng_normal(&rng);
            dist.Y_n  = dist_a * dist.Y_n +
                        dist_b * DIST_SIG_Y_N * rng_normal(&rng);
            dist.N_nm = dist_a * dist.N_nm +
                        dist_b * DIST_SIG_N_NM * rng_normal(&rng);
        }
        for (int i = 0; i < SUBSTEPS; i++) {
            if (fdt_v3_step(&tru, &x, &applied, &dist,
                            FDT_ANT_DT_S / SUBSTEPS) != 0) {
                return -1;
            }
        }
    }

    if (measured == 0) {
        return -1;
    }
    const double m = (double)measured;
    out->est_pos_m       = sqrt(s_pos / m);
    out->est_yaw_deg     = sqrt(s_yaw / m);
    out->est_surge_mps   = sqrt(s_u / m);
    out->est_yawrate_rps = sqrt(s_r / m);
    out->ctl_track_m     = sqrt(s_trk / m);
    out->ctl_heading_deg = sqrt(s_hdg / m);
    return 0;
}
