#include "../tools/anticipation/anticipation.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/*
 * The boat of these tests is NOT the Tilapia hull. It is the nominal set
 * plus a linear yaw damping chosen so that the control law of the tool
 * holds a course; the tests check the machinery of a run, not a hull.
 */
static void fixture(fdt_v3_params_t *p, fdt_v3_thruster_t *th)
{
    fdt_ant_nominal(p, th);
    p->Nr = -2.0;
}

static fdt_ant_result_t run(fdt_ant_estimator_t e, unsigned d, uint64_t seed)
{
    fdt_v3_params_t p;
    fdt_v3_thruster_t th;
    fdt_ant_run_t r;
    fdt_ant_result_t o;

    fixture(&p, &th);
    fdt_ant_defaults(&r);
    r.estimator = e;
    r.d = d;
    r.seed = seed;
    assert(fdt_ant_run_with(&r, &p, &th, &o) == 0);
    return o;
}

static double mean_pos(fdt_ant_estimator_t e, unsigned d)
{
    double s = 0.0;
    for (uint64_t seed = 1; seed <= 30; seed++) {
        s += run(e, d, seed).est_pos_m;
    }
    return s / 30.0;
}

int main(void)
{
    /* The same seed gives the same run, bit for bit. */
    {
        const fdt_ant_result_t a = run(FDT_ANT_HISTORY, 4, 7);
        const fdt_ant_result_t b = run(FDT_ANT_HISTORY, 4, 7);
        assert(memcmp(&a, &b, sizeof a) == 0);
        const fdt_ant_result_t c = run(FDT_ANT_HISTORY, 4, 8);
        assert(memcmp(&a, &c, sizeof a) != 0);
    }

    /* With no delay there is nothing to anticipate: projecting B_k zero
     * ticks and advancing the model zero ticks both return B_k. */
    {
        const fdt_ant_result_t n = run(FDT_ANT_NONE, 0, 3);
        const fdt_ant_result_t k = run(FDT_ANT_KALMAN, 0, 3);
        const fdt_ant_result_t m = run(FDT_ANT_MODEL, 0, 3);
        assert(memcmp(&n, &k, sizeof n) == 0);
        assert(memcmp(&n, &m, sizeof n) == 0);
    }

    /* Every measure of a run is finite and the boat stays near its path. */
    {
        const fdt_ant_result_t o = run(FDT_ANT_NONE, 0, 11);
        assert(isfinite(o.est_pos_m) && isfinite(o.est_yaw_deg) &&
               isfinite(o.est_surge_mps) && isfinite(o.est_yawrate_rps) &&
               isfinite(o.ctl_track_m) && isfinite(o.ctl_heading_deg));
        assert(o.ctl_track_m < 1.0);
    }

    /* Acting on the present state while the boat sails on for d ticks
     * misplaces it by about d ticks of travel; the estimators that carry
     * the state forward misplace it less. At 4 ticks and 1 m/s the boat
     * travels 0.5 m. */
    {
        const double none  = mean_pos(FDT_ANT_NONE, 4);
        const double proj  = mean_pos(FDT_ANT_KALMAN, 4);
        const double model = mean_pos(FDT_ANT_MODEL, 4);
        assert(none > 0.35);
        assert(proj < none);
        assert(model < none);
    }

    /* Arguments out of range are refused. */
    {
        fdt_v3_params_t p;
        fdt_v3_thruster_t th;
        fdt_ant_run_t r;
        fdt_ant_result_t o;

        fixture(&p, &th);
        fdt_ant_defaults(&r);
        assert(fdt_ant_run(NULL, &o) == -1);
        assert(fdt_ant_run(&r, NULL) == -1);
        assert(fdt_ant_run_with(&r, NULL, &th, &o) == -1);
        assert(fdt_ant_run_with(&r, &p, NULL, &o) == -1);

        r.d = FDT_ANT_MAX_D + 1;
        assert(fdt_ant_run_with(&r, &p, &th, &o) == -1);
        fdt_ant_defaults(&r);
        r.ticks = 0;
        assert(fdt_ant_run_with(&r, &p, &th, &o) == -1);
        fdt_ant_defaults(&r);
        r.estimator = FDT_ANT_HISTORY;
        r.n = 2;
        r.degree = 2; /* a parabola needs three states */
        assert(fdt_ant_run_with(&r, &p, &th, &o) == -1);
        r.degree = 3;
        r.n = 8;
        assert(fdt_ant_run_with(&r, &p, &th, &o) == -1);
        fdt_ant_defaults(&r);
        p.m11 = 0.0;
        assert(fdt_ant_run_with(&r, &p, &th, &o) == -1);
    }

    printf("anticipation: all tests passed\n");
    return 0;
}
