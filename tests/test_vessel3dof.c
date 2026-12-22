/**
 * @file test_vessel3dof.c
 * @brief The simulated boat of tools/vessel3dof: what equations (1) to (12)
 *        of Menges and Rasheed (arXiv:2211.08360v2, Section 2.1) require.
 *
 * Every coefficient below is a test value chosen to exercise a term. None is
 * a parameter of the Jundia boat.
 */
#include <vessel3dof/vessel3dof.h>

#include <assert.h>
#include <math.h>
#include <stdio.h>

#define TICK_S 0.125 /* Section III: the DTI updates every 125 ms. */

static fdt_v3_params_t inertia_only(void)
{
    fdt_v3_params_t p = {0};
    p.m11 = 12.0;
    p.m22 = 15.0;
    p.m23 = 0.8;
    p.m33 = 2.5;
    return p;
}

/** With no force and no motion the boat stays where it is. */
static void test_rest(void)
{
    const fdt_v3_params_t p = inertia_only();
    fdt_v3_state_t s = {.x_m = 3.0, .y_m = -2.0, .psi_rad = 0.7};
    for (int i = 0; i < 80; i++) {
        assert(fdt_v3_step(&p, &s, NULL, NULL, TICK_S) == 0);
    }
    assert(fabs(s.x_m - 3.0) < 1e-12 && fabs(s.y_m + 2.0) < 1e-12);
    assert(fabs(s.psi_rad - 0.7) < 1e-12);
    assert(s.u_mps == 0.0 && s.v_mps == 0.0 && s.r_rps == 0.0);
}

/** Equation (1): pure surge moves the boat along its heading. */
static void test_kinematics(void)
{
    const fdt_v3_params_t p = inertia_only();
    const double psi = 0.5;
    fdt_v3_state_t s = {.psi_rad = psi, .u_mps = 2.0};
    for (int i = 0; i < 80; i++) { /* 10 s */
        assert(fdt_v3_step(&p, &s, NULL, NULL, TICK_S) == 0);
    }
    assert(fabs(s.x_m - 20.0 * cos(psi)) < 1e-9);
    assert(fabs(s.y_m - 20.0 * sin(psi)) < 1e-9);
    assert(fabs(s.u_mps - 2.0) < 1e-12);
}

/**
 * Equation (10): C is skew-symmetric, so nu^T C nu = 0 and the Coriolis term
 * does no work. With no damping and no force the kinetic energy holds in the
 * equations, so what the integrator loses must shrink with the step: here by
 * well over the factor of 16 a fourth-order method owes.
 */
static double coriolis_energy_drift(double dt, int steps)
{
    const fdt_v3_params_t p = inertia_only();
    fdt_v3_state_t s = {.u_mps = 1.5, .v_mps = 0.4, .r_rps = 0.3};
    const double e0 = fdt_v3_kinetic_energy(&p, &s);
    for (int i = 0; i < steps; i++) {
        assert(fdt_v3_step(&p, &s, NULL, NULL, dt) == 0);
    }
    /* The velocities themselves did change: the term is active. */
    assert(fabs(s.u_mps - 1.5) > 1e-3);
    return fabs(fdt_v3_kinetic_energy(&p, &s) - e0) / e0;
}

static void test_coriolis_does_no_work(void)
{
    const double coarse = coriolis_energy_drift(TICK_S, 800); /* 100 s */
    const double fine   = coriolis_energy_drift(TICK_S / 2.0, 1600);
    assert(coarse < 1e-3);
    assert(fine < coarse / 16.0);
}

/**
 * Equations (5) and (11a): under a constant surge force and linear damping
 * the surge speed settles where the damping balances the force,
 * u = X / (-X_u).
 */
static void test_terminal_speed(void)
{
    fdt_v3_params_t p = inertia_only();
    p.Xu = -6.0;
    p.Yv = -9.0;
    p.Nr = -1.5;
    const fdt_v3_force_t tau = {.X_n = 9.0};
    fdt_v3_state_t s = {0};
    for (int i = 0; i < 800; i++) {
        assert(fdt_v3_step(&p, &s, &tau, NULL, TICK_S) == 0);
    }
    assert(fabs(s.u_mps - 1.5) < 1e-6);
    assert(fabs(s.v_mps) < 1e-12 && fabs(s.r_rps) < 1e-12);
}

/** Equation (3): tau and tau_d enter the same way. */
static void test_disturbance_adds_to_control(void)
{
    fdt_v3_params_t p = inertia_only();
    p.Xu = -6.0;
    p.Yv = -9.0;
    p.Nr = -1.5;
    const fdt_v3_force_t a = {.X_n = 4.0, .Y_n = 1.0, .N_nm = -0.2};
    const fdt_v3_force_t b = {.X_n = 1.0, .Y_n = -0.5, .N_nm = 0.3};
    const fdt_v3_force_t sum = {.X_n = 5.0, .Y_n = 0.5, .N_nm = 0.1};
    fdt_v3_state_t s1 = {0}, s2 = {0};
    for (int i = 0; i < 80; i++) {
        assert(fdt_v3_step(&p, &s1, &a, &b, TICK_S) == 0);
        assert(fdt_v3_step(&p, &s2, &sum, NULL, TICK_S) == 0);
    }
    assert(fabs(s1.x_m - s2.x_m) < 1e-12 && fabs(s1.y_m - s2.y_m) < 1e-12);
    assert(fabs(s1.psi_rad - s2.psi_rad) < 1e-12);
}

/**
 * The property the injector's sinusoid lacks: a different command gives a
 * different trajectory. A cage turned to one side yaws the boat one way, the
 * mirrored command yaws it the other way by the same amount.
 */
static void test_responds_to_command(void)
{
    fdt_v3_params_t p = inertia_only();
    p.m23 = 0.0;
    p.Xu = -6.0;
    p.Yv = -9.0;
    p.Nr = -1.5;
    const fdt_v3_thruster_t th = {.thrust_max_n = 20.0, .lever_m = 0.5};
    const fdt_actuation_t left  = {.throttle_pct = 50.0f, .cage_rad = 0.2f};
    const fdt_actuation_t right = {.throttle_pct = 50.0f, .cage_rad = -0.2f};
    const fdt_actuation_t ahead = {.throttle_pct = 50.0f, .cage_rad = 0.0f};

    fdt_v3_force_t fl, fr, fa;
    assert(fdt_v3_thrust(&th, &left, &fl) == 0);
    assert(fdt_v3_thrust(&th, &right, &fr) == 0);
    assert(fdt_v3_thrust(&th, &ahead, &fa) == 0);
    assert(fabs(fa.X_n - 10.0) < 1e-9 && fa.Y_n == 0.0 && fa.N_nm == 0.0);

    fdt_v3_state_t sl = {0}, sr = {0}, sa = {0};
    for (int i = 0; i < 40; i++) {
        assert(fdt_v3_step(&p, &sl, &fl, NULL, TICK_S) == 0);
        assert(fdt_v3_step(&p, &sr, &fr, NULL, TICK_S) == 0);
        assert(fdt_v3_step(&p, &sa, &fa, NULL, TICK_S) == 0);
    }
    assert(fabs(sa.psi_rad) < 1e-12 && fabs(sa.y_m) < 1e-12);
    assert(fabs(sl.psi_rad) > 1e-2);
    assert(fabs(sl.psi_rad + sr.psi_rad) < 1e-9);
    assert(fabs(sl.y_m + sr.y_m) < 1e-9);
    assert(fabs(sl.x_m - sr.x_m) < 1e-9);
}

/** Halving the step changes a fourth-order result by about one sixteenth. */
static void test_rk4_order(void)
{
    fdt_v3_params_t p = inertia_only();
    p.Xu = -6.0;  p.Xuu = -2.0;
    p.Yv = -9.0;  p.Yvv = -3.0;
    p.Nr = -1.5;  p.Nrr = -0.5;
    const fdt_v3_force_t tau = {.X_n = 9.0, .Y_n = 1.0, .N_nm = 0.4};

    double x[3];
    const int steps[3] = {8, 16, 32};
    for (int k = 0; k < 3; k++) {
        fdt_v3_state_t s = {0};
        const double dt = 1.0 / (double)steps[k];
        for (int i = 0; i < steps[k]; i++) {
            assert(fdt_v3_step(&p, &s, &tau, NULL, dt) == 0);
        }
        x[k] = s.x_m;
    }
    const double ratio = fabs(x[0] - x[1]) / fabs(x[1] - x[2]);
    assert(ratio > 10.0 && ratio < 24.0);
}

/** The heading stays in (-pi, pi]. */
static void test_heading_wraps(void)
{
    const fdt_v3_params_t p = inertia_only();
    fdt_v3_state_t s = {.r_rps = 1.0};
    for (int i = 0; i < 800; i++) {
        assert(fdt_v3_step(&p, &s, NULL, NULL, TICK_S) == 0);
        assert(s.psi_rad > -3.14159265358979323846 - 1e-12);
        assert(s.psi_rad <= 3.14159265358979323846 + 1e-12);
    }
}

static void test_rejects_bad_input(void)
{
    fdt_v3_params_t p = inertia_only();
    fdt_v3_state_t s = {0};
    double a, b, c;
    assert(fdt_v3_step(NULL, &s, NULL, NULL, TICK_S) == -1);
    assert(fdt_v3_step(&p, NULL, NULL, NULL, TICK_S) == -1);
    assert(fdt_v3_step(&p, &s, NULL, NULL, 0.0) == -1);
    assert(fdt_v3_accel(&p, &s, NULL, NULL, NULL, &b, &c) == -1);
    p.m23 = 10.0; /* m22 m33 - m23^2 < 0: not positive definite */
    assert(fdt_v3_params_check(&p) == -1);
    assert(fdt_v3_step(&p, &s, NULL, NULL, TICK_S) == -1);
    assert(fdt_v3_accel(&p, &s, NULL, NULL, &a, &b, &c) == -1);
    assert(fdt_v3_thrust(NULL, NULL, NULL) == -1);
}

int main(void)
{
    test_rest();
    test_kinematics();
    test_coriolis_does_no_work();
    test_terminal_speed();
    test_disturbance_adds_to_control();
    test_responds_to_command();
    test_rk4_order();
    test_heading_wraps();
    test_rejects_bad_input();
    printf("vessel3dof: all tests passed\n");
    return 0;
}
