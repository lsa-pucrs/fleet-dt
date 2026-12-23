#ifndef FLEET_DT_TOOLS_VESSEL3DOF_H
#define FLEET_DT_TOOLS_VESSEL3DOF_H

#include <fleet_dt/model.h>

/**
 * @file vessel3dof.h
 * @brief A simulated boat that responds to its command: surge, sway and yaw.
 *
 * The injector of Section V-B moves every boat along a fixed sinusoid, so the
 * actuation the twin sends back changes nothing. That is enough to load the
 * network and useless for measuring what a command does. This tool is the
 * boat those measurements need: the planar manoeuvring model of
 *
 *   Menges and Rasheed, "An environmental disturbance observer framework for
 *   autonomous surface vessels", arXiv:2211.08360v2, Section 2.1,
 *
 * equations (1) to (12):
 *
 *     eta_dot = R(psi) nu                                   (1), (2)
 *     nu_dot  = M^-1 ( -D(nu) nu - C(nu) nu + tau + tau_d )  (5)
 *
 * with eta = [x, y, psi], nu = [u, v, r], the symmetric mass matrix of (7),
 * the damping matrix of (9) and (11), and the Coriolis matrix of (10) and
 * (12). tau is the control force and tau_d the sum of wind, wave and current
 * forces (4).
 *
 * It is a tool, like the injector, and not part of the paper's model: the
 * manuscript states no vessel dynamics. Nothing here carries a parameter of
 * the Jundia boat. The caller supplies every coefficient.
 */

/** Coefficients of equations (7), (11) and (12). SI units throughout. */
typedef struct {
    double m11; /**< Mass matrix (7), surge. kg. */
    double m22; /**< Mass matrix (7), sway. kg. */
    double m23; /**< Mass matrix (7), sway-yaw coupling; m32 = m23. kg m. */
    double m33; /**< Mass matrix (7), yaw. kg m^2. */

    double Xu, Xuu, Xuuu;       /**< d11 of (11a): X_u, X_|u|u, X_uuu. */
    double Yv, Yvv, Yrv, Yvvv;  /**< d22 of (11b): Y_v, Y_|v|v, Y_|r|v, Y_vvv. */
    double Yr, Yvr, Yrr;        /**< d23 of (11c): Y_r, Y_|v|r, Y_|r|r. */
    double Nv, Nvv, Nrv;        /**< d32 of (11d): N_v, N_|v|v, N_|r|v. */
    double Nr, Nvr, Nrr, Nrrr;  /**< d33 of (11e): N_r, N_|v|r, N_|r|r, N_rrr. */
} fdt_v3_params_t;

/** eta and nu of equations (1) and (5). */
typedef struct {
    double x_m;     /**< x_s: position along the global x axis, m. */
    double y_m;     /**< y_s: position along the global y axis, m. */
    double psi_rad; /**< psi: heading, radians, kept in (-pi, pi]. */
    double u_mps;   /**< u: surge velocity, m/s. */
    double v_mps;   /**< v: sway velocity, m/s. */
    double r_rps;   /**< r: yaw rate, rad/s. */
} fdt_v3_state_t;

/** A generalised force in the body frame: tau or tau_d of equation (3). */
typedef struct {
    double X_n;  /**< Surge force, N. */
    double Y_n;  /**< Sway force, N. */
    double N_nm; /**< Yaw moment, N m. */
} fdt_v3_force_t;

/**
 * @brief How an air propeller in a steerable cage turns A^t into tau.
 *
 * Table I gives the actuation as a throttle and a cage angle. The mapping
 * below is this tool's assumption, stated by no source: the thrust grows
 * linearly with the throttle, acts along the cage axis, and is applied
 * @c lever_m behind the centre of gravity.
 */
typedef struct {
    double thrust_max_n; /**< Thrust at 100 percent throttle, N. */
    double lever_m;      /**< Distance from the centre of gravity aft to the cage, m. */
} fdt_v3_thruster_t;

/**
 * @brief Checks that the mass matrix of (7) is positive definite.
 * @return 0 when it is; -1 on NULL or a matrix that cannot be inverted.
 */
int fdt_v3_params_check(const fdt_v3_params_t *p);

/**
 * @brief nu_dot of equation (5) at the given velocities.
 * @return 0 on success; -1 on NULL or invalid parameters.
 */
int fdt_v3_accel(const fdt_v3_params_t *p, const fdt_v3_state_t *s,
                 const fdt_v3_force_t *tau, const fdt_v3_force_t *tau_d,
                 double *du, double *dv, double *dr);

/**
 * @brief Advances the boat by @p dt_s with a fourth-order Runge-Kutta step.
 *
 * @p tau and @p tau_d are held constant over the step; either may be NULL
 * for a zero force.
 * @return 0 on success; -1 on NULL, invalid parameters or a non-positive dt.
 */
int fdt_v3_step(const fdt_v3_params_t *p, fdt_v3_state_t *s,
                const fdt_v3_force_t *tau, const fdt_v3_force_t *tau_d,
                double dt_s);

/**
 * @brief tau produced by the actuation A^t of Table I.
 * @return 0 on success; -1 on NULL.
 */
int fdt_v3_thrust(const fdt_v3_thruster_t *th, const fdt_actuation_t *a,
                  fdt_v3_force_t *tau);

/** Kinetic energy (1/2) nu^T M nu, joules. Used by the tests. */
double fdt_v3_kinetic_energy(const fdt_v3_params_t *p,
                             const fdt_v3_state_t *s);

#endif /* FLEET_DT_TOOLS_VESSEL3DOF_H */
