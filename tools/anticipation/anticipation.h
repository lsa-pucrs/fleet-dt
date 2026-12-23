#ifndef FLEET_DT_TOOLS_ANTICIPATION_H
#define FLEET_DT_TOOLS_ANTICIPATION_H

#include <fleet_dt/model.h>

#include "../vessel3dof/vessel3dof.h"

#include <stddef.h>
#include <stdint.h>

/**
 * @file anticipation.h
 * @brief One closed-loop run of the anticipated-operation experiment.
 *
 * Section IV of the paper: the twin runs ashore, so a command computed at
 * tick k reaches the boat d ticks later; the window of states lets the twin
 * compute the command for the state the boat will be in on arrival,
 * "enabling proactive operation, as in model predictive control". The paper
 * shows no measurement of that. This tool measures it on a simulated boat.
 *
 * One run, tick by tick (one tick is the 125 ms DT frame):
 *
 *   1. the simulated boat (tools/vessel3dof) is sampled by noisy sensors,
 *      I_k;
 *   2. the operator's Kalman filter (src/kalman.c) turns I_k into B_k, and
 *      B_k enters the twin's queue;
 *   3. an estimator produces x̂_{k+d} from what the twin holds at tick k;
 *   4. pi computes the command a_k from x̂_{k+d} and the path;
 *   5. the boat applies a_{k-d}, the command that has just arrived, for one
 *      tick.
 *
 * Two measures come out of a run. The estimation error compares x̂_{k+d}
 * with the true state at tick k+d. The control error is the distance of the
 * true boat from the path and the difference between its heading and the
 * heading the path asks for.
 *
 * What is NOT from the paper and is this tool's own choice: the control law
 * pi (line-of-sight guidance, proportional-derivative heading, proportional
 * speed), the three paths, the disturbance process, the sensor noise
 * figures and the way the model error is drawn. Each is documented where it
 * is defined.
 */

/** Seconds per DT tick (Section III of the paper). */
#define FDT_ANT_DT_S 0.125

/** Largest delay, in ticks, a run accepts. */
#define FDT_ANT_MAX_D 16

/** The estimator of x̂_{k+d}. */
typedef enum {
    FDT_ANT_NONE,    /**< x̂ = B_k: the command acts on the present state. */
    FDT_ANT_HISTORY, /**< fdt_predict() over the n newest states. */
    FDT_ANT_KALMAN,  /**< B_k projected d ticks at constant velocity and
                          constant yaw rate. */
    FDT_ANT_MODEL    /**< The nominal vessel model advanced d ticks from B_k
                          under the commands still in flight. */
} fdt_ant_estimator_t;

/** The path pi follows. */
typedef enum {
    FDT_ANT_STRAIGHT,  /**< A straight line. */
    FDT_ANT_CIRCLE,    /**< A circle of constant radius. */
    FDT_ANT_WAYPOINTS  /**< A polyline with 90 degree changes of course. */
} fdt_ant_path_t;

/** Everything that defines one run. */
typedef struct {
    fdt_ant_estimator_t estimator;
    size_t   n;       /**< Window depth, FDT_ANT_HISTORY only. */
    unsigned degree;  /**< Fit degree 0..2, FDT_ANT_HISTORY only. */
    unsigned d;       /**< Delay in ticks, 0..FDT_ANT_MAX_D. */

    fdt_ant_path_t path;
    int      disturbance;   /**< 0 none; 1 slowly varying force. */
    double   noise_scale;   /**< Multiplies every sensor noise figure. */
    double   model_error;   /**< Half-width of the relative error drawn on
                                 each parameter of the true boat; 0 none. */

    unsigned warmup_ticks;  /**< Ticks before the measures start. */
    unsigned ticks;         /**< Measured ticks. */
    uint64_t seed;          /**< Same seed, same run. */
} fdt_ant_run_t;

/** The measures of one run. */
typedef struct {
    double est_pos_m;     /**< RMS error of the estimated position, m. */
    double est_yaw_deg;   /**< RMS error of the estimated heading, deg. */
    double est_surge_mps; /**< RMS error of the estimated surge, m/s. */
    double est_yawrate_rps; /**< RMS error of the estimated yaw rate. */
    double ctl_track_m;   /**< RMS distance of the true boat from the path. */
    double ctl_heading_deg; /**< RMS of true heading minus asked heading. */
} fdt_ant_result_t;

/** @brief The nominal parameters the twin uses; see anticipation.c. */
void fdt_ant_nominal(fdt_v3_params_t *p, fdt_v3_thruster_t *th);

/** @brief Fills @p r with the defaults of the campaign for a run. */
void fdt_ant_defaults(fdt_ant_run_t *r);

/**
 * @brief Runs one simulation.
 * @return 0 on success; -1 on a NULL argument or a run out of range.
 */
int fdt_ant_run(const fdt_ant_run_t *run, fdt_ant_result_t *out);

/**
 * @brief Runs one simulation with the twin's boat given by the caller.
 * @param boat      The parameters the twin uses; the true boat is drawn
 *                  around them when the run asks for a model error.
 * @param thruster  The thruster the twin assumes.
 * @return 0 on success; -1 on a NULL argument, parameters that fail
 *         fdt_v3_params_check(), or a run out of range.
 */
int fdt_ant_run_with(const fdt_ant_run_t *run, const fdt_v3_params_t *boat,
                     const fdt_v3_thruster_t *thruster, fdt_ant_result_t *out);

#endif /* FLEET_DT_TOOLS_ANTICIPATION_H */
