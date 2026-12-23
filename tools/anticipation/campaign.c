/**
 * @file campaign.c
 * @brief The campaign of the anticipated-operation experiment.
 *
 *   tools/anticipation/fdt_anticipation [--runs N] [--out FILE]
 *                                       [--per-run FILE] [--shard I/N]
 *
 * Sweeps path x disturbance x sensor noise x model error x delay x
 * estimator, runs each cell N times with recorded seeds, and writes one row
 * per cell to FILE (default results/anticipation.csv): the mean, the
 * standard deviation and the median of each measure. --per-run also writes
 * every run, one row each, for the statistical tests, which are made
 * outside this program. --shard I/N keeps the cells whose index modulo N is
 * I, so N processes cover the campaign.
 *
 * The seed of run j of cell c is c * 1000003 + j: every cell, estimators
 * included, has its own independent runs.
 */
#include "anticipation.h"

#include <fleet_dt/plot.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define N_MEASURES 6

static const char *const MEASURE[N_MEASURES] = {
    "est_pos_m", "est_yaw_deg", "est_surge_mps", "est_yawrate_rps",
    "ctl_track_m", "ctl_heading_deg",
};

static const unsigned DELAYS[]  = { 0, 1, 2, 4, 8 };
static const size_t   WINDOWS[] = { 2, 4, 8, 16, 32, 64 };
static const double   NOISE[]   = { 0.5, 1.0, 2.0 };
static const double   MODEL_ERR[] = { 0.0, 0.2 };
static const char *const PATH[] = { "straight", "circle", "waypoints" };
static const char *const ESTIMATOR[] = { "none", "history", "kalman",
                                         "model" };

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

static int cmp_double(const void *a, const void *b)
{
    const double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

static void stats(double *v, size_t n, double *mean, double *sd, double *med)
{
    double s = 0.0, s2 = 0.0;
    for (size_t i = 0; i < n; i++) {
        s += v[i];
    }
    *mean = s / (double)n;
    for (size_t i = 0; i < n; i++) {
        s2 += (v[i] - *mean) * (v[i] - *mean);
    }
    *sd = (n > 1) ? sqrt(s2 / (double)(n - 1)) : 0.0;
    qsort(v, n, sizeof v[0], cmp_double);
    *med = (n % 2) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

int main(int argc, char **argv)
{
    unsigned runs = 1000, shard = 0, shards = 1;
    const char *out_path = "results/anticipation.csv";
    const char *run_path = NULL;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--runs") == 0 && i + 1 < argc) {
            runs = (unsigned)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--per-run") == 0 && i + 1 < argc) {
            run_path = argv[++i];
        } else if (strcmp(argv[i], "--shard") == 0 && i + 1 < argc &&
                   sscanf(argv[i + 1], "%u/%u", &shard, &shards) == 2) {
            i++;
        } else {
            fprintf(stderr, "usage: %s [--runs N] [--out FILE] "
                    "[--per-run FILE] [--shard I/N]\n", argv[0]);
            return 2;
        }
    }
    if (runs == 0 || shards == 0 || shard >= shards) {
        fprintf(stderr, "--runs must be positive and --shard I/N have I < N\n");
        return 2;
    }

    fdt_mkdir_p("results");
    FILE *out = fopen(out_path, "w");
    FILE *per = (run_path != NULL) ? fopen(run_path, "w") : NULL;
    double *v[N_MEASURES];
    int ok = (out != NULL) && (run_path == NULL || per != NULL);
    for (int m = 0; m < N_MEASURES; m++) {
        v[m] = malloc(runs * sizeof(double));
        ok = ok && (v[m] != NULL);
    }
    if (!ok) {
        fprintf(stderr, "cannot open the output or allocate\n");
        return 1;
    }

    fprintf(out, "cell,path,disturbance,noise_scale,model_error,d,"
                 "estimator,n,degree,runs");
    for (int m = 0; m < N_MEASURES; m++) {
        fprintf(out, ",%s_mean,%s_sd,%s_median", MEASURE[m], MEASURE[m],
                MEASURE[m]);
    }
    fprintf(out, "\n");
    if (per != NULL) {
        fprintf(per, "cell,seed");
        for (int m = 0; m < N_MEASURES; m++) {
            fprintf(per, ",%s", MEASURE[m]);
        }
        fprintf(per, "\n");
    }

    unsigned long cell = 0;
    for (size_t ip = 0; ip < COUNT(PATH); ip++)
    for (int dist = 0; dist <= 1; dist++)
    for (size_t in = 0; in < COUNT(NOISE); in++)
    for (size_t ie = 0; ie < COUNT(MODEL_ERR); ie++)
    for (size_t id = 0; id < COUNT(DELAYS); id++)
    for (int est = FDT_ANT_NONE; est <= FDT_ANT_MODEL; est++) {
        const int hist = (est == FDT_ANT_HISTORY);
        const size_t nw = hist ? COUNT(WINDOWS) : 1;
        const unsigned ndeg = hist ? 3 : 1;
        for (size_t iw = 0; iw < nw; iw++)
        for (unsigned deg = 0; deg < ndeg; deg++) {
            if (hist && WINDOWS[iw] < (size_t)deg + 1) {
                continue; /* the fit needs degree + 1 states */
            }
            const unsigned long c = cell++;
            if (c % shards != shard) {
                continue;
            }

            fdt_ant_run_t r;
            fdt_ant_defaults(&r);
            r.estimator   = (fdt_ant_estimator_t)est;
            r.n           = hist ? WINDOWS[iw] : 0;
            r.degree      = hist ? deg : 0;
            r.d           = DELAYS[id];
            r.path        = (fdt_ant_path_t)ip;
            r.disturbance = dist;
            r.noise_scale = NOISE[in];
            r.model_error = MODEL_ERR[ie];

            for (unsigned j = 0; j < runs; j++) {
                fdt_ant_result_t o;
                r.seed = (uint64_t)c * 1000003ull + j;
                if (fdt_ant_run(&r, &o) != 0) {
                    fprintf(stderr, "cell %lu run %u failed\n", c, j);
                    return 1;
                }
                const double x[N_MEASURES] = {
                    o.est_pos_m, o.est_yaw_deg, o.est_surge_mps,
                    o.est_yawrate_rps, o.ctl_track_m, o.ctl_heading_deg,
                };
                for (int m = 0; m < N_MEASURES; m++) {
                    v[m][j] = x[m];
                }
                if (per != NULL) {
                    fprintf(per, "%lu,%llu", c, (unsigned long long)r.seed);
                    for (int m = 0; m < N_MEASURES; m++) {
                        fprintf(per, ",%.6g", x[m]);
                    }
                    fprintf(per, "\n");
                }
            }

            fprintf(out, "%lu,%s,%d,%g,%g,%u,%s,%zu,%u,%u", c, PATH[ip],
                    dist, NOISE[in], MODEL_ERR[ie], DELAYS[id],
                    ESTIMATOR[est], r.n, r.degree, runs);
            for (int m = 0; m < N_MEASURES; m++) {
                double mean, sd, med;
                stats(v[m], runs, &mean, &sd, &med);
                fprintf(out, ",%.6g,%.6g,%.6g", mean, sd, med);
            }
            fprintf(out, "\n");
        }
    }

    for (int m = 0; m < N_MEASURES; m++) {
        free(v[m]);
    }
    if (per != NULL) {
        fclose(per);
    }
    fclose(out);
    printf("%lu cells, %u runs each; wrote %s\n", cell, runs, out_path);
    return 0;
}
