/**
 * @file linkrun.c
 * @brief The two ends of the emulated-network experiment.
 *
 *   fdt_linkrun boat   --host H --port P --vessels N --seconds S [--raw]
 *                      [--broker-per-vessel]
 *   fdt_linkrun ground --host H --port P --vessels N --seconds S
 *                      [--drop none|order|age] [--max-age MS] [--newest]
 *
 * The boat end stands for N boats on the boat broker. Each boat samples its
 * four sensors at their rates (IMU 1 kHz, barometer 50 Hz, GPS and power
 * 10 Hz) and passes them through the regulated stage of the paper, stamped
 * with the wall clock; with --raw the stage is bypassed and every sample
 * leaves at once. It listens for the actuation and measures the round trip:
 * from the stamp of a reading to the arrival of the actuation that answers
 * it.
 *
 * The ground end is the twin side on the ground broker. It assembles I^t
 * per boat, closes a frame every 125 ms, and answers every boat that sent
 * something in the frame with one actuation carrying the stamp of the
 * newest reading it answers. It counts the frame symptoms of Section V-B
 * and the age of every reading on arrival.
 *
 * Each end prints one line of key=value pairs. Both ends read the same wall
 * clock, so the two must run on one machine, as the emulated link does.
 * The readings carry no boat dynamics: this program measures the link.
 */
#define _POSIX_C_SOURCE 200809L

#include "mqtt/fdt_mqtt.h"

#include <fleet_dt/assembler.h>
#include <fleet_dt/codec.h>
#include <fleet_dt/envelope.h>
#include <fleet_dt/regpub.h>
#include <fleet_dt/tick.h>
#include <fleet_dt/transport.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define TICK_MS     125
#define MAX_VESSELS 64
#define MAX_SAMPLES 4000000

static uint64_t mono_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static uint32_t wall_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000ull +
                      (uint64_t)ts.tv_nsec / 1000000ull);
}

/* ---- a bag of samples and its order statistics ---- */

typedef struct {
    int32_t *v;
    size_t   n, cap;
    uint64_t lost; /* samples beyond cap */
} bag_t;

static int bag_init(bag_t *b, size_t cap)
{
    b->v = malloc(cap * sizeof b->v[0]);
    b->n = 0;
    b->cap = cap;
    b->lost = 0;
    return (b->v != NULL) ? 0 : -1;
}

static void bag_add(bag_t *b, int32_t x)
{
    if (b->n < b->cap) {
        b->v[b->n++] = x;
    } else {
        b->lost++;
    }
}

static int cmp_i32(const void *a, const void *b)
{
    const int32_t x = *(const int32_t *)a, y = *(const int32_t *)b;
    return (x > y) - (x < y);
}

/** Nearest-rank quantile of a sorted bag; -1 when it is empty. */
static long bag_q(const bag_t *b, double q)
{
    if (b->n == 0) {
        return -1;
    }
    size_t i = (size_t)(q * (double)b->n);
    if (i >= b->n) {
        i = b->n - 1;
    }
    return (long)b->v[i];
}

static void bag_print(bag_t *b, const char *name)
{
    qsort(b->v, b->n, sizeof b->v[0], cmp_i32);
    printf(" %s_n=%zu %s_p50_ms=%ld %s_p95_ms=%ld %s_p99_ms=%ld %s_max_ms=%ld",
           name, b->n, name, bag_q(b, 0.50), name, bag_q(b, 0.95),
           name, bag_q(b, 0.99), name, bag_q(b, 1.0));
    if (b->lost > 0) {
        printf(" %s_unrecorded=%llu", name, (unsigned long long)b->lost);
    }
}

/* ---- the boat end ---- */

typedef struct {
    bag_t    rtt;
    uint64_t acts;
} boat_ctx_t;

static void on_act(const char *topic, const uint8_t *buf, size_t len,
                   void *user)
{
    (void)topic;
    boat_ctx_t *c = (boat_ctx_t *)user;
    fdt_env_t   env;
    if (fdt_env_decode(buf, len, &env, NULL) < 0 || env.kind != FDT_ENV_ACT) {
        return;
    }
    c->acts++;
    if (env.flags & FDT_ENV_FLAG_STAMP) {
        bag_add(&c->rtt, fdt_env_age_ms(wall_ms(), env.stamp_ms));
    }
}

/* With per_vessel, vessel v has its own broker at port + v, as in the paper,
 * where every boat runs a broker bridged to the ground one. Otherwise all
 * the vessels publish to one broker and share its bridge. */
static int run_boat(const char *host, int port, unsigned vessels,
                    unsigned seconds, int raw, int per_vessel)
{
    static fdt_regpub_t    rp[MAX_VESSELS];
    static boat_ctx_t      ctx;
    static fdt_transport_t trs[MAX_VESSELS];
    const unsigned         ntr = per_vessel ? vessels : 1;
    const double hz[FDT_SENSOR_COUNT] = { 1000.0, 10.0, 50.0, 10.0 };
    /* Period of each sensor in milliseconds, indexed by fdt_sensor_t. */
    const unsigned period_ms[FDT_SENSOR_COUNT] = { 1, 100, 20, 100 };

    if (bag_init(&ctx.rtt, MAX_SAMPLES) != 0) {
        return 1;
    }
    for (unsigned k = 0; k < ntr; k++) {
        char id[40], topic[48];
        (void)snprintf(id, sizeof id, "fdt-linkrun-boat-%u", k);
        if (per_vessel) {
            (void)snprintf(topic, sizeof topic, "fleet/%u/" FDT_TOPIC_ACT, k);
        } else {
            (void)snprintf(topic, sizeof topic, "fleet/+/" FDT_TOPIC_ACT);
        }
        if (fdt_mqtt_open(host, port + (int)k, id, &trs[k]) != 0) {
            fprintf(stderr, "boat: cannot reach the broker at %s:%d\n", host,
                    port + (int)k);
            return 1;
        }
        if (trs[k].subscribe(trs[k].self, topic, on_act, &ctx) != 0) {
            return 1;
        }
    }
    for (unsigned v = 0; v < vessels; v++) {
        if (fdt_regpub_init(&rp[v], &trs[per_vessel ? v : 0], v, hz, raw) != 0) {
            return 1;
        }
    }

    fdt_input_t    in = {0};
    const uint64_t t0 = mono_ns();
    const uint64_t total_ms = (uint64_t)seconds * 1000ull;
    uint64_t       late_ms = 0; /* milliseconds the loop fell behind */

    for (uint64_t ms = 1; ms <= total_ms; ms++) {
        /* Raw: every millisecond in real time. Regulated: the samples of a
         * tick are offered at its edge, since only the newest one leaves. */
        if (raw || ms % TICK_MS == 0) {
            const uint64_t due = t0 + ms * 1000000ull;
            uint64_t       now = mono_ns();
            if (now > due + 1000000ull) {
                late_ms++;
            }
            while (now < due) {
                const uint64_t left_ms = (due - now) / 1000000ull;
                /* One transport: block in its poll. Several: sweep them
                 * without blocking and nap a millisecond. */
                if (ntr == 1) {
                    (void)trs[0].poll(trs[0].self,
                                      (left_ms > 0) ? (int)left_ms : 0);
                } else {
                    for (unsigned k = 0; k < ntr; k++) {
                        (void)trs[k].poll(trs[k].self, 0);
                    }
                    if (left_ms > 0) {
                        const struct timespec ms1 = { 0, 1000000L };
                        nanosleep(&ms1, NULL);
                    }
                }
                if (left_ms == 0) {
                    const struct timespec nap = { 0, (long)(due - now) };
                    nanosleep(&nap, NULL);
                }
                now = mono_ns();
            }
        }

        const uint32_t stamp = wall_ms();
        in.wz_rps = (float)ms;
        for (unsigned v = 0; v < vessels; v++) {
            (void)fdt_regpub_set_clock(&rp[v], stamp);
            for (int s = 0; s < FDT_SENSOR_COUNT; s++) {
                if (ms % period_ms[s] == 0) {
                    (void)fdt_regpub_offer(&rp[v], (fdt_sensor_t)s, &in);
                }
            }
            if (ms % TICK_MS == 0) {
                (void)fdt_regpub_tick(&rp[v]);
            }
        }
        if (ms % TICK_MS == 0 || raw) {
            for (unsigned k = 0; k < ntr; k++) {
                (void)trs[k].poll(trs[k].self, 0);
            }
        }
    }

    /* Let the last answers arrive. */
    const uint64_t end = mono_ns() + 3000000000ull;
    while (mono_ns() < end) {
        for (unsigned k = 0; k < ntr; k++) {
            (void)trs[k].poll(trs[k].self, (ntr == 1) ? 20 : 0);
        }
        if (ntr > 1) {
            const struct timespec ms1 = { 0, 1000000L };
            nanosleep(&ms1, NULL);
        }
    }

    uint64_t msgs = 0, bytes = 0, refused = 0;
    for (unsigned v = 0; v < vessels; v++) {
        msgs    += fdt_regpub_messages(&rp[v]);
        bytes   += fdt_regpub_bytes(&rp[v]);
        refused += fdt_regpub_refused(&rp[v]);
    }
    printf("end=boat vessels=%u seconds=%u raw=%d brokers=%u messages=%llu "
           "bytes=%llu refused=%llu late_ms=%llu acts=%llu",
           vessels, seconds, raw, ntr, (unsigned long long)msgs,
           (unsigned long long)bytes, (unsigned long long)refused,
           (unsigned long long)late_ms, (unsigned long long)ctx.acts);
    bag_print(&ctx.rtt, "rtt");
    printf("\n");
    for (unsigned k = 0; k < ntr; k++) {
        fdt_mqtt_close(&trs[k]);
    }
    return 0;
}

/* ---- the ground end ---- */

typedef struct {
    fdt_rx_t      rx;
    fdt_rx_slot_t slots[MAX_VESSELS];
    bag_t         age;
    uint32_t      newest_stamp[MAX_VESSELS];
    uint8_t       stamped[MAX_VESSELS];
    unsigned      vessels;
} ground_ctx_t;

static void on_lsdt(const char *topic, const uint8_t *buf, size_t len,
                    void *user)
{
    (void)topic;
    ground_ctx_t  *c = (ground_ctx_t *)user;
    const uint32_t now = wall_ms();
    fdt_env_t      env;

    if (fdt_env_decode(buf, len, &env, NULL) > 0 &&
        (env.flags & FDT_ENV_FLAG_STAMP) && env.vessel < c->vessels) {
        bag_add(&c->age, fdt_env_age_ms(now, env.stamp_ms));
        if (!c->stamped[env.vessel] ||
            fdt_env_age_ms(env.stamp_ms, c->newest_stamp[env.vessel]) > 0) {
            c->newest_stamp[env.vessel] = env.stamp_ms;
            c->stamped[env.vessel] = 1;
        }
    }
    fdt_rx_set_now(&c->rx, now);
    (void)fdt_rx_accept(&c->rx, buf, len);
}

static int run_ground(const char *host, int port, unsigned vessels,
                      unsigned seconds, const char *drop, int max_age,
                      int newest)
{
    static ground_ctx_t ctx;
    fdt_transport_t     tr;

    ctx.vessels = vessels;
    if (bag_init(&ctx.age, MAX_SAMPLES) != 0 ||
        fdt_rx_init(&ctx.rx, ctx.slots, vessels, NULL) != 0 ||
        fdt_mqtt_open(host, port, "fdt-linkrun-ground", &tr) != 0) {
        fprintf(stderr, "ground: cannot reach the broker at %s:%d\n", host,
                port);
        return 1;
    }
    if (strcmp(drop, "order") == 0) {
        fdt_rx_set_drop_stale(&ctx.rx, 1);
    } else if (strcmp(drop, "age") == 0) {
        fdt_rx_set_max_age(&ctx.rx, max_age);
    } else if (strcmp(drop, "none") != 0) {
        fprintf(stderr, "ground: --drop takes none, order or age\n");
        return 2;
    }
    fdt_rx_set_newest_per_frame(&ctx.rx, newest);
    if (tr.subscribe(tr.self, FDT_TOPIC_LSDT_ALL, on_lsdt, &ctx) != 0) {
        return 1;
    }

    const uint64_t t0 = mono_ns();
    const uint64_t frames = (uint64_t)seconds * 1000ull / TICK_MS;
    uint64_t       acts = 0, late_vessel_frames = 0, silent_vessel_frames = 0;
    uint32_t       act_seq = 0;

    fdt_rx_begin_frame(&ctx.rx);
    for (uint64_t f = 1; f <= frames; f++) {
        const uint64_t due = t0 + f * (uint64_t)TICK_MS * 1000000ull;
        for (uint64_t now = mono_ns(); now < due; now = mono_ns()) {
            const uint64_t left_ms = (due - now) / 1000000ull;
            (void)tr.poll(tr.self, (left_ms > 0) ? (int)left_ms : 1);
        }

        /* The frame closes: one actuation per boat heard in it. */
        const uint32_t now = wall_ms();
        act_seq++;
        for (unsigned v = 0; v < vessels; v++) {
            if (ctx.slots[v].have == 0) {
                silent_vessel_frames++;
                continue;
            }
            if (ctx.stamped[v] &&
                fdt_env_age_ms(now, ctx.newest_stamp[v]) > TICK_MS) {
                late_vessel_frames++;
            }
            const fdt_actuation_t a = { 0.0f, 0.0f };
            uint8_t payload[FDT_WIRE_ACT_BYTES];
            uint8_t frame[FDT_ENV_HEADER_BYTES + FDT_ENV_STAMP_BYTES +
                          FDT_WIRE_ACT_BYTES];
            char    topic[64];
            const fdt_env_t env = {
                .magic = FDT_ENV_MAGIC, .vessel = (uint16_t)v,
                .kind = FDT_ENV_ACT,
                .flags = ctx.stamped[v] ? FDT_ENV_FLAG_STAMP : 0,
                .seq = act_seq, .payload_len = FDT_WIRE_ACT_BYTES,
                .stamp_ms = ctx.stamped[v] ? ctx.newest_stamp[v] : 0 };
            if (fdt_enc_act(&a, payload, sizeof payload) < 0 ||
                fdt_topic(topic, sizeof topic, FDT_TOPIC_ACT, v) != 0) {
                continue;
            }
            const long n = fdt_env_encode(&env, payload, sizeof payload,
                                          frame, sizeof frame);
            if (n > 0 && tr.publish(tr.self, topic, frame, (size_t)n, 1) == 0) {
                acts++;
            }
        }
        fdt_rx_end_frame(&ctx.rx);
        fdt_rx_begin_frame(&ctx.rx);
    }
    (void)tr.poll(tr.self, 50);

    printf("end=ground vessels=%u seconds=%u drop=%s max_age_ms=%d newest=%d "
           "frames=%llu partial_frames=%llu incomplete=%llu doubles=%llu "
           "stale=%llu aged=%llu superseded=%llu accepted=%llu rejected=%llu "
           "silent_vessel_frames=%llu late_vessel_frames=%llu acts=%llu",
           vessels, seconds, drop, max_age, newest,
           (unsigned long long)fdt_rx_frames(&ctx.rx),
           (unsigned long long)fdt_rx_partial_frames(&ctx.rx),
           (unsigned long long)fdt_rx_incomplete(&ctx.rx),
           (unsigned long long)fdt_rx_doubles(&ctx.rx),
           (unsigned long long)fdt_rx_stale(&ctx.rx),
           (unsigned long long)fdt_rx_aged(&ctx.rx),
           (unsigned long long)fdt_rx_superseded(&ctx.rx),
           (unsigned long long)fdt_rx_accepted(&ctx.rx),
           (unsigned long long)fdt_rx_rejected(&ctx.rx),
           (unsigned long long)silent_vessel_frames,
           (unsigned long long)late_vessel_frames,
           (unsigned long long)acts);
    bag_print(&ctx.age, "age");
    printf("\n");
    fdt_mqtt_close(&tr);
    return 0;
}

int main(int argc, char **argv)
{
    const char *host = "127.0.0.1", *drop = "none";
    int         port = 1883, raw = 0, newest = 0, max_age = 250;
    int         per_vessel = 0;
    unsigned    vessels = 1, seconds = 10;

    if (argc < 2) {
        goto usage;
    }
    for (int i = 2; i < argc; i++) {
        const int more = (i + 1 < argc);
        if (strcmp(argv[i], "--host") == 0 && more) {
            host = argv[++i];
        } else if (strcmp(argv[i], "--port") == 0 && more) {
            port = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--vessels") == 0 && more) {
            vessels = (unsigned)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--seconds") == 0 && more) {
            seconds = (unsigned)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--drop") == 0 && more) {
            drop = argv[++i];
        } else if (strcmp(argv[i], "--max-age") == 0 && more) {
            max_age = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--raw") == 0) {
            raw = 1;
        } else if (strcmp(argv[i], "--broker-per-vessel") == 0) {
            per_vessel = 1;
        } else if (strcmp(argv[i], "--newest") == 0) {
            newest = 1;
        } else {
            goto usage;
        }
    }
    if (vessels == 0 || vessels > MAX_VESSELS || seconds == 0) {
        fprintf(stderr, "--vessels takes 1 to %d and --seconds at least 1\n",
                MAX_VESSELS);
        return 2;
    }
    if (strcmp(argv[1], "boat") == 0) {
        return run_boat(host, port, vessels, seconds, raw, per_vessel);
    }
    if (strcmp(argv[1], "ground") == 0) {
        return run_ground(host, port, vessels, seconds, drop, max_age, newest);
    }
usage:
    fprintf(stderr,
            "usage: %s boat   --host H --port P --vessels N --seconds S [--raw]\n"
            "                 [--broker-per-vessel]\n"
            "       %s ground --host H --port P --vessels N --seconds S\n"
            "                 [--drop none|order|age] [--max-age MS] [--newest]\n",
            argv[0], argv[0]);
    return 2;
}
