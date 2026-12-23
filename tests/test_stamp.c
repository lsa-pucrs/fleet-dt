#include <fleet_dt/assembler.h>
#include <fleet_dt/envelope.h>
#include <fleet_dt/regpub.h>

#include <assert.h>
#include <stdio.h>
#include <string.h>

/* The time stamp of the envelope, the drop by age and the newest-per-frame
 * rule of the assembler. */

static size_t frame_of(uint8_t *out, size_t cap, fdt_sensor_t s, uint32_t seq,
                       float value, int stamped, uint32_t stamp_ms)
{
    fdt_input_t in = {0};
    in.wz_rps = value;
    in.gps_lat_deg = value;
    in.press_pa = value;
    in.vbat_v = value;
    uint8_t payload[FDT_WIRE_SENSOR_MAX_BYTES];
    const long n = fdt_enc_sensor(&in, s, payload, sizeof payload);
    assert(n > 0);
    const fdt_env_t env = { .magic = FDT_ENV_MAGIC, .vessel = 0,
                            .kind = fdt_env_sensor_kind((int)s),
                            .flags = stamped ? FDT_ENV_FLAG_STAMP : 0,
                            .seq = seq, .payload_len = (uint32_t)n,
                            .stamp_ms = stamp_ms };
    const long m = fdt_env_encode(&env, payload, (size_t)n, out, cap);
    assert(m > 0);
    return (size_t)m;
}

static void test_envelope(void)
{
    const uint8_t payload[3] = { 7, 8, 9 };
    uint8_t       plain[64], stamped[64];

    fdt_env_t env = { .magic = FDT_ENV_MAGIC, .vessel = 12,
                      .kind = FDT_ENV_IMU, .flags = 0, .seq = 77,
                      .payload_len = 3, .stamp_ms = 0xDEADBEEFu };

    /* Without the flag the frame is the paper's: 16 bytes of header, and
     * the stamp field does not reach the wire. */
    const long np = fdt_env_encode(&env, payload, 3, plain, sizeof plain);
    assert(np == FDT_ENV_HEADER_BYTES + 3);

    env.flags = FDT_ENV_FLAG_STAMP;
    const long ns = fdt_env_encode(&env, payload, 3, stamped, sizeof stamped);
    assert(ns == FDT_ENV_HEADER_BYTES + FDT_ENV_STAMP_BYTES + 3);
    assert(fdt_env_encode(&env, payload, 3, stamped, (size_t)ns - 1) == -1);

    fdt_env_t      got;
    const uint8_t *pl = NULL;
    assert(fdt_env_decode(plain, (size_t)np, &got, &pl) == np);
    assert(got.flags == 0 && got.stamp_ms == 0);
    assert(memcmp(pl, payload, 3) == 0);

    assert(fdt_env_decode(stamped, (size_t)ns, &got, &pl) == ns);
    assert(got.flags == FDT_ENV_FLAG_STAMP && got.stamp_ms == 0xDEADBEEFu);
    assert(got.vessel == 12 && got.seq == 77 && got.payload_len == 3);
    assert(memcmp(pl, payload, 3) == 0);

    /* Truncated inside the stamp, and inside the payload. */
    assert(fdt_env_decode(stamped, FDT_ENV_HEADER_BYTES + 2, &got, &pl) == -1);
    assert(fdt_env_decode(stamped, (size_t)ns - 1, &got, &pl) == -1);

    /* A reserved flag is refused both ways. */
    env.flags = 0x02;
    assert(fdt_env_encode(&env, payload, 3, plain, sizeof plain) == -1);
    stamped[7] = 0x80 | FDT_ENV_FLAG_STAMP;
    assert(fdt_env_decode(stamped, (size_t)ns, &got, &pl) == -1);

    /* A payload length near 2^32 does not wrap the length check. */
    stamped[7] = FDT_ENV_FLAG_STAMP;
    memset(&stamped[12], 0xFF, 4);
    assert(fdt_env_decode(stamped, (size_t)ns, &got, &pl) == -1);
}

static void test_age(void)
{
    assert(fdt_env_age_ms(1000, 875) == 125);
    assert(fdt_env_age_ms(875, 1000) == -125);
    assert(fdt_env_age_ms(0, 0) == 0);
    /* Across the wrap of the stamp. */
    assert(fdt_env_age_ms(100, 0xFFFFFFFFu - 24) == 125);
    assert(fdt_env_age_ms(0xFFFFFFFFu - 24, 100) == -125);
}

static void test_drop_by_age(void)
{
    fdt_rx_slot_t slots[1];
    fdt_rx_t      rx;
    uint8_t       f[64];
    size_t        n;

    assert(fdt_rx_init(&rx, slots, 1, NULL) == 0);

    /* Off by default: an old stamp passes. */
    fdt_rx_set_now(&rx, 10000);
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 1, 1.0f, 1, 0);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_FRESH);
    assert(fdt_rx_aged(&rx) == 0);

    fdt_rx_set_max_age(&rx, 250);

    /* At the limit: kept. One millisecond past it: dropped, in order or not. */
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 2, 2.0f, 1, 9750);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_FRESH);
    assert(fdt_rx_input(&rx, 0)->wz_rps == 2.0f);
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 3, 3.0f, 1, 9749);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_STALE);
    assert(fdt_rx_input(&rx, 0)->wz_rps == 2.0f);
    assert(fdt_rx_aged(&rx) == 1);
    assert(fdt_rx_stale(&rx) == 0); /* in order: old, not stale */

    /* A stamp ahead of the receiver's clock has a negative age: kept. */
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 4, 4.0f, 1, 10040);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_FRESH);

    /* No stamp, no age: applied and counted. */
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 5, 5.0f, 0, 0);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_FRESH);
    assert(fdt_rx_input(&rx, 0)->wz_rps == 5.0f);
    assert(fdt_rx_unstamped(&rx) == 1);

    /* The clock moves on and the same stamp ages out. */
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 6, 6.0f, 1, 10000);
    fdt_rx_set_now(&rx, 10251);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_STALE);
    assert(fdt_rx_aged(&rx) == 2);

    /* A negative limit switches the rule off again. */
    fdt_rx_set_max_age(&rx, -1);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_FRESH);
    assert(fdt_rx_input(&rx, 0)->wz_rps == 6.0f);
}

static void test_newest_per_frame(void)
{
    fdt_rx_slot_t slots[1];
    fdt_rx_t      rx;
    uint8_t       f[64];
    size_t        n;

    assert(fdt_rx_init(&rx, slots, 1, NULL) == 0);

    /* The paper's behaviour: the late reading of tick 1 arrives after tick 2
     * in the same frame and overwrites it. */
    fdt_rx_begin_frame(&rx);
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 2, 2.0f, 0, 0);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_FRESH);
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 1, 1.0f, 0, 0);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_STALE);
    fdt_rx_end_frame(&rx);
    assert(fdt_rx_input(&rx, 0)->wz_rps == 1.0f);
    assert(fdt_rx_doubles(&rx) == 1);

    /* With the rule on, the newest reading of the frame stays. */
    fdt_rx_set_newest_per_frame(&rx, 1);
    fdt_rx_begin_frame(&rx);
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 4, 4.0f, 0, 0);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_FRESH);
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 3, 3.0f, 0, 0);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_STALE);
    assert(fdt_rx_input(&rx, 0)->wz_rps == 4.0f);
    /* The other sensors of the boat are not touched by the rule. */
    n = frame_of(f, sizeof f, FDT_SENSOR_GPS, 3, 3.0f, 0, 0);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_FRESH);
    assert(fdt_rx_input(&rx, 0)->gps_lat_deg == 3.0f);
    fdt_rx_end_frame(&rx);
    assert(fdt_rx_superseded(&rx) == 1);
    assert(fdt_rx_doubles(&rx) == 2); /* still a double update, counted */

    /* In order within a frame, both apply and the newest stays, as before. */
    fdt_rx_begin_frame(&rx);
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 5, 5.0f, 0, 0);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_FRESH);
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 6, 6.0f, 0, 0);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_FRESH);
    fdt_rx_end_frame(&rx);
    assert(fdt_rx_input(&rx, 0)->wz_rps == 6.0f);
    assert(fdt_rx_superseded(&rx) == 1);

    /* The rule looks inside one frame only: a late reading that arrives
     * alone in a later frame is the business of the stale drop. */
    fdt_rx_begin_frame(&rx);
    n = frame_of(f, sizeof f, FDT_SENSOR_IMU, 2, 9.0f, 0, 0);
    assert(fdt_rx_accept(&rx, f, n) == FDT_FS_STALE);
    fdt_rx_end_frame(&rx);
    assert(fdt_rx_input(&rx, 0)->wz_rps == 9.0f);
    assert(fdt_rx_superseded(&rx) == 1);
}

/* A transport that keeps the last frame. */
typedef struct {
    uint8_t buf[64];
    size_t  len;
} last_t;

static int keep(void *self, const char *topic, const uint8_t *buf, size_t len,
                int qos)
{
    (void)topic;
    (void)qos;
    last_t *l = (last_t *)self;
    assert(len <= sizeof l->buf);
    memcpy(l->buf, buf, len);
    l->len = len;
    return 0;
}

static void test_publisher(void)
{
    last_t          last = { .len = 0 };
    fdt_transport_t tr = {0};
    tr.self    = &last;
    tr.publish = keep;

    const double hz[FDT_SENSOR_COUNT] = { 1000.0, 10.0, 50.0, 10.0 };
    fdt_regpub_t rp;
    fdt_input_t  in = {0};
    fdt_env_t    env;

    /* Never given a clock: the 16-byte envelope of the paper. */
    assert(fdt_regpub_init(&rp, &tr, 3, hz, 0) == 0);
    assert(fdt_regpub_offer(&rp, FDT_SENSOR_BARO, &in) == 0);
    assert(fdt_regpub_tick(&rp) == 1);
    assert(last.len == FDT_ENV_HEADER_BYTES + FDT_WIRE_BARO_BYTES);
    assert(fdt_env_decode(last.buf, last.len, &env, NULL) > 0);
    assert(env.flags == 0);

    /* With a clock: four more bytes, carrying the time of the tick. */
    assert(fdt_regpub_set_clock(NULL, 0) == -1);
    assert(fdt_regpub_set_clock(&rp, 4125) == 0);
    assert(fdt_regpub_offer(&rp, FDT_SENSOR_BARO, &in) == 0);
    assert(fdt_regpub_tick(&rp) == 1);
    assert(last.len == FDT_ENV_HEADER_BYTES + FDT_ENV_STAMP_BYTES +
                       FDT_WIRE_BARO_BYTES);
    assert(fdt_env_decode(last.buf, last.len, &env, NULL) > 0);
    assert(env.flags == FDT_ENV_FLAG_STAMP && env.stamp_ms == 4125);
    assert(env.vessel == 3 && env.seq == 2);
}

int main(void)
{
    test_envelope();
    test_age();
    test_drop_by_age();
    test_newest_per_frame();
    test_publisher();
    printf("stamp: all tests passed\n");
    return 0;
}
