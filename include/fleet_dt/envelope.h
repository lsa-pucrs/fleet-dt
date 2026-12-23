#ifndef FLEET_DT_ENVELOPE_H
#define FLEET_DT_ENVELOPE_H

#include <stddef.h>
#include <stdint.h>

/**
 * @file envelope.h
 * @brief The wire envelope, carrying what Table I does not.
 */

/** Magic word "FDT1", identifying the envelope format. */
#define FDT_ENV_MAGIC 0x46445431u

/** Header size in bytes, ahead of the payload. */
#define FDT_ENV_HEADER_BYTES 16

/** Bytes of the time stamp that follows the header when
 *  ::FDT_ENV_FLAG_STAMP is set. */
#define FDT_ENV_STAMP_BYTES 4

/** Flag: a 32-bit time stamp follows the header, ahead of the payload. */
#define FDT_ENV_FLAG_STAMP 0x01u

/** What the payload holds. */
typedef enum {
    FDT_ENV_INPUT = 1, /**< I^t, encoded by fdt_enc_input(). */
    FDT_ENV_STATE = 2, /**< B^t, encoded by fdt_enc_state(). */
    FDT_ENV_ACT   = 3, /**< A^t, encoded by fdt_enc_act(). */
    FDT_ENV_GOAL  = 4, /**< g^t, encoded by fdt_enc_state(). */
    FDT_ENV_IMU   = 5, /**< One IMU sample, encoded by fdt_enc_sensor(). */
    FDT_ENV_GPS   = 6, /**< One GPS sample, encoded by fdt_enc_sensor(). */
    FDT_ENV_BARO  = 7, /**< One barometer sample, by fdt_enc_sensor(). */
    FDT_ENV_POWER = 8  /**< One power sample, by fdt_enc_sensor(). */
} fdt_env_kind_t;

/**
 * @brief The envelope kind carrying sensor @p sensor (an ::fdt_sensor_t).
 * @return The kind, or 0 for an unknown sensor.
 */
uint8_t fdt_env_sensor_kind(int sensor);

/**
 * @brief The ::fdt_sensor_t an envelope kind carries.
 * @return The sensor, or -1 when @p kind carries no sensor sample.
 */
int fdt_env_kind_sensor(uint8_t kind);

/** The envelope header. */
typedef struct {
    uint32_t magic;       /**< ::FDT_ENV_MAGIC. */
    uint16_t vessel;      /**< Vessel index this message concerns. */
    uint8_t  kind;        /**< One of ::fdt_env_kind_t. */
    uint8_t  flags;       /**< ::FDT_ENV_FLAG_STAMP or zero; the other bits
                               are reserved and must be zero. */
    uint32_t seq;         /**< Per-vessel, per-kind monotonic counter. */
    uint32_t payload_len; /**< Payload bytes following the header. */
    uint32_t stamp_ms;    /**< When the sample left its source, in
                               milliseconds of a clock the sender and the
                               receiver share, modulo 2^32. On the wire only
                               with ::FDT_ENV_FLAG_STAMP; zero otherwise. */
} fdt_env_t;

/**
 * @brief Milliseconds from @p stamp_ms to @p now_ms on the shared clock.
 *
 * The difference is taken modulo 2^32 and read as signed, so it stays right
 * across the wrap of the stamp, 49.7 days. A negative age is a stamp ahead
 * of the receiver's clock.
 */
int32_t fdt_env_age_ms(uint32_t now_ms, uint32_t stamp_ms);

/**
 * @brief Writes a header followed by its payload.
 * @param env      Header to write; @c payload_len must equal @p plen.
 * @param payload  Payload bytes, may be NULL when @p plen is zero.
 * @param plen     Payload length.
 * @param buf      Destination.
 * @param cap      Capacity of @p buf.
 * @return Total bytes written, or -1 when an argument is inconsistent, a
 *         reserved flag is set, or @p cap is too small.
 */
long fdt_env_encode(const fdt_env_t *env, const uint8_t *payload, size_t plen,
                    uint8_t *buf, size_t cap);

/**
 * @brief Reads a header and locates its payload.
 * @param buf          Frame bytes.
 * @param len          Bytes available.
 * @param env          Receives the decoded header.
 * @param payload_out  Receives a pointer into @p buf, not a copy. May be NULL
 *                     if the caller only wants the header.
 * @return Total bytes consumed, or -1 when the magic is wrong, the kind is
 *         unknown, a reserved flag is set, or the frame is truncated.
 */
long fdt_env_decode(const uint8_t *buf, size_t len, fdt_env_t *env,
                    const uint8_t **payload_out);

#endif /* FLEET_DT_ENVELOPE_H */
