#ifndef NS_RX_MEASURE_H
#define NS_RX_MEASURE_H
#include <stdint.h>
#include "ns_observe.h"
#include "ns_elrs.h"

enum { NS_EXPECTED = 6, NS_TAG = 0x4E535231U, NS_LAYOUT = 1 };
/* SWD layout uses aligned 32-bit words throughout. Each publication is bracketed by
 * matching epochs. No address here is a command mailbox. */
typedef struct {
    uint32_t id, count, age_ms, gap_max_us, dlc, low, high;
} Source;
typedef struct {
    uint32_t seq, magic, layout, bytes, uptime_ms, stage, error;
    uint32_t can_cccr, txbc, tx_pending, can_psr, can_ecr, fifo_lost, read_errors;
    uint32_t used, overflow, invalid, expected_recent, id_mismatch;
    uint32_t rc_ok, rc_bad, rc_uart_error, rc_age_ms, rc_valid, sw[2];
    int32_t ch[4];
    uint32_t imu_ids, imu_setup, imu_samples, imu_errors, imu_age_ms;
    int32_t acc[3], gyro[3], sensor_pitch_mdeg, sensor_roll_mdeg;
    uint32_t gravity_mg, adc_raw, nominal_mv, adc_samples, adc_errors, adc_age_ms;
    uint32_t sd_stage, block_crc_ok, seq_end;
} RxWatch;
typedef struct {
    uint32_t seq, magic, used;
    Source source[NS_OBS_IDS];
    uint32_t seq_end;
} RxSources;

/* Separate record preserves the old DBUS layout and does not mix protocols. */
typedef struct {
    uint32_t seq, magic, layout, bytes;
    NsElrsSample sample;
    uint32_t seq_end;
} RxElrs;

typedef struct {
    uint32_t error, stage, fifo_lost, read_errors, rc_uart_error;
    uint32_t imu_ids, imu_setup, imu_samples, imu_errors, imu_ms;
    int32_t acc[3], gyro[3], sensor_pitch_mdeg, sensor_roll_mdeg;
    uint32_t gravity_mg, adc_raw, adc_samples, adc_errors, adc_ms, adc_ready;
    uint32_t sd_stage, block_crc_ok;
    NsElrs elrs;
} Diagnostics;
extern volatile RxWatch g_ns_rx;
extern volatile RxSources g_ns_sources;
extern volatile RxElrs g_ns_elrs;
void measure_publish(const NsObserver *o, Diagnostics *s, uint32_t ms, uint32_t us,
                     const uint32_t can[5]);
void measure_tilt(Diagnostics *s);
uint16_t sector_crc(const uint8_t *block, unsigned len);
#endif
