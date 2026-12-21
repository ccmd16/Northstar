#ifndef CRSF_H
#define CRSF_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define CRSF_ADDRESS_FC 0xC8
#define CRSF_ADDRESS_RC 0xEA
#define CRSF_ADDRESS_RX 0xEC
#define CRSF_ADDRESS_TX 0XEE

#define CRSF_FRAME_TYPE_GPS 0x02
#define CRSF_FRAME_TYPE_BAT 0x08
#define CRSF_FRAME_TYPE_LNK 0x14
#define CRSF_FRAME_TYPE_ATT 0x1E
#define CRSF_FRAME_TYPE_CHN 0x16

#define CRSF_EXT_TYPE_MIN 0x28
#define CRSF_EXT_TYPE_MAX 0x96
#define CRSF_TYPE_IS_EXTENDED(t)          \
    ((uint8_t)(t) >= CRSF_EXT_TYPE_MIN && \
     (uint8_t)(t) <= CRSF_EXT_TYPE_MAX)

#define CRSF_FRAME_TYPE_MSP_REQ 0x7A
#define CRSF_FRAME_TYPE_MSP_RSP 0x7B

#define CRSF_FRAME_SIZE_MAX 64

#define CRSF_HEADER_SIZE 4
#define CRSF_DATA_MAX \
    (CRSF_FRAME_SIZE_MAX - CRSF_HEADER_SIZE)

#define CRSF_EXT_HEADER_SIZE 6
#define CRSF_EXT_DATA_MAX \
    (CRSF_FRAME_SIZE_MAX - CRSF_EXT_HEADER_SIZE)

#define CRSF_MSP_META_SIZE 6
#define CRSF_MSP_DATA_MAX \
    (CRSF_EXT_DATA_MAX - CRSF_MSP_META_SIZE)

#define CRSF_PAYLOAD_SIZE_GPS 15
#define CRSF_PAYLOAD_SIZE_BAT 8
#define CRSF_PAYLOAD_SIZE_LNK 10
#define CRSF_PAYLOAD_SIZE_ATT 6
#define CRSF_PAYLOAD_SIZE_CHN 22

#define CRSF_FRAME_SIZE_GPS \
    (CRSF_PAYLOAD_SIZE_GPS + CRSF_HEADER_SIZE)
#define CRSF_FRAME_SIZE_BAT \
    (CRSF_PAYLOAD_SIZE_BAT + CRSF_HEADER_SIZE)
#define CRSF_FRAME_SIZE_LNK \
    (CRSF_PAYLOAD_SIZE_LNK + CRSF_HEADER_SIZE)
#define CRSF_FRAME_SIZE_ATT \
    (CRSF_PAYLOAD_SIZE_ATT + CRSF_HEADER_SIZE)
#define CRSF_FRAME_SIZE_CHN \
    (CRSF_PAYLOAD_SIZE_CHN + CRSF_HEADER_SIZE)

#define CRSF_CHANNEL_COUNT 16
#define CRSF_CHANNEL_MIN_PERIOD_MS 4 // 250 Hz

#define CRSF_CHANNEL_OUTPUT_PULSE_WIDTH_MIN_US 1000
#define CRSF_CHANNEL_OUTPUT_PULSE_WIDTH_MAX_US 2000

#define CRSF_CHANNEL_TICKS_TO_US(x) \
    ((x - 992) * 5 / 8 + 1500)
#define CRSF_CHANNEL_US_TO_TICKS(x) \
    ((x - 1500) * 8 / 5 + 992)

#define CRSF_PI 3.1415927f

typedef struct
{
    int16_t voltage_mv;    // millivolts  (e.g. 12600 for 12.6 V)
    int16_t current_ma;    // milliamps   (e.g.  8500 for 8.5 A)
    uint32_t capacity_mah; // milliamp‑hours (0‑16 777 215)
    uint8_t percentage;    // integer 0‑100
} crsf_frame_battery_sensor_t;

typedef struct
{
    float pitch_rad; // [rad × 10 000]
    float roll_rad;  // [rad × 10 000]
    float yaw_rad;   // [rad × 10 000]
} crsf_frame_attitude_t;

typedef struct
{
    int8_t snr_uplink_db;
    int8_t snr_downlink_db;
    int8_t rssi_uplink_ant1_dbm;
    int8_t rssi_uplink_ant2_dbm;
    int8_t rssi_downlink_dbm;
    uint8_t link_quality_percentage_uplink;
    uint8_t link_quality_percentage_downlink;
    uint8_t active_antenna;  // 0=ant1, 1=ant2
    uint8_t rf_mode;         // 0=4 fps, 1=50 fps, 2=150 fps
    uint8_t uplink_tx_power; // enum: 0,10,25,100,500,1000,2000,250,50 mW
} crsf_frame_link_stats_t;

typedef struct
{
    int32_t latitude_e7;       // degrees * 1e7
    int32_t longitude_e7;      // degrees * 1e7
    uint16_t ground_speed_kmh; // km/h     (1 LSB = 1 km/h)      ← decode /10   encode *10
    uint16_t heading_deg;      // degrees  (whole degrees)       ← decode /100  encode *100
    int32_t altitude_m;        // meters   (sea‑level = 0 m)     ← decode -1000 encode +1000
    uint8_t sats_in_use;
} crsf_frame_gps_t;

typedef struct
{
    uint16_t channels[CRSF_CHANNEL_COUNT];
} crsf_frame_channels_t;

typedef struct
{
    uint16_t cmd;        // MSPv2 command ID
    uint8_t seq;         // 0 for single-chunk
    uint8_t flags;       // 0 unless add semantics
    uint16_t total_len;  // total data len across chunks; for single chunk = dataLen
    const uint8_t *data; // pointer into payload (not owned)
    uint8_t data_len;    // bytes of data in this chunk
} crsf_msp_chunk_t;

extern unsigned char crsf_crc8_table[256];

uint8_t crsf_crc8(const uint8_t *ptr, uint8_t len);

void crsf_parse_payload_battery_sensor(const uint8_t *payload, crsf_frame_battery_sensor_t *dst);
void crsf_parse_payload_gps(const uint8_t *payload, crsf_frame_gps_t *dst);
void crsf_parse_payload_attitude(const uint8_t *payload, crsf_frame_attitude_t *dst);
void crsf_parse_payload_link_stats(const uint8_t *payload, crsf_frame_link_stats_t *dst);
void crsf_parse_payload_channels(const uint8_t *payload, crsf_frame_channels_t *dst);

void crsf_build_payload_battery_sensor(uint8_t *payload, const crsf_frame_battery_sensor_t *src);
void crsf_build_payload_gps(uint8_t *payload, const crsf_frame_gps_t *src);
void crsf_build_payload_attitude(uint8_t *payload, const crsf_frame_attitude_t *src);
void crsf_build_payload_link_stats(uint8_t *payload, const crsf_frame_link_stats_t *src);
void crsf_build_payload_channels(uint8_t *payload, const crsf_frame_channels_t *src);

void crsf_build_frame_battery_sensor(uint8_t *frame, uint8_t address, const uint8_t *payload);
void crsf_build_frame_gps(uint8_t *frame, uint8_t address, const uint8_t *payload);
void crsf_build_frame_attitude(uint8_t *frame, uint8_t address, const uint8_t *payload);
void crsf_build_frame_link_stats(uint8_t *frame, uint8_t address, const uint8_t *payload);
void crsf_build_frame_channels(uint8_t *frame, uint8_t address, const uint8_t *payload);

int crsf_msp_parse_payload(const uint8_t *payload, uint8_t payload_len,
                           crsf_msp_chunk_t *out);
void crsf_msp_build_req(uint8_t *frame, uint8_t dev_addr,
                        uint8_t dest_addr, uint8_t orig_addr,
                        uint16_t cmd, const uint8_t *opt_body, uint8_t optLen);
void crsf_msp_build_rsp(uint8_t *frame, uint8_t dev_addr,
                        uint8_t dest_addr, uint8_t orig_addr,
                        uint16_t cmd, const uint8_t *data, uint8_t dataLen);

#endif // CRSF_H
