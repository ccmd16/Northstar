#include "crsf.h"

static inline uint8_t write_simple_crsf_frame(uint8_t *dst, uint8_t addr, uint8_t type,
                                              const uint8_t *payload, uint8_t payload_len);
static void write_extended_crsf_frame(uint8_t *frame, uint8_t dev_addr, uint8_t type,
                                      uint8_t dest_addr, uint8_t orig_addr,
                                      const uint8_t *payload, uint8_t payload_len);
static inline void write_u16_le(uint8_t *p, uint16_t v);
static inline int16_t radians_to_raw(float rad);

unsigned char crsf_crc8_table[256] = {
    0x00, 0xD5, 0x7F, 0xAA, 0xFE, 0x2B, 0x81, 0x54, 0x29, 0xFC, 0x56, 0x83, 0xD7, 0x02, 0xA8, 0x7D,
    0x52, 0x87, 0x2D, 0xF8, 0xAC, 0x79, 0xD3, 0x06, 0x7B, 0xAE, 0x04, 0xD1, 0x85, 0x50, 0xFA, 0x2F,
    0xA4, 0x71, 0xDB, 0x0E, 0x5A, 0x8F, 0x25, 0xF0, 0x8D, 0x58, 0xF2, 0x27, 0x73, 0xA6, 0x0C, 0xD9,
    0xF6, 0x23, 0x89, 0x5C, 0x08, 0xDD, 0x77, 0xA2, 0xDF, 0x0A, 0xA0, 0x75, 0x21, 0xF4, 0x5E, 0x8B,
    0x9D, 0x48, 0xE2, 0x37, 0x63, 0xB6, 0x1C, 0xC9, 0xB4, 0x61, 0xCB, 0x1E, 0x4A, 0x9F, 0x35, 0xE0,
    0xCF, 0x1A, 0xB0, 0x65, 0x31, 0xE4, 0x4E, 0x9B, 0xE6, 0x33, 0x99, 0x4C, 0x18, 0xCD, 0x67, 0xB2,
    0x39, 0xEC, 0x46, 0x93, 0xC7, 0x12, 0xB8, 0x6D, 0x10, 0xC5, 0x6F, 0xBA, 0xEE, 0x3B, 0x91, 0x44,
    0x6B, 0xBE, 0x14, 0xC1, 0x95, 0x40, 0xEA, 0x3F, 0x42, 0x97, 0x3D, 0xE8, 0xBC, 0x69, 0xC3, 0x16,
    0xEF, 0x3A, 0x90, 0x45, 0x11, 0xC4, 0x6E, 0xBB, 0xC6, 0x13, 0xB9, 0x6C, 0x38, 0xED, 0x47, 0x92,
    0xBD, 0x68, 0xC2, 0x17, 0x43, 0x96, 0x3C, 0xE9, 0x94, 0x41, 0xEB, 0x3E, 0x6A, 0xBF, 0x15, 0xC0,
    0x4B, 0x9E, 0x34, 0xE1, 0xB5, 0x60, 0xCA, 0x1F, 0x62, 0xB7, 0x1D, 0xC8, 0x9C, 0x49, 0xE3, 0x36,
    0x19, 0xCC, 0x66, 0xB3, 0xE7, 0x32, 0x98, 0x4D, 0x30, 0xE5, 0x4F, 0x9A, 0xCE, 0x1B, 0xB1, 0x64,
    0x72, 0xA7, 0x0D, 0xD8, 0x8C, 0x59, 0xF3, 0x26, 0x5B, 0x8E, 0x24, 0xF1, 0xA5, 0x70, 0xDA, 0x0F,
    0x20, 0xF5, 0x5F, 0x8A, 0xDE, 0x0B, 0xA1, 0x74, 0x09, 0xDC, 0x76, 0xA3, 0xF7, 0x22, 0x88, 0x5D,
    0xD6, 0x03, 0xA9, 0x7C, 0x28, 0xFD, 0x57, 0x82, 0xFF, 0x2A, 0x80, 0x55, 0x01, 0xD4, 0x7E, 0xAB,
    0x84, 0x51, 0xFB, 0x2E, 0x7A, 0xAF, 0x05, 0xD0, 0xAD, 0x78, 0xD2, 0x07, 0x53, 0x86, 0x2C, 0xF9};

uint8_t crsf_crc8(const uint8_t *ptr,
                  uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++)
    {
        crc = crsf_crc8_table[crc ^ *ptr++];
    }
    return crc;
}

void crsf_parse_payload_battery_sensor(const uint8_t *payload, crsf_frame_battery_sensor_t *dst)
{
    if (!payload || !dst)
    {
        return;
    }

    int16_t voltage_raw = (int16_t)((payload[0] << 8) | payload[1]);
    dst->voltage_mv = (int32_t)voltage_raw * 100;

    int16_t current_raw = (int16_t)((payload[2] << 8) | payload[3]);
    dst->current_ma = (int32_t)current_raw * 100;

    dst->capacity_mah = ((uint32_t)payload[4] << 16) |
                        ((uint32_t)payload[5] << 8) |
                        (uint32_t)payload[6];

    dst->percentage = payload[7];
}

void crsf_parse_payload_gps(const uint8_t *payload, crsf_frame_gps_t *dst)
{
    if (!payload || !dst)
    {
        return;
    }

    dst->latitude_e7 = (int32_t)((uint32_t)payload[0] << 24 |
                                 (uint32_t)payload[1] << 16 |
                                 (uint32_t)payload[2] << 8 |
                                 (uint32_t)payload[3]);

    dst->longitude_e7 = (int32_t)((uint32_t)payload[4] << 24 |
                                  (uint32_t)payload[5] << 16 |
                                  (uint32_t)payload[6] << 8 |
                                  (uint32_t)payload[7]);

    uint16_t gs_raw = (uint16_t)((payload[8] << 8) | payload[9]);
    dst->ground_speed_kmh = gs_raw / 10;

    uint16_t hdg_raw = (uint16_t)((payload[10] << 8) | payload[11]);
    dst->heading_deg = hdg_raw / 100;

    uint16_t alt_raw = (uint16_t)((payload[12] << 8) | payload[13]);
    dst->altitude_m = (int32_t)alt_raw - 1000;

    dst->sats_in_use = payload[14];
}

void crsf_parse_payload_attitude(const uint8_t *payload, crsf_frame_attitude_t *dst)
{
    if (!payload || !dst)
    {
        return;
    }

    int16_t pitch_raw = (int16_t)((payload[0] << 8) | payload[1]);
    int16_t roll_raw = (int16_t)((payload[2] << 8) | payload[3]);
    int16_t yaw_raw = (int16_t)((payload[4] << 8) | payload[5]);

    dst->pitch_rad = pitch_raw / 10000.0f;
    dst->roll_rad = roll_raw / 10000.0f;
    dst->yaw_rad = yaw_raw / 10000.0f;
}

void crsf_parse_payload_link_stats(const uint8_t *payload, crsf_frame_link_stats_t *dst)
{
    if (!payload || !dst)
    {
        return;
    }

    dst->rssi_uplink_ant1_dbm = -(int8_t)payload[0];
    dst->rssi_uplink_ant2_dbm = -(int8_t)payload[1];
    dst->link_quality_percentage_uplink = payload[2];
    dst->snr_uplink_db = (int8_t)payload[3];
    dst->active_antenna = payload[4];
    dst->rf_mode = payload[5];
    dst->uplink_tx_power = payload[6];
    dst->rssi_downlink_dbm = -(int8_t)payload[7];
    dst->link_quality_percentage_downlink = payload[8];
    dst->snr_downlink_db = (int8_t)payload[9];
}

void crsf_parse_payload_channels(const uint8_t *payload, crsf_frame_channels_t *dst)
{
    if (!payload || !dst)
    {
        return;
    }

    uint32_t bit_buffer = 0;
    int bit_count = 0;
    int idx = 0;

    for (int ch = 0; ch < CRSF_CHANNEL_COUNT; ch++)
    {
        while (bit_count < 11 && idx < CRSF_PAYLOAD_SIZE_CHN)
        {
            bit_buffer |= ((uint32_t)payload[idx++]) << bit_count;
            bit_count += 8;
        }
        dst->channels[ch] = bit_buffer & 0x7FF;
        bit_buffer >>= 11;
        bit_count -= 11;
    }
}

void crsf_build_payload_battery_sensor(uint8_t *payload, const crsf_frame_battery_sensor_t *src)
{
    if (!payload || !src)
    {
        return;
    }

    uint16_t v_raw = (uint16_t)(src->voltage_mv / 100);
    uint16_t i_raw = (uint16_t)(src->current_ma / 100);

    payload[0] = v_raw >> 8;
    payload[1] = v_raw;
    payload[2] = i_raw >> 8;
    payload[3] = i_raw;

    uint32_t cap = src->capacity_mah > 0xFFFFFFu
                       ? 0xFFFFFFu
                       : src->capacity_mah;
    payload[4] = cap >> 16;
    payload[5] = cap >> 8;
    payload[6] = cap;
    payload[7] = src->percentage;
}

void crsf_build_payload_gps(uint8_t *payload, const crsf_frame_gps_t *src)
{
    if (!payload || !src)
    {
        return;
    }

    payload[0] = (uint8_t)(src->latitude_e7 >> 24);
    payload[1] = (uint8_t)(src->latitude_e7 >> 16);
    payload[2] = (uint8_t)(src->latitude_e7 >> 8);
    payload[3] = (uint8_t)(src->latitude_e7);
    payload[4] = (uint8_t)(src->longitude_e7 >> 24);
    payload[5] = (uint8_t)(src->longitude_e7 >> 16);
    payload[6] = (uint8_t)(src->longitude_e7 >> 8);
    payload[7] = (uint8_t)(src->longitude_e7);

    int spd10 = (int)src->ground_speed_kmh * 10;
    if (spd10 < 0)
    {
        spd10 = 0;
    }
    if (spd10 > 0xFFFF)
    {
        spd10 = 0xFFFF;
    }
    uint16_t gs_raw = (uint16_t)spd10;
    payload[8] = (uint8_t)(gs_raw >> 8);
    payload[9] = (uint8_t)(gs_raw);

    uint16_t hdg_raw = (uint16_t)(src->heading_deg * 100);
    payload[10] = (uint8_t)(hdg_raw >> 8);
    payload[11] = (uint8_t)(hdg_raw);

    int32_t alt = src->altitude_m + 1000;
    if (alt < 0)
    {
        alt = 0;
    }
    if (alt > 0xFFFF)
    {
        alt = 0xFFFF;
    }
    uint16_t alt_raw = (uint16_t)alt;
    payload[12] = (uint8_t)(alt_raw >> 8);
    payload[13] = (uint8_t)(alt_raw);

    payload[14] = src->sats_in_use;
}

void crsf_build_payload_attitude(uint8_t *payload, const crsf_frame_attitude_t *src)
{
    if (!payload || !src)
    {
        return;
    }

    int16_t pitch_raw = radians_to_raw(src->pitch_rad);
    int16_t roll_raw = radians_to_raw(src->roll_rad);
    int16_t yaw_raw = radians_to_raw(src->yaw_rad);

    payload[0] = (uint8_t)(pitch_raw >> 8);
    payload[1] = (uint8_t)(pitch_raw);
    payload[2] = (uint8_t)(roll_raw >> 8);
    payload[3] = (uint8_t)(roll_raw);
    payload[4] = (uint8_t)(yaw_raw >> 8);
    payload[5] = (uint8_t)(yaw_raw);
}

void crsf_build_payload_link_stats(uint8_t *payload, const crsf_frame_link_stats_t *src)
{
    if (!payload || !src)
    {
        return;
    }

    payload[0] = (uint8_t)(-src->rssi_uplink_ant1_dbm);
    payload[1] = (uint8_t)(-src->rssi_uplink_ant2_dbm);
    payload[2] = src->link_quality_percentage_uplink;
    payload[3] = (uint8_t)src->snr_uplink_db;

    payload[4] = src->active_antenna;
    payload[5] = src->rf_mode;
    payload[6] = src->uplink_tx_power;

    payload[7] = (uint8_t)(-src->rssi_downlink_dbm);
    payload[8] = src->link_quality_percentage_downlink;
    payload[9] = (uint8_t)src->snr_downlink_db;
}

void crsf_build_payload_channels(uint8_t *payload, const crsf_frame_channels_t *src)
{
    if (!payload || !src)
    {
        return;
    }

    memset(payload, 0, CRSF_PAYLOAD_SIZE_CHN);

    uint32_t bitbuf = 0;
    uint8_t bitcount = 0;
    uint8_t idx = 0;

    for (int ch = 0; ch < CRSF_CHANNEL_COUNT; ch++)
    {
        bitbuf |= (uint32_t)(src->channels[ch] & 0x07FF) << bitcount;
        bitcount += 11;

        while (bitcount >= 8)
        {
            payload[idx++] = (uint8_t)(bitbuf & 0xFF);
            bitbuf >>= 8;
            bitcount -= 8;
        }
    }

    if (bitcount > 0 && idx < CRSF_PAYLOAD_SIZE_CHN)
    {
        payload[idx++] = (uint8_t)(bitbuf & 0xFF);
    }
}

void crsf_build_frame_battery_sensor(uint8_t *frame, uint8_t address, const uint8_t *payload)
{
    write_simple_crsf_frame(frame, address, CRSF_FRAME_TYPE_BAT,
                            payload, CRSF_PAYLOAD_SIZE_BAT);
}

void crsf_build_frame_gps(uint8_t *frame, uint8_t address, const uint8_t *payload)
{
    write_simple_crsf_frame(frame, address, CRSF_FRAME_TYPE_GPS,
                            payload, CRSF_PAYLOAD_SIZE_GPS);
}

void crsf_build_frame_attitude(uint8_t *frame, uint8_t address, const uint8_t *payload)
{
    write_simple_crsf_frame(frame, address, CRSF_FRAME_TYPE_ATT,
                            payload, CRSF_PAYLOAD_SIZE_ATT);
}

void crsf_build_frame_link_stats(uint8_t *frame, uint8_t address, const uint8_t *payload)
{
    write_simple_crsf_frame(frame, address, CRSF_FRAME_TYPE_LNK,
                            payload, CRSF_PAYLOAD_SIZE_LNK);
}

void crsf_build_frame_channels(uint8_t *frame, uint8_t address, const uint8_t *payload)
{
    write_simple_crsf_frame(frame, address, CRSF_FRAME_TYPE_CHN,
                            payload, CRSF_PAYLOAD_SIZE_CHN);
}

int crsf_msp_parse_payload(const uint8_t *payload, uint8_t payload_len,
                           crsf_msp_chunk_t *out)
{
    if (!payload || !out)
    {
        return 0;
    }

    if (payload_len < CRSF_MSP_META_SIZE)
    {
        return 0;
    }

    uint16_t cmd = (uint16_t)(payload[0] |
                              ((uint16_t)payload[1] << 8));
    uint8_t seq = payload[2];
    uint8_t flags = payload[3];
    uint16_t total = (uint16_t)(payload[4] |
                                ((uint16_t)payload[5] << 8));

    out->cmd = cmd;
    out->seq = seq;
    out->flags = flags;
    out->total_len = total;
    out->data = &payload[CRSF_MSP_META_SIZE];
    out->data_len = (uint8_t)(payload_len - CRSF_MSP_META_SIZE);

    return 1;
}

void crsf_msp_build_req(uint8_t *frame, uint8_t dev_addr,
                        uint8_t dest_addr, uint8_t orig_addr,
                        uint16_t cmd, const uint8_t *opt_body, uint8_t opt_len)
{
    if (opt_len > CRSF_MSP_DATA_MAX)
    {
        opt_len = CRSF_MSP_DATA_MAX;
    }

    uint8_t payload[CRSF_EXT_DATA_MAX];
    write_u16_le(&payload[0], cmd);
    payload[2] = 0;
    payload[3] = 0;
    write_u16_le(&payload[4], opt_len);
    if (opt_len && opt_body)
    {
        memcpy(&payload[CRSF_MSP_META_SIZE], opt_body, opt_len);
    }
    const uint8_t pay_len = (uint8_t)(CRSF_MSP_META_SIZE + opt_len);

    write_extended_crsf_frame(frame, dev_addr, CRSF_FRAME_TYPE_MSP_REQ,
                              dest_addr, orig_addr, payload, pay_len);
}

void crsf_msp_build_rsp(uint8_t *frame, uint8_t dev_addr,
                        uint8_t dest_addr, uint8_t orig_addr,
                        uint16_t cmd, const uint8_t *data, uint8_t data_len)
{
    if (data_len > CRSF_MSP_DATA_MAX)
    {
        data_len = CRSF_MSP_DATA_MAX;
    }

    uint8_t payload[CRSF_EXT_DATA_MAX];
    write_u16_le(&payload[0], cmd);
    payload[2] = 0;
    payload[3] = 0;
    write_u16_le(&payload[4], data_len);

    if (data_len && data)
    {
        memcpy(&payload[CRSF_MSP_META_SIZE], data, data_len);
    }
    const uint8_t pay_len = (uint8_t)(CRSF_MSP_META_SIZE + data_len);

    write_extended_crsf_frame(frame, dev_addr, CRSF_FRAME_TYPE_MSP_RSP,
                              dest_addr, orig_addr, payload, pay_len);
}

static inline uint8_t write_simple_crsf_frame(uint8_t *dst, uint8_t addr, uint8_t type,
                                              const uint8_t *payload, uint8_t payload_len)
{
    dst[0] = addr;
    dst[1] = (uint8_t)(1 + payload_len + 1);
    dst[2] = type;
    if (payload_len)
    {
        memcpy(&dst[3], payload, payload_len);
    }
    dst[3 + payload_len] = crsf_crc8(&dst[2],
                                     (uint8_t)(1 + payload_len));
    return (uint8_t)(3 + payload_len + 1);
}

static void write_extended_crsf_frame(uint8_t *frame, uint8_t dev_addr, uint8_t type,
                                      uint8_t dest_addr, uint8_t orig_addr,
                                      const uint8_t *payload, uint8_t payload_len)
{
    if (!frame)
    {
        return;
    }

    if (payload_len > CRSF_EXT_DATA_MAX)
    {
        payload_len = CRSF_EXT_DATA_MAX;
    }

    frame[0] = dev_addr;
    frame[1] = (uint8_t)(payload_len + 4);
    frame[2] = type;
    frame[3] = dest_addr;
    frame[4] = orig_addr;

    if (payload && payload_len)
    {
        for (uint8_t i = 0; i < payload_len; i++)
        {
            frame[5 + i] = payload[i];
        }
    }

    const uint8_t crc_span = (uint8_t)(frame[1] - 1);
    frame[5 + payload_len] = crsf_crc8(&frame[2], crc_span);
}

static inline void write_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static inline int16_t radians_to_raw(float rad)
{
    while (rad > CRSF_PI)
    {
        rad -= 2.0f * CRSF_PI;
    }
    while (rad < -CRSF_PI)
    {
        rad += 2.0f * CRSF_PI;
    }

    long val = lroundf(rad * 10000.0f);
    if (val > INT16_MAX)
    {
        val = INT16_MAX;
    }
    if (val < INT16_MIN)
    {
        val = INT16_MIN;
    }

    return (int16_t)val;
}
