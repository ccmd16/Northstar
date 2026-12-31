#include "northstar/ns_config.h"
#include "northstar/ns_diag.h"
#include "northstar/ns_protocol.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool parse_hex_payload(const char *hex_str, uint8_t *out_bytes, uint8_t *out_dlc) {
    size_t len;
    size_t i;
    while (*hex_str != '\0' && isspace((unsigned char)*hex_str)) {
        ++hex_str;
    }
    len = 0U;
    while (hex_str[len] != '\0' && !isspace((unsigned char)hex_str[len]) && hex_str[len] != ',') {
        ++len;
    }
    if (len == 0U || (len % 2U) != 0U || (len / 2U) > NS_CAN_MAX_DLC) {
        return false;
    }
    for (i = 0U; i < len / 2U; ++i) {
        char buf[3];
        char *endp = NULL;
        unsigned long v;
        buf[0] = hex_str[2U * i];
        buf[1] = hex_str[2U * i + 1U];
        buf[2] = '\0';
        if (!isxdigit((unsigned char)buf[0]) || !isxdigit((unsigned char)buf[1])) {
            return false;
        }
        v = strtoul(buf, &endp, 16);
        if (endp == NULL || *endp != '\0') {
            return false;
        }
        out_bytes[i] = (uint8_t)v;
    }
    *out_dlc = (uint8_t)(len / 2U);
    return true;
}

static int split_csv_line(char *line, char **cols, int max_cols) {
    int count = 0;
    char *p = line;
    /* Strip UTF-8 BOM if present */
    if ((unsigned char)p[0] == 0xEFU && (unsigned char)p[1] == 0xBBU && (unsigned char)p[2] == 0xBFU) {
        p += 3;
    }
    while (*p != '\0' && *p != '\r' && *p != '\n' && count < max_cols) {
        cols[count++] = p;
        while (*p != '\0' && *p != ',' && *p != '\r' && *p != '\n') {
            ++p;
        }
        if (*p == ',') {
            *p = '\0';
            ++p;
            if (*p == '\0' || *p == '\r' || *p == '\n') {
                if (count < max_cols) {
                    cols[count++] = p;
                }
                break;
            }
        }
    }
    /* Strip trailing CR/LF from last token */
    if (count > 0) {
        char *last = cols[count - 1];
        size_t l = strlen(last);
        while (l > 0U && (last[l - 1U] == '\r' || last[l - 1U] == '\n')) {
            last[--l] = '\0';
        }
    }
    return count;
}

typedef struct {
    const char *dataset_name;
    uint32_t    rows_total;
    uint32_t    frames_replayed;
    uint32_t    valid_state_frames;
    uint32_t    param_reply_frames;
    uint32_t    poll_cancels;
    uint32_t    bad_frames;
    uint32_t    csv_cross_check_mismatches;
    double      max_abs_pos_rad_diff;
    double      max_abs_vel_diff;
    double      max_abs_torq_diff;
} replay_stats_t;

/* 1. Replay 03-05-joint-id-readback.txt (ReadMonitor CAN dump lines). */
static bool replay_joint_id_readback(const char *path,
                                     const ns_vehicle_config_t *cfg,
                                     ns_diag_context_t *diag,
                                     replay_stats_t *st) {
    FILE *fp = fopen(path, "rb");
    char line[512];
    if (fp == NULL) {
        return false;
    }
    memset(st, 0, sizeof(*st));
    st->dataset_name = "03-05-joint-id-readback.txt";
    ns_diag_init(diag, cfg);

    while (fgets(line, sizeof(line), fp) != NULL) {
        unsigned int can_id = 0, count = 0, last_ms = 0, flags = 0, dlc = 0;
        char hex_buf[64];
        st->rows_total += 1U;
        if (sscanf(line, "ID 0x%x count %u last %u flags %u DLC %u data %63s",
                   &can_id, &count, &last_ms, &flags, &dlc, hex_buf) == 6) {
            ns_can_frame_t f;
            ns_parsed_frame_t parsed;
            uint8_t parsed_dlc = 0U;
            memset(&f, 0, sizeof(f));
            if (!parse_hex_payload(hex_buf, f.data, &parsed_dlc)) {
                st->bad_frames += 1U;
                continue;
            }
            f.timestamp_us = (uint64_t)last_ms * 1000ULL;
            f.can_id = can_id;
            f.dlc = (uint8_t)dlc;
            st->frames_replayed += 1U;
            if (ns_diag_ingest_frame(diag, cfg, &f, &parsed) == NS_PARSE_OK) {
                if (parsed.kind == NS_FRAME_DM_PARAM_REPLY) {
                    st->param_reply_frames += 1U;
                } else {
                    st->valid_state_frames += 1U;
                }
            } else {
                st->bad_frames += 1U;
            }
        }
    }
    fclose(fp);
    return true;
}

/* 2. Replay 07-hip-static-unpaired.csv */
static bool replay_hip_static_unpaired(const char *path,
                                       const ns_vehicle_config_t *cfg,
                                       ns_diag_context_t *diag,
                                       replay_stats_t *st) {
    FILE *fp = fopen(path, "rb");
    char line[512];
    bool header = true;
    if (fp == NULL) {
        return false;
    }
    memset(st, 0, sizeof(*st));
    st->dataset_name = "07-hip-static-unpaired.csv";
    ns_diag_init(diag, cfg);

    while (fgets(line, sizeof(line), fp) != NULL) {
        char *cols[16];
        int n = split_csv_line(line, cols, 16);
        ns_can_frame_t f;
        ns_parsed_frame_t p;
        if (header) {
            header = false;
            continue;
        }
        if (n < 12) {
            continue;
        }
        st->rows_total += 1U;
        memset(&f, 0, sizeof(f));
        f.timestamp_us = (uint64_t)strtoull(cols[0], NULL, 10) * 1000ULL;
        f.can_id = (uint32_t)strtoul(cols[2], NULL, 0);
        if (!parse_hex_payload(cols[11], f.data, &f.dlc)) {
            st->bad_frames += 1U;
            continue;
        }
        st->frames_replayed += 1U;
        if (ns_diag_ingest_frame(diag, cfg, &f, &p) == NS_PARSE_OK && p.kind == NS_FRAME_DM_STATE) {
            double dp = fabs(p.payload.damiao.position_rad - strtod(cols[5], NULL));
            double dv = fabs(p.payload.damiao.velocity_rad_s - strtod(cols[7], NULL));
            double dt = fabs(p.payload.damiao.torque_nm - strtod(cols[8], NULL));
            st->valid_state_frames += 1U;
            if (dp > st->max_abs_pos_rad_diff) st->max_abs_pos_rad_diff = dp;
            if (dv > st->max_abs_vel_diff) st->max_abs_vel_diff = dv;
            if (dt > st->max_abs_torq_diff) st->max_abs_torq_diff = dt;
            if (dp > 1e-12 || dv > 1e-12 || dt > 1e-12 ||
                (int)p.payload.damiao.position_raw != atoi(cols[4]) ||
                (int)p.payload.damiao.state_code != atoi(cols[3])) {
                st->csv_cross_check_mismatches += 1U;
            }
        } else {
            st->bad_frames += 1U;
        }
    }
    fclose(fp);
    return true;
}

/* 3. Replay 07-hip-manual-swing.csv */
static bool replay_hip_manual_swing(const char *path,
                                    ns_vehicle_config_t *cfg,
                                    ns_diag_context_t *diag,
                                    replay_stats_t *st) {
    FILE *fp = fopen(path, "rb");
    char line[512];
    bool header = true;
    if (fp == NULL) {
        return false;
    }
    memset(st, 0, sizeof(*st));
    st->dataset_name = "07-hip-manual-swing.csv";
    ns_config_set_hip_poll_mode(cfg, true);
    ns_diag_init(diag, cfg);

    while (fgets(line, sizeof(line), fp) != NULL) {
        char *cols[24];
        int n = split_csv_line(line, cols, 24);
        if (header) {
            header = false;
            continue;
        }
        if (n < 5) {
            continue;
        }
        st->rows_total += 1U;
        if (strcmp(cols[4], "cancel") == 0) {
            int req_id = atoi(cols[3]);
            uint64_t send_us = (uint64_t)strtoull(cols[2], NULL, 10) * 1000ULL;
            if (req_id >= 3 && req_id <= 6) {
                ns_diag_record_poll_cancel(diag, (ns_channel_id_t)(NS_CH_J3 + (req_id - 3)), send_us);
            }
            st->poll_cancels += 1U;
            continue;
        }
        if (n >= 20) {
            ns_can_frame_t f;
            ns_parsed_frame_t p;
            memset(&f, 0, sizeof(f));
            f.timestamp_us = (uint64_t)strtoull(cols[7], NULL, 10) * 1000ULL;
            f.can_id = (uint32_t)strtoul(cols[10], NULL, 0);
            if (!parse_hex_payload(cols[19], f.data, &f.dlc)) {
                st->bad_frames += 1U;
                continue;
            }
            st->frames_replayed += 1U;
            if (ns_diag_ingest_frame(diag, cfg, &f, &p) == NS_PARSE_OK &&
                p.kind == NS_FRAME_DM_STATE) {
                double dp = fabs(p.payload.damiao.position_rad - strtod(cols[13], NULL));
                double dv = fabs(p.payload.damiao.velocity_rad_s - strtod(cols[15], NULL));
                double dt = fabs(p.payload.damiao.torque_nm - strtod(cols[16], NULL));
                st->valid_state_frames += 1U;
                if (dp > st->max_abs_pos_rad_diff) st->max_abs_pos_rad_diff = dp;
                if (dv > st->max_abs_vel_diff) st->max_abs_vel_diff = dv;
                if (dt > st->max_abs_torq_diff) st->max_abs_torq_diff = dt;
                if (dp > 1e-12 || dv > 1e-12 || dt > 1e-12 ||
                    (int)p.payload.damiao.position_raw != atoi(cols[12]) ||
                    (int)p.payload.damiao.state_code != atoi(cols[11]) ||
                    (int)p.payload.damiao.mos_temp_c != atoi(cols[17]) ||
                    (int)p.payload.damiao.rotor_temp_c != atoi(cols[18])) {
                    st->csv_cross_check_mismatches += 1U;
                }
            } else {
                st->bad_frames += 1U;
            }
        }
    }
    fclose(fp);
    return true;
}

/* 4. Replay 07-wheel-manual-swing.csv */
static bool replay_wheel_manual_swing(const char *path,
                                      const ns_vehicle_config_t *cfg,
                                      ns_diag_context_t *diag,
                                      replay_stats_t *st) {
    FILE *fp = fopen(path, "rb");
    char line[512];
    bool header = true;
    if (fp == NULL) {
        return false;
    }
    memset(st, 0, sizeof(*st));
    st->dataset_name = "07-wheel-manual-swing.csv";
    ns_diag_init(diag, cfg);

    while (fgets(line, sizeof(line), fp) != NULL) {
        char *cols[16];
        int n = split_csv_line(line, cols, 16);
        ns_can_frame_t f;
        ns_parsed_frame_t p;
        if (header) {
            header = false;
            continue;
        }
        if (n < 10) {
            continue;
        }
        st->rows_total += 1U;
        memset(&f, 0, sizeof(f));
        f.timestamp_us = (uint64_t)strtoull(cols[1], NULL, 10) * 1000ULL;
        f.can_id = (uint32_t)strtoul(cols[2], NULL, 0);
        if (!parse_hex_payload(cols[9], f.data, &f.dlc)) {
            st->bad_frames += 1U;
            continue;
        }
        st->frames_replayed += 1U;
        if (ns_diag_ingest_frame(diag, cfg, &f, &p) == NS_PARSE_OK &&
            p.kind == NS_FRAME_C620_STATE) {
            st->valid_state_frames += 1U;
            if ((int)p.payload.c620.rotor_raw != atoi(cols[5]) ||
                (int)p.payload.c620.rotor_rpm != atoi(cols[6]) ||
                (int)p.payload.c620.raw_current != atoi(cols[7]) ||
                (int)p.payload.c620.temperature_c != atoi(cols[8])) {
                st->csv_cross_check_mismatches += 1U;
            }
        } else {
            st->bad_frames += 1U;
        }
    }
    fclose(fp);
    return true;
}

/* 5. Replay 06-wheel-hand-roll.csv (reconstructs 8-byte C620 frames from recorded fields). */
static void pack_be16(uint8_t *dst, uint16_t val) {
    dst[0] = (uint8_t)(val >> 8);
    dst[1] = (uint8_t)(val & 0xFFU);
}

static bool replay_wheel_hand_roll(const char *path,
                                   const ns_vehicle_config_t *cfg,
                                   ns_diag_context_t *diag,
                                   replay_stats_t *st) {
    FILE *fp = fopen(path, "rb");
    char line[512];
    bool header = true;
    if (fp == NULL) {
        return false;
    }
    memset(st, 0, sizeof(*st));
    st->dataset_name = "06-wheel-hand-roll.csv";
    ns_diag_init(diag, cfg);

    while (fgets(line, sizeof(line), fp) != NULL) {
        char *cols[20];
        int n = split_csv_line(line, cols, 20);
        ns_can_frame_t f1, f2;
        ns_parsed_frame_t p1, p2;
        if (header) {
            header = false;
            continue;
        }
        if (n < 15) {
            continue;
        }
        st->rows_total += 1U;

        memset(&f1, 0, sizeof(f1));
        f1.timestamp_us = (uint64_t)strtoull(cols[3], NULL, 10) * 1000ULL;
        f1.can_id = 0x201U;
        f1.dlc = 8U;
        pack_be16(&f1.data[0], (uint16_t)atoi(cols[5]));
        pack_be16(&f1.data[2], (uint16_t)(int16_t)atoi(cols[6]));
        pack_be16(&f1.data[4], (uint16_t)(int16_t)atoi(cols[7]));
        f1.data[6] = (uint8_t)atoi(cols[8]);

        memset(&f2, 0, sizeof(f2));
        f2.timestamp_us = (uint64_t)strtoull(cols[9], NULL, 10) * 1000ULL;
        f2.can_id = 0x202U;
        f2.dlc = 8U;
        pack_be16(&f2.data[0], (uint16_t)atoi(cols[11]));
        pack_be16(&f2.data[2], (uint16_t)(int16_t)atoi(cols[12]));
        pack_be16(&f2.data[4], (uint16_t)(int16_t)atoi(cols[13]));
        f2.data[6] = (uint8_t)atoi(cols[14]);

        st->frames_replayed += 2U;
        if (ns_diag_ingest_frame(diag, cfg, &f1, &p1) == NS_PARSE_OK) {
            st->valid_state_frames += 1U;
        } else {
            st->bad_frames += 1U;
        }
        if (ns_diag_ingest_frame(diag, cfg, &f2, &p2) == NS_PARSE_OK) {
            st->valid_state_frames += 1U;
        } else {
            st->bad_frames += 1U;
        }
    }
    fclose(fp);
    return true;
}

static void print_stats_json(FILE *out, const replay_stats_t *st, bool trailing_comma) {
    fprintf(out,
            "    {\n"
            "      \"dataset\": \"%s\",\n"
            "      \"rows_total\": %u,\n"
            "      \"frames_replayed\": %u,\n"
            "      \"valid_state_frames\": %u,\n"
            "      \"param_reply_frames\": %u,\n"
            "      \"poll_cancels\": %u,\n"
            "      \"bad_frames\": %u,\n"
            "      \"csv_cross_check_mismatches\": %u,\n"
            "      \"max_abs_pos_rad_diff\": %.3e,\n"
            "      \"max_abs_vel_diff\": %.3e,\n"
            "      \"max_abs_torq_diff\": %.3e\n"
            "    }%s\n",
            st->dataset_name,
            st->rows_total,
            st->frames_replayed,
            st->valid_state_frames,
            st->param_reply_frames,
            st->poll_cancels,
            st->bad_frames,
            st->csv_cross_check_mismatches,
            st->max_abs_pos_rad_diff,
            st->max_abs_vel_diff,
            st->max_abs_torq_diff,
            trailing_comma ? "," : "");
}

int main(int argc, char **argv) {
    const char *evidence_dir = "../northstar-handoff/evidence";
    const char *json_out_path = NULL;
    char path_buf[1024];
    ns_vehicle_config_t cfg;
    ns_diag_context_t d_id, d_hstat, d_hswing, d_wswing, d_wroll;
    replay_stats_t s_id, s_hstat, s_hswing, s_wswing, s_wroll;
    int i;

    for (i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--evidence-dir") == 0 && (i + 1) < argc) {
            evidence_dir = argv[++i];
        } else if (strcmp(argv[i], "--json-out") == 0 && (i + 1) < argc) {
            json_out_path = argv[++i];
        }
    }

    ns_config_init_stage07_baseline(&cfg);

    snprintf(path_buf, sizeof(path_buf), "%s/03-05-joint-id-readback.txt", evidence_dir);
    if (!replay_joint_id_readback(path_buf, &cfg, &d_id, &s_id)) {
        fprintf(stderr, "Failed to open %s\n", path_buf);
        return 2;
    }

    snprintf(path_buf, sizeof(path_buf), "%s/07-hip-static-unpaired.csv", evidence_dir);
    if (!replay_hip_static_unpaired(path_buf, &cfg, &d_hstat, &s_hstat)) {
        fprintf(stderr, "Failed to open %s\n", path_buf);
        return 2;
    }

    snprintf(path_buf, sizeof(path_buf), "%s/07-hip-manual-swing.csv", evidence_dir);
    if (!replay_hip_manual_swing(path_buf, &cfg, &d_hswing, &s_hswing)) {
        fprintf(stderr, "Failed to open %s\n", path_buf);
        return 2;
    }

    snprintf(path_buf, sizeof(path_buf), "%s/07-wheel-manual-swing.csv", evidence_dir);
    if (!replay_wheel_manual_swing(path_buf, &cfg, &d_wswing, &s_wswing)) {
        fprintf(stderr, "Failed to open %s\n", path_buf);
        return 2;
    }

    snprintf(path_buf, sizeof(path_buf), "%s/06-wheel-hand-roll.csv", evidence_dir);
    if (!replay_wheel_hand_roll(path_buf, &cfg, &d_wroll, &s_wroll)) {
        fprintf(stderr, "Failed to open %s\n", path_buf);
        return 2;
    }

    printf("=== Northstar Real-Vehicle Evidence Replay Summary ===\n");
    printf("[1] %s: replayed=%u (state=%u, param=%u, bad=%u)\n",
           s_id.dataset_name, s_id.frames_replayed, s_id.valid_state_frames,
           s_id.param_reply_frames, s_id.bad_frames);
    printf("[2] %s: replayed=%u, mismatches=%u, max_pos_err=%.3e rad, J6_ts_gap_ms=%.0f\n",
           s_hstat.dataset_name, s_hstat.frames_replayed, s_hstat.csv_cross_check_mismatches,
           s_hstat.max_abs_pos_rad_diff,
           (double)(d_hstat.channels[NS_CH_J6].last_rx_ts_us -
                    d_hstat.channels[NS_CH_J5].last_rx_ts_us) / 1000.0);
    printf("[3] %s: rows=%u, valid=%u, cancel=%u, bad=%u, mismatches=%u\n",
           s_hswing.dataset_name, s_hswing.rows_total, s_hswing.valid_state_frames,
           s_hswing.poll_cancels, s_hswing.bad_frames, s_hswing.csv_cross_check_mismatches);
    printf("    Swing peaks (deg): J3=%.2f, J4=%.2f, J5=+%.2f (return +%.2f), J6=+%.2f (return +%.2f)\n",
           d_hswing.channels[NS_CH_J3].min_delta_deg,
           d_hswing.channels[NS_CH_J4].min_delta_deg,
           d_hswing.channels[NS_CH_J5].max_delta_deg,
           d_hswing.channels[NS_CH_J5].last_damiao.position_deg -
               d_hswing.channels[NS_CH_J5].initial_pos_deg,
           d_hswing.channels[NS_CH_J6].max_delta_deg,
           d_hswing.channels[NS_CH_J6].last_damiao.position_deg -
               d_hswing.channels[NS_CH_J6].initial_pos_deg);
    printf("[4] %s: replayed=%u, bad=%u, mismatches=%u, W1_rpm=[%d,%d] (wraps=%d), W2_rpm=[%d,%d] (wraps=%d)\n",
           s_wswing.dataset_name, s_wswing.frames_replayed, s_wswing.bad_frames,
           s_wswing.csv_cross_check_mismatches,
           (int)d_wswing.channels[NS_CH_W1].min_rotor_rpm,
           (int)d_wswing.channels[NS_CH_W1].max_rotor_rpm,
           (int)d_wswing.channels[NS_CH_W1].wrap_turn_count,
           (int)d_wswing.channels[NS_CH_W2].min_rotor_rpm,
           (int)d_wswing.channels[NS_CH_W2].max_rotor_rpm,
           (int)d_wswing.channels[NS_CH_W2].wrap_turn_count);
    printf("[5] %s: rows=%u, replayed=%u, bad=%u, W1_rpm=[%d,%d], W2_rpm=[%d,%d]\n",
           s_wroll.dataset_name, s_wroll.rows_total, s_wroll.frames_replayed, s_wroll.bad_frames,
           (int)d_wroll.channels[NS_CH_W1].min_rotor_rpm,
           (int)d_wroll.channels[NS_CH_W1].max_rotor_rpm,
           (int)d_wroll.channels[NS_CH_W2].min_rotor_rpm,
           (int)d_wroll.channels[NS_CH_W2].max_rotor_rpm);
    printf("[Gate] allow_power_output=%s, block_mask=0x%03X, uncalibrated_actuators=%u\n",
           d_hswing.power_gate.allow_power_output ? "true" : "false",
           d_hswing.power_gate.block_mask,
           d_hswing.power_gate.uncalibrated_actuator_count);

    if (json_out_path != NULL) {
        FILE *jf = fopen(json_out_path, "wb");
        if (jf == NULL) {
            fprintf(stderr, "Failed to write JSON report to %s\n", json_out_path);
            return 3;
        }
        fprintf(jf,
                "{\n"
                "  \"schema_version\": 1,\n"
                "  \"power_gate\": {\n"
                "    \"allow_power_output\": %s,\n"
                "    \"block_mask_hex\": \"0x%03X\",\n"
                "    \"uncalibrated_actuator_count\": %u\n"
                "  },\n"
                "  \"datasets\": [\n",
                d_hswing.power_gate.allow_power_output ? "true" : "false",
                d_hswing.power_gate.block_mask,
                d_hswing.power_gate.uncalibrated_actuator_count);
        print_stats_json(jf, &s_id, true);
        print_stats_json(jf, &s_hstat, true);
        print_stats_json(jf, &s_hswing, true);
        print_stats_json(jf, &s_wswing, true);
        print_stats_json(jf, &s_wroll, false);
        fprintf(jf,
                "  ],\n"
                "  \"verified_observations\": {\n"
                "    \"W1_peak_rotor_rpm\": %d,\n"
                "    \"W2_peak_rotor_rpm\": %d,\n"
                "    \"J3_swing_peak_deg\": %.4f,\n"
                "    \"J4_swing_peak_deg\": %.4f,\n"
                "    \"J5_swing_peak_deg\": %.4f,\n"
                "    \"J6_swing_peak_deg\": %.4f,\n"
                "    \"J5_return_offset_deg\": %.4f,\n"
                "    \"J6_return_offset_deg\": %.4f\n"
                "  }\n"
                "}\n",
                (int)d_wswing.channels[NS_CH_W1].min_rotor_rpm,
                (int)d_wswing.channels[NS_CH_W2].max_rotor_rpm,
                d_hswing.channels[NS_CH_J3].min_delta_deg,
                d_hswing.channels[NS_CH_J4].min_delta_deg,
                d_hswing.channels[NS_CH_J5].max_delta_deg,
                d_hswing.channels[NS_CH_J6].max_delta_deg,
                d_hswing.channels[NS_CH_J5].last_damiao.position_deg -
                    d_hswing.channels[NS_CH_J5].initial_pos_deg,
                d_hswing.channels[NS_CH_J6].last_damiao.position_deg -
                    d_hswing.channels[NS_CH_J6].initial_pos_deg);
        fclose(jf);
    }

    if (s_id.bad_frames != 0U || s_hstat.bad_frames != 0U || s_hswing.bad_frames != 0U ||
        s_wswing.bad_frames != 0U || s_wroll.bad_frames != 0U ||
        s_hstat.csv_cross_check_mismatches != 0U ||
        s_hswing.csv_cross_check_mismatches != 0U ||
        s_wswing.csv_cross_check_mismatches != 0U ||
        d_hswing.power_gate.allow_power_output) {
        fprintf(stderr, "Replay verification detected unexpected discrepancy!\n");
        return 1;
    }

    return 0;
}
