#include "mc02_tf_card.h"
#include "mc02_sd_spi3.h"
#include "sd_spi.h"
#include "fatfs/ff.h"

#include <string.h>

static FATFS s_fs;
static FIL   s_fp;
static bool  s_mounted = false;
static bool  s_file_open = false;
static bool  s_busy_uart = false;
static char  s_active_path[20] = "";
static uint32_t s_last_mount_try_ms = 0UL;
static uint32_t s_last_sync_ms = 0UL;
static uint32_t s_bytes_written = 0UL;
static uint32_t s_samples_written = 0UL;
static uint32_t s_unsynced_bytes = 0UL;
static uint32_t s_card_mb = 0UL;
static int32_t  s_last_err = 0;
static uint8_t  s_prev_mode = 0U;
static ns_tf_uart_puts_fn s_puts = NULL;

static void tf_puts(const char *s) {
    if (s_puts != NULL) s_puts(s);
}

static void tf_put_u32(uint32_t v) {
    char buf[16];
    int i = 0;
    if (v == 0UL) { tf_puts("0"); return; }
    while (v > 0UL && i < 15) {
        buf[i++] = (char)('0' + (v % 10UL));
        v /= 10UL;
    }
    while (i > 0) {
        char c[2] = { buf[--i], '\0' };
        tf_puts(c);
    }
}

static void tf_put_i32(int32_t v) {
    if (v < 0) {
        tf_puts("-");
        tf_put_u32((uint32_t)(-(v + 1)) + 1UL);
    } else {
        tf_put_u32((uint32_t)v);
    }
}

static const char *tf_card_type_str(void) {
    switch (SdSpiGetCardType()) {
    case SD_SPI_CARD_SDHC: return "SDHC";
    case SD_SPI_CARD_SDSC: return "SDSC";
    case SD_SPI_CARD_MMC:  return "MMC";
    default:               return "NONE";
    }
}

static int parse_imu_csv_index(const char *name) {
    /* Match IMU0000.CSV .. IMU9999.CSV case-insensitively */
    int idx = 0;
    int i;
    if (name == NULL) return -1;
    if ((name[0] != 'I' && name[0] != 'i') ||
        (name[1] != 'M' && name[1] != 'm') ||
        (name[2] != 'U' && name[2] != 'u')) {
        return -1;
    }
    for (i = 3; i < 7; ++i) {
        if (name[i] < '0' || name[i] > '9') return -1;
        idx = idx * 10 + (name[i] - '0');
    }
    if (name[7] != '.' ||
        (name[8]  != 'C' && name[8]  != 'c') ||
        (name[9]  != 'S' && name[9]  != 's') ||
        (name[10] != 'V' && name[10] != 'v') ||
        name[11] != '\0') {
        return -1;
    }
    return idx;
}

static void format_imu_path(int idx, char out[20]) {
    if (idx < 0) idx = 0;
    if (idx > 9999) idx = 9999;
    out[0] = '0'; out[1] = ':'; out[2] = '/';
    out[3] = 'I'; out[4] = 'M'; out[5] = 'U';
    out[6]  = (char)('0' + ((idx / 1000) % 10));
    out[7]  = (char)('0' + ((idx / 100) % 10));
    out[8]  = (char)('0' + ((idx / 10) % 10));
    out[9]  = (char)('0' + (idx % 10));
    out[10] = '.'; out[11] = 'C'; out[12] = 'S'; out[13] = 'V';
    out[14] = '\0';
}

static int find_max_imu_index(void) {
    DIR dir;
    FILINFO fno;
    int max_idx = -1;
    FRESULT res = f_opendir(&dir, "0:/");
    if (res != FR_OK) {
        return -1;
    }
    for (;;) {
        int idx;
        res = f_readdir(&dir, &fno);
        if (res != FR_OK || fno.fname[0] == '\0') break;
        if ((fno.fattrib & AM_DIR) != 0U) continue;
        idx = parse_imu_csv_index(fno.fname);
        if (idx > max_idx) max_idx = idx;
    }
    (void)f_closedir(&dir);
    return max_idx;
}

static void tf_close_and_unmount(int32_t err, uint32_t now_ms) {
    s_last_err = err;
    s_last_mount_try_ms = now_ms;
    if (s_file_open) {
        (void)f_sync(&s_fp);
        (void)f_close(&s_fp);
        s_file_open = false;
    }
    if (s_mounted) {
        (void)f_mount(NULL, "0:", 0);
        s_mounted = false;
    }
    /* 写失败后，原文件可能只有半行，下次挂载必须新建。 */
    s_active_path[0] = '\0';
}

static bool tf_open_next_log(uint32_t now_ms) {
    char hdr[NS_TF_CSV_CAP];
    char path[20] = {0};
    size_t hdr_len;
    UINT bw = 0U;
    FRESULT res;
    int next_idx;

    if (!s_mounted) return false;
    if (s_file_open) {
        (void)f_sync(&s_fp);
        (void)f_close(&s_fp);
        s_file_open = false;
    }

    s_active_path[0] = '\0';
    hdr_len = ns_tf_format_csv_header(hdr, sizeof(hdr));
    if (!hdr_len) {
        s_last_err = -103;
        return false;
    }
    next_idx = find_max_imu_index() + 1;
    if (next_idx > 9999) {
        s_last_err = -104;
        return false;
    }
    format_imu_path(next_idx, path);

    res = f_open(&s_fp, path, FA_CREATE_NEW | FA_WRITE);
    if (res != FR_OK) {
        s_last_err = (int32_t)res;
        return false;
    }

    res = f_write(&s_fp, hdr, (UINT)hdr_len, &bw);
    if (res == FR_OK && bw == (UINT)hdr_len) res = f_sync(&s_fp);
    if (res != FR_OK || bw != (UINT)hdr_len) {
        (void)f_close(&s_fp);
        s_last_err = (res != FR_OK) ? (int32_t)res : -101;
        return false;
    }
    memcpy(s_active_path, path, sizeof(s_active_path));
    s_file_open = true;
    s_bytes_written = (uint32_t)bw;
    s_samples_written = 0UL;
    s_unsynced_bytes = 0UL;
    s_last_sync_ms = now_ms;
    s_last_err = 0;

    tf_puts("[TF] logging -> ");
    tf_puts(s_active_path);
    tf_puts("\r\n");
    return true;
}

static bool tf_open_resume_or_next_log(uint32_t now_ms) {
    if (!s_mounted) return false;
    if (s_active_path[0] != '\0') {
        FRESULT res = f_open(&s_fp, s_active_path, FA_OPEN_APPEND | FA_WRITE);
        if (res == FR_OK) {
            s_file_open = true;
            s_bytes_written = (uint32_t)f_size(&s_fp);
            s_unsynced_bytes = 0UL;
            s_last_sync_ms = now_ms;
            s_last_err = 0;
            tf_puts("[TF] resumed -> ");
            tf_puts(s_active_path);
            tf_puts("\r\n");
            return true;
        }
    }
    return tf_open_next_log(now_ms);
}

static void tf_try_mount(uint32_t now_ms) {
    FRESULT res;
    uint32_t sectors = 0UL;

    s_last_mount_try_ms = now_ms;
    res = f_mount(&s_fs, "0:", 1);
    if (res != FR_OK) {
        if (s_last_err != (int32_t)res) {
            tf_puts("[TF] mount err=");
            tf_put_i32((int32_t)res);
            tf_puts("\r\n");
        }
        s_last_err = (int32_t)res;
        s_mounted = false;
        return;
    }

    s_mounted = true;
    if (SdSpiGetSectorCount(&sectors) == 0) {
        s_card_mb = sectors / 2048UL;
    } else {
        s_card_mb = 0UL;
    }

    tf_puts("[TF] mounted ");
    tf_puts(tf_card_type_str());
    tf_puts(" size=");
    tf_put_u32(s_card_mb);
    tf_puts("MB\r\n");

    if (!tf_open_next_log(now_ms)) tf_close_and_unmount(s_last_err, now_ms);
}

static void tf_print_status(const ns_tf_ring_t *ring) {
    tf_puts("[TF] mnt="); tf_put_u32(s_mounted ? 1UL : 0UL);
    tf_puts(" type="); tf_puts(tf_card_type_str());
    tf_puts(" mb="); tf_put_u32(s_card_mb);
    tf_puts(" open="); tf_put_u32(s_file_open ? 1UL : 0UL);
    tf_puts(" file="); tf_puts(s_active_path[0] ? s_active_path : "-");
    tf_puts(" bytes="); tf_put_u32(s_bytes_written);
    tf_puts(" rows="); tf_put_u32(s_samples_written);
    tf_puts(" push="); tf_put_u32(ring ? ring->pushed : 0UL);
    tf_puts(" drop="); tf_put_u32(ring ? ring->dropped : 0UL);
    tf_puts(" err="); tf_put_i32(s_last_err);
    tf_puts("\r\n");
}

static void tf_cmd_list_dir(void) {
    DIR dir;
    FILINFO fno;
    FRESULT res;
    uint32_t count = 0UL;

    if (!s_mounted) {
        tf_puts("#TF_DIR_NOT_MOUNTED\r\n");
        return;
    }

    s_busy_uart = true;
    tf_puts("#TF_DIR_START 0:/\r\n");
    res = f_opendir(&dir, "0:/");
    if (res != FR_OK) {
        tf_puts("#TF_DIR_ERR="); tf_put_i32((int32_t)res); tf_puts("\r\n");
        s_busy_uart = false;
        return;
    }
    for (;;) {
        res = f_readdir(&dir, &fno);
        if (res != FR_OK || fno.fname[0] == '\0') break;
        tf_puts("@TF_FILE,");
        tf_puts(fno.fname);
        tf_puts(",");
        tf_put_u32((uint32_t)fno.fsize);
        tf_puts(",");
        tf_puts(((fno.fattrib & AM_DIR) != 0U) ? "DIR" : "FILE");
        tf_puts("\r\n");
        ++count;
        SdSpiPortDelayMs(2UL);
    }
    (void)f_closedir(&dir);
    tf_puts("#TF_DIR_END count="); tf_put_u32(count); tf_puts("\r\n");
    s_busy_uart = false;
}

static void tf_cmd_read_latest(uint32_t now_ms) {
    FIL rfp;
    FRESULT res;
    char path[20];
    int max_idx;
    char buf[129];
    UINT br = 0U;

    if (!s_mounted) {
        tf_puts("#TF_READ_NOT_MOUNTED\r\n");
        return;
    }

    s_busy_uart = true;

    /* Flush and temporarily close active writer so FatFs single-open access is clean */
    if (s_file_open) {
        (void)f_sync(&s_fp);
        (void)f_close(&s_fp);
        s_file_open = false;
    }

    if (s_active_path[0] != '\0') {
        memcpy(path, s_active_path, sizeof(path));
    } else {
        max_idx = find_max_imu_index();
        if (max_idx < 0) {
            tf_puts("#TF_READ_NO_FILE\r\n");
            s_busy_uart = false;
            return;
        }
        format_imu_path(max_idx, path);
    }

    res = f_open(&rfp, path, FA_READ);
    if (res != FR_OK) {
        tf_puts("#TF_READ_ERR="); tf_put_i32((int32_t)res); tf_puts("\r\n");
        s_busy_uart = false;
        return;
    }

    tf_puts("#TF_READ_START "); tf_puts(path);
    tf_puts(" size="); tf_put_u32((uint32_t)f_size(&rfp));
    tf_puts("\r\n");

    for (;;) {
        res = f_read(&rfp, buf, 128U, &br);
        if (res != FR_OK || br == 0U) break;
        buf[br] = '\0';
        tf_puts(buf);
        /* Pace at <= ~5.8 KB/s so USART1 TX ring @ 115200 baud never drops bytes */
        SdSpiPortDelayMs(22UL);
    }
    (void)f_close(&rfp);
    tf_puts("\r\n#TF_READ_END\r\n");

    /* Reopen active log in append mode so data capture resumes immediately */
    if (s_active_path[0] != '\0' && f_open(&s_fp, path, FA_OPEN_APPEND | FA_WRITE) == FR_OK) {
        s_file_open = true;
        s_last_sync_ms = now_ms;
    }
    s_busy_uart = false;
}

void mc02_tf_init(ns_tf_uart_puts_fn puts_fn) {
    s_puts = puts_fn;
    s_mounted = false;
    s_file_open = false;
    s_busy_uart = false;
    s_active_path[0] = '\0';
    s_last_mount_try_ms = 0UL;
    s_last_sync_ms = 0UL;
    s_bytes_written = 0UL;
    s_samples_written = 0UL;
    s_unsynced_bytes = 0UL;
    s_card_mb = 0UL;
    s_last_err = 0;
    s_prev_mode = 0U;
}

bool mc02_tf_is_busy_uart(void) {
    return s_busy_uart;
}

bool mc02_tf_is_mounted(void) {
    return s_mounted;
}

int32_t mc02_tf_last_err(void) {
    return s_last_err;
}

void mc02_tf_service(uint32_t now_ms, uint8_t ctrl_mode, ns_tf_ring_t *ring, uint8_t cmd) {
    if (!s_mounted) {
        if ((now_ms - s_last_mount_try_ms) >= 2000UL || s_last_mount_try_ms == 0UL) {
            tf_try_mount(now_ms);
        }
    }

    if (cmd == 's' || cmd == 'S') {
        tf_print_status(ring);
    } else if (cmd == 'l' || cmd == 'L') {
        tf_cmd_list_dir();
    } else if (cmd == 'r' || cmd == 'R') {
        tf_cmd_read_latest(now_ms);
    } else if (cmd == 'w' || cmd == 'W') {
        if (s_mounted) {
            if (!tf_open_next_log(now_ms)) tf_close_and_unmount(s_last_err, now_ms);
        } else {
            tf_try_mount(now_ms);
        }
    }

    if (s_mounted && !s_file_open) {
        if (!tf_open_resume_or_next_log(now_ms)) tf_close_and_unmount(s_last_err, now_ms);
    }

    if (s_mounted && s_file_open && ring != NULL) {
        char batch[4096];
        size_t batch_len = 0U;
        uint32_t rows_in_batch = 0UL;
        bool stop_written = false;
        while (rows_in_batch < 10U && (sizeof(batch) - batch_len) >= NS_TF_CSV_CAP) {
            const ns_tf_sample_t *sample = TfPeek(ring, rows_in_batch);
            if (sample == NULL) break;
            size_t n = ns_tf_format_csv_row(sample, &batch[batch_len], sizeof(batch) - batch_len);
            if (n == 0U) {
                tf_close_and_unmount(-105, now_ms);
                return;
            }
            stop_written |= sample->stop_event != 0U;
            batch_len += n;
            ++rows_in_batch;
        }

        if (batch_len > 0U) {
            UINT bw = 0U;
            FRESULT res = f_write(&s_fp, batch, (UINT)batch_len, &bw);
            if (res != FR_OK || bw != (UINT)batch_len) {
                tf_close_and_unmount((res != FR_OK) ? (int32_t)res : -102, now_ms);
                return;
            }
            s_bytes_written += (uint32_t)bw;
            s_samples_written += rows_in_batch;
            s_unsynced_bytes += (uint32_t)bw;
        }

        /* 停机行写完立刻同步。即使前台曾被卡拖慢，也不会把退出前的行误当成停机行。 */
        bool mode_exited = ((s_prev_mode == 2U || s_prev_mode == 3U) &&
                            (ctrl_mode != 2U && ctrl_mode != 3U));
        if (s_unsynced_bytes > 0UL &&
            (stop_written || mode_exited || (uint32_t)(now_ms - s_last_sync_ms) >= 1000UL)) {
            FRESULT sres = f_sync(&s_fp);
            if (sres != FR_OK) {
                tf_close_and_unmount((int32_t)sres, now_ms);
                return;
            }
            s_unsynced_bytes = 0UL;
            s_last_sync_ms = now_ms;
        }
        TfConsume(ring, rows_in_batch);
    }

    s_prev_mode = ctrl_mode;
}
