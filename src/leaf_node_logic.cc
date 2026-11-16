//
// Arduino-free logic layer extracted out of leaf_node.cc / get_battery_voltage.cc
// (TASK-001, IC-001).
//
// James Gallagher <jgallagher@opendap.org>
// 10/11/26

#include "leaf_node_logic.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

time_t get_epoch(const char *date, const char *time) {
    char s_month[5];
    struct tm t = {}; // zero-initialize every field (avoids -Wmissing-field-initializers)
    static const char month_names[] = "JanFebMarAprMayJunJulAugSepOctNovDec";

    sscanf(date, "%s %d %d", s_month, &t.tm_mday, &t.tm_year);

    // pointer math
    int month = (strstr(month_names, s_month) - month_names) / 3;

    t.tm_mon = month;
    t.tm_year -= 1900;
    t.tm_isdst = -1;

    sscanf(time, "%d:%d:%d", &t.tm_hour, &t.tm_min, &t.tm_sec);

    return mktime(&t);
}

bool should_request_time(uint32_t message_count, uint32_t period) {
    return period != 0 && message_count % period == 0;
}

uint8_t clear_transient_status(uint8_t status) {
    return status & 0xF0;
}

bool should_resync_time(uint32_t main_node_time, uint32_t local_time, int32_t *out_delta) {
    int32_t delta_time = (int32_t)(main_node_time - local_time);
    if (out_delta)
        *out_delta = delta_time;

    int32_t magnitude = delta_time < 0 ? -delta_time : delta_time;
    return magnitude > 1;
}

int adc_average_to_centivolts(long raw_sum, int n_samples) {
    if (n_samples <= 0)
        return 0;

    // Matches get_battery_voltage.cc's ADC_MAX_VALUE (12-bit ADC) and
    // VOLTAGE_OFFSET (measured calibration bias) constants exactly.
    constexpr float ADC_MAX_VALUE = 4096.0f;
    constexpr float VOLTAGE_OFFSET = 0.01f;

    float avg_adc_reading = (float)raw_sum / n_samples;

    // Vref = 2.23, the voltage divider cuts the voltage in half. ADC/ADC_MAX *
    // 2.23 is the actual voltage the ADC measures. Double that to account for
    // the voltage divider. The divider keeps the voltage measured below 3.3
    // (Vbat can be 3.7V).
    float voltage = 4.46f * (avg_adc_reading / ADC_MAX_VALUE);

    return (int)roundf((voltage + VOLTAGE_OFFSET) * 100.0f); // voltage * 100
}

bool bump_log_file_name(char *name, uint8_t base_name_size) {
    if (name[base_name_size + 1] != '9') {
        name[base_name_size + 1]++;
        return true;
    } else if (name[base_name_size] != '9') {
        name[base_name_size + 1] = '0';
        name[base_name_size]++;
        return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
// Flash data log bookkeeping (ADR-001, FR-002, FR-015)
// ---------------------------------------------------------------------------

static const uint8_t FLASH_LOG_MAGIC[FLASH_LOG_MAGIC_SIZE] = {'H', 'S', 'T', 'F'};

uint32_t flash_log_file_length(uint32_t chip_capacity, uint32_t block_size) {
    if (chip_capacity <= block_size)
        return 0;
    return chip_capacity - block_size;
}

uint32_t flash_log_slot_count(uint32_t file_length, uint32_t slot_size) {
    if (slot_size == 0)
        return 0;
    return file_length / slot_size;
}

bool slot_is_erased(const uint8_t *buf, uint32_t len) {
    for (uint32_t i = 0; i < len; ++i) {
        if (buf[i] != 0xFF)
            return false;
    }
    return true;
}

uint32_t find_first_erased_slot(uint32_t first, uint32_t count, bool (*is_erased)(uint32_t slot, void *ctx),
                                void *ctx) {
    uint32_t lo = first;
    uint32_t hi = count;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2;
        if (is_erased(mid, ctx))
            hi = mid;
        else
            lo = mid + 1;
    }
    return lo;
}

bool record_fits(uint32_t offset, uint32_t record_size, uint32_t file_size) {
    // Written as a subtraction so offset + record_size can't overflow.
    return offset <= file_size && record_size <= file_size - offset;
}

bool build_flash_log_header(uint8_t *buf, uint32_t slot_size, uint8_t node) {
    if (slot_size < FLASH_LOG_HEADER_MIN || slot_size > 255)
        return false;
    memset(buf, 0, slot_size);
    memcpy(buf, FLASH_LOG_MAGIC, FLASH_LOG_MAGIC_SIZE);
    buf[FLASH_LOG_MAGIC_SIZE] = FLASH_LOG_FORMAT_VERSION;
    buf[FLASH_LOG_MAGIC_SIZE + 1] = (uint8_t)slot_size;
    buf[FLASH_LOG_MAGIC_SIZE + 2] = node;
    return true;
}

bool check_flash_log_header(const uint8_t *buf, uint32_t slot_size) {
    if (slot_size < FLASH_LOG_HEADER_MIN || slot_size > 255)
        return false;
    return memcmp(buf, FLASH_LOG_MAGIC, FLASH_LOG_MAGIC_SIZE) == 0
           && buf[FLASH_LOG_MAGIC_SIZE] == FLASH_LOG_FORMAT_VERSION
           && buf[FLASH_LOG_MAGIC_SIZE + 1] == (uint8_t)slot_size;
}

bool build_flash_slot(uint8_t *slot, uint32_t slot_size, const void *record, uint32_t record_size) {
    if (record_size > slot_size)
        return false;
    memcpy(slot, record, record_size);
    memset(slot + record_size, 0, slot_size - record_size);
    return true;
}

bool flash_page_aligned(uint32_t address) {
    return address % SPI_FLASH_PAGE_SIZE == 0;
}

bool flash_id_valid(const uint8_t *id) {
    bool all_ff = id[0] == 0xFF && id[1] == 0xFF && id[2] == 0xFF;
    bool all_00 = id[0] == 0x00 && id[1] == 0x00 && id[2] == 0x00;
    return !all_ff && !all_00;
}

bool deadline_passed(uint32_t start_ms, uint32_t now_ms, uint32_t timeout_ms) {
    return (uint32_t)(now_ms - start_ms) >= timeout_ms;
}

// ---------------------------------------------------------------------------
// Reader protocol (FR-013, FR-014)
// ---------------------------------------------------------------------------

void reader_line_reset(reader_line_t *line) {
    line->len = 0;
    line->overflow = false;
    line->buf[0] = '\0';
}

bool reader_line_add(reader_line_t *line, char c) {
    if (c == '\r')
        return false;

    if (c == '\n') {
        if (line->overflow) {
            reader_line_reset(line); // drop the whole over-long line
            return false;
        }
        line->buf[line->len] = '\0';
        return true;
    }

    if (line->len < READER_LINE_MAX - 1)
        line->buf[line->len++] = c;
    else
        line->overflow = true;

    return false;
}

ReaderCommand parse_reader_command(const char *line) {
    if (strcmp(line, "HAST-READER 1") == 0)
        return reader_cmd_hello;
    if (strcmp(line, "DUMP") == 0)
        return reader_cmd_dump;
    return reader_cmd_unknown;
}

int format_reader_hello_reply(char *buf, uint32_t size, uint8_t node, uint32_t slot_size, uint32_t slot_count,
                              uint32_t records) {
    return snprintf(buf, size, "HAST-NODE %u %u %lu %lu %lu\n", (unsigned int)READER_PROTOCOL_VERSION,
                    (unsigned int)node, (unsigned long)slot_size, (unsigned long)slot_count,
                    (unsigned long)records);
}

uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t len) {
    // Bitwise (table-free) to keep ~1 KB of table out of flash; speed is
    // irrelevant next to USB transfer time.
    crc = ~crc;
    for (uint32_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}
