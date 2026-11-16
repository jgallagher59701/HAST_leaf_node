//
// Native tests for the flash data log bookkeeping and the reader protocol
// (ADR-001, FR-002, FR-013, FR-014, FR-015; plans/flash-storage-plan.md
// phases 4, 5 and 7).
// Run with: pio test -e native
//

#include <string.h>

#include <unity.h>

#include "leaf_node_logic.h"

void setUp() {}
void tearDown() {}

// ---------------------------------------------------------------------------
// A fake "file" for find_first_erased_slot(): an array of slots, each either
// erased (all 0xFF) or written.
// ---------------------------------------------------------------------------

static const uint32_t SLOT = FLASH_LOG_SLOT_SIZE; // 32-byte slots (ADR-002)
static const uint32_t RECORD = 24;              // sizeof(data_message_t) on the SAMD21 target
static const uint32_t MAX_SLOTS = 64;
static uint8_t fake_file[MAX_SLOTS * SLOT];
static uint32_t reads = 0;

static void fake_erase_all() {
    memset(fake_file, 0xFF, sizeof(fake_file));
}

static void fake_write_slots(uint32_t from, uint32_t to) {
    for (uint32_t s = from; s < to; ++s) {
        memset(&fake_file[s * SLOT], 0, SLOT);
        fake_file[s * SLOT] = 10; // data_message type tag
    }
}

static bool fake_is_erased(uint32_t slot, void *ctx) {
    (void)ctx;
    ++reads;
    return slot_is_erased(&fake_file[slot * SLOT], SLOT);
}

// --- flash_log_file_length / flash_log_slot_count ---

void test_file_length_is_chip_minus_directory_block() {
    // W25Q16JV: 2 MiB, SerialFlash uses 64 KiB blocks.
    TEST_ASSERT_EQUAL_UINT32(2031616u, flash_log_file_length(2097152u, 65536u));
}

void test_file_length_zero_when_chip_too_small() {
    TEST_ASSERT_EQUAL_UINT32(0u, flash_log_file_length(65536u, 65536u));
    TEST_ASSERT_EQUAL_UINT32(0u, flash_log_file_length(1000u, 65536u));
}

void test_slot_count_32_byte_slots_on_w25q16jv() {
    // ADR-002: 63,488 slots, i.e. 63,487 records after the header slot.
    TEST_ASSERT_EQUAL_UINT32(63488u, flash_log_slot_count(2031616u, FLASH_LOG_SLOT_SIZE));
}

void test_slot_count_rounds_down() {
    TEST_ASSERT_EQUAL_UINT32(84650u, flash_log_slot_count(2031616u, 24u));
    TEST_ASSERT_EQUAL_UINT32(1u, flash_log_slot_count(47u, 24u));
    TEST_ASSERT_EQUAL_UINT32(0u, flash_log_slot_count(23u, 24u));
}

void test_slot_count_zero_slot_size() {
    TEST_ASSERT_EQUAL_UINT32(0u, flash_log_slot_count(1000u, 0u));
}

// --- slot_is_erased ---

void test_slot_is_erased() {
    uint8_t buf[SLOT];
    memset(buf, 0xFF, SLOT);
    TEST_ASSERT_TRUE(slot_is_erased(buf, SLOT));
    buf[SLOT - 1] = 0xFE; // a single programmed bit anywhere makes it used
    TEST_ASSERT_FALSE(slot_is_erased(buf, SLOT));
}

// --- find_first_erased_slot (end-of-data recovery, phase 4 step 3) ---

void test_find_first_erased_empty_file() {
    fake_erase_all();
    TEST_ASSERT_EQUAL_UINT32(1u, find_first_erased_slot(1, MAX_SLOTS, fake_is_erased, nullptr));
}

void test_find_first_erased_single_record() {
    fake_erase_all();
    fake_write_slots(0, 2); // header + one record
    TEST_ASSERT_EQUAL_UINT32(2u, find_first_erased_slot(1, MAX_SLOTS, fake_is_erased, nullptr));
}

void test_find_first_erased_every_fill_level() {
    for (uint32_t used = 1; used <= MAX_SLOTS; ++used) {
        fake_erase_all();
        fake_write_slots(0, used);
        TEST_ASSERT_EQUAL_UINT32(used, find_first_erased_slot(1, MAX_SLOTS, fake_is_erased, nullptr));
    }
}

void test_find_first_erased_full_file_returns_count() {
    fake_erase_all();
    fake_write_slots(0, MAX_SLOTS);
    TEST_ASSERT_EQUAL_UINT32(MAX_SLOTS, find_first_erased_slot(1, MAX_SLOTS, fake_is_erased, nullptr));
}

void test_find_first_erased_torn_last_record_is_kept() {
    // Power lost mid-write: slot 5 has only its first 3 bytes programmed. It
    // must count as used, so the next record goes to slot 6, not over it.
    fake_erase_all();
    fake_write_slots(0, 5);
    memset(&fake_file[5 * SLOT], 0x00, 3);
    TEST_ASSERT_EQUAL_UINT32(6u, find_first_erased_slot(1, MAX_SLOTS, fake_is_erased, nullptr));
}

void test_find_first_erased_is_logarithmic() {
    // ~84,650 slots on the real chip must take ~17 reads, not a linear scan.
    fake_erase_all();
    fake_write_slots(0, 40);
    reads = 0;
    find_first_erased_slot(1, MAX_SLOTS, fake_is_erased, nullptr);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(7u, reads); // ceil(log2(63)) + 1
}

// --- record_fits (FR-015) ---

void test_record_fits_boundaries() {
    TEST_ASSERT_TRUE(record_fits(0, 24, 48));
    TEST_ASSERT_TRUE(record_fits(24, 24, 48));  // last slot exactly fills the file
    TEST_ASSERT_FALSE(record_fits(48, 24, 48)); // file full
    TEST_ASSERT_FALSE(record_fits(30, 24, 48)); // partial slot doesn't fit
}

void test_record_fits_no_overflow() {
    TEST_ASSERT_FALSE(record_fits(0xFFFFFFF0u, 24, 0xFFFFFFFFu));
    TEST_ASSERT_FALSE(record_fits(100, 24, 50)); // offset past end
}

// --- header ---

void test_header_round_trip() {
    uint8_t buf[SLOT];
    TEST_ASSERT_TRUE(build_flash_log_header(buf, SLOT, 11));
    TEST_ASSERT_EQUAL_MEMORY("HSTF", buf, 4);
    TEST_ASSERT_EQUAL_UINT8(FLASH_LOG_FORMAT_VERSION, buf[4]);
    TEST_ASSERT_EQUAL_UINT8(SLOT, buf[5]);
    TEST_ASSERT_EQUAL_UINT8(11, buf[6]);
    TEST_ASSERT_EQUAL_UINT8(0, buf[SLOT - 1]);
    TEST_ASSERT_TRUE(check_flash_log_header(buf, SLOT));
    TEST_ASSERT_FALSE(slot_is_erased(buf, SLOT));
}

void test_header_rejects_wrong_magic_version_or_size() {
    uint8_t buf[SLOT];
    build_flash_log_header(buf, SLOT, 3);
    buf[0] = 'X';
    TEST_ASSERT_FALSE(check_flash_log_header(buf, SLOT));

    build_flash_log_header(buf, SLOT, 3);
    buf[4] = FLASH_LOG_FORMAT_VERSION + 1;
    TEST_ASSERT_FALSE(check_flash_log_header(buf, SLOT));

    build_flash_log_header(buf, SLOT, 3);
    TEST_ASSERT_FALSE(check_flash_log_header(buf, 24)); // version-1 slot size

    memset(buf, 0xFF, SLOT); // erased header slot
    TEST_ASSERT_FALSE(check_flash_log_header(buf, SLOT));
}

void test_header_rejects_bad_slot_size() {
    uint8_t buf[300];
    TEST_ASSERT_FALSE(build_flash_log_header(buf, FLASH_LOG_HEADER_MIN - 1, 1));
    TEST_ASSERT_FALSE(build_flash_log_header(buf, 256, 1));
}

// --- reader line accumulator / command parsing (FR-014) ---

static bool feed(reader_line_t *line, const char *s) {
    bool complete = false;
    for (; *s; ++s)
        complete = reader_line_add(line, *s);
    return complete;
}

void test_reader_line_complete_and_crlf() {
    reader_line_t line;
    reader_line_reset(&line);
    TEST_ASSERT_TRUE(feed(&line, "HAST-READER 1\r\n"));
    TEST_ASSERT_EQUAL_STRING("HAST-READER 1", line.buf);
}

void test_reader_line_partial_input() {
    reader_line_t line;
    reader_line_reset(&line);
    TEST_ASSERT_FALSE(feed(&line, "HAST-REA"));
    TEST_ASSERT_TRUE(feed(&line, "DER 1\n"));
    TEST_ASSERT_EQUAL_INT(reader_cmd_hello, parse_reader_command(line.buf));
}

void test_reader_line_overlong_line_dropped() {
    reader_line_t line;
    reader_line_reset(&line);
    // 40 chars of garbage (e.g. diagnostics), then a valid command.
    TEST_ASSERT_FALSE(feed(&line, "0123456789012345678901234567890123456789\n"));
    TEST_ASSERT_TRUE(feed(&line, "DUMP\n"));
    TEST_ASSERT_EQUAL_STRING("DUMP", line.buf);
}

void test_parse_reader_commands() {
    TEST_ASSERT_EQUAL_INT(reader_cmd_hello, parse_reader_command("HAST-READER 1"));
    TEST_ASSERT_EQUAL_INT(reader_cmd_dump, parse_reader_command("DUMP"));
    TEST_ASSERT_EQUAL_INT(reader_cmd_unknown, parse_reader_command("HAST-READER 2")); // other protocol version
    TEST_ASSERT_EQUAL_INT(reader_cmd_unknown, parse_reader_command(""));
    TEST_ASSERT_EQUAL_INT(reader_cmd_unknown, parse_reader_command("dump"));
}

void test_format_hello_reply() {
    char buf[64];
    format_reader_hello_reply(buf, sizeof(buf), 11, 24, 84650, 1234);
    TEST_ASSERT_EQUAL_STRING("HAST-NODE 1 11 24 84650 1234\n", buf);
}

// --- crc32 ---

void test_crc32_standard_check_value() {
    const char *s = "123456789";
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, crc32_update(0, (const uint8_t *)s, 9));
}

void test_crc32_chunked_matches_whole() {
    const char *s = "123456789";
    uint32_t crc = crc32_update(0, (const uint8_t *)s, 4);
    crc = crc32_update(crc, (const uint8_t *)s + 4, 5);
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, crc);
    TEST_ASSERT_EQUAL_HEX32(0u, crc32_update(0, nullptr, 0));
}

// BUG-005: a chip still in deep power-down reads all 0xFF.
void test_flash_id_valid_accepts_w25q16jv() {
    const uint8_t id[] = {0xEF, 0x40, 0x15};
    TEST_ASSERT_TRUE(flash_id_valid(id));
}

void test_flash_id_valid_rejects_silent_or_stuck_bus() {
    const uint8_t ff[] = {0xFF, 0xFF, 0xFF};
    const uint8_t zero[] = {0x00, 0x00, 0x00};
    TEST_ASSERT_FALSE(flash_id_valid(ff));
    TEST_ASSERT_FALSE(flash_id_valid(zero));
}

void test_flash_id_valid_partial_ff_is_valid() {
    const uint8_t id[] = {0xFF, 0xFF, 0x15};
    TEST_ASSERT_TRUE(flash_id_valid(id));
}

void test_deadline_passed_basic() {
    TEST_ASSERT_FALSE(deadline_passed(1000, 1000, 10));
    TEST_ASSERT_FALSE(deadline_passed(1000, 1009, 10));
    TEST_ASSERT_TRUE(deadline_passed(1000, 1010, 10));
    TEST_ASSERT_TRUE(deadline_passed(1000, 5000, 10));
}

void test_deadline_passed_across_millis_wrap() {
    TEST_ASSERT_FALSE(deadline_passed(0xFFFFFFFAu, 0x00000002u, 10)); // 8 ms elapsed
    TEST_ASSERT_TRUE(deadline_passed(0xFFFFFFFAu, 0x00000004u, 10));  // 10 ms elapsed
}

void test_deadline_passed_zero_timeout() {
    TEST_ASSERT_TRUE(deadline_passed(42, 42, 0));
}

// --- 32-byte slots (ADR-002, BUG-005) ---

void test_format_version_is_2() {
    TEST_ASSERT_EQUAL_UINT8(2, FLASH_LOG_FORMAT_VERSION);
}

void test_build_flash_slot_pads_with_zeros() {
    uint8_t record[RECORD];
    for (uint32_t i = 0; i < RECORD; ++i)
        record[i] = (uint8_t)(0xA0 + i);
    uint8_t slot[SLOT];
    memset(slot, 0xFF, sizeof(slot));
    TEST_ASSERT_TRUE(build_flash_slot(slot, SLOT, record, RECORD));
    TEST_ASSERT_EQUAL_MEMORY(record, slot, RECORD);
    for (uint32_t i = RECORD; i < SLOT; ++i)
        TEST_ASSERT_EQUAL_UINT8(0, slot[i]);
    TEST_ASSERT_FALSE(slot_is_erased(slot, SLOT));
}

void test_build_flash_slot_rejects_oversize_record() {
    uint8_t record[SLOT + 1] = {0};
    uint8_t slot[SLOT];
    memset(slot, 0xFF, sizeof(slot));
    TEST_ASSERT_FALSE(build_flash_slot(slot, SLOT, record, SLOT + 1));
    TEST_ASSERT_TRUE(slot_is_erased(slot, SLOT)); // untouched
}

void test_build_flash_slot_exact_fit() {
    uint8_t record[SLOT];
    memset(record, 0x5A, sizeof(record));
    uint8_t slot[SLOT];
    TEST_ASSERT_TRUE(build_flash_slot(slot, SLOT, record, SLOT));
    TEST_ASSERT_EQUAL_MEMORY(record, slot, SLOT);
}

void test_no_slot_crosses_a_page() {
    // Every slot of a page-aligned file lies within one 256-byte page.
    for (uint32_t s = 0; s < 1000; ++s) {
        uint32_t first = s * SLOT;
        uint32_t last = first + SLOT - 1;
        TEST_ASSERT_EQUAL_UINT32(first / SPI_FLASH_PAGE_SIZE, last / SPI_FLASH_PAGE_SIZE);
    }
}

void test_flash_page_aligned() {
    TEST_ASSERT_TRUE(flash_page_aligned(0));
    TEST_ASSERT_TRUE(flash_page_aligned(65536u)); // SerialFlash block-aligned file
    TEST_ASSERT_TRUE(flash_page_aligned(256u));
    TEST_ASSERT_FALSE(flash_page_aligned(24u));
    TEST_ASSERT_FALSE(flash_page_aligned(65536u + 32u));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_file_length_is_chip_minus_directory_block);
    RUN_TEST(test_file_length_zero_when_chip_too_small);
    RUN_TEST(test_slot_count_32_byte_slots_on_w25q16jv);
    RUN_TEST(test_slot_count_rounds_down);
    RUN_TEST(test_slot_count_zero_slot_size);
    RUN_TEST(test_slot_is_erased);
    RUN_TEST(test_find_first_erased_empty_file);
    RUN_TEST(test_find_first_erased_single_record);
    RUN_TEST(test_find_first_erased_every_fill_level);
    RUN_TEST(test_find_first_erased_full_file_returns_count);
    RUN_TEST(test_find_first_erased_torn_last_record_is_kept);
    RUN_TEST(test_find_first_erased_is_logarithmic);
    RUN_TEST(test_record_fits_boundaries);
    RUN_TEST(test_record_fits_no_overflow);
    RUN_TEST(test_header_round_trip);
    RUN_TEST(test_header_rejects_wrong_magic_version_or_size);
    RUN_TEST(test_header_rejects_bad_slot_size);
    RUN_TEST(test_reader_line_complete_and_crlf);
    RUN_TEST(test_reader_line_partial_input);
    RUN_TEST(test_reader_line_overlong_line_dropped);
    RUN_TEST(test_parse_reader_commands);
    RUN_TEST(test_format_hello_reply);
    RUN_TEST(test_crc32_standard_check_value);
    RUN_TEST(test_crc32_chunked_matches_whole);
    RUN_TEST(test_flash_id_valid_accepts_w25q16jv);
    RUN_TEST(test_flash_id_valid_rejects_silent_or_stuck_bus);
    RUN_TEST(test_flash_id_valid_partial_ff_is_valid);
    RUN_TEST(test_deadline_passed_basic);
    RUN_TEST(test_deadline_passed_across_millis_wrap);
    RUN_TEST(test_deadline_passed_zero_timeout);
    RUN_TEST(test_format_version_is_2);
    RUN_TEST(test_build_flash_slot_pads_with_zeros);
    RUN_TEST(test_build_flash_slot_rejects_oversize_record);
    RUN_TEST(test_build_flash_slot_exact_fit);
    RUN_TEST(test_no_slot_crosses_a_page);
    RUN_TEST(test_flash_page_aligned);
    return UNITY_END();
}
