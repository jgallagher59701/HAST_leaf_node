//
// Arduino-free logic layer extracted out of leaf_node.cc / get_battery_voltage.cc
// (TASK-001, IC-001). No dependency on the Arduino core, so it can be tested on
// the host (pio test -e native).
//
// James Gallagher <jgallagher@opendap.org>
// 10/11/26

#ifndef leaf_node_logic_h
#define leaf_node_logic_h

#include <stdint.h>
#include <time.h>

/// Parse compile-time __DATE__ ("Mmm dd yyyy") and __TIME__ ("hh:mm:ss") strings
/// into a unix epoch (seconds since 1 Jan 1970), to seed the RTC at boot before
/// the first time sync. Uses mktime(), so the result is in the process/device's
/// local time zone, not necessarily UTC - this matches the pre-extraction
/// behavior exactly (unchanged by TASK-001), not a new assumption.
/// @note input must be formatted exactly as the compiler emits __DATE__/__TIME__.
time_t get_epoch(const char *date, const char *time);

/// True every period-th message (message_count % period == 0) - decides whether
/// this cycle also sends a time request. period == 0 always returns false
/// rather than dividing by zero.
bool should_request_time(uint32_t message_count, uint32_t period);

/// Clear the per-cycle error flags (the low nibble: RFM95_SEND_ERROR,
/// RFM95_NO_REPLY, STORAGE_WRITE_ERROR, STORAGE_WAKEUP_ERROR) at the
/// start of a cycle, preserving the persistent boot-time error flags in the
/// high nibble (STORAGE_FULL, STORAGE_INIT_ERROR, RFM95_INIT_ERROR,
/// SHT_31_INIT_ERROR).
uint8_t clear_transient_status(uint8_t status);

/// Bump the two-digit numeric suffix at name[base_name_size]/[base_name_size+1]
/// (e.g. "00" -> "01", ..., "08" -> "09" -> "10", ..., "98" -> "99"). Returns
/// false, leaving name unchanged, once the suffix is already "99" (all 100
/// names exhausted); true (with name updated) otherwise. name must point at a
/// buffer at least base_name_size + 2 characters long, with two ASCII digits
/// at that offset.
bool bump_log_file_name(char *name, uint8_t base_name_size);

/// Decide whether the node's clock should be resynced to main_node_time, given
/// its current local_time (both unix epoch seconds). Always sets *out_delta to
/// main_node_time - local_time; returns true (resync) only if the magnitude of
/// that delta exceeds the 1-second threshold.
bool should_resync_time(uint32_t main_node_time, uint32_t local_time, int32_t *out_delta);

/// Convert an accumulated sum of raw ADC counts (raw_sum, over n_samples
/// readings) to centivolts (voltage * 100), for the 1M|1M battery-voltage
/// divider circuit on the 2.23V internal reference (get_battery_voltage.cc's
/// USE_AREF_2V23 path). Returns 0 if n_samples <= 0 (no valid average, avoids a
/// divide-by-zero) rather than an undefined/garbage reading.
int adc_average_to_centivolts(long raw_sum, int n_samples);

// ---------------------------------------------------------------------------
// Flash data log bookkeeping (ADR-001, FR-002, FR-015). The flash build stores
// one fixed-size binary record per reading in a single preallocated file. The
// file is divided into equal "slots": slot 0 holds a header (magic number,
// format version, slot size, node), slots 1..N-1 hold data records written in
// order. Erased flash reads 0xFF, so the first all-0xFF slot marks the end of
// the data.
// ---------------------------------------------------------------------------

/// Version of the on-flash record format, stored in the header slot. Bump it
/// whenever the record layout changes so the reader can refuse old/new files.
/// Version 2 (ADR-002): 32-byte slots, the 24-byte record then reserved bytes.
constexpr uint8_t FLASH_LOG_FORMAT_VERSION = 2;

/// Size in bytes of one slot in the data file, header slot included (ADR-002).
/// Larger than the record so it divides the flash page: no slot crosses a page.
constexpr uint32_t FLASH_LOG_SLOT_SIZE = 32;

/// Program page size of the W25Q16JV in bytes (datasheet Rev G). SerialFlash
/// writes a page-crossing range as one program per page, with an unbounded
/// wait between them (BUG-005), so no slot may cross a page.
constexpr uint32_t SPI_FLASH_PAGE_SIZE = 256;

static_assert(SPI_FLASH_PAGE_SIZE % FLASH_LOG_SLOT_SIZE == 0,
              "a flash slot must divide the page size so no slot crosses a page (ADR-002)");

/// Size in bytes of the header's magic number ("HSTF").
constexpr uint32_t FLASH_LOG_MAGIC_SIZE = 4;

/// Minimum slot size that can hold the header (magic, version, slot size, node).
constexpr uint32_t FLASH_LOG_HEADER_MIN = FLASH_LOG_MAGIC_SIZE + 3;

/// Length in bytes to request for the data file: the whole chip less the first
/// erase block, which SerialFlash uses for its directory. Both inputs in bytes;
/// returns 0 if the chip is not larger than one block.
uint32_t flash_log_file_length(uint32_t chip_capacity, uint32_t block_size);

/// Number of whole slots of slot_size bytes in a file of file_length bytes
/// (header slot included). Returns 0 if slot_size is 0.
uint32_t flash_log_slot_count(uint32_t file_length, uint32_t slot_size);

/// True if every one of the len bytes in buf is 0xFF (erased flash).
bool slot_is_erased(const uint8_t *buf, uint32_t len);

/// Binary search for the first erased slot in [first, count), assuming slots
/// are written strictly in order (all used slots precede all erased ones).
/// is_erased(slot, ctx) reports whether one slot is erased. Returns count if
/// no slot in the range is erased (file full). A partly written (torn) slot is
/// not erased, so it is treated as used and never overwritten.
uint32_t find_first_erased_slot(uint32_t first, uint32_t count, bool (*is_erased)(uint32_t slot, void *ctx),
                                void *ctx);

/// True if a record of record_size bytes written at byte offset fits within a
/// file of file_size bytes (FR-015's "is there room for one more").
bool record_fits(uint32_t offset, uint32_t record_size, uint32_t file_size);

/// Fill buf (slot_size bytes, slot_size >= FLASH_LOG_HEADER_MIN and <= 255)
/// with the header: "HSTF", FLASH_LOG_FORMAT_VERSION, slot_size, node, then
/// zeros. Returns false, leaving buf untouched, if slot_size is out of range.
bool build_flash_log_header(uint8_t *buf, uint32_t slot_size, uint8_t node);

/// True if buf (slot_size bytes) is a header this firmware wrote: matching
/// magic, format version and slot size.
bool check_flash_log_header(const uint8_t *buf, uint32_t slot_size);

/// Fill slot (slot_size bytes) with the record_size-byte record, then zero
/// the reserved bytes after it (ADR-002). Returns false, leaving slot
/// untouched, if the record doesn't fit.
bool build_flash_slot(uint8_t *slot, uint32_t slot_size, const void *record, uint32_t record_size);

/// True if address (bytes from the start of the chip) is on a page boundary.
bool flash_page_aligned(uint32_t address);

/// True if the first 3 bytes of a JEDEC ID read (manufacturer, type, capacity)
/// came from a chip that answered: not all 0xFF (silent chip, MISO pulled up)
/// and not all 0x00 (bus held low). BUG-005.
bool flash_id_valid(const uint8_t *id);

/// True once at least timeout_ms has elapsed between start_ms and now_ms
/// (millis() values); correct across the 32-bit millis() wrap-around.
bool deadline_passed(uint32_t start_ms, uint32_t now_ms, uint32_t timeout_ms);

// ---------------------------------------------------------------------------
// Reader protocol (FR-013, FR-014, UC-002). Line-oriented ASCII commands from
// the desktop reader over USB serial, '\n' terminated ('\r' ignored):
//   "HAST-READER 1" -> node replies "HAST-NODE 1 <node> <slot_size>
//                      <slot_count> <records>\n" and enters transfer mode
//   "DUMP"          -> node replies "DATA <nbytes>\n", then nbytes of raw
//                      file bytes (header slot + used record slots), then
//                      "END <crc32 as 8 hex digits>\n"
// Anything else gets "ERR unknown command\n". Bytes that aren't part of a
// complete line (e.g. SERIAL_DIAG output on the reader's side) are ignored.
// ---------------------------------------------------------------------------

/// Reader protocol version, sent in both handshake lines.
constexpr uint8_t READER_PROTOCOL_VERSION = 1;

/// Longest command line accepted, including the terminating NUL.
constexpr uint32_t READER_LINE_MAX = 32;

/// Fixed-size accumulator for one incoming command line (no allocation, IC-001).
struct reader_line_t {
    char buf[READER_LINE_MAX];
    uint8_t len;
    bool overflow;
};

/// Empty the accumulator.
void reader_line_reset(reader_line_t *line);

/// Add one received character. Returns true when c completes a line; the
/// NUL-terminated line is then in line->buf and the caller must call
/// reader_line_reset() after handling it. Over-long lines are discarded whole.
bool reader_line_add(reader_line_t *line, char c);

/// Commands the node understands in transfer mode.
enum ReaderCommand : uint8_t { reader_cmd_unknown = 0, reader_cmd_hello, reader_cmd_dump };

/// Classify one complete command line.
ReaderCommand parse_reader_command(const char *line);

/// Write the handshake reply line (with trailing '\n') into buf. Returns the
/// snprintf result (characters that would have been written).
int format_reader_hello_reply(char *buf, uint32_t size, uint8_t node, uint32_t slot_size, uint32_t slot_count,
                              uint32_t records);

/// Standard (zlib/PNG) CRC-32. Start with crc = 0 and feed data in any number
/// of chunks; matches Python's zlib.crc32(data).
uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t len);

#endif
