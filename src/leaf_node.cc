//
// Simple lora client. Uses Simple lora server.
//
// Modified from the pro-mini version to work with the Rocket Scream
// Mini Ultra Pro, V3, which includes a LoRa module on the RS board.
//
// Based on LoRa Simple Yun Client by Edwin Chen <support@dragino.com>,
// Dragino Technology Co., Limited
//
// James Gallagher <jgallagher@opendap.org>
// 7/26/20

#include <Arduino.h>

#include <string.h>

#include <SPI.h>
#include <Wire.h>

#include <RHDatagram.h>
#include <RHReliableDatagram.h>
#include <RH_RF95.h>
#include <RTCZero.h>
#include <SerialFlash.h>

#include "Adafruit_SHT31.h" // Uses the BusIO library from Adafruit
#include "SdFat.h"

#include "blink.h"
#include "data_packet.h"
#include "get_battery_voltage.h"
#include "leaf_node_logic.h"
#include "messages.h"
#include "slot_schedule.h"

// Exclude some parts of the code for debugging. Zero excludes the code.
#ifndef SERIAL_DIAG
#define SERIAL_DIAG 0 // setup()-time diagnostics over USB serial; requires USB, setup()-only (FR-008)
#endif

#ifndef DEBUG_LOG
#define DEBUG_LOG 0 // Write loop()-time diagnostics to the SD-card debug log (FR-009)
#endif

#ifndef LORA_ERROR_REPORT
#define LORA_ERROR_REPORT 0 // Report hardware/local-storage errors to the main node over LoRa (FR-010)
#endif

// Local storage medium (ADR-001): 0 = SD card (CSV data log, debug log), 1 =
// onboard 2 MB flash (binary data log, no debug log, desktop reader).
#ifndef LOG_STORAGE_FLASH
#define LOG_STORAGE_FLASH 0
#endif

#if LOG_STORAGE_FLASH
#define SD 0
#define FLASH_LOG 1
#else
#define SD 1
#define FLASH_LOG 0
#endif

// FLASH_ERASE_BUILD=1 (flash build only, bench use): erase the whole flash
// chip in flash_log_init() on every boot, then create a new empty data file.
// Boot it once, then rebuild with 0 - left on, every boot erases all data.
// Stands in for UC-002's erase program until one exists.
#ifndef FLASH_ERASE_BUILD
#define FLASH_ERASE_BUILD 0
#endif

#if FLASH_LOG && DEBUG_LOG
#error "The flash build has no debug log (ADR-001): set DEBUG_LOG=0 when LOG_STORAGE_FLASH=1"
#endif

#include "debug.h"

#define MAIN_NODE_ADDRESS 0

// Define in the platformio file. jhrg 7/31/21
#ifndef NODE_ADDRESS
#define NODE_ADDRESS 4
#endif

// Transmit-slot layout (see slot_schedule.h). 0 = staggered, node N at minute
// N-1 (FR-011); 1 = grouped, node N at GROUPED_START_S + 5 * (N-1) s (FR-012).
#ifndef SLOT_SCHEDULE
#define SLOT_SCHEDULE 0
#endif

// Seconds past the hour where the grouped window starts; only used when
// SLOT_SCHEDULE is 1. Not yet decided (plans/node-time-slots-plan.md, open
// question 3) - 0 is a placeholder.
#ifndef GROUPED_START_S
#define GROUPED_START_S 0
#endif

// The explicit range test catches values the uint8_t parameter would wrap (e.g. 260 -> 4).
static_assert(NODE_ADDRESS >= 1 && NODE_ADDRESS <= MAX_LEAF_NODES
                  && slot_is_valid(NODE_ADDRESS, static_cast<SlotSchedule>(SLOT_SCHEDULE), GROUPED_START_S),
              "NODE_ADDRESS must be 1-15 (IC-005) and its slot must end within the hour");

#define Serial SerialUSB // Needed for RS. jhrg 7/26/20
#define SERIAL_CONNECT_TRIES 10
#define SERIAL_CONNECT_INTERVAL 1000 // ms

#ifndef STANDBY_MODE
#define STANDBY_MODE 1
#endif

#define TX_LED 1 // 1 == show the LED during operation, 0 == not
#define SHT30D 1
// SD / FLASH_LOG are set from LOG_STORAGE_FLASH above.
#define SPI_SLEEP 1
#define LORA 1

// Pin assignments

#define RFM95_INT 2 // RF95 Interrupt
#define FLASH_CS 4  // CS for 2MB onboard flash on the SPI bus
#define RFM95_CS 5  // RF95 SPI CS

// NB: The two hand-built units have SD_PWR on 11, the PCB uses pin 9
#if NODE_ADDRESS < 3
#define SD_PWR 11 // HIGH == power on SD card; hand built nodes use pin 11 for this
#else
#define SD_PWR 9 // HIGH == power on SD card; hand built nodes use pin 11 for this
#endif

#define SD_CS 10 // CS for the SD card, SPI uses dedicated lines

#define STATUS_LED 13

// These GPIO pins are used for debugging the leaf node state in case
// it crashes/freezes. Could add 17–19 if needed. jhrg 1/1/21
#define STATE_1 3
#define STATE_2 6
#define STATE_3 7
#define STATE_4 8
#define STATE_5 12

#define USE_AREF_2V23 1
#define V_BAT A1 // A5

// Constants

// Channel 0 is 902.3, others are + 200KHz for BW = 125 KHz. There are 64 channels.
// 915.0 MHz is the no-channel nominal freq
// Define in the platformio file. jhrg 7/31/21
#ifndef FREQUENCY
#define FREQUENCY 902.3
#endif

// Use these settings:
#define BANDWIDTH 125000
#define SPREADING_FACTOR 10
#define CODING_RATE 5

// RH_CAD_DEFAULT_TIMEOUT 10seconds

#ifndef STANDBY_INTERVAL_S
#define STANDBY_INTERVAL_S 300 // seconds to wait/sleep before next transmission; only used when STANDBY_MODE is 0
#endif

// Ask the time once for every N data samples. Also the phase 4/5 drift-measurement
// knob (NFR-006): a longer period gives a finer ppm estimate from the whole-second
// deltas update_time() logs (e.g. +-1 s over 24 h is only ~12 ppm of resolution), a
// shorter one shows the residual error right after a sync instead.
#ifndef TIME_REQUEST_SAMPLE_PERIOD
#define TIME_REQUEST_SAMPLE_PERIOD 24
#endif

// Phase 3 (FR-003/FR-005): nominal time needed to send a time request and get a
// prompt reply (no retry) - not the same as WAIT_AVAILABLE below, which is the
// hard ceiling used while actually waiting for the response. fits_in_slot() uses
// this to decide whether the request still fits after the data exchange, or
// should be deferred to the next cycle. Provisional until phase 4/5 measurements
// give a real number.
#ifndef TIME_REQUEST_BUDGET_MS
#define TIME_REQUEST_BUDGET_MS 1000
#endif

// Phase 3: holds off the first send after waking, so a leaf running slightly
// fast doesn't transmit before the main node is listening. Provisional 0 in v1 -
// the main node is always awake today; a real value comes from phase 5.
#ifndef SLOT_LEAD_GUARD_MS
#define SLOT_LEAD_GUARD_MS 0
#endif

// Phase 3: margin fits_in_slot() keeps before the slot ends. Provisional 0 in
// v1, like SLOT_LEAD_GUARD_MS; a real value comes from phase 5.
#ifndef SLOT_TRAILING_GUARD_MS
#define SLOT_TRAILING_GUARD_MS 0
#endif

// Normal operation: wake once per hour, at the node's slot start (computed from
// NODE_ADDRESS/SLOT_SCHEDULE/GROUPED_START_S - see slot_schedule.h), using the
// RTC's recurring MATCH_MMSS alarm (matches every hour; day/month/year are
// ignored). Because the match is on minute/second only, it is unaffected by a
// time_request/time_response clock correction applied before the node sleeps -
// unlike an absolute wake-up epoch, this alarm can never end up already in the
// past.
//
// WAKE_UP_MINUTE/WAKE_UP_SECOND (FR-004) are obsolete: the wake time is now the
// slot start, not a hand-set minute/second. Fail the build instead of silently
// ignoring an old platformio.ini that still sets them.
#ifdef WAKE_UP_MINUTE
#error "WAKE_UP_MINUTE is obsolete (FR-004) - remove it from platformio.ini; the wake time comes from the node's slot (slot_schedule.h) now."
#endif

#ifdef WAKE_UP_SECOND
#error "WAKE_UP_SECOND is obsolete (FR-004) - remove it from platformio.ini; the wake time comes from the node's slot (slot_schedule.h) now."
#endif

// For testing: sample once per minute, at SAMPLE_SECOND, using the RTC's
// recurring MATCH_SS alarm, instead of once per hour.
#ifndef SAMPLE_ONCE_PER_MINUTE
#define SAMPLE_ONCE_PER_MINUTE 0
#endif

#ifndef SAMPLE_SECOND
#define SAMPLE_SECOND 0 // second of each minute to wake up and sample, 0-59; only used when SAMPLE_ONCE_PER_MINUTE is 1
#endif

#define BOOT_SAFETY_DELAY 10000  // 10s

// Flash build: how long setup() listens on USB for the desktop reader's
// handshake (FR-014). It runs inside the existing BOOT_SAFETY_DELAY upload
// window, so it adds no awake time to a boot.
#define READER_DETECT_WINDOW BOOT_SAFETY_DELAY // ms

// Flash build: the single preallocated data file (ADR-001, FR-002).
#define FLASH_LOG_FILE_NAME "data.bin"
// W25Q16JV release-from-power-down time (tRES1) is 3 us max (datasheet Rev G,
// AC Electrical Characteristics). Use a 10x margin; the cost is negligible.
#define FLASH_WAKEUP_DELAY_US 30
// BUG-005: never wait on the flash chip without a limit. Page program (tPP)
// is 3 ms max per the datasheet, so 10 ms means the chip isn't answering.
#define FLASH_PROGRAM_TIMEOUT_MS 10
// Wake attempts per cycle before giving up on the flash for that cycle.
#define FLASH_WAKE_TRIES 3
// Transfer mode: if no USB start-of-frame is seen for this long, the cable has
// been unplugged and the node reboots into normal operation (UC-002).
#define USB_UNPLUGGED_MS 500

#define WAIT_AVAILABLE 5000   // ms to wait for reply from main node
#define SD_POWER_ON_DELAY 200 // ms

#define ADC_BITS 12
#define ADC_MAX_VALUE 4096

// Log file name.
#define FILE_BASE_NAME "Data"
// Fixed name, appended to across boots - unlike FILE_BASE_NAME's numbered
// DataNN.csv rollover scheme, there is only ever one debug log (FR-009).
#define DEBUG_LOG_FILE_NAME "Debug.log"
// To avoid a race condition when using 'standby mode' this must be >= 2.
#define SD_CARD_WAIT 2 // seconds to wait after last write before power off

// Error codes for setup(). If any of these errors during the boot of the node
// flash the status led 2, 3, ..., n times. The sequence will repeat ERROR_TIMES
// then the node boot will continue. The node status will also be set to include
// some boot error information (see the codes below).
#define SHT31_BEGIN_FAIL 2
#define STORAGE_BEGIN_FAIL 3
#define STORAGE_WRITE_HEADER_FAIL 4
#define RFM95_INIT_FAIL 5
#define RFM95_SET_FREQ_FAIL 6
#define STORAGE_LOG_FILE_NAME_FAIL 7

#define ERROR_TIMES 3

// In the RH Datagram and ReliableDatagram header, we can use the four
// LSB of the 'status' field. However, currently node status is part of
// the data packet.
#define STATUS_OK 0x00

// These errors are reset on every iteration of loop()
#define RFM95_SEND_ERROR 0x01
#define RFM95_NO_REPLY 0x02
#define STORAGE_WRITE_ERROR 0x04
#define STORAGE_WAKEUP_ERROR 0x08

// These codes are persistent (not cleared by clear_transient_status()).
// STORAGE_FULL: local storage is out of room. SD build - all 100 DataNN.csv
// names are used, so "Data99.csv" is reused. Flash build - the data file is
// full, so readings are no longer stored locally but are still sent (FR-015).
#define STORAGE_FULL 0x10
#define STORAGE_INIT_ERROR 0x20
#define RFM95_INIT_ERROR 0x40
#define SHT_31_INIT_ERROR 0x80

#if LORA
// Singleton instance of the radio driver
RH_RF95 rf95(RFM95_CS, RFM95_INT);
// Singleton instance for the reliable datagram manager
RHReliableDatagram rf95_manager(rf95, NODE_ADDRESS);
#endif

unsigned int tx_power = 23; // dBm; 5 to 23 for RF95

// Singleton for the Real Time Clock
RTCZero rtc;

// Temp/humidity sensor. Use the SHT31 code. We actually have the 30-D sensor.
Adafruit_SHT31 sht30d = Adafruit_SHT31();

// Singletons for the SD card objects
SdFat sd; // File system object.

uint8_t status = STATUS_OK;

// The on-flash record is a raw dump of data_message_t, so its size and layout
// are the file format (format version FLASH_LOG_FORMAT_VERSION) that
// tools/reader decodes. On this target MessageType is one byte, giving 24
// bytes; the 28 bytes in docs/deep-dives/flash-sample-capacity.md were
// measured with the host compiler. Each record sits in a FLASH_LOG_SLOT_SIZE
// (32-byte) slot; the bytes after it are reserved (ADR-002).
static_assert(sizeof(data_message_t) == 24,
              "data_message_t layout changed: bump FLASH_LOG_FORMAT_VERSION and update tools/reader");
static_assert(DATA_MESSAGE_SIZE <= FLASH_LOG_SLOT_SIZE, "a data record must fit in one flash slot (ADR-002)");


/// Debugging output - set the state of unused GPIOs to track progress
void init_state_pins() {
    pinMode(STATE_1, OUTPUT);
    pinMode(STATE_2, OUTPUT);
    pinMode(STATE_3, OUTPUT);
    pinMode(STATE_4, OUTPUT);
    pinMode(STATE_5, OUTPUT);
}

void clear_state_pins() {
    digitalWrite(STATE_1, LOW);
    digitalWrite(STATE_2, LOW);
    digitalWrite(STATE_3, LOW);
    digitalWrite(STATE_4, LOW);
    digitalWrite(STATE_5, LOW);
}

void set_state_pin(unsigned int pin) {
    digitalWrite(pin, HIGH);
}

/** 
 * @brief Call back for the sleep alarm
 */
void alarmMatch() {
    rtc.detachInterrupt();
}

/**
 * @brief Report a hardware/SD-card error to the main node over LoRa (FR-010)
 * @param msg The message; null terminated string
 * @param to Send to this node
 */
void report_error_to_main_node(const char *msg, uint8_t to) {
#if LORA && LORA_ERROR_REPORT
    rf95_manager.sendtoWait((uint8_t *)msg, strlen(msg) + 1, to);
#endif
}

// Set to 1 to use delay(), zero to use yield(). There are problems
// debugging the RocketScream using yield().
#define USE_DELAY 1

/**
   @brief delay that enables background tasks

   Used for debugging and to enable program upload. See setup().

   @note Cannot be used when interrupts are disabled (cf. millis())
*/
void yield(unsigned long ms_delay) {
#if USE_DELAY
    delay(ms_delay);
#else
    unsigned long start = millis();
    while ((millis() - start) < ms_delay)
        yield();
#endif
}

// get_epoch() (parses __DATE__/__TIME__ into a unix epoch) moved to
// leaf_node_logic.cc - no Arduino dependency, TASK-001.

#if SD
// SD card data/debug log. Compiled only into the SD build (ADR-001); the flash
// build's equivalents are under #if FLASH_LOG below.

/// Use get_log_filename() and get_new_log_filename()
char file_name[13] = FILE_BASE_NAME "00.csv";

/**
 * @brief get an unused filename for the new log.
 * 
 * This function returns a pointer to local static storage. 
 * 
 * @note Only call this from setup(), never from loop() and never if
 * the SD library has not been initialized correctly and never after
 * the Radiohead library (RFM95) has been initialized.
 * 
 * @return A pointer to the new file name. Global static storage.
 * @see get_log_filename()
 */
const char *
get_new_log_filename() {
    // If the SD card/library failed to init, don't run this code.

    const uint8_t BASE_NAME_SIZE = sizeof(FILE_BASE_NAME) - 1;

    // Find an unused file name.
    if (BASE_NAME_SIZE > 6) {
        blink(STATUS_LED, STORAGE_LOG_FILE_NAME_FAIL, ERROR_TIMES);
    }

    // Look for a BASE_NAME00.csv. if all are taken return BASE_NAME99.csv
    while (sd.exists(file_name)) {
        if (!bump_log_file_name(file_name, BASE_NAME_SIZE)) {
            status |= STORAGE_FULL;
            break;
        }
    }

    return file_name;
}

/**
 * @return The log file name
 */
const char *
get_log_filename() {
    return file_name;
}

/**
   @brief Write a header for the new log file.
   @param file_name open/create this file, append if it exists
   @note Never call this if the SD card initialization fails.
*/
void write_header(const char *file_name) {
#if SD
    if (status & STORAGE_INIT_ERROR) {
        return;
    }

    // disable interrupts
    noInterrupts();

    FatFile file; // Log file.
    if (file.open(file_name, O_WRONLY | O_CREAT | O_APPEND)) {
        file.write("# Start Log\n");
        // getWriteError returns true if there was an error writing OR
        // if the file has been closed (which is not an error...)
        if (file.getWriteError())
            status |= STORAGE_WRITE_ERROR;
        file.close();
    } else {
        status |= STORAGE_WRITE_ERROR;
    }

    if (status & STORAGE_WRITE_ERROR) {
        char error_info[256];
        int error = sd.sdErrorCode();
        snprintf(error_info, 256, "SD Card error: 0x%02x, node status: 0x%02x.", error, status);

        IO(Serial.println(F("Couldn't write file header")));
        IO(Serial.println(error_info));

        blink(STATUS_LED, STORAGE_WRITE_HEADER_FAIL, ERROR_TIMES);
    }

    // enable interrupts
    interrupts();
#endif
}

/**
   @brief log data
   write data to the log, append a new line
   @param file_name open for append
   @param data write this char string
*/
void log_data(const char *file_name, const char *data) {
#if SD
    if (status & STORAGE_INIT_ERROR) {
        return;
    }

    // disable interrupts
    noInterrupts();

    FatFile file; // Log file.
    if (file.open(file_name, O_WRONLY | O_CREAT | O_APPEND)) {
        file.write(data);
        file.write('\n');
        // getWriteError returns true if there was an error writing OR
        // if the file has been closed (which is not an error...)
        if (file.getWriteError())
            status |= STORAGE_WRITE_ERROR;
        file.close();
    } else {
        status |= STORAGE_WRITE_ERROR;
    }

    if (status & STORAGE_WRITE_ERROR) {
        char error_info[256];
        int error = sd.sdErrorCode();
        snprintf(error_info, 256, "SD Card error: 0x%02x, node status: 0x%02x.", error, status);

        interrupts(); // enable interrupts for the rfm95

        report_error_to_main_node(error_info, MAIN_NODE_ADDRESS);
    }

    // enable interrupts
    interrupts();
#endif
}

/**
 * @brief Append a timestamped line to the SD-card debug log (FR-009)
 *
 * For information useful to understand program flow/timing while testing -
 * not needed during normal operation - without the execution-halting cost of
 * a debug probe. Reuses log_data()'s file I/O and error handling (including
 * reporting a write failure to the main node via report_error_to_main_node()),
 * against the single append-only DEBUG_LOG_FILE_NAME file rather than the
 * numbered data-sample log.
 * @param msg Null-terminated diagnostic message; a date/time stamp is prepended
 */
void debug_log(const char *msg) {
    char line[320];
    snprintf(line, sizeof(line), "%d/%d/%dT%d:%d:%d %s", rtc.getMonth(), rtc.getDay(), rtc.getYear(),
             rtc.getHours(), rtc.getMinutes(), rtc.getSeconds(), msg);

    log_data(DEBUG_LOG_FILE_NAME, line);
}
#endif // SD

#if FLASH_LOG
// ---------------------------------------------------------------------------
// Flash data log - hardware adapter (ADR-001, FR-002, FR-015). The bookkeeping
// (slot math, end-of-data search, header) is in leaf_node_logic.cc.
// ---------------------------------------------------------------------------

SerialFlashFile flash_file;
uint32_t flash_slot_count = 0; // slots in the data file, header slot included
uint32_t flash_next_slot = 0;  // next slot to write; 1 + number of records stored
// False when the chip didn't start, didn't answer after a wake, or didn't
// finish a write in time (BUG-005). Skips flash access until the next
// successful wake, so a silent chip costs records, never a hung node.
bool flash_available = true;

/**
 * @brief Wake the flash chip from deep power-down
 * @note Call after SerialFlash.begin() has configured the CS pin, with SPI running.
 */
void flash_wakeup() {
    SerialFlash.wakeup();
    // SerialFlash's wakeup()/sleep() begin an SPI transaction but never end it.
    // Close it so any interrupt masking that beginTransaction() applied for
    // the RFM95 (RadioHead registers usingInterrupt) is lifted again.
    SPI.endTransaction();
    delayMicroseconds(FLASH_WAKEUP_DELAY_US);
}

/**
 * @brief Poll the chip until it isn't busy, for at most timeout_ms
 *
 * SerialFlash.wait() has no time limit, and a chip in deep power-down never
 * answers: MISO's pull-up reads as status 0xFF, i.e. busy forever (BUG-005).
 * ready() does one status read per call and clears the library's busy flag
 * once the chip reports idle; it returns true at once if that flag is clear.
 * @return true if the chip is idle (or nothing was pending)
 */
static bool flash_wait_ready(uint32_t timeout_ms) {
    uint32_t start = millis();
    while (!SerialFlash.ready()) {
        if (deadline_passed(start, millis(), timeout_ms))
            return false;
    }
    return true;
}

/**
 * @brief Wake the flash chip and check that it answers, retrying (BUG-005)
 *
 * Only calls SerialFlash functions that can't wait forever: readID() is used
 * only after flash_wait_ready() has cleared any pending busy flag.
 * @return true if the chip returned a valid JEDEC ID
 */
static bool flash_wake_verified() {
    for (int attempt = 0; attempt < FLASH_WAKE_TRIES; ++attempt) {
        flash_wakeup();
        if (!flash_wait_ready(FLASH_PROGRAM_TIMEOUT_MS))
            continue;
        uint8_t id[5];
        SerialFlash.readID(id);
        if (flash_id_valid(id))
            return true;
    }
    return false;
}

/**
 * @brief Finish any pending flash program, then put the chip in deep power-down
 *
 * Skipped when the flash isn't available: SerialFlash.sleep() calls the
 * unbounded wait() whenever its busy flag is set (BUG-005).
 */
void flash_sleep() {
    if (!flash_available)
        return;
    if (!flash_wait_ready(FLASH_PROGRAM_TIMEOUT_MS)) {
        flash_available = false;
        return;
    }
    SerialFlash.sleep();
    SPI.endTransaction(); // see flash_wakeup()
}

/// find_first_erased_slot() callback: read one slot of the data file.
static bool flash_slot_erased(uint32_t slot, void *ctx) {
    (void)ctx;
    uint8_t buf[FLASH_LOG_SLOT_SIZE];
    flash_file.seek(slot * FLASH_LOG_SLOT_SIZE);
    flash_file.read(buf, sizeof(buf));
    return slot_is_erased(buf, sizeof(buf));
}

/// Record a flash init failure: blink code, persistent status bit.
static void flash_init_failed(const char *why, int blink_code) {
    IO(Serial.println(why));
    (void)why;
    blink(STATUS_LED, blink_code, ERROR_TIMES);
    digitalWrite(STATUS_LED, HIGH);
    status |= STORAGE_INIT_ERROR;
    flash_available = false; // never touch the chip again this boot (BUG-005)
}

/**
 * @brief Open the flash data file (creating it on first boot) and find the end of the data
 *
 * Sets STORAGE_INIT_ERROR on failure, and STORAGE_FULL if the file is already
 * full (FR-015). Call from setup(), before the RFM95 is initialized.
 */
void flash_log_init() {
    // A reset doesn't power-cycle the flash chip, so it can still be in deep
    // power-down from the previous run. begin() configures the CS pin (its ID
    // read may fail while the chip sleeps); wake the chip, then begin() again.
    SerialFlash.begin(FLASH_CS);
    flash_wakeup();
    if (!SerialFlash.begin(FLASH_CS)) {
        flash_init_failed("Couldn't init the flash chip", STORAGE_BEGIN_FAIL);
        return;
    }

#if FLASH_ERASE_BUILD
    // Bench-only erase (see FLASH_ERASE_BUILD above). The wait has no time
    // limit; chip erase takes 5 s typical, 25 s max (tCE, datasheet Rev G).
    SerialFlash.eraseAll();
    while (!SerialFlash.ready()) {
    }
#endif

    if (!SerialFlash.exists(FLASH_LOG_FILE_NAME)) {
        uint8_t id[5];
        SerialFlash.readID(id);
        uint32_t length = flash_log_file_length(SerialFlash.capacity(id), SerialFlash.blockSize());
        // Erasable (block-aligned) so a future erase program can clear just
        // this file (UC-002).
        if (length == 0 || !SerialFlash.createErasable(FLASH_LOG_FILE_NAME, length)) {
            flash_init_failed("Couldn't create the flash data file", STORAGE_BEGIN_FAIL);
            return;
        }
    }

    flash_file = SerialFlash.open(FLASH_LOG_FILE_NAME);
    if (!flash_file) {
        flash_init_failed("Couldn't open the flash data file", STORAGE_BEGIN_FAIL);
        return;
    }
    // A slot can't cross a page only if the file starts on a page boundary
    // (ADR-002). createErasable() block-aligns it; check rather than assume,
    // since a page-crossing write can hang the node (BUG-005).
    if (!flash_page_aligned(flash_file.getFlashAddress())) {
        flash_init_failed("Flash data file isn't page-aligned", STORAGE_BEGIN_FAIL);
        return;
    }
    flash_slot_count = flash_log_slot_count(flash_file.size(), FLASH_LOG_SLOT_SIZE);

    // Slot 0 is the header. It's still erased if this is the first boot, or if
    // power was lost between creating the file and writing the header.
    uint8_t header[FLASH_LOG_SLOT_SIZE];
    flash_file.seek(0);
    flash_file.read(header, sizeof(header));
    if (slot_is_erased(header, sizeof(header))) {
        build_flash_log_header(header, sizeof(header), NODE_ADDRESS);
        flash_file.seek(0);
        flash_file.write(header, sizeof(header));
    } else if (!check_flash_log_header(header, sizeof(header))) {
        // Written by firmware with a different record format; don't append to it.
        flash_init_failed("Flash data file has a different format", STORAGE_WRITE_HEADER_FAIL);
        return;
    }

    flash_next_slot = find_first_erased_slot(1, flash_slot_count, flash_slot_erased, nullptr);
    if (!record_fits(flash_next_slot * FLASH_LOG_SLOT_SIZE, FLASH_LOG_SLOT_SIZE, flash_slot_count * FLASH_LOG_SLOT_SIZE))
        status |= STORAGE_FULL; // FR-015, survives resets because the file stays full
}

/**
 * @brief Append one reading to the flash data file (FR-002)
 *
 * When the file is full, sets STORAGE_FULL and returns without writing; the
 * caller keeps sending readings over LoRa (FR-015). A write that doesn't read
 * back correctly sets STORAGE_WRITE_ERROR and is reported to the main node
 * (FR-010).
 * @param data The reading, stored as a raw data_message_t dump in a 32-byte slot
 *             whose bytes after the record are reserved and zero (ADR-002)
 */
void flash_log_record(const data_message_t *data) {
    if (status & STORAGE_INIT_ERROR)
        return;

    // The wake in sleep_node() failed (status has STORAGE_WAKEUP_ERROR). Report
    // it here, inside this node's transmit slot (FR-010, BUG-005).
    if (!flash_available) {
        char error_info[64];
        snprintf(error_info, sizeof(error_info), "Flash not answering, record not stored, node status: 0x%02x.",
                 status);
        report_error_to_main_node(error_info, MAIN_NODE_ADDRESS);
        return;
    }

    uint32_t offset = flash_next_slot * FLASH_LOG_SLOT_SIZE;
    if (!record_fits(offset, FLASH_LOG_SLOT_SIZE, flash_slot_count * FLASH_LOG_SLOT_SIZE)) {
        status |= STORAGE_FULL;
        return;
    }

    // The whole slot goes in one write; it never crosses a page, so SerialFlash
    // sends it as a single program with no unbounded wait inside (ADR-002).
    uint8_t slot[FLASH_LOG_SLOT_SIZE];
    build_flash_slot(slot, sizeof(slot), data, DATA_MESSAGE_SIZE);
 
    flash_file.seek(offset);
    flash_file.write(slot, sizeof(slot));

    // Always move on: even a failed program leaves the slot non-erased, and
    // flash can't be reprogrammed without an erase.
    ++flash_next_slot;

    // Wait (bounded) for the program to finish before the read-back: read()
    // would otherwise call SerialFlash's unbounded wait() (BUG-005).
    if (!flash_wait_ready(FLASH_PROGRAM_TIMEOUT_MS)) {
        flash_available = false;
        status |= STORAGE_WRITE_ERROR;
        char error_info[64];
        snprintf(error_info, sizeof(error_info), "Flash write timed out, slot %lu, node status: 0x%02x.",
                 (unsigned long)(flash_next_slot - 1), status);
        report_error_to_main_node(error_info, MAIN_NODE_ADDRESS);
        return;
    }

    // SerialFlashFile::write() can't report a failed program, so read it back.
    uint8_t check[FLASH_LOG_SLOT_SIZE];
    flash_file.seek(offset);
    flash_file.read(check, sizeof(check));
    if (memcmp(check, slot, sizeof(slot)) != 0) {
        status |= STORAGE_WRITE_ERROR;
        char error_info[64];
        snprintf(error_info, sizeof(error_info), "Flash write error, slot %lu, node status: 0x%02x.",
                 (unsigned long)(flash_next_slot - 1), status);
        report_error_to_main_node(error_info, MAIN_NODE_ADDRESS);
    }
}

// ---------------------------------------------------------------------------
// Reader detection and data-transfer mode (FR-013, FR-014, UC-002). The
// command parsing and CRC are in leaf_node_logic.cc.
// ---------------------------------------------------------------------------

/**
 * @brief True while a USB host is sending start-of-frame packets (one per ms)
 *
 * A physical unplug doesn't clear the CDC DTR state, so this is the reliable
 * "cable still connected" test. Takes ~2 ms.
 */
bool usb_host_present() {
    uint16_t frame = USB->DEVICE.FNUM.bit.FNUM;
    delay(2);
    return frame != USB->DEVICE.FNUM.bit.FNUM;
}

/// Send the handshake reply: protocol version, node, slot size/count, records stored.
void reader_send_hello() {
    char reply[64];
    uint32_t records = flash_next_slot > 0 ? flash_next_slot - 1 : 0;
    format_reader_hello_reply(reply, sizeof(reply), NODE_ADDRESS, FLASH_LOG_SLOT_SIZE, flash_slot_count, records);
    Serial.print(reply);
}

/// Send the header slot and every stored record, framed by DATA/END lines with a CRC-32.
void reader_send_dump() {
    if (status & STORAGE_INIT_ERROR) {
        Serial.print("ERR flash not available\n");
        return;
    }

    uint32_t nbytes = flash_next_slot * FLASH_LOG_SLOT_SIZE;
    char line[32];
    snprintf(line, sizeof(line), "DATA %lu\n", (unsigned long)nbytes);
    Serial.print(line);

    uint8_t buf[8 * FLASH_LOG_SLOT_SIZE];
    uint32_t crc = 0;
    for (uint32_t offset = 0; offset < nbytes;) {
        uint32_t n = nbytes - offset < sizeof(buf) ? nbytes - offset : sizeof(buf);
        flash_file.seek(offset);
        flash_file.read(buf, n);
        crc = crc32_update(crc, buf, n);
        Serial.write(buf, n);
        offset += n;
    }

    snprintf(line, sizeof(line), "END %08lx\n", (unsigned long)crc);
    Serial.print(line);
}

/**
 * @brief Listen on USB serial for the reader's handshake line (FR-014)
 * @param window_ms How long to listen
 * @return true if "HAST-READER 1" arrived in time
 */
bool reader_detected(unsigned long window_ms) {
    reader_line_t line;
    reader_line_reset(&line);
    unsigned long start = millis();
    while (millis() - start < window_ms) {
        while (Serial.available() > 0) {
            if (reader_line_add(&line, (char)Serial.read())) {
                if (parse_reader_command(line.buf) == reader_cmd_hello)
                    return true;
                reader_line_reset(&line);
            }
        }
        yield(10);
    }
    return false;
}

/**
 * @brief Data-transfer mode: answer reader commands until the cable is unplugged
 *
 * Never returns. USB stays attached and the MCU never enters standby, so a
 * firmware upload (1200-baud reset) still works here. Closing the port leaves
 * the node in transfer mode for another download; unplugging reboots it into
 * normal operation (UC-002).
 */
[[noreturn]] void serve_reader() {
    reader_send_hello();

    reader_line_t line;
    reader_line_reset(&line);
    unsigned long last_frame_seen = millis();
    for (;;) {
        if (usb_host_present())
            last_frame_seen = millis();
        else if (millis() - last_frame_seen > USB_UNPLUGGED_MS)
            NVIC_SystemReset();

        while (Serial.available() > 0) {
            if (reader_line_add(&line, (char)Serial.read())) {
                switch (parse_reader_command(line.buf)) {
                    case reader_cmd_hello:
                        reader_send_hello();
                        break;
                    case reader_cmd_dump:
                        reader_send_dump();
                        break;
                    default:
                        Serial.print("ERR unknown command\n");
                        break;
                }
                reader_line_reset(&line);
            }
        }
    }
}
#endif // FLASH_LOG

#if SD
/**
 * @brief Shutdown the SD card by cutting power
 * 
 * Wait for SD_CARD_WAIT seconds before cutting the power.
 */
void shutdown_sd_card() {
    // FIXME only do this if the card started. jhrg 9/26/21
#if STANDBY_MODE
    // Wait SD_CARD_WAIT seconds for the SD card to settle.
    rtc.setAlarmEpoch(rtc.getEpoch() + SD_CARD_WAIT);
    rtc.enableAlarm(rtc.MATCH_YYMMDDHHMMSS);
    rtc.attachInterrupt(alarmMatch);
    yield(10);
    rtc.standbyMode();
#else
    yield(SD_CARD_WAIT * 1000);
#endif

    digitalWrite(SD_PWR, LOW); // Now, turn off the SD card
}

/**
 * @brief Power on teh SD card and initialize the driver
 */
void wake_up_sd_card() {
    // FIXME Only do this if the SD card was initialized. jhrg 9/26/21
    digitalWrite(SD_PWR, HIGH);

    // Calling this here freezes the RS. jhrg 3/24/21
    // noInterrupts();

    yield(SD_POWER_ON_DELAY);

    // FIXME If the SD card didn't init, don't try to start it here.
    // OR, maybe we should try if it was a transient problem? Probably
    // a problem at boot time is real and should not be ignored. jhrg 9/25/21
    if (!sd.begin(SD_CS)) {
        status |= STORAGE_WAKEUP_ERROR;
    }

    // See above. interrupts();
}
#endif // SD

void send_message(uint8_t *data, uint8_t to, uint32_t size) {
#if LORA
    // This may block for up to CAD_TIMEOUT seconds
    if (!rf95_manager.sendtoWait(data, size, to)) {
        status |= RFM95_SEND_ERROR;
    }

    // This is not needed if the 'TO' address above is a specific node. If
    // RH_BROADCAST_ADDRESS is used, then we should wait
    if (to == RH_BROADCAST_ADDRESS) {
        if (!rf95_manager.waitPacketSent(WAIT_AVAILABLE)) {
            status |= RFM95_SEND_ERROR;
        }
    }
#endif
}

/**
 * Read a message. Each time this is called, the static storage used to hold
 * the message is cleared. This function waits for 5s (see WAIT_AVAILABLE)
 * for a message to appear.
 *
 * If no message is received, the global 'status' is set with the code
 * RFM95_NO_REPLY.
 *
 * @return The message, held in static storage. Returns nullptr if no message
 * was received.
 */
uint8_t *receive_message() {
#if LORA
    // Used to hold any reply from the main node
    static uint8_t rf95_buf[RH_RF95_MAX_MESSAGE_LEN];
    memset(rf95_buf, 0, sizeof(rf95_buf));

    // Now wait for a reply
    uint8_t len = sizeof(rf95_buf);
    uint8_t from;

    // Should be a reply message for us now
    if (rf95_manager.waitAvailableTimeout(WAIT_AVAILABLE)) {
        if (rf95_manager.recvfromAck(rf95_buf, &len, &from)) {
            return rf95_buf;
        } else {
            IO_LOG(debug_log("Message available, but ack failure."));
            status |= RFM95_NO_REPLY;
        }
    } else {
        IO_LOG(debug_log("No message available."));
        status |= RFM95_NO_REPLY;
    }
#endif

    return nullptr;
}

#if 0
/**
 * Update the node's time using 'main_node_time' if the difference between
 * the two times is greater than one second.
 *
 * @param main_node_time The unix time from the main node
 * @return True if the time was updated, false if not.
 */
bool update_time(uint32_t main_node_time) {
    uint32_t local_time = rtc.getEpoch();
    int32_t delta_time;
    bool resync = should_resync_time(main_node_time, local_time, &delta_time);

    IO_LOG(
        char msg[128];
        snprintf(msg, sizeof(msg), "Time from main node: %lu, Time from this node: %lu, Delta: %ld",
                 (unsigned long)main_node_time, (unsigned long)local_time, (long)delta_time);
        debug_log(msg));

    if (resync) {
        rtc.setEpoch(main_node_time);
        return true;
    }

    return false;
}

/**
 * @brief RMF95 sleep mode. Any API call wakes the RMF95 up.
 */
void radio_silence() {
#if LORA
    rf95.sleep(); // Turn off the LoRa
#endif
}
#endif

/**
 * @brief Get the temperature from the SHT-30D
 * @note If the SHT30D didn't initialize correctly, this will return zero.
 * @return the temperature * 100 as a 16-bit signed int
 */
int16_t get_temperature() {
#if SHT30D
    return (int16_t)(sht30d.readTemperature() * 100);
#else
    return 0;
#endif
}

/**
 * @brief Get the humidity from the SHT-30-D
 * @return the humidity * 100 as a 16-bit unsigned int
 */
uint16_t get_humidity() {
#if SHT30D
    return (uint16_t)(sht30d.readHumidity() * 100);
#else
    return 0;
#endif
}

/**
 * Update the node's time to 'main_node_time', and record a drift measurement
 * (phase 4, NFR-006/FR-005): main time, local time, delta, seconds since the
 * last sync, and the node's current temperature (drift is strongly
 * temperature-dependent). The correction is always applied - not only when
 * |delta| > 1 as before - so every recorded delta covers exactly one sync
 * interval rather than one carried over from a skipped correction. Whether the
 * > 1 threshold comes back for production, after a sync interval and guard
 * bands are sized from this data, is a phase 5 decision.
 *
 * @param main_node_time The unix time from the main node
 */
void update_time(uint32_t main_node_time) {
    static uint32_t last_sync_main_time = 0;
    static bool have_prior_sync = false;

    uint32_t local_time = rtc.getEpoch();
    int32_t delta_time = main_node_time - local_time;
    uint32_t since_last_sync_s = have_prior_sync ? (main_node_time - last_sync_main_time) : 0;

    IO_LOG(
        char msg[128];
        snprintf(msg, sizeof(msg), "Time from main node: %lu, Time from this node: %lu, Delta: %ld",
                 (unsigned long)main_node_time, (unsigned long)local_time, (long)delta_time);
        debug_log(msg));

#if SD
    // Drift record, always written to the SD data log (not just the debug log),
    // "#"-prefixed like the phase 3 slot-use record so a reader skipping comment
    // lines sees only data rows. SD build only: the flash data file holds
    // fixed-size data records, and drift studies run on SD builds (ADR-001).
    char sync_msg[96];
    snprintf(sync_msg, sizeof(sync_msg), "# SYNC, %lu, %lu, %ld, %lu, %d", (unsigned long)main_node_time,
             (unsigned long)local_time, (long)delta_time, (unsigned long)since_last_sync_s, get_temperature());
    log_data(get_log_filename(), sync_msg);
#else
    (void)delta_time;
    (void)since_last_sync_s;
#endif

    last_sync_main_time = main_node_time;
    have_prior_sync = true;

    rtc.setEpoch(main_node_time);
}

/**
 * @brief RMF95 sleep mode. Any API call wakes the RMF95 up.
 */
void radio_silence() {
#if LORA
    rf95.sleep(); // Turn off the LoRa
#endif
}

/**
 * Enter the sleep mode. Wake up after an interrupt. This
 * handles shutting down the peripherals and puts the RS to
 * sleep with an interrupt handler set to trigger wakeup.
 *
 * The wake-up time is a recurring RTC alarm rather than an absolute
 * epoch: once per hour, at the node's slot start (slot_schedule.h), or -
 * when SAMPLE_ONCE_PER_MINUTE is set - once per minute at SAMPLE_SECOND,
 * for testing. See the definitions of those macros above.
 */

void sleep_node() {
#if TX_LED
    digitalWrite(STATUS_LED, LOW);
#endif

#if LORA
    // low-power configuration. There is no corresponding wake up
    // function since the first use of the LoRa module cancels
    // its sleep mode.
    radio_silence();
    IO_LOG(debug_log("Radio silence"));
#endif

    // Log once, before the SD card is powered off: debug_log() needs the card
    // up (and, below, SPI active) to write to it. shutdown_sd_card() cuts SD
    // power internally (after its own settle wait) and SPI.end() drops the
    // bus, so neither a "SD shutdown" nor a "SPI shutdown" message logged
    // *after* those calls could actually reach the debug log - there is no
    // safe point between them to split this into two messages. jhrg 9/21/26
#if SD || SPI_SLEEP
    IO_LOG(debug_log("SD/SPI shutdown"));
#endif

#if SD
    shutdown_sd_card();
#endif

#if FLASH_LOG
    flash_sleep(); // needs SPI, so before SPI.end()
#endif

#if SPI_SLEEP
    SPI.end();
#endif

#if STANDBY_MODE
#if SAMPLE_ONCE_PER_MINUTE
    rtc.setAlarmSeconds(SAMPLE_SECOND);
    rtc.enableAlarm(rtc.MATCH_SS);
#else
    // NODE_ADDRESS/SLOT_SCHEDULE/GROUPED_START_S already passed slot_is_valid()
    // in the static_assert above, so these two calls cannot fail here.
    uint16_t slot_start_seconds;
    slot_start_s(NODE_ADDRESS, static_cast<SlotSchedule>(SLOT_SCHEDULE), GROUPED_START_S, &slot_start_seconds);
    uint8_t slot_minute, slot_second;
    slot_to_mmss(slot_start_seconds, &slot_minute, &slot_second);
    rtc.setAlarmTime(0, slot_minute, slot_second);
    rtc.enableAlarm(rtc.MATCH_MMSS);
#endif
    rtc.attachInterrupt(alarmMatch);
    // 10ms wait here. jhrg 12/5/20
    yield(10);
    // At this point the node will enter sleep and wake up when the alarm is triggered.
    // Execution resumes in alarmMatch() and then the line following the standbyMode()
    // call.
    rtc.standbyMode();
#else
    yield(STANDBY_INTERVAL_S * 1000);
#endif

#if SPI_SLEEP
    SPI.begin();
#endif

#if SD
    wake_up_sd_card();
#endif

#if FLASH_LOG
    // Retry the wake and check the chip answers; on failure skip the flash
    // this cycle and keep sampling and sending (BUG-005).
    if (!(status & STORAGE_INIT_ERROR)) {
        flash_available = flash_wake_verified();
        if (!flash_available)
            status |= STORAGE_WAKEUP_ERROR;
    }
#endif

    // Symmetric with the shutdown message above: only safe to log once SPI is
    // back and wake_up_sd_card() has re-initialized the card. jhrg 9/21/26
#if SD || SPI_SLEEP
    IO_LOG(debug_log("SPI/SD up"));
#endif

#if TX_LED
    digitalWrite(STATUS_LED, HIGH);
#endif
}

void setup() {
    // Blanket pin mode settings
    // Switch unused pins as input and enabled built-in pullup
    for (unsigned int pinNumber = 0; pinNumber < 23; pinNumber++) {
        pinMode(pinNumber, INPUT_PULLUP);
    }

    for (unsigned int pinNumber = 32; pinNumber < 42; pinNumber++) {
        pinMode(pinNumber, INPUT_PULLUP);
    }

    pinMode(25, INPUT_PULLUP);
    pinMode(26, INPUT_PULLUP);

    pinMode(STATUS_LED, OUTPUT);
    digitalWrite(STATUS_LED, HIGH);

    // Debugging pins initialized
    init_state_pins();
    clear_state_pins();

    // Configure the ADC
    get_battery_voltage_setup();

#if SD
    // The SD build doesn't use RocketScream's built-in flash; put it in deep
    // power-down. (The flash build starts it in flash_log_init() below.)
    SerialFlash.begin(FLASH_CS);
    SerialFlash.sleep();
    // digitalWrite(FLASH_CS, HIGH); // deselect
#endif

    // SD card power control (low-side switching)
    pinMode(SD_PWR, OUTPUT);
#if SD
    digitalWrite(SD_PWR, HIGH); // Power on the card
#else
    digitalWrite(SD_PWR, LOW); // Flash build: keep any fitted SD card unpowered (ADR-001)
#endif

    // SPI bus control. Deselect both devices explicitly rather than relying
    // on the DOUT bit carried over from the INPUT_PULLUP pass above - each
    // device's own driver (RadioHead, SdFat) only asserts its CS for the
    // duration of its own transactions, so nothing else keeps these pins
    // deselected between transactions. jhrg 9/14/26
#if SD
    pinMode(SD_CS, OUTPUT);
    digitalWrite(SD_CS, HIGH);
#else
    // Flash build: the SD slot is unpowered and must be empty (IC-009). Don't
    // drive CS (or pull it up) into a card fitted by mistake - it stopped the
    // flash chip waking after standby (BUG-005).
    pinMode(SD_CS, INPUT);
#endif
    pinMode(RFM95_CS, OUTPUT);
    digitalWrite(RFM95_CS, HIGH);
#if FLASH_LOG
    pinMode(FLASH_CS, OUTPUT);
    digitalWrite(FLASH_CS, HIGH);
#endif

    // Only start the Serial interface when SERIAL_DIAG is 1 - except in the
    // flash build, which always needs it to hear the reader's handshake (FR-014).
#if FLASH_LOG && !SERIAL_DIAG
    Serial.begin(115200);
#endif
    IO(Serial.begin(115200));
    int tries = 0;
    // Wait for serial port to be available
    IO(while ((tries < SERIAL_CONNECT_TRIES) && !Serial) { yield(SERIAL_CONNECT_INTERVAL); ++tries; });

    IO(Serial.println(F("Start LoRa Client")));

    // Initialize the RTC

    rtc.begin(/*reset*/ true);
    rtc.setEpoch(get_epoch(__DATE__, __TIME__));

    IO(
        Serial.print(F("Initial Date, Time: "));
        Serial.print(__DATE__);
        Serial.print(F(", "));
        Serial.println(__TIME__);
        char date_str[32] = {0};
        snprintf(date_str, sizeof(date_str), "%d/%d/%dT%d:%d:%d", rtc.getMonth(), rtc.getDay(), rtc.getYear(),
                 rtc.getHours(), rtc.getMinutes(), rtc.getSeconds());
        Serial.print(F("RTC: "));
        Serial.println((const char *)date_str));

    // Initialize the temp/humidity sensor
#if SHT30D
    IO(Serial.print(F("Initializing SHT30D...")));

    if (!sht30d.begin(0x44)) { // Set to 0x45 for alternate i2c addr
        IO(Serial.println(F("Couldn't find SHT30D")));
        blink(STATUS_LED, SHT31_BEGIN_FAIL, ERROR_TIMES);
        digitalWrite(STATUS_LED, HIGH);
        status |= SHT_31_INIT_ERROR;
    }

    // The SHT30D temp/humidity sensor has a heater; turn it off
    sht30d.heater(false);

    IO(Serial.println(F(" Done.")));
#endif // SHT30D

    // Not disabling interrupts here since the RFM 95 is not yet running

#if FLASH_LOG
    IO(Serial.print(F("Initializing flash data log... ")));
    flash_log_init();
    IO(Serial.print(F("next slot "));
       Serial.print(flash_next_slot);
       Serial.print(F(" of "));
       Serial.print(flash_slot_count);
       Serial.println(F(" Done.")));
#endif

#if SD
    // Initialize the SD card
    IO(Serial.print(F("Initializing SD card... ")));
    yield(SD_POWER_ON_DELAY);

    if (!sd.begin(SD_CS)) {
        IO(Serial.println(F("Couldn't init the SD Card")));
        blink(STATUS_LED, STORAGE_BEGIN_FAIL, ERROR_TIMES);
        digitalWrite(STATUS_LED, HIGH);
        status |= STORAGE_INIT_ERROR;
    } else {
        const char *file_name = get_new_log_filename();
        IO(Serial.print(file_name));

        // Write data header. This will call error_blink() if it fails.
        write_header(file_name);
    }

    IO(Serial.println(F(" Done.")));
#endif

#if LORA
    IO(Serial.print(F("Initializing LORA...")));

    if (!rf95_manager.init()) {
        IO(Serial.println(F("LoRa init failed.")));
        // SD is confirmed working by this point in setup(), unlike STORAGE_BEGIN_FAIL. jhrg 9/21/26
        IO_LOG(debug_log("LoRa init failed."));
        error_blink(STATUS_LED, RFM95_INIT_FAIL);
        digitalWrite(STATUS_LED, HIGH);
        status |= RFM95_INIT_ERROR;
    }

    rf95_manager.setRetries(2); // default is 3
    // the value based on the ACK time (6 Octets == 327ms given SF 10, CR 5, BW 125kHz)
    rf95_manager.setTimeout(400);

    // Setup ISM frequency
    if (!rf95.setFrequency(FREQUENCY)) {
        IO(Serial.println(F("LoRa frequency out of range.")));
        IO_LOG(debug_log("LoRa frequency out of range."));
        blink(STATUS_LED, RFM95_SET_FREQ_FAIL, ERROR_TIMES);
        digitalWrite(STATUS_LED, HIGH);
        status |= RFM95_INIT_ERROR;
    }

    // Setup Power,dBm
    rf95.setTxPower(tx_power);
    // Setup BandWidth, option: 7800,10400,15600,20800,31200,41700,62500,125000,250000,500000
    // Lower BandWidth for longer distance.
    rf95.setSignalBandwidth(BANDWIDTH);
    // Setup Spreading Factor (6 ~ 12)
    rf95.setSpreadingFactor(SPREADING_FACTOR);
    // Setup Coding Rate:5(4/5),6(4/6),7(4/7),8(4/8)
    rf95.setCodingRate4(CODING_RATE);
    // 10 seconds
    rf95.setCADTimeout(RH_CAD_DEFAULT_TIMEOUT);

    IO(Serial.println(F(" Done.")));
#endif // LORA

#if LORA
    // send time request
    time_request_t request;
    build_time_request(&request, NODE_ADDRESS);
    send_message((uint8_t *)&request, RH_BROADCAST_ADDRESS, TIME_REQUEST_SIZE);

    // get the time response
    uint8_t *response = receive_message();
    MessageType mt = get_message_type(response);
    switch (mt) {
        case time_response: {
            uint8_t node;
            uint32_t time;
            parse_time_response((time_response_t *)response, &node, &time);

            update_time(time);
               IO(
                Serial.print(F("Updated Date, Time from main node: "));
                char date_str[32] = {0};
                snprintf(date_str, sizeof(date_str), "%d/%d/%dT%d:%d:%d", rtc.getMonth(), rtc.getDay(), rtc.getYear(),
                        rtc.getHours(), rtc.getMinutes(), rtc.getSeconds());
                Serial.print(F("RTC: "));
                Serial.println((const char *)date_str));
            break;
        }

        default: {
            IO(Serial.print(F("Unexpected response type: ")));
            IO(Serial.println(get_message_type_string(mt)));
            status |= RFM95_NO_REPLY;  // We're pretty lean on codes...
        }
    }
#endif

    IO(Serial.println(F("Setup complete.")));

    // Because the RS Ultra Pro board's native USB won't work with the standby() mode
    // in the LowPower or RTCZero libraries, the MCU board can easily wind up bricked
    // when using standby(). It will then become impossible to upload new/fixed
    // code. Add a 10s delay here so a coordinated reset/upload will work.
    //
    // 'tries' is the number of times the code tries to init the USB serial object.
#if FLASH_LOG
    // Flash build: spend the same window listening for the desktop reader
    // (FR-014). If it's there, stay in data-transfer mode; serve_reader()
    // never returns (it reboots when the cable is unplugged).
    if (reader_detected(max(0, READER_DETECT_WINDOW - tries * SERIAL_CONNECT_INTERVAL)))
        serve_reader();
#else
    yield(max(0, BOOT_SAFETY_DELAY - tries * SERIAL_CONNECT_INTERVAL));
#endif

#if STANDBY_MODE  // !SERIAL_DIAG jhrg 6/17/23
    // Once past setup(), the USB cannot be used unless SERIAL_DIAG is on. Then it must
    // be toggled during the sleep period.
    // NB: I cannot get the SerialUSB class to work after the RS has woken from its
    // StandbyMode.
    USBDevice.detach();
#endif
}

void loop() {
    static unsigned long last_tx_time = 0;
    static unsigned long message = 0;

    // Start of this wake cycle, for fits_in_slot() below (phase 3, FR-003/FR-005).
    unsigned long wake_time_ms = millis();

    // Leading guard: hold off the first send so a leaf running slightly fast
    // doesn't transmit before the main node is listening (phase 3, FR-011).
    yield(SLOT_LEAD_GUARD_MS);

    // The data sent to the main node
    // packet_t data;

    data_message_t data;

    unsigned long sample_time = rtc.getEpoch();

    ++message;

    build_data_message(&data, NODE_ADDRESS, message, sample_time, (uint16_t)get_battery_voltage(), (uint16_t)last_tx_time,
                       get_temperature(), get_humidity(), status);

    clear_state_pins();
    set_state_pin(STATE_1);
    IO_LOG(debug_log("STATE 1"));

    status = clear_transient_status(status);

#if LORA
    last_tx_time = millis();
    send_message((uint8_t *)&data, RH_BROADCAST_ADDRESS, DATA_MESSAGE_SIZE);
    last_tx_time = millis() - last_tx_time;
#endif

    IO_LOG(
        char msg[300];
        snprintf(msg, sizeof(msg), "Data msg: %s", data_message_to_string((data_message_t *)&data, true));
        debug_log(msg));

    set_state_pin(STATE_2);
    IO_LOG(debug_log("STATE 2"));

    // Both LoRa exchanges happen back to back here, before the SD write below
    // (phase 3 step 1): the time request only runs if it still fits in the slot
    // given how long the data exchange just took (open question 1 - deferred,
    // not dropped, and not a reduced retry count).
    bool time_request_deferred = false;

    if (should_request_time(message, TIME_REQUEST_SAMPLE_PERIOD)) {
        set_state_pin(STATE_3);
        IO_LOG(debug_log("STATE 3"));
#if LORA
        // send time request
        time_request_t request;
        build_time_request(&request, NODE_ADDRESS);
        send_message((uint8_t *)&request, RH_BROADCAST_ADDRESS, TIME_REQUEST_SIZE);

        IO_LOG(debug_log("Sent time request..."));

        // get the time response
        uint8_t *response = receive_message();
        MessageType mt = get_message_type(response);
        if (mt == time_response) {
            uint8_t node;
            uint32_t time;
            parse_time_response((time_response_t *)response, &node, &time);

            IO_LOG(debug_log(time_response_to_string((time_response_t *)response, true)));

            // update_time() now always applies the correction (phase 4), so this
            // always runs when a response was parsed.
            update_time(time);
            sample_time = time;  // for the elapsed-time debug output below
        } else {
            IO_LOG(debug_log("No response."));
            status |= RFM95_NO_REPLY;  // We're pretty lean on codes...
        }
#endif
    } else {
        time_request_deferred = true;
        IO_LOG(debug_log("Time request deferred: no room left in the slot."));
    }

    set_state_pin(STATE_4);
    IO_LOG(debug_log("STATE 4"));

    // Local storage write happens last, after both LoRa exchanges (phase 3
    // step 1), so a deferred time request doesn't change what gets logged for
    // this cycle.
#if FLASH_LOG
    flash_log_record(&data); // FR-002; skipped, with STORAGE_FULL set, when full (FR-015)
    // No slot-use record in the flash build (see update_time()'s SYNC record).
    (void)wake_time_ms;
    (void)time_request_deferred;
#else
    log_data(get_log_filename(), data_message_to_string(&data, false));

    // Slot-use record (phase 3 step 4): elapsed ms this cycle and whether the
    // time request was deferred. Always written (unlike IO_LOG's debug_log()
    // calls) since phase 5 sizes the guard bands from this across many
    // nodes/cycles, not just from debug builds. "#"-prefixed, like
    // write_header()'s "# Start Log" marker, so a reader skipping comment
    // lines sees only data rows.
    char slot_msg[80];
    snprintf(slot_msg, sizeof(slot_msg), "# SLOT, %u, %lu, %lu, %d", (unsigned int)NODE_ADDRESS, message,
             (unsigned long)(millis() - wake_time_ms), time_request_deferred ? 1 : 0);
    log_data(get_log_filename(), slot_msg);
#endif

    sleep_node();

    set_state_pin(STATE_5);
    IO_LOG(debug_log("STATE 5"));

    // Elapsed-wake-time diagnostic - moved off LoRa (FR-010 is for errors, not
    // this) and onto the debug log (FR-009) where it belongs. jhrg 9/21/26
    IO_LOG(
        char msg[64];
        snprintf(msg, sizeof(msg), "t: %ld, o: %d", (unsigned long)rtc.getEpoch() - sample_time, STANDBY_INTERVAL_S);
        debug_log(msg));
}
