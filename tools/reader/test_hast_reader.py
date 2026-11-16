"""Tests for hast_reader's decoding (FR-013). Run: python3 -m unittest discover tools/reader

Fixtures are hand-written byte strings in the SAMD21 target layout of
data_message_t (see hast_reader.RECORD), not produced by hast_reader itself,
so a layout mistake in the decoder shows up here.
"""

import unittest
import zlib

import hast_reader as hr

HEADER = bytes.fromhex("48535446" "02" "20" "0b") + bytes(25)  # "HSTF", v2, 32-byte slots, node 11

# node 11, message 7, time 0x6A000000, battery 412, last_tx 345, temp -125,
# humidity 6789, status 0x10. Padding bytes deliberately non-zero (the
# firmware dumps the struct as-is, padding included).
RECORD_1 = bytes.fromhex(
    "0a" "0b" "aaaa"   # type 10, node 11, pad
    "07000000"         # message 7
    "0000006a"         # time 0x6A000000
    "9c01"             # battery 412
    "5901"             # last_tx_duration 345
    "83ff"             # temp -125
    "851a"             # humidity 6789
    "10" "bbbbbb"      # status 0x10, pad
)

# The firmware writes the reserved bytes as zeros (ADR-002); non-zero here to
# show the reader discards them whatever they hold.
RESERVED = bytes.fromhex("cccccccccccccccc")
SLOT_1 = RECORD_1 + RESERVED


class DecodeTests(unittest.TestCase):
    def test_record_and_slot_size_match_target(self):
        self.assertEqual(24, hr.RECORD_SIZE)
        self.assertEqual(24, len(RECORD_1))
        self.assertEqual(32, hr.SLOT_SIZE)
        self.assertEqual(32, len(HEADER))
        self.assertEqual(32, len(SLOT_1))

    def test_decode_one_record(self):
        rows, skipped = hr.decode_records(HEADER + SLOT_1, 32)
        self.assertEqual([(11, 7, 0x6A000000, 412, 345, -125, 6789, 0x10)], rows)
        self.assertEqual(0, skipped)

    def test_reserved_bytes_discarded(self):
        zeroed = RECORD_1 + bytes(8)
        self.assertEqual(hr.decode_records(HEADER + SLOT_1, 32), hr.decode_records(HEADER + zeroed, 32))

    def test_consecutive_slots(self):
        second = bytearray(SLOT_1)
        second[4] = 8  # message 8
        rows, skipped = hr.decode_records(HEADER + SLOT_1 + bytes(second), 32)
        self.assertEqual([7, 8], [r[1] for r in rows])
        self.assertEqual(0, skipped)

    def test_header_only_is_empty(self):
        self.assertEqual(([], 0), hr.decode_records(HEADER, 32))

    def test_invalid_record_skipped(self):
        torn = bytes([0xFF]) + SLOT_1[1:]  # type byte never programmed
        rows, skipped = hr.decode_records(HEADER + torn + SLOT_1, 32)
        self.assertEqual(1, len(rows))
        self.assertEqual(1, skipped)

    def test_bad_magic_rejected(self):
        with self.assertRaises(hr.ReaderError):
            hr.decode_records(b"XXXX" + HEADER[4:] + SLOT_1, 32)

    def test_version_1_file_rejected(self):
        v1 = bytes.fromhex("48535446" "01" "18" "0b") + bytes(17)  # 24-byte slots, before ADR-002
        with self.assertRaises(hr.ReaderError):
            hr.decode_records(v1 + RECORD_1, 24)

    def test_other_format_version_rejected(self):
        with self.assertRaises(hr.ReaderError):
            hr.decode_records(HEADER[:4] + b"\x03" + HEADER[5:], 32)

    def test_other_slot_size_rejected(self):
        with self.assertRaises(hr.ReaderError):
            hr.decode_records(HEADER + SLOT_1, 24)


class CsvTests(unittest.TestCase):
    def test_header_row_and_sd_formatting(self):
        text = hr.format_csv([(11, 7, 0x6A000000, 412, 345, -125, 6789, 0x10)])
        self.assertEqual(
            "node, message, time, battery, last_tx_duration, temp, humidity, status\n"
            "11, 7, 1778384896, 412, 345, -125, 6789, 0x10\n",
            text,
        )


class ProtocolTests(unittest.TestCase):
    def test_parse_hello(self):
        self.assertEqual(
            {"version": 1, "node": 11, "slot_size": 32, "slot_count": 63488, "records": 3},
            hr.parse_hello("HAST-NODE 1 11 32 63488 3\r\n"),
        )

    def test_parse_hello_rejects_other_lines(self):
        self.assertIsNone(hr.parse_hello("Start LoRa Client"))
        self.assertIsNone(hr.parse_hello("HAST-NODE 1 11 24"))
        self.assertIsNone(hr.parse_hello("HAST-NODE a b c d e"))

    def test_crc_matches_firmware_check_value(self):
        # Same check value the firmware's crc32_update() is tested against.
        self.assertEqual(0xCBF43926, zlib.crc32(b"123456789"))


if __name__ == "__main__":
    unittest.main()
