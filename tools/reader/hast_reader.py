#!/usr/bin/env python3
"""Download stored measurements from a HAST leaf node's onboard flash (FR-013, UC-002).

Usage:
    1. Connect the leaf node to this computer over USB.
    2. Start this program:  python3 hast_reader.py --port /dev/cu.usbmodem14101 -o node11.csv
    3. Reset the leaf node. The program waits for it to reboot, performs the
       handshake during the node's 10 s detection window (FR-014), downloads
       every stored record, checks the CRC, and writes a CSV file.

The node then stays in data-transfer mode until it is unplugged or reset;
unplugging it returns it to normal operation. This program never erases the
flash (UC-002).

Only works with a flash build of the firmware (platformio.ini:
LOG_STORAGE_FLASH=1). Needs pyserial (pip install pyserial).

Wire protocol and on-flash format: see include/leaf_node_logic.h
("Reader protocol" and "Flash data log bookkeeping").
"""

import argparse
import struct
import sys
import time
import zlib

PROTOCOL_VERSION = 1
FORMAT_VERSION = 2  # FLASH_LOG_FORMAT_VERSION in include/leaf_node_logic.h
MAGIC = b"HSTF"
DATA_MESSAGE_TYPE = 10  # MessageType::data_message in lib/soil_sensor_common/messages.h

# data_message_t as laid out by arm-none-eabi-g++ for the SAMD21 (little
# endian, one-byte enum). Offsets: type 0, node 1, message 4, time 8,
# battery 12, last_tx_duration 14, temp 16, humidity 18, status 20; 24 bytes.
# leaf_node.cc has a static_assert on the size; if it fires, update this too.
RECORD = struct.Struct("<BBxxIIHHhHB3x")
RECORD_SIZE = RECORD.size  # 24

# Each record sits at the start of a 32-byte slot (format version 2, ADR-002);
# the slot's remaining bytes are reserved and discarded here.
# FLASH_LOG_SLOT_SIZE in include/leaf_node_logic.h.
SLOT_SIZE = 32

# Same columns and value formatting as the SD build's data log
# (data_message_to_string() in lib/soil_sensor_common/messages.cc).
CSV_COLUMNS = ["node", "message", "time", "battery", "last_tx_duration", "temp", "humidity", "status"]


class ReaderError(Exception):
    """A protocol or data problem that should stop the download."""


def parse_hello(line):
    """Parse 'HAST-NODE <ver> <node> <slot_size> <slot_count> <records>'.

    Returns a dict, or None if line isn't a hello reply.
    """
    parts = line.strip().split()
    if len(parts) != 6 or parts[0] != "HAST-NODE":
        return None
    try:
        version, node, slot_size, slot_count, records = (int(p) for p in parts[1:])
    except ValueError:
        return None
    return {"version": version, "node": node, "slot_size": slot_size, "slot_count": slot_count,
            "records": records}


def check_header(data, slot_size):
    """Raise ReaderError unless data starts with a header slot this reader understands."""
    if slot_size != SLOT_SIZE:
        raise ReaderError(f"node reports {slot_size}-byte slots; this reader decodes {SLOT_SIZE}-byte slots")
    if len(data) < slot_size:
        raise ReaderError("download is shorter than the header slot")
    if data[:4] != MAGIC:
        raise ReaderError(f"bad magic number {data[:4]!r}; not a HAST flash data file")
    if data[4] != FORMAT_VERSION:
        raise ReaderError(f"file format version {data[4]}, this reader understands version {FORMAT_VERSION}")
    if data[5] != slot_size:
        raise ReaderError(f"header says {data[5]}-byte slots, node says {slot_size}")


def decode_records(data, slot_size):
    """Decode the record slots after the header.

    Returns (rows, skipped): rows is a list of tuples in CSV_COLUMNS order;
    skipped counts slots that aren't valid data records (e.g. a record torn by
    a power loss during the write).
    """
    check_header(data, slot_size)
    rows = []
    skipped = 0
    for offset in range(slot_size, len(data) - slot_size + 1, slot_size):
        # Only the record at the start of the slot; the reserved bytes after it are discarded.
        (msg_type, node, message, t, battery, last_tx, temp, humidity, status) = RECORD.unpack_from(data, offset)
        if msg_type != DATA_MESSAGE_TYPE:
            skipped += 1
            continue
        rows.append((node, message, t, battery, last_tx, temp, humidity, status))
    if len(data) % slot_size:
        skipped += 1  # trailing partial slot
    return rows, skipped


def format_csv(rows):
    """CSV text: a header row, then one row per record in the SD build's format."""
    lines = [", ".join(CSV_COLUMNS)]
    for node, message, t, battery, last_tx, temp, humidity, status in rows:
        lines.append(f"{node}, {message}, {t}, {battery}, {last_tx}, {temp}, {humidity}, 0x{status:02x}")
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# Serial transport
# ---------------------------------------------------------------------------

def _read_line(port, deadline):
    buf = bytearray()
    while time.monotonic() < deadline:
        b = port.read(1)
        if not b:
            continue
        if b == b"\n":
            return buf.decode("ascii", errors="replace").rstrip("\r")
        buf += b
    raise ReaderError("timed out waiting for the node")


def _read_exact(port, n, deadline):
    buf = bytearray()
    while len(buf) < n:
        if time.monotonic() > deadline:
            raise ReaderError(f"timed out after {len(buf)} of {n} bytes")
        buf += port.read(n - len(buf))
    return bytes(buf)


def connect(port_name, wait_s):
    """Open the port and handshake, reopening as the node resets and re-enumerates.

    Returns (port, hello dict).
    """
    import serial  # pyserial; imported here so the tests run without it

    deadline = time.monotonic() + wait_s
    while time.monotonic() < deadline:
        try:
            # Any baud except 1200: opening at 1200 and closing resets the
            # board into its bootloader.
            port = serial.Serial(port_name, 115200, timeout=0.2)
        except (serial.SerialException, OSError):
            time.sleep(0.2)
            continue
        try:
            next_hello = 0.0
            while time.monotonic() < deadline:
                if time.monotonic() >= next_hello:
                    port.write(f"HAST-READER {PROTOCOL_VERSION}\n".encode("ascii"))
                    next_hello = time.monotonic() + 0.5
                line = port.readline().decode("ascii", errors="replace")
                hello = parse_hello(line)
                if hello:
                    return port, hello
        except (serial.SerialException, OSError):
            port.close()  # node reset; wait for the port to come back
            time.sleep(0.2)
    raise ReaderError(f"no leaf node answered on {port_name} within {wait_s} s "
                      "(was it reset after this program started? is it a flash build?)")


def download(port, timeout_s=120):
    """Send DUMP and return the verified raw bytes (header slot + records)."""
    deadline = time.monotonic() + timeout_s
    port.reset_input_buffer()
    port.write(b"DUMP\n")
    line = _read_line(port, deadline)
    while line.startswith("HAST-NODE"):  # late replies to repeated handshakes
        line = _read_line(port, deadline)
    if line.startswith("ERR"):
        raise ReaderError(f"node: {line}")
    if not line.startswith("DATA "):
        raise ReaderError(f"unexpected reply {line!r}")
    nbytes = int(line.split()[1])
    data = _read_exact(port, nbytes, deadline)
    end = _read_line(port, deadline)
    if not end.startswith("END "):
        raise ReaderError(f"unexpected trailer {end!r}")
    expected = int(end.split()[1], 16)
    actual = zlib.crc32(data) & 0xFFFFFFFF
    if actual != expected:
        raise ReaderError(f"CRC mismatch (node {expected:08x}, received {actual:08x}); download again")
    return data


def main(argv=None):
    parser = argparse.ArgumentParser(description="Download measurements from a HAST leaf node's flash (FR-013).")
    parser.add_argument("--port", required=True, help="serial port, e.g. /dev/cu.usbmodem14101 or COM5")
    parser.add_argument("-o", "--output", required=True, help="CSV file to write")
    parser.add_argument("--wait", type=float, default=60.0,
                        help="seconds to wait for the node to be reset and answer (default 60)")
    args = parser.parse_args(argv)

    try:
        print(f"Waiting for the leaf node on {args.port}; reset it now.", file=sys.stderr)
        port, hello = connect(args.port, args.wait)
        with port:
            if hello["version"] != PROTOCOL_VERSION:
                raise ReaderError(f"node speaks protocol {hello['version']}, this reader {PROTOCOL_VERSION}")
            print(f"Node {hello['node']}: {hello['records']} records stored "
                  f"({hello['slot_count'] - 1} slots available).", file=sys.stderr)
            data = download(port)
        rows, skipped = decode_records(data, hello["slot_size"])
    except ReaderError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1

    with open(args.output, "w", newline="") as f:
        f.write(format_csv(rows))
    print(f"Wrote {len(rows)} records to {args.output}" + (f"; skipped {skipped} invalid slots" if skipped else "")
          + ". The node stays in transfer mode until unplugged or reset.", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
