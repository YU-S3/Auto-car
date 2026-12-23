"""Decode concatenated TC264 V20/V21 r8_a/b/c rows (only the first nr records)."""
import argparse
import csv
import json
from pathlib import Path
import struct

ROW = struct.Struct("<HH10hHHi4hii")
COLUMNS = ("ms flags dl dr ax_raw ay_raw az_raw gx_raw gy_raw gz_raw pwm_l pwm_r "
           "fan battery_cv heading_mdeg left_crps right_crps target_l_crps target_r_crps "
           "yaw_cdps ref_mdeg_s fast_phase step phase fresh anchored fault_stopping "
           "arc_was_visual").split()


def decode(raw):
    if len(raw) % ROW.size or not 0 < len(raw) <= 2080 * ROW.size:
        raise ValueError("Expected 1..2080 complete V20/V21 rows")
    previous = -1
    for lo, flags, *payload in ROW.iter_unpack(raw):
        ms = lo | ((flags >> 15) << 16)
        if ms < previous:
            raise ValueError("Timestamp regression: check image version and row order")
        previous = ms
        yield [ms, flags, *payload, flags & 7, flags >> 3 & 63,
               (0, 1, 5, 6)[flags >> 12 & 3], flags >> 9 & 1,
               flags >> 10 & 1, flags >> 11 & 1, flags >> 14 & 1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("rows", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    raw = args.rows.read_bytes()
    status = args.rows.with_name("status.json")
    if status.exists():
        data = json.loads(status.read_text(encoding="utf-8-sig"))
        if data[23] not in (0x52380020, 0x52380021) or data[13]*ROW.size != len(raw):
            parser.error("Firmware or row count mismatch")
    rows = list(decode(raw))
    with args.out.open("x", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        writer.writerows(rows)


if __name__ == "__main__":
    main()
