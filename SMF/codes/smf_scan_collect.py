r"""
YDLIDAR X4 Pro - Single 360-degree Scan Collector
==================================================
Collects one complete 360-degree LiDAR scan and saves it as a raw
polar CSV file ready for the SMF / RANSAC algorithms.

Pipeline:
  1. Open serial port
  2. Warm up - read and discard for WARMUP_SEC seconds
  3. Wait for the next revolution boundary (is_start CT bit)
  4. Collect one complete 360-degree revolution
  5. Save raw (angle_deg, distance_mm) to OUTPUT_DIR/EXPERIMENT_NAME.csv

FIX APPLIED (vs earlier version):
  The previous version required the FIRST point's angle to be
  within 5 degrees of 0/360 before accepting a revolution boundary.
  This is unnecessary and can hang indefinitely -- the level-2 angle
  correction shifts angles by several degrees at close range, so if
  an object sits near 0 degrees the corrected first-point angle can
  drift outside that narrow window EVERY revolution, causing an
  effectively infinite wait.

  Fixed by relying SOLELY on the is_start CT bit to mark revolution
  boundaries -- exactly as surface_sampler.py and the other working
  scripts already do. No angle-proximity gate needed.

No calibration, no XY conversion applied here.
All post-processing runs separately in smf_algorithm.py / ransac script.

INSTALL:
  pip install pyserial

RUN:
  Set EXPERIMENT_NAME and PORT below, then:
  python scan_collector_360.py
"""

import serial
import struct
import math
import csv
import time
import os
from datetime import datetime

# ======================================================================
#  USER PARAMETERS - set these before every run
# ======================================================================

PORT            = "COM3"
EXPERIMENT_NAME = "test_environment_TP7"
OUTPUT_DIR      = r"C:\Users\Asus\Desktop\LIDAR\SMF"
WARMUP_SEC      = 10

# ======================================================================
#  CONSTANTS - do not change
# ======================================================================

BAUD_RATE      = 128000
SYNC_LOW       = 0xAA
SYNC_HIGH      = 0x55
FRAME_HDR_SIZE = 10
ANGLE_CORR_A   = 21.8
ANGLE_CORR_B   = 155.3
MIN_DIST_MM    = 120
MAX_DIST_MM    = 4910


# ======================================================================
#  ANGLE CORRECTION - datasheet section 5.4
# ======================================================================

def angle_correction(dist_mm):
    if dist_mm == 0:
        return 0.0
    return math.degrees(
        math.atan(
            (ANGLE_CORR_A * (ANGLE_CORR_B - dist_mm))
            / (ANGLE_CORR_B * dist_mm)
        )
    )


# ======================================================================
#  FRAME PARSER
# ======================================================================

def parse_frame(raw):
    """
    Parse one complete LiDAR data frame.
    Returns (points, is_start) where points is a list of
    (angle_deg, dist_mm) and is_start is True when the CT byte
    signals the start of a new revolution.
    """
    if len(raw) < FRAME_HDR_SIZE:
        return [], False
    if raw[0] != SYNC_LOW or raw[1] != SYNC_HIGH:
        return [], False

    ct       = raw[2]
    lsn      = raw[3]
    is_start = (ct & 0x01) == 1

    if lsn == 0:
        return [], is_start
    if len(raw) < FRAME_HDR_SIZE + lsn * 2:
        return [], is_start

    fsa_raw = struct.unpack_from('<H', raw, 4)[0]
    lsa_raw = struct.unpack_from('<H', raw, 6)[0]

    if (fsa_raw & 1) != 1 or (lsa_raw & 1) != 1:
        return [], is_start

    angle_fsa = (fsa_raw >> 1) / 64.0
    angle_lsa = (lsa_raw >> 1) / 64.0
    diff      = angle_lsa - angle_fsa
    if diff < 0:
        diff += 360.0

    points = []
    for i in range(lsn):
        si_raw = struct.unpack_from('<H', raw, FRAME_HDR_SIZE + i * 2)[0]
        IS     = si_raw & 0x0003
        dist   = si_raw >> 2

        if IS != 0:
            continue
        if dist < MIN_DIST_MM or dist > MAX_DIST_MM:
            continue

        angle_raw   = angle_fsa if lsn == 1 else \
                      angle_fsa + (diff / (lsn - 1)) * i
        angle_final = (angle_raw + angle_correction(dist)) % 360.0

        points.append((angle_final, float(dist)))

    return points, is_start


# ======================================================================
#  SERIAL FRAME READER
# ======================================================================

def read_frames(ser, buf):
    chunk = ser.read(512)
    if chunk:
        buf.extend(chunk)

    frames = []
    while True:
        pos = -1
        for i in range(len(buf) - 1):
            if buf[i] == SYNC_LOW and buf[i + 1] == SYNC_HIGH:
                pos = i
                break

        if pos < 0:
            buf = buf[-1:] if buf else bytearray()
            break
        if pos > 0:
            buf = buf[pos:]
        if len(buf) < FRAME_HDR_SIZE:
            break

        lsn        = buf[3]
        frame_size = FRAME_HDR_SIZE + lsn * 2
        if len(buf) < frame_size:
            break

        frames.append(bytes(buf[:frame_size]))
        buf = buf[frame_size:]

    return frames, buf


# ======================================================================
#  MAIN
# ======================================================================

def main():
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    csv_path = os.path.join(OUTPUT_DIR, f"{EXPERIMENT_NAME}.csv")

    print("=" * 60)
    print("  YDLIDAR X4 Pro - Single 360deg Scan Collector")
    print("=" * 60)
    print(f"  Experiment  : {EXPERIMENT_NAME}")
    print(f"  Port        : {PORT}")
    print(f"  Warm-up     : {WARMUP_SEC} seconds")
    print(f"  Max range   : {MAX_DIST_MM} mm")
    print(f"  Output CSV  : {csv_path}")
    print("=" * 60)

    ser = serial.Serial(
        port     = PORT,
        baudrate = BAUD_RATE,
        bytesize = serial.EIGHTBITS,
        parity   = serial.PARITY_NONE,
        stopbits = serial.STOPBITS_ONE,
        timeout  = 0.1,
        rtscts   = False,
        dsrdtr   = False,
    )
    ser.rts = False
    ser.dtr = False

    try:
        ser.set_buffer_size(rx_size=65536)
        print("  Serial buffer   : 65536 bytes")
    except Exception:
        print("  Serial buffer   : default")

    buf = bytearray()
    scan_points = []

    try:
        # -- Phase 1: Warm up - read and discard ------------------------
        print(f"\n  [1/3] Warming up for {WARMUP_SEC} seconds...")
        warmup_end = time.time() + WARMUP_SEC
        while time.time() < warmup_end:
            _, buf = read_frames(ser, buf)
            remaining = warmup_end - time.time()
            print(f"        {remaining:.0f}s remaining...   ", end='\r')
        buf.clear()
        print(f"\n  [1/3] Warm-up complete.")

        # -- Phase 2: Collect exactly one revolution -----------------------
        # FIX: Previous version discarded the points contained in the
        # is_start frame itself (since it only used that frame to mark
        # a boundary, then started a NEW read afterwards). Those points
        # are the FIRST beams of the new revolution -- i.e. the points
        # right around 0 degrees (front) -- so they were silently lost
        # every single revolution, producing the missing front wedge.
        #
        # Correct pattern (matches the proven live GUI stream_parser):
        # on is_start, reset the buffer THEN still extend it with this
        # same frame's points, since they belong to the round that is
        # just beginning. Only the SECOND is_start event ends collection,
        # and that frame's points are correctly excluded (they belong
        # to the round AFTER the one we want).
        print("  [2/3] Waiting for revolution boundary and collecting...")
        revolution_count = 0

        while revolution_count < 2:
            frames, buf = read_frames(ser, buf)
            for frame in frames:
                pts, is_start = parse_frame(frame)

                if is_start:
                    revolution_count += 1
                    if revolution_count == 2:
                        # Second boundary reached -- exactly one full
                        # revolution is now in scan_points. Stop here,
                        # do NOT add this frame's points (next round).
                        break
                    else:
                        # First boundary -- this frame begins the
                        # revolution we want. Reset, then fall through
                        # to extend with THIS frame's points too.
                        scan_points = []

                scan_points.extend(pts)

            if revolution_count >= 2:
                break

        print(f"  [3/3] Collected {len(scan_points)} raw points.")

        # -- Save raw polar CSV -------------------------------------------
        print(f"  Saving CSV...")
        with open(csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['angle_deg', 'distance_mm'])
            for angle, dist in scan_points:
                writer.writerow([f"{angle:.4f}", f"{dist:.4f}"])

        print(f"  Done.")

    except KeyboardInterrupt:
        print(f"\n\n  Stopped by user.")

    finally:
        ser.close()

    print()
    print("=" * 60)
    print(f"  Points saved  : {len(scan_points)}")
    print(f"  CSV saved to  : {csv_path}")
    print("=" * 60)
    print()
    print("  Next step:")
    print(f"  Set CSV_FILENAME = '{EXPERIMENT_NAME}.csv' in smf_algorithm.py")
    print(f"  or INPUT_CSV in ransac_line_extraction.py, then run.")


if __name__ == "__main__":
    main()