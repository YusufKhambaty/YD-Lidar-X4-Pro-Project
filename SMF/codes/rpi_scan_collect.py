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
  5. Save raw (angle_deg, distance_mm) to scans/<experiment_name>.csv

USAGE:
  python scan_collect.py <experiment_name>

EXAMPLE:
  python scan_collect.py test_environment_TP8

INSTALL:
  pip install pyserial

FIRST-TIME SETUP (RPi - run once, then reboot):
  sudo usermod -aG dialout $USER

PORT:
  Default is /dev/ttyUSB0.
  To confirm your port, run `ls /dev/tty*` before and after plugging
  in the LiDAR, and note the new entry.
  For a stable name that never shifts, use:
    ls -l /dev/serial/by-id/
  and set PORT to the full /dev/serial/by-id/... path below.
"""

import serial
import struct
import math
import csv
import time
import os
import argparse
from datetime import datetime

# ======================================================================
#  USER PARAMETERS - adjust PORT if your device differs
# ======================================================================

PORT = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"  # Change to /dev/ttyACM0 or the
                               # /dev/serial/by-id/... path if needed
WARMUP_SEC = 20

# ======================================================================
#  PATHS - relative to this script file, do not change
# ======================================================================

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUTPUT_DIR = os.path.join(SCRIPT_DIR, "scans")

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
    # -- Parse experiment name from command line -------------------------
    parser = argparse.ArgumentParser(
        description="YDLIDAR X4 Pro - Single 360-degree Scan Collector"
    )
    parser.add_argument(
        "experiment_name",
        help="Name for this scan, used as the CSV filename. "
             "Example: python scan_collect.py test_environment_TP8"
    )
    args = parser.parse_args()
    experiment_name = args.experiment_name

    # -- Build output path -----------------------------------------------
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    csv_path = os.path.join(OUTPUT_DIR, f"{experiment_name}.csv")

    print("=" * 60)
    print("  YDLIDAR X4 Pro - Single 360deg Scan Collector")
    print("=" * 60)
    print(f"  Experiment  : {experiment_name}")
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

    # set_buffer_size is Windows-only; silently ignored on Linux
    try:
        ser.set_buffer_size(rx_size=65536)
        print("  Serial buffer   : 65536 bytes")
    except Exception:
        print("  Serial buffer   : default (Linux)")

    buf = bytearray()
    scan_points = []

    try:
        # -- Phase 1: Warm up -------------------------------------------
        print(f"\n  [1/3] Warming up for {WARMUP_SEC} seconds...")
        warmup_end = time.time() + WARMUP_SEC
        while time.time() < warmup_end:
            _, buf = read_frames(ser, buf)
            remaining = warmup_end - time.time()
            print(f"        {remaining:.0f}s remaining...   ", end='\r')
        buf.clear()
        print(f"\n  [1/3] Warm-up complete.")

        # -- Phase 2: Collect exactly one revolution ---------------------
        print("  [2/3] Waiting for revolution boundary and collecting...")
        revolution_count = 0

        while revolution_count < 2:
            frames, buf = read_frames(ser, buf)
            for frame in frames:
                pts, is_start = parse_frame(frame)

                if is_start:
                    revolution_count += 1
                    if revolution_count == 2:
                        break
                    else:
                        scan_points = []

                scan_points.extend(pts)

            if revolution_count >= 2:
                break

        print(f"  [3/3] Collected {len(scan_points)} raw points.")

        # -- Save raw polar CSV -----------------------------------------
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
    print(f"  Set CSV_FILENAME = '{experiment_name}.csv' in smf_algorithm.py")
    print(f"  or INPUT_CSV in ransac_line_extraction.py, then run.")


if __name__ == "__main__":
    main()
    #python scan_collect.py test_environment_TP1