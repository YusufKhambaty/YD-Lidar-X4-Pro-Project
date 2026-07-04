r"""
YDLIDAR X4 Pro - Single 360-degree Scan Collector
==================================================
Collects one complete 360-degree LiDAR scan and saves it as a raw
polar CSV file ready for the SMF / RANSAC algorithms.

Pipeline:
  1. Open serial port
  2. Send start scan command (0xA5 0x60) - REQUIRED on Linux
  3. Confirm data is flowing
  4. Dedicated reader thread drains kernel buffer into Python memory
  5. Warm up - read and discard for WARMUP_SEC seconds
  6. Wait for the next revolution boundary (is_start CT bit)
  7. Collect one complete 360-degree revolution
  8. Send stop scan command (0xA5 0x65)
  9. Save raw (angle_deg, distance_mm) to scans/<experiment_name>.csv

USAGE:
  python scan_collect.py <experiment_name>

EXAMPLE:
  python scan_collect.py test_environment_TP8

INSTALL:
  pip install pyserial

FIRST-TIME SETUP (RPi - run once, then reboot):
  sudo usermod -aG dialout $USER
"""

import serial
import struct
import math
import csv
import time
import os
import argparse
import threading
import queue

# ======================================================================
#  USER PARAMETERS - adjust PORT if your device differs
# ======================================================================

PORT       = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"
WARMUP_SEC = 10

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

# YDLIDAR protocol commands
CMD_START_SCAN = bytes([0xA5, 0x60])
CMD_STOP_SCAN  = bytes([0xA5, 0x65])


# ======================================================================
#  LIDAR START / STOP
# ======================================================================

def lidar_start(ser):
    """
    Send the start scan command and flush any early bytes.
    No strict header validation -- the LiDAR may already be streaming
    on Linux after the CP210x USB bridge asserts DTR on port open.
    """
    ser.reset_input_buffer()
    ser.write(CMD_START_SCAN)
    ser.flush()
    time.sleep(0.2)           # let LiDAR respond / stabilise
    ser.reset_input_buffer()  # flush response header + any early scan data

    # Confirm data is actually flowing
    time.sleep(0.3)
    waiting = ser.in_waiting
    if waiting == 0:
        raise RuntimeError(
            "LiDAR not sending data after start command. "
            "Check power and port."
        )
    print(f"  LiDAR streaming : confirmed ({waiting} bytes ready)")


def lidar_stop(ser):
    """Send the stop scan command to halt the LiDAR motor stream."""
    try:
        ser.write(CMD_STOP_SCAN)
        ser.flush()
        time.sleep(0.1)
        ser.reset_input_buffer()
    except Exception:
        pass


# ======================================================================
#  SERIAL READER THREAD
#  Runs independently, drains the kernel TTY buffer (4096 bytes default)
#  into a Python queue as fast as possible. Python memory has no
#  meaningful size limit so no bytes are ever dropped here.
# ======================================================================

def serial_reader_thread(ser, raw_queue, stop_event):
    """
    Dedicated thread: continuously drain the kernel serial buffer
    into the Python-side queue. Reads 4096 bytes at a time so the
    kernel buffer never backs up at ~12800 bytes/sec incoming rate.
    """
    while not stop_event.is_set():
        try:
            chunk = ser.read(4096)
            if chunk:
                raw_queue.put(chunk)
        except Exception:
            break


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
#  QUEUE -> FRAME EXTRACTOR
#  Drains all chunks currently in the queue into the byte buffer,
#  then extracts every complete frame from that buffer.
# ======================================================================

def read_frames_from_queue(raw_queue, buf):
    """
    Pull all available chunks from the reader thread's queue into
    the local byte buffer, then extract every complete frame.
    Returns (frames, buf).
    """
    # Drain everything the reader thread has queued so far
    try:
        while True:
            chunk = raw_queue.get_nowait()
            buf.extend(chunk)
    except queue.Empty:
        pass

    # Extract complete frames from the buffer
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
    # -- Parse experiment name from command line ------------------------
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

    # -- Build output path ----------------------------------------------
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    csv_path = os.path.join(OUTPUT_DIR, f"{experiment_name}.csv")

    print("=" * 60)
    print("  YDLIDAR X4 Pro - Single 360deg Scan Collector")
    print("=" * 60)
    print(f"  Experiment  : {experiment_name}")
    print(f"  Port        : {PORT}")
    print(f"  Warm-up     : {WARMUP_SEC} seconds")
    print(f"  Max range   : {MAX_DIST_MM} mm")
    print(f"  Scan freq   : hardware max (~12 Hz)")
    print(f"  Output CSV  : {csv_path}")
    print(f"  Buffer mode : threaded reader (no kernel buffer overflow)")
    print("=" * 60)

    ser = serial.Serial(
        port     = PORT,
        baudrate = BAUD_RATE,
        bytesize = serial.EIGHTBITS,
        parity   = serial.PARITY_NONE,
        stopbits = serial.STOPBITS_ONE,
        timeout  = 0.05,
        rtscts   = False,
        dsrdtr   = False,
    )
    ser.rts = False
    ser.dtr = False

    # -- Send start command BEFORE doing anything else -----------------
    print("\n  Sending start scan command to LiDAR...")
    lidar_start(ser)

    # -- Start the dedicated serial reader thread ----------------------
    raw_queue  = queue.Queue()
    stop_event = threading.Event()
    reader     = threading.Thread(
        target = serial_reader_thread,
        args   = (ser, raw_queue, stop_event),
        daemon = True
    )
    reader.start()
    print("  Reader thread   : started")

    buf         = bytearray()
    scan_points = []

    try:
        # -- Phase 1: Warm up ------------------------------------------
        print(f"\n  [1/3] Warming up for {WARMUP_SEC} seconds...")
        warmup_end = time.time() + WARMUP_SEC
        while time.time() < warmup_end:
            _, buf = read_frames_from_queue(raw_queue, buf)
            buf.clear()
            remaining = warmup_end - time.time()
            print(f"        {remaining:.0f}s remaining...   ", end='\r')

        # Flush queue and buffer cleanly before collection starts
        with raw_queue.mutex:
            raw_queue.queue.clear()
        buf.clear()
        print(f"\n  [1/3] Warm-up complete.")

        # -- Phase 2: Collect exactly one revolution -------------------
        print("  [2/3] Waiting for revolution boundary and collecting...")
        revolution_count = 0

        while revolution_count < 2:
            frames, buf = read_frames_from_queue(raw_queue, buf)
            for frame in frames:
                pts, is_start = parse_frame(frame)

                if is_start:
                    revolution_count += 1
                    if revolution_count == 2:
                        # Second boundary -- one full revolution collected.
                        # Do not add this frame's points (next round).
                        break
                    else:
                        # First boundary -- reset, then include this
                        # frame's points (they open the revolution).
                        scan_points = []

                scan_points.extend(pts)

            if revolution_count >= 2:
                break

            time.sleep(0.005)

        print(f"  [3/3] Collected {len(scan_points)} raw points.")

        # -- Save raw polar CSV ----------------------------------------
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
        print("\n  Stopping LiDAR...")
        stop_event.set()
        reader.join(timeout=2.0)
        lidar_stop(ser)
        ser.close()
        print("  LiDAR stopped and port closed.")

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
