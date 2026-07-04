r"""
YDLIDAR X4PRO — Surface Reflectance Sampler
=============================================

WHAT THIS DOES:
  For each revolution, collects all distance points falling in the
  angular window, averages them into one sample, and immediately
  writes that sample to CSV. Stops after NUM_SAMPLES are collected.

  One sample = mean of all points in angular window for one revolution.

CSV OUTPUT:
  {OUTPUT_DIR}\{EXPERIMENT_NAME}_{YYYYMMDD_HHMMSS}.csv
  Example: C:\Users\Asus\Desktop\LIDAR\calib\red_3000_20260606_182913.csv
  Columns: sample_num, distance_mm

NAMING CONVENTION:
  EXPERIMENT_NAME = "{colour}_{true_distance_mm}"
  Example: red_120  ->  colour=red, true distance=120mm
  The analyser extracts colour and true distance from this name.

MEMORY / DATA SAFETY:
  - OS serial buffer increased to 65536 bytes to prevent overflow
  - Every sample written and flushed immediately - no batching
  - If script crashes at sample 743, you have 742 safe samples on disk

INSTALL:
  pip install pyserial

RUN:
  python surface_sampler.py
"""

import serial
import struct
import math
import csv
import time
import os
from datetime import datetime

# ======================================================================
#  USER PARAMETERS - change these before every run
# ======================================================================

PORT            = "COM3"      # Serial port e.g. /dev/ttyUSB0
ANGLE_MIN       = 356         # Angular window start (degrees)
ANGLE_MAX       = 4           # Angular window end (degrees)
NUM_SAMPLES     = 1500         # Number of revolution samples to collect
EXPERIMENT_NAME = "gold_5000"   # Format: {colour}_{true_distance_mm}
                                # Examples: red_120, blue_692, aluminum_1192

# Folder where CSV files are saved
OUTPUT_DIR      = r"C:\Users\Asus\Desktop\LIDAR"

# ======================================================================
#  CONSTANTS - do not change
# ======================================================================

BAUD_RATE      = 128000
SYNC_LOW       = 0xAA
SYNC_HIGH      = 0x55
FRAME_HDR_SIZE = 10           # PH(2)+CT(1)+LSN(1)+FSA(2)+LSA(2)+CS(2)
ANGLE_CORR_A   = 21.8
ANGLE_CORR_B   = 155.3
MIN_DIST_MM    = 120
MAX_DIST_MM    = 10000


# ======================================================================
#  ANGLE CORRECTION
# ======================================================================

def level2_correction(dist_mm):
    """
    Datasheet section 5.4 optical angle correction.
    Applied per point based on its measured distance.
    Returns correction in degrees.
    """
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
    Parse one complete LiDAR frame.
    Returns list of (angle_deg, dist_mm) for all valid points.
    Returns empty list if frame is malformed or fails validation.
    """
    if len(raw) < FRAME_HDR_SIZE:
        return []
    if raw[0] != SYNC_LOW or raw[1] != SYNC_HIGH:
        return []

    lsn = raw[3]
    if lsn == 0:
        return []
    if len(raw) < FRAME_HDR_SIZE + lsn * 2:
        return []

    fsa_raw = struct.unpack_from('<H', raw, 4)[0]
    lsa_raw = struct.unpack_from('<H', raw, 6)[0]

    if (fsa_raw & 1) != 1 or (lsa_raw & 1) != 1:
        return []

    angle_fsa = (fsa_raw >> 1) / 64.0
    angle_lsa = (lsa_raw >> 1) / 64.0

    diff = angle_lsa - angle_fsa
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
        angle_final = (angle_raw + level2_correction(dist)) % 360.0

        points.append((angle_final, dist))

    return points


# ======================================================================
#  MAIN
# ======================================================================

def main():

    # -- Ensure output directory exists ---------------------------------
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    # -- Auto-generate CSV filename --------------------------------------
    run_timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_filename  = f"{EXPERIMENT_NAME}_{run_timestamp}.csv"
    output_csv    = os.path.join(OUTPUT_DIR, csv_filename)

    print("=" * 60)
    print("  YDLIDAR X4PRO - Surface Reflectance Sampler")
    print("=" * 60)
    print(f"  Experiment      : {EXPERIMENT_NAME}")
    print(f"  Port            : {PORT}")
    print(f"  Angular window  : {ANGLE_MIN} deg to {ANGLE_MAX} deg")
    print(f"  Samples target  : {NUM_SAMPLES}")
    print(f"  Output folder   : {OUTPUT_DIR}")
    print(f"  Output CSV      : {csv_filename}")
    print("=" * 60)
    print()

    # -- Open serial port -------------------------------------------------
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

    # -- Increase OS serial buffer to prevent overflow ---------------------
    # Default is 4096 bytes on Windows - at 128000 baud this fills
    # in ~320ms. 65536 bytes gives ~5 seconds of headroom.
    try:
        ser.set_buffer_size(rx_size=65536)
        print("  Serial buffer   : 65536 bytes (overflow protection ON)")
    except Exception:
        print("  Serial buffer   : default (set_buffer_size not supported)")
    print()

    # -- Open CSV - write header immediately --------------------------------
    csv_file   = open(output_csv, 'w', newline='')
    csv_writer = csv.writer(csv_file)
    csv_writer.writerow(['sample_num', 'distance_mm'])
    csv_file.flush()

    print(f"  {'Sample':>8}  {'Distance (mm)':>16}  {'Window pts':>12}")
    print("  " + "-" * 42)

    # -- State -----------------------------------------------------------
    buf           = bytearray()
    in_revolution = False
    rev_points    = []          # all points accumulated in current revolution
    sample_count  = 0
    empty_window  = 0
    total_revs    = 0

    try:
        while sample_count < NUM_SAMPLES:

            # -- Read bytes from serial -----------------------------------
            chunk = ser.read(512)
            if chunk:
                buf.extend(chunk)

            # -- Parse as many complete frames as possible -----------------
            while True:

                # Find AA 55 sync word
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

                frame = bytes(buf[:frame_size])
                buf   = buf[frame_size:]

                ct       = frame[2]
                is_start = (ct & 0x01) == 1

                # -- Revolution boundary ------------------------------------
                if is_start:

                    if in_revolution:
                        total_revs += 1

                        # Filter points to angular window
                        # Handle wraparound (e.g. 356 to 4 crosses zero)
                        if ANGLE_MIN <= ANGLE_MAX:
                            window_pts = [
                                d for (a, d) in rev_points
                                if ANGLE_MIN <= a <= ANGLE_MAX
                            ]
                        else:
                            window_pts = [
                                d for (a, d) in rev_points
                                if a >= ANGLE_MIN or a <= ANGLE_MAX
                            ]

                        if window_pts:
                            # One sample = mean of all window points this revolution
                            rev_mean     = sum(window_pts) / len(window_pts)
                            sample_count += 1

                            # Write immediately and flush - no data lost on crash
                            csv_writer.writerow([
                                sample_count,
                                f"{rev_mean:.6f}"
                            ])
                            csv_file.flush()

                            print(
                                f"  {sample_count:>8}  "
                                f"{rev_mean:>16.6f}  "
                                f"{len(window_pts):>12}",
                                end='\r'
                            )

                            if sample_count >= NUM_SAMPLES:
                                break

                        else:
                            empty_window += 1
                            if empty_window % 10 == 1:
                                print(
                                    f"\n  WARNING: No points in window "
                                    f"{ANGLE_MIN} deg-{ANGLE_MAX} deg "
                                    f"for {empty_window} revolutions. "
                                    f"Is target at this angle?"
                                )

                    # Reset for new revolution
                    rev_points    = []
                    in_revolution = True

                # Accumulate all points from this frame into revolution
                if in_revolution:
                    rev_points.extend(parse_frame(frame))

    except KeyboardInterrupt:
        print(f"\n\n  [Stopped by user at sample {sample_count}]")

    finally:
        csv_file.close()
        ser.close()

    print()
    print()
    print("=" * 60)
    print(f"  DONE")
    print(f"  Samples collected : {sample_count} / {NUM_SAMPLES}")
    print(f"  Revolutions seen  : {total_revs}")
    print(f"  Empty windows     : {empty_window}")
    print(f"  CSV saved to      : {output_csv}")
    print("=" * 60)


if __name__ == "__main__":
    main()