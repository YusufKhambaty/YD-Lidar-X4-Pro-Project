"""
YDLIDAR X4PRO — Ranging Efficiency Analyser
============================================

PER FRAME BREAKDOWN:
  Overhead  = PH(2) + CT(1) + LSN(1) + CS(2)       = 6 bytes  (fixed)
  Ranging   = FSA(2) + LSA(2) + Distance(LSN×2)     = 4 + LSN×2 bytes

PER REVOLUTION — 3 values measured:
  1. total_bytes    = sum of all frame sizes          (overhead + ranging)
  2. ranging_bytes  = sum of (4 + LSN*2) per frame   (FSA + LSA + distances)
  3. overhead_bytes = sum of 6 per frame              (PH + CT + LSN + CS)

SUMMARY AFTER N REVOLUTIONS:
  avg of each → useful% = avg_ranging / avg_total * 100

INSTALL:
  pip install pyserial

RUN:
  python lidar_ranging_efficiency.py
"""

import serial
import time

# ─── Constants ────────────────────────────────────────────────────
BAUD_RATE      = 128000
SYNC_LOW       = 0xAA
SYNC_HIGH      = 0x55
FRAME_HDR_SIZE = 10      # PH(2)+CT(1)+LSN(1)+FSA(2)+LSA(2)+CS(2)
OVERHEAD_BYTES = 6       # PH(2)+CT(1)+LSN(1)+CS(2) — pure overhead
RANGING_FIXED  = 4       # FSA(2)+LSA(2) — always present per frame

# ─── Config ───────────────────────────────────────────────────────
PORT     = "COM3"        # ← change to your port
NUM_REVS = 500


def main():
    print("=" * 70)
    print("  YDLIDAR X4PRO — Ranging Efficiency Analyser")
    print("=" * 70)
    print(f"  Port         : {PORT}")
    print(f"  Baud rate    : {BAUD_RATE}")
    print(f"  Revolutions  : {NUM_REVS}")
    print()
    print("  Per frame byte breakdown:")
    print(f"    Overhead  = PH(2)+CT(1)+LSN(1)+CS(2)       = {OVERHEAD_BYTES} bytes (fixed)")
    print(f"    Ranging   = FSA(2)+LSA(2)+Distance(LSN×2)  = 4 + LSN×2 bytes")
    print("=" * 70)
    print()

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

    print("Connected. Waiting for data...\n")
    print(
        f"{'Rev':>5}  "
        f"{'Total(B)':>10}  "
        f"{'Ranging(B)':>12}  "
        f"{'Overhead(B)':>13}  "
        f"{'Useful%':>8}"
    )
    print("-" * 60)

    # ── Per-revolution state ───────────────────────────────────────
    buf            = bytearray()
    rev_total      = 0       # total bytes this revolution
    rev_ranging    = 0       # ranging bytes this revolution (FSA+LSA+distances)
    rev_overhead   = 0       # overhead bytes this revolution (PH+CT+LSN+CS)
    rev_start_time = None
    in_revolution  = False
    revolution_num = 0

    # ── Independent sample lists ───────────────────────────────────
    samples_total    = []    # total bytes per revolution
    samples_ranging  = []    # ranging bytes per revolution
    samples_overhead = []    # overhead bytes per revolution
    samples_useful   = []    # useful % per revolution

    try:
        while revolution_num < NUM_REVS:

            chunk = ser.read(512)
            if chunk:
                buf.extend(chunk)

            while True:

                # ── Find AA 55 sync ───────────────────────────────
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

                # ── Read LSN and compute sizes ────────────────────
                lsn            = buf[3]
                frame_size     = FRAME_HDR_SIZE + lsn * 2

                # Ranging bytes in this frame:
                #   FSA(2) + LSA(2) + Distance samples(LSN*2)
                frame_ranging  = RANGING_FIXED + lsn * 2

                # Overhead bytes in this frame:
                #   PH(2) + CT(1) + LSN(1) + CS(2)
                frame_overhead = OVERHEAD_BYTES

                if len(buf) < frame_size:
                    break

                frame = bytes(buf[:frame_size])
                buf   = buf[frame_size:]

                ct       = frame[2]
                is_start = (ct & 0x01) == 1

                if is_start:

                    if in_revolution and rev_start_time is not None:

                        revolution_num += 1

                        # ── Compute useful % for this revolution ──
                        useful_pct = (rev_ranging / rev_total * 100) \
                                      if rev_total > 0 else 0.0

                        # ── Store independently ───────────────────
                        samples_total.append(rev_total)
                        samples_ranging.append(rev_ranging)
                        samples_overhead.append(rev_overhead)
                        samples_useful.append(useful_pct)

                        print(
                            f"{revolution_num:>5}  "
                            f"{rev_total:>10}  "
                            f"{rev_ranging:>12}  "
                            f"{rev_overhead:>13}  "
                            f"{useful_pct:>8.2f}"
                        )

                        if revolution_num >= NUM_REVS:
                            break

                    # ── Reset for new revolution ──────────────────
                    rev_total      = 0
                    rev_ranging    = 0
                    rev_overhead   = 0
                    rev_start_time = time.time()
                    in_revolution  = True

                # ── Accumulate this frame into revolution totals ──
                if in_revolution:
                    rev_total    += frame_size
                    rev_ranging  += frame_ranging
                    rev_overhead += frame_overhead

    except KeyboardInterrupt:
        print("\n[Interrupted by user]")

    finally:
        ser.close()

    # ── Summary ───────────────────────────────────────────────────
    if samples_total:
        n = len(samples_total)

        avg_total    = sum(samples_total)    / n
        avg_ranging  = sum(samples_ranging)  / n
        avg_overhead = sum(samples_overhead) / n
        avg_useful   = sum(samples_useful)   / n
        avg_overhead_pct = 100 - avg_useful

        print()
        print("=" * 70)
        print(f"  SUMMARY  —  each value averaged over {n} revolutions")
        print("=" * 70)
        print(f"  Avg total bytes/revolution         : {avg_total:.1f} bytes")
        print(f"  Avg ranging bytes/revolution       : {avg_ranging:.1f} bytes")
        print(f"    ├─ FSA + LSA  (per frame × frames): included above")
        print(f"    └─ Distance samples               : included above")
        print(f"  Avg overhead bytes/revolution      : {avg_overhead:.1f} bytes")
        print()
        print(f"  Useful ranging %  (avg_ranging / avg_total) : {avg_useful:.2f} %")
        print(f"  Overhead %        (avg_overhead/ avg_total) : {avg_overhead_pct:.2f} %")
        print("=" * 70)


if __name__ == "__main__":
    main()