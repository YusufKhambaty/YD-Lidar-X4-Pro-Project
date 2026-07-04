"""
YDLIDAR X4PRO — Byte Counter Per Revolution
============================================

AVERAGING APPROACH:
  - Collect Z, F, Z*F*8, Utilization independently for every revolution
  - At the end average each parameter separately across all NUM_REVS samples
  - This is more statistically honest than deriving from avg_Z * avg_F

PARAMETERS PRINTED IN SUMMARY:
  1. Avg bytes per revolution        (Z)       averaged across N revs
  2. Avg LiDAR frequency             (F)       averaged across N revs
  3. Avg bits generated per second   (Z*F*8)   averaged across N revs
  4. Avg utilization                           averaged across N revs

INSTALL:
  pip install pyserial

RUN:
  python lidar_byte_counter.py
"""

import serial
import time

# ─── Constants ────────────────────────────────────────────────────
BAUD_RATE      = 128000
SYNC_LOW       = 0xAA
SYNC_HIGH      = 0x55
FRAME_HDR_SIZE = 10        # PH(2) + CT(1) + LSN(1) + FSA(2) + LSA(2) + CS(2)
USEFUL_BITS    = BAUD_RATE * 8 / 10   # 102,400 bits/sec after 8N1 tax

# ─── Config ───────────────────────────────────────────────────────
PORT     = "COM3"   # ← Change to your port e.g. /dev/ttyUSB0
NUM_REVS = 500       # Number of revolution samples to average over


def decode_frequency(ct):
    """
    ONLY valid for index 0 — the start frame where CT bit 0 == 1.

    Datasheet section 5.6 — CT carry information analysis:
      Index 0  (start frame) : CT = (Freq * 10) << 1
      Index 1                : CT = customer version info
      Index 2, 6-8, 13       : CT = production debug info
      Index 3                : CT = health info
      Index 4                : CT = hardware/firmware version
      Index 9-13             : CT = serial number parts

    CT bits[7:1] mean COMPLETELY DIFFERENT things for every index.
    Frequency is ONLY encoded at index 0. Never call this on other frames.

    This function self-protects: if CT bit 0 is not set (not a start frame),
    it returns None immediately instead of decoding garbage as a frequency.

    Example: CT = 0x79
      bit 0      = 1   → is_start confirmed
      bits[7:1]  = 60  → freq = 60 / 10 = 6.0 Hz
    """
    # Guard — refuse to decode if this is not a start frame
    if (ct & 0x01) != 1:
        return None

    freq_raw = ct >> 1
    if freq_raw == 0:
        return None

    return freq_raw / 10.0


def main():
    print("=" * 65)
    print("  YDLIDAR X4PRO — Byte & Frequency Counter")
    print("=" * 65)
    print(f"  Port           : {PORT}")
    print(f"  Baud rate      : {BAUD_RATE}")
    print(f"  Wire capacity  : {USEFUL_BITS:.0f} useful bits/sec  (8N1)")
    print(f"  Sampling       : {NUM_REVS} revolutions")
    print("=" * 65)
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

    print(f"Connected. Waiting for data...\n")
    print(f"{'Rev':>5}  {'Z bytes':>9}  {'F Hz':>8}  {'Z*F*8 b/s':>12}  {'Util%':>7}")
    print("-" * 55)

    # ── Per-revolution state ───────────────────────────────────────
    buf            = bytearray()
    rev_bytes      = 0
    rev_freq_hz    = None
    rev_start_time = None
    in_revolution  = False
    revolution_num = 0

    # ── Four independent sample lists — one per parameter ─────────
    samples_Z    = []    # bytes per revolution
    samples_F    = []    # frequency Hz
    samples_bits = []    # Z * F * 8  bits/sec
    samples_util = []    # utilization %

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

                lsn        = buf[3]
                frame_size = FRAME_HDR_SIZE + lsn * 2

                if len(buf) < frame_size:
                    break

                frame = bytes(buf[:frame_size])
                buf   = buf[frame_size:]

                ct       = frame[2]
                is_start = (ct & 0x01) == 1

                if is_start:

                    if in_revolution and rev_start_time is not None:

                        revolution_num += 1

                        # ── Frequency: CT decode, fallback to timing ──
                        if rev_freq_hz is not None and rev_freq_hz > 0:
                            F = rev_freq_hz
                        else:
                            elapsed = time.time() - rev_start_time
                            F = 1.0 / elapsed if elapsed > 0 else 0

                        # ── Compute all 4 parameters for this revolution ──
                        Z    = rev_bytes
                        bits = Z * F * 8
                        util = (bits / USEFUL_BITS) * 100

                        # ── Store each independently ──────────────
                        samples_Z.append(Z)
                        samples_F.append(F)
                        samples_bits.append(bits)
                        samples_util.append(util)

                        print(
                            f"{revolution_num:>5}  "
                            f"{Z:>9.0f}  "
                            f"{F:>8.1f}  "
                            f"{bits:>12.0f}  "
                            f"{util:>7.1f}"
                        )

                        if revolution_num >= NUM_REVS:
                            break

                    # ── Decode freq for the revolution about to begin ──
                    rev_freq_hz    = decode_frequency(ct)
                    rev_bytes      = 0
                    rev_start_time = time.time()
                    in_revolution  = True

                if in_revolution:
                    rev_bytes += frame_size

    except KeyboardInterrupt:
        print("\n[Interrupted by user]")

    finally:
        ser.close()

    # ── Summary — each parameter averaged independently ───────────
    if samples_Z:
        n = len(samples_Z)

        avg_Z    = sum(samples_Z)    / n
        avg_F    = sum(samples_F)    / n
        avg_bits = sum(samples_bits) / n
        avg_util = sum(samples_util) / n

        if avg_util < 80:
            verdict = "COMFORTABLE — plenty of headroom"
        elif avg_util < 100:
            verdict = "TIGHT — small margin, monitor closely"
        else:
            verdict = "OVERLOADED — data will queue/lag"

        print()
        print("=" * 65)
        print(f"  SUMMARY  —  each parameter averaged over {n} revolutions")
        print("=" * 65)
        print(f"  1. Avg bytes/revolution   (Z)     : {avg_Z:.1f} bytes")
        print(f"  2. Avg frequency          (F)     : {avg_F:.2f} Hz")
        print(f"  3. Avg bits/sec           (Z*F*8) : {avg_bits:.0f} bits/sec")
        print(f"  4. Wire capacity          (8N1)   : {USEFUL_BITS:.0f} bits/sec")
        print(f"     Avg utilization                : {avg_util:.1f} %")
        print(f"     Verdict                        : {verdict}")
        print("=" * 65)


if __name__ == "__main__":
    main()