"""
YDLIDAR X4PRO — Live 2D Point Cloud GUI  v3
=============================================

THREE BUGS FIXED:
  FIX 1: RTS=False, DTR=False on serial open  → motor runs at full speed
  FIX 2: Cartesian XY display                 → matches company software
  FIX 3: CW coordinate transform              → x=dist*sin(θ), y=dist*cos(θ)

Orientation (datasheet §2.7):
  0°=motor front(+Y)  90°=right(+X)  180°=rear(-Y)  270°=left(-X)
  CW = positive angle direction

Install: pip install pyserial matplotlib numpy
Run:     python lidar_live_gui.py
"""

import serial
import struct
import math
import threading
import collections
import time
import tkinter as tk
from tkinter import ttk, messagebox
import numpy as np
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.animation as animation

# ══════════════════════════════════════════════════════════════════
#  DATASHEET CONSTANTS
# ══════════════════════════════════════════════════════════════════
BAUD_RATE      = 128000
MIN_DIST_MM    = 120
MAX_DIST_MM    = 10000
ANGLE_CORR_A   = 21.8      # optical geometry constant
ANGLE_CORR_B   = 155.3     # optical geometry constant (mm)
SYNC_LOW       = 0xAA
SYNC_HIGH      = 0x55
FRAME_HDR_SIZE = 10         # PH(2)+CT(1)+LSN(1)+FSA(2)+LSA(2)+CS(2)

# ══════════════════════════════════════════════════════════════════
#  COLOUR THEME
# ══════════════════════════════════════════════════════════════════
BG       = "#07090f"
SURFACE  = "#0d1117"
SURFACE2 = "#161b22"
SURFACE3 = "#1c2333"
BORDER   = "#30363d"
ACCENT   = "#00d4ff"
GREEN    = "#3fb950"
ORANGE   = "#f0883e"
YELLOW   = "#ffd166"
RED      = "#ff6b6b"
TEXT     = "#e6edf3"
MUTED    = "#8b949e"

# ══════════════════════════════════════════════════════════════════
#  SHARED STATE
# ══════════════════════════════════════════════════════════════════
latest_scan = []
scan_lock   = threading.Lock()

ring_buf  = collections.deque(maxlen=131072)
ring_lock = threading.Lock()

stats = dict(
    points=0, min_mm=0, max_mm=0, mean_mm=0,
    freq_hz=0.0, packets=0, rounds=0,
    status="Disconnected"
)
stats_lock = threading.Lock()


# ══════════════════════════════════════════════════════════════════
#  PROTOCOL HELPERS
# ══════════════════════════════════════════════════════════════════
def level2_correction(dist_mm):
    """
    Angle correction — datasheet section 5.4:
    AngCorrect = atan( 21.8 * (155.3 - dist) / (155.3 * dist) )
    Returns degrees.
    """
    if dist_mm == 0:
        return 0.0
    return math.degrees(
        math.atan(
            (ANGLE_CORR_A * (ANGLE_CORR_B - dist_mm))
            / (ANGLE_CORR_B * dist_mm)
        )
    )


def parse_frame(raw, filter_is=True):
    """
    Parse one complete scan frame.
    Returns ([(angle_deg, dist_mm), ...], freq_hz_or_None)
    """
    if len(raw) < FRAME_HDR_SIZE:
        return [], None
    if raw[0] != SYNC_LOW or raw[1] != SYNC_HIGH:
        return [], None

    ct  = raw[2]
    lsn = raw[3]
    if lsn == 0:
        return [], None
    if len(raw) < FRAME_HDR_SIZE + lsn * 2:
        return [], None

    fsa_raw = struct.unpack_from('<H', raw, 4)[0]
    lsa_raw = struct.unpack_from('<H', raw, 6)[0]

    # Parity bit (LSB) must be 1 on both angle words
    if (fsa_raw & 1) != 1 or (lsa_raw & 1) != 1:
        return [], None

    # Level 1: raw angles
    angle_fsa = (fsa_raw >> 1) / 64.0
    angle_lsa = (lsa_raw >> 1) / 64.0

    # CW angular span — handle 360°/0° wraparound
    diff = angle_lsa - angle_fsa
    if diff < 0:
        diff += 360.0

    is_start = (ct & 0x01) == 1
    freq_hz  = ((ct >> 1) / 10.0) if is_start else None

    points = []
    for i in range(lsn):
        si_raw = struct.unpack_from('<H', raw, FRAME_HDR_SIZE + i * 2)[0]
        IS     = si_raw & 0x0003    # interference flag
        dist   = si_raw >> 2        # distance in mm

        if filter_is and IS != 0:
            continue
        if dist < MIN_DIST_MM or dist > MAX_DIST_MM:
            continue

        # Level 1: interpolate angle
        if lsn == 1:
            angle_raw = angle_fsa
        else:
            angle_raw = angle_fsa + (diff / (lsn - 1)) * i

        # Level 2: angle correction
        angle_final = (angle_raw + level2_correction(dist)) % 360.0
        points.append((angle_final, dist))

    return points, freq_hz


# ══════════════════════════════════════════════════════════════════
#  BACKGROUND THREADS
# ══════════════════════════════════════════════════════════════════
def serial_reader(port_obj, stop_evt):
    """Reads raw bytes from serial → ring_buf."""
    while not stop_evt.is_set():
        try:
            chunk = port_obj.read(512)
            if chunk:
                with ring_lock:
                    ring_buf.extend(chunk)
        except serial.SerialException:
            with stats_lock:
                stats["status"] = "Serial Error"
            break


def stream_parser(stop_evt, filter_ref):
    """
    Consumes ring_buf → complete frames → 360° scan rounds → latest_scan.
    filter_ref is a list[bool] so GUI can toggle live without reconnecting.
    """
    global latest_scan
    work      = bytearray()
    cur_round = []
    pkts      = 0
    rounds    = 0
    last_freq = 0.0

    while not stop_evt.is_set():

        with ring_lock:
            if ring_buf:
                work.extend(ring_buf)
                ring_buf.clear()

        if len(work) < 2:
            time.sleep(0.001)
            continue

        # Find AA 55 sync
        pos = -1
        for i in range(len(work) - 1):
            if work[i] == SYNC_LOW and work[i + 1] == SYNC_HIGH:
                pos = i
                break

        if pos < 0:
            work = work[-1:]        # keep last byte — might be first sync byte
            time.sleep(0.001)
            continue

        if pos > 0:
            work = work[pos:]       # discard garbage before sync

        if len(work) < FRAME_HDR_SIZE:
            time.sleep(0.001)
            continue

        lsn   = work[3]
        total = FRAME_HDR_SIZE + lsn * 2

        if len(work) < total:
            time.sleep(0.001)
            continue

        frame = bytes(work[:total])
        work  = work[total:]

        pts, freq = parse_frame(frame, filter_ref[0])
        pkts += 1
        if freq is not None:
            last_freq = freq

        is_start = (frame[2] & 0x01) == 1

        if is_start:
            # Publish completed round
            if cur_round:
                rounds += 1
                ds = [p[1] for p in cur_round]
                with scan_lock:
                    latest_scan = cur_round.copy()
                with stats_lock:
                    stats.update(
                        points  = len(cur_round),
                        min_mm  = int(min(ds)),
                        max_mm  = int(max(ds)),
                        mean_mm = int(sum(ds) / len(ds)),
                        freq_hz = last_freq,
                        packets = pkts,
                        rounds  = rounds,
                        status  = "Live",
                    )
            cur_round = []

        cur_round.extend(pts)


# ══════════════════════════════════════════════════════════════════
#  GUI
# ══════════════════════════════════════════════════════════════════
class App:
    def __init__(self, root):
        self.root       = root
        self.port_obj   = None
        self.stop_evt   = threading.Event()
        self.filter_ref = [True]

        self._build_window()
        self._build_sidebar()
        self._build_plot()
        self._start_anim()
        root.protocol("WM_DELETE_WINDOW", self._on_close)

    # ──────────────────────────────────────────────────────────────
    #  WINDOW SKELETON
    # ──────────────────────────────────────────────────────────────
    def _build_window(self):
        self.root.title("YDLIDAR X4PRO  ·  Live Point Cloud")
        self.root.configure(bg=BG)
        self.root.geometry("1200x800")
        self.root.minsize(960, 680)

        # Header bar
        hdr = tk.Frame(self.root, bg=SURFACE, height=50)
        hdr.pack(fill=tk.X)
        hdr.pack_propagate(False)

        tk.Label(hdr, text="YDLIDAR X4PRO",
                 bg=SURFACE, fg=ACCENT,
                 font=("Segoe UI", 14, "bold")
                 ).pack(side=tk.LEFT, padx=18, pady=12)

        tk.Label(hdr, text="Live 2D Point Cloud Visualiser",
                 bg=SURFACE, fg=MUTED,
                 font=("Segoe UI", 10)
                 ).pack(side=tk.LEFT)

        self._status_lbl = tk.Label(
            hdr, text="● Disconnected",
            bg=SURFACE, fg=RED,
            font=("Courier New", 10, "bold"))
        self._status_lbl.pack(side=tk.RIGHT, padx=20)

        # Body
        body = tk.Frame(self.root, bg=BG)
        body.pack(fill=tk.BOTH, expand=True)

        self._sidebar = tk.Frame(body, bg=SURFACE, width=245)
        self._sidebar.pack(side=tk.LEFT, fill=tk.Y, padx=(8, 4), pady=8)
        self._sidebar.pack_propagate(False)

        self._plot_frame = tk.Frame(body, bg=BG)
        self._plot_frame.pack(side=tk.LEFT, fill=tk.BOTH,
                              expand=True, padx=(4, 8), pady=8)

    # ──────────────────────────────────────────────────────────────
    #  SIDEBAR HELPERS
    # ──────────────────────────────────────────────────────────────
    def _section(self, text):
        tk.Label(self._sidebar, text=text,
                 bg=SURFACE2, fg=ACCENT,
                 font=("Segoe UI", 8, "bold"),
                 anchor='w', padx=10, pady=5
                 ).pack(fill=tk.X, pady=(10, 2))

    def _lbl(self, text):
        tk.Label(self._sidebar, text=text,
                 bg=SURFACE, fg=MUTED,
                 font=("Segoe UI", 9), anchor='w'
                 ).pack(fill=tk.X, padx=12, pady=(5, 0))

    # ──────────────────────────────────────────────────────────────
    #  SIDEBAR CONTENT
    # ──────────────────────────────────────────────────────────────
    def _build_sidebar(self):
        s = self._sidebar

        # ── CONNECTION ────────────────────────────────────────────
        self._section("  CONNECTION")
        self._lbl("Serial Port")

        self._port_var = tk.StringVar(value="COM3")
        tk.Entry(s, textvariable=self._port_var,
                 bg=SURFACE3, fg=TEXT,
                 insertbackground=ACCENT,
                 relief=tk.FLAT,
                 font=("Courier New", 10), bd=5
                 ).pack(fill=tk.X, padx=12, pady=3)

        tk.Label(s, text=f"Baud: {BAUD_RATE}  (fixed)",
                 bg=SURFACE, fg=MUTED,
                 font=("Segoe UI", 8), anchor='w'
                 ).pack(fill=tk.X, padx=12)

        # Motor fix indicator
        tk.Label(s, text="✓ RTS=OFF  DTR=OFF  (motor speed fix)",
                 bg=SURFACE, fg=GREEN,
                 font=("Segoe UI", 8), anchor='w'
                 ).pack(fill=tk.X, padx=12, pady=(2, 0))

        self._conn_btn = tk.Button(
            s, text="▶  CONNECT",
            bg=ACCENT, fg=BG,
            font=("Segoe UI", 10, "bold"),
            relief=tk.FLAT, cursor="hand2",
            activebackground="#00aad4",
            command=self._on_connect)
        self._conn_btn.pack(fill=tk.X, padx=12, pady=(8, 2))

        self._disc_btn = tk.Button(
            s, text="■  DISCONNECT",
            bg=SURFACE3, fg=RED,
            font=("Segoe UI", 10, "bold"),
            relief=tk.FLAT, cursor="hand2",
            state=tk.DISABLED,
            command=self._on_disconnect)
        self._disc_btn.pack(fill=tk.X, padx=12, pady=(2, 6))

        # ── DISPLAY ───────────────────────────────────────────────
        self._section("  DISPLAY")

        self._filter_var = tk.BooleanVar(value=True)
        tk.Checkbutton(s, text="Filter interference (IS≠0)",
                       variable=self._filter_var,
                       bg=SURFACE, fg=TEXT,
                       selectcolor=SURFACE3,
                       activebackground=SURFACE,
                       font=("Segoe UI", 9),
                       command=lambda:
                           self.filter_ref.__setitem__(0, self._filter_var.get())
                       ).pack(anchor='w', padx=12, pady=4)

        self._lbl("Point size")
        self._pt_size = tk.IntVar(value=4)
        tk.Scale(s, from_=1, to=15,
                 orient=tk.HORIZONTAL,
                 variable=self._pt_size,
                 bg=SURFACE, fg=TEXT,
                 troughcolor=SURFACE3,
                 highlightthickness=0,
                 font=("Segoe UI", 8)
                 ).pack(fill=tk.X, padx=12)

        self._lbl("Max range (m)")
        self._max_range = tk.DoubleVar(value=6.0)
        tk.Scale(s, from_=1, to=10,
                 resolution=0.5,
                 orient=tk.HORIZONTAL,
                 variable=self._max_range,
                 bg=SURFACE, fg=TEXT,
                 troughcolor=SURFACE3,
                 highlightthickness=0,
                 font=("Segoe UI", 8)
                 ).pack(fill=tk.X, padx=12)

        self._lbl("Colour map")
        self._cmap = tk.StringVar(value="plasma")
        ttk.Combobox(s, textvariable=self._cmap,
                     values=["plasma", "viridis", "inferno",
                             "cool", "spring", "RdYlGn", "turbo"],
                     state="readonly",
                     font=("Segoe UI", 9)
                     ).pack(fill=tk.X, padx=12, pady=3)

        # ── LIVE STATS ────────────────────────────────────────────
        self._section("  LIVE STATS")
        self._stat_vars = {}
        for lbl, key, unit in [
            ("Points",    "points",  "pts"),
            ("Min dist",  "min_mm",  "mm"),
            ("Max dist",  "max_mm",  "mm"),
            ("Mean dist", "mean_mm", "mm"),
            ("Scan freq", "freq_hz", "Hz"),
            ("Packets",   "packets", ""),
            ("Rounds",    "rounds",  ""),
        ]:
            row = tk.Frame(s, bg=SURFACE)
            row.pack(fill=tk.X, padx=12, pady=1)
            tk.Label(row, text=lbl + ":",
                     bg=SURFACE, fg=MUTED,
                     font=("Segoe UI", 8),
                     anchor='w', width=12
                     ).pack(side=tk.LEFT)
            v = tk.StringVar(value="—")
            self._stat_vars[key] = (v, unit)
            tk.Label(row, textvariable=v,
                     bg=SURFACE, fg=GREEN,
                     font=("Courier New", 9),
                     anchor='e'
                     ).pack(side=tk.RIGHT)

        # ── ORIENTATION NOTE ──────────────────────────────────────
        self._section("  ORIENTATION  (datasheet §2.7)")
        tk.Label(s,
                 text=" 0° = Motor Front → +Y (top)\n"
                      "90° = Right       → +X\n"
                      "CW  = Positive direction\n"
                      "x = dist·sin(θ)\n"
                      "y = dist·cos(θ)",
                 bg=SURFACE, fg=YELLOW,
                 font=("Courier New", 8),
                 justify=tk.LEFT, anchor='w', padx=8
                 ).pack(fill=tk.X, pady=4)

    # ──────────────────────────────────────────────────────────────
    #  PLOT  — Cartesian XY with range circles
    # ──────────────────────────────────────────────────────────────
    def _build_plot(self):
        plt.style.use('dark_background')
        self._fig = plt.Figure(figsize=(7.5, 7.5), facecolor=BG)
        self._ax  = self._fig.add_subplot(111, facecolor=SURFACE)
        self._fig.subplots_adjust(
            left=0.09, right=0.97,
            top=0.94, bottom=0.08)

        self._draw_grid(first_time=True)

        self._canvas = FigureCanvasTkAgg(self._fig, master=self._plot_frame)
        self._canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _draw_grid(self, first_time=False):
        ax     = self._ax
        max_mm = (self._max_range.get()
                  if hasattr(self, '_max_range') else 6.0) * 1000

        if not first_time:
            ax.cla()

        ax.set_facecolor(SURFACE)
        ax.set_xlim(-max_mm, max_mm)
        ax.set_ylim(-max_mm, max_mm)
        ax.set_aspect('equal', adjustable='box')

        # Range circles every 1 m
        for r in range(1000, int(max_mm) + 1, 1000):
            circle = plt.Circle(
                (0, 0), r,
                color=BORDER, fill=False,
                linewidth=0.7, linestyle='--', zorder=1)
            ax.add_patch(circle)
            # Distance label at 45° bearing  (CW: x=sin45, y=cos45)
            ax.text(r * 0.707, r * 0.707,
                    f"{r // 1000}m",
                    color=MUTED, fontsize=7,
                    fontfamily='monospace',
                    ha='center', va='center', zorder=2)

        # Cross-hair through origin
        ax.axhline(0, color=BORDER, linewidth=0.7, zorder=1)
        ax.axvline(0, color=BORDER, linewidth=0.7, zorder=1)

        # Spoke lines every 30°  (CW: x=sin, y=cos)
        for deg in range(0, 360, 30):
            rad = math.radians(deg)
            sx  = max_mm * math.sin(rad)
            sy  = max_mm * math.cos(rad)
            ax.plot([0, sx], [0, sy],
                    color=BORDER, linewidth=0.4,
                    linestyle=':', zorder=1)
            lx = max_mm * 1.06 * math.sin(rad)
            ly = max_mm * 1.06 * math.cos(rad)
            ax.text(lx, ly, f"{deg}°",
                    color=MUTED, fontsize=7,
                    fontfamily='monospace',
                    ha='center', va='center', zorder=2)

        # Compass labels
        # N=0°=+Y(front)  E=90°=+X(right)  S=180°=-Y(rear)  W=270°=-X(left)
        off = max_mm * 1.15
        for cx, cy, label in [
            ( 0,    off,  "N\n(Front)"),
            ( 0,   -off,  "S\n(Rear)"),
            ( off,  0,    "E\n(Right)"),
            (-off,  0,    "W\n(Left)"),
        ]:
            ax.text(cx, cy, label,
                    color=ACCENT, fontsize=8, fontweight='bold',
                    fontfamily='monospace',
                    ha='center', va='center', zorder=3)

        # Axis tick labels in metres
        tick_mm = np.arange(-max_mm, max_mm + 1, 2000)
        ax.set_xticks(tick_mm)
        ax.set_yticks(tick_mm)
        ax.set_xticklabels(
            [f"{int(t // 1000)}m" for t in tick_mm],
            color=MUTED, fontsize=7)
        ax.set_yticklabels(
            [f"{int(t // 1000)}m" for t in tick_mm],
            color=MUTED, fontsize=7)
        ax.tick_params(colors=MUTED, length=3)
        for sp in ax.spines.values():
            sp.set_color(BORDER)

        ax.set_xlabel("X  [right = +,  left = −]",
                      color=MUTED, fontsize=8)
        ax.set_ylabel("Y  [front = +,  rear = −]",
                      color=MUTED, fontsize=8)
        ax.set_title(
            "YDLIDAR X4PRO  ·  CW+  ·  0° = Motor Front",
            color=MUTED, fontsize=9, fontfamily='monospace')

    # ──────────────────────────────────────────────────────────────
    #  ANIMATION
    # ──────────────────────────────────────────────────────────────
    def _start_anim(self):
        self._anim = animation.FuncAnimation(
            self._fig, self._update,
            interval=100, blit=False,
            cache_frame_data=False)

    def _update(self, _frame):
        # Pull latest data
        with scan_lock:
            scan = latest_scan.copy()
        with stats_lock:
            s = stats.copy()

        # Status label
        cfg = {
            "Live"        : (f"● Live  {s['freq_hz']:.1f} Hz", GREEN),
            "Reading"     : ("● Connecting...",                 YELLOW),
            "Serial Error": ("● Serial Error",                  ORANGE),
        }
        txt, col = cfg.get(s["status"], ("● Disconnected", RED))
        self._status_lbl.config(text=txt, fg=col)

        # Stat labels
        for key, (var, unit) in self._stat_vars.items():
            val = s.get(key, 0)
            var.set(f"{val:.1f} {unit}"
                    if isinstance(val, float) else f"{val} {unit}")

        if not scan:
            return

        # ── COORDINATE TRANSFORM ──────────────────────────────────
        # Datasheet §2.7: CW positive, 0° = motor front
        # Same as compass bearing → XY:
        #   x =  dist * sin(θ)    right  = +X
        #   y =  dist * cos(θ)    front  = +Y
        angles = np.radians([p[0] for p in scan])
        dists  = np.array([p[1] for p in scan])
        xs     = dists * np.sin(angles)
        ys     = dists * np.cos(angles)

        # Redraw grid + points
        max_mm = self._max_range.get() * 1000
        self._draw_grid(first_time=False)
        self._ax.set_xlim(-max_mm, max_mm)
        self._ax.set_ylim(-max_mm, max_mm)

        # LiDAR origin dot
        self._ax.plot(0, 0, 'o',
                      color=ORANGE, markersize=9, zorder=10,
                      markeredgecolor='white', markeredgewidth=0.5)

        # Point cloud coloured by distance
        self._ax.scatter(
            xs, ys,
            s=self._pt_size.get(),
            c=dists,
            cmap=self._cmap.get(),
            vmin=MIN_DIST_MM,
            vmax=MAX_DIST_MM,
            alpha=0.92,
            linewidths=0,
            zorder=5)

        self._canvas.draw_idle()

    # ──────────────────────────────────────────────────────────────
    #  CONNECT / DISCONNECT
    # ──────────────────────────────────────────────────────────────
    def _on_connect(self):
        port = self._port_var.get().strip()
        if not port:
            messagebox.showerror(
                "Error",
                "Enter a serial port (e.g. COM3 or /dev/ttyUSB0)")
            return

        try:
            self.port_obj = serial.Serial(
                port     = port,
                baudrate = BAUD_RATE,
                bytesize = serial.EIGHTBITS,
                parity   = serial.PARITY_NONE,
                stopbits = serial.STOPBITS_ONE,
                timeout  = 1.0,
                rtscts   = False,   # FIX 1a: no HW flow control
                dsrdtr   = False,   # FIX 1b: no DSR/DTR
            )
            # FIX 1c: drive both lines LOW explicitly
            # LOW on M_CTR = higher motor speed (inverse per datasheet)
            self.port_obj.rts = False
            self.port_obj.dtr = False

        except serial.SerialException as e:
            messagebox.showerror("Connection Failed",
                                 f"Cannot open {port}:\n{e}")
            return

        self.stop_evt.clear()

        threading.Thread(
            target=serial_reader,
            args=(self.port_obj, self.stop_evt),
            daemon=True, name="SerialReader"
        ).start()

        threading.Thread(
            target=stream_parser,
            args=(self.stop_evt, self.filter_ref),
            daemon=True, name="StreamParser"
        ).start()

        self._conn_btn.config(state=tk.DISABLED)
        self._disc_btn.config(state=tk.NORMAL)
        with stats_lock:
            stats["status"] = "Reading"

    def _on_disconnect(self):
        self.stop_evt.set()
        if self.port_obj and self.port_obj.is_open:
            self.port_obj.close()
        self._conn_btn.config(state=tk.NORMAL)
        self._disc_btn.config(state=tk.DISABLED)
        with stats_lock:
            stats["status"] = "Disconnected"

    def _on_close(self):
        self.stop_evt.set()
        if self.port_obj and self.port_obj.is_open:
            self.port_obj.close()
        self.root.destroy()


# ══════════════════════════════════════════════════════════════════
#  ENTRY POINT
# ══════════════════════════════════════════════════════════════════
def main():
    root = tk.Tk()

    style = ttk.Style(root)
    style.theme_use('clam')
    style.configure("TCombobox",
                    fieldbackground=SURFACE3,
                    background=SURFACE3,
                    foreground=TEXT,
                    arrowcolor=ACCENT,
                    bordercolor=BORDER,
                    lightcolor=BORDER,
                    darkcolor=BORDER)

    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()