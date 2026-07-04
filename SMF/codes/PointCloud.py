r"""
YDLIDAR X4PRO - CSV Point Cloud Viewer (Static, Dark Theme)
=============================================================

PURPOSE:
  Reads a scan CSV (the same file fed into RANSAC / SMF) and renders
  a static point cloud plot in the SAME visual style as the live GUI
  (lidar_live_gui.py) -- dark theme, range circles, 30-degree spokes,
  compass labels -- so you can visually cross-check the RANSAC/SMF
  PNG outputs against the raw point cloud.

COORDINATE CONVENTION (matches live GUI and RANSAC/SMF scripts):
    0 deg = motor front = +Y axis
    90 deg = right = +X axis
    CW = positive angle direction
    x = dist * sin(angle)
    y = dist * cos(angle)

  This is the SAME convention used in ransac_line_extraction.py and
  smf_algorithm.py -- a wall that appears on the right side here will
  also appear on the right side in those outputs. No flipping.

INPUT CSV:
  Accepts either column naming style used across our scripts:
    'Angle_deg' / 'angle_deg'  and  'Distance_mm' / 'distance_mm'

INSTALL:
  pip install matplotlib numpy

RUN:
  python csv_point_cloud_viewer.py
"""

import csv
import os
import math
import numpy as np
import matplotlib.pyplot as plt

# ======================================================================
#  USER PARAMETERS
# ======================================================================

INPUT_CSV  = r"C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_9.csv"
OUTPUT_DIR = r"C:\Users\Asus\Desktop\LIDAR\SMF\PointCloud_PNGS"

MAX_RANGE_M = 6.0       # plot range in metres (matches GUI default)
POINT_SIZE  = 4         # matches GUI default point size
COLOUR_MAP  = "plasma"  # matches GUI default colour map

MIN_DIST_MM = 120
MAX_DIST_MM = 10000

# ======================================================================
#  COLOUR THEME -- identical to lidar_live_gui.py
# ======================================================================

BG       = "#07090f"
SURFACE  = "#0d1117"
BORDER   = "#30363d"
ACCENT   = "#00d4ff"
TEXT     = "#e6edf3"
MUTED    = "#8b949e"


# ======================================================================
#  CSV LOADER -- accepts either column naming convention
# ======================================================================

def load_scan_csv(filepath):
    """
    Reads angle_deg / distance_mm pairs from CSV, accepting either
    'Angle_deg'/'Distance_mm' or 'angle_deg'/'distance_mm' headers.
    Filters out points outside the valid sensor range.
    Returns (angles_deg, dists_mm) as numpy arrays.
    """
    angles = []
    dists  = []

    with open(filepath, 'r') as f:
        reader = csv.DictReader(f)
        fieldnames = reader.fieldnames
        angle_key = 'Angle_deg' if 'Angle_deg' in fieldnames else 'angle_deg'
        dist_key  = 'Distance_mm' if 'Distance_mm' in fieldnames else 'distance_mm'

        for row in reader:
            d = float(row[dist_key])
            if d < MIN_DIST_MM or d > MAX_DIST_MM:
                continue
            angles.append(float(row[angle_key]))
            dists.append(d)

    return np.array(angles), np.array(dists)


# ======================================================================
#  PLOT -- styled identically to the live GUI's _draw_grid + _update
# ======================================================================

def plot_point_cloud(angles_deg, dists_mm, output_path, title_suffix=""):
    plt.style.use('dark_background')
    fig, ax = plt.subplots(figsize=(9, 9), facecolor=BG)
    ax.set_facecolor(SURFACE)

    max_mm = MAX_RANGE_M * 1000
    ax.set_xlim(-max_mm, max_mm)
    ax.set_ylim(-max_mm, max_mm)
    ax.set_aspect('equal', adjustable='box')

    # -- Range circles every 1 m (matches GUI) ---------------------------
    for r in range(1000, int(max_mm) + 1, 1000):
        circle = plt.Circle(
            (0, 0), r,
            color=BORDER, fill=False,
            linewidth=0.7, linestyle='--', zorder=1
        )
        ax.add_patch(circle)
        ax.text(
            r * 0.707, r * 0.707,
            f"{r // 1000}m",
            color=MUTED, fontsize=7,
            fontfamily='monospace',
            ha='center', va='center', zorder=2
        )

    # -- Cross-hair through origin ----------------------------------------
    ax.axhline(0, color=BORDER, linewidth=0.7, zorder=1)
    ax.axvline(0, color=BORDER, linewidth=0.7, zorder=1)

    # -- Spoke lines every 30 degrees (CW: x=sin, y=cos) -------------------
    for deg in range(0, 360, 30):
        rad = math.radians(deg)
        sx  = max_mm * math.sin(rad)
        sy  = max_mm * math.cos(rad)
        ax.plot(
            [0, sx], [0, sy],
            color=BORDER, linewidth=0.4,
            linestyle=':', zorder=1
        )
        lx = max_mm * 1.06 * math.sin(rad)
        ly = max_mm * 1.06 * math.cos(rad)
        ax.text(
            lx, ly, f"{deg}°",
            color=MUTED, fontsize=7,
            fontfamily='monospace',
            ha='center', va='center', zorder=2
        )

    # -- Compass labels (N=front, E=right, S=rear, W=left) -----------------
    off = max_mm * 1.15
    for cx, cy, label in [
        ( 0,   off,  "N\n(Front)"),
        ( 0,  -off,  "S\n(Rear)"),
        ( off, 0,    "E\n(Right)"),
        (-off, 0,    "W\n(Left)"),
    ]:
        ax.text(
            cx, cy, label,
            color=ACCENT, fontsize=8, fontweight='bold',
            fontfamily='monospace',
            ha='center', va='center', zorder=3
        )

    # -- Axis ticks in metres ----------------------------------------------
    tick_mm = np.arange(-max_mm, max_mm + 1, 2000)
    ax.set_xticks(tick_mm)
    ax.set_yticks(tick_mm)
    ax.set_xticklabels(
        [f"{int(t // 1000)}m" for t in tick_mm], color=MUTED, fontsize=7
    )
    ax.set_yticklabels(
        [f"{int(t // 1000)}m" for t in tick_mm], color=MUTED, fontsize=7
    )
    ax.tick_params(colors=MUTED, length=3)
    for sp in ax.spines.values():
        sp.set_color(BORDER)

    ax.set_xlabel("X  [right = +,  left = -]", color=MUTED, fontsize=8)
    ax.set_ylabel("Y  [front = +,  rear = -]", color=MUTED, fontsize=8)
    ax.set_title(
        f"YDLIDAR X4PRO  -  CW+  -  0deg = Motor Front{title_suffix}",
        color=MUTED, fontsize=9, fontfamily='monospace'
    )

    # -- COORDINATE TRANSFORM -- same convention as GUI / RANSAC / SMF -----
    rad = np.radians(angles_deg)
    xs  = dists_mm * np.sin(rad)
    ys  = dists_mm * np.cos(rad)

    # -- Point cloud coloured by distance -----------------------------------
    sc = ax.scatter(
        xs, ys,
        s=POINT_SIZE,
        c=dists_mm,
        cmap=COLOUR_MAP,
        vmin=MIN_DIST_MM,
        vmax=MAX_DIST_MM,
        alpha=0.92,
        linewidths=0,
        zorder=5
    )

    cbar = fig.colorbar(sc, ax=ax, fraction=0.04, pad=0.06)
    cbar.set_label("Distance (mm)", color=MUTED, fontsize=8)
    cbar.ax.yaxis.set_tick_params(color=MUTED, labelsize=7)
    plt.setp(plt.getp(cbar.ax, 'yticklabels'), color=MUTED)

    plt.tight_layout()
    plt.savefig(output_path, dpi=150, facecolor=BG)
    plt.show()


# ======================================================================
#  MAIN
# ======================================================================

def main():
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    print("=" * 60)
    print("  CSV Point Cloud Viewer (Dark Theme, GUI Style)")
    print("=" * 60)
    print(f"  Input CSV  : {INPUT_CSV}")
    print("=" * 60)

    angles_deg, dists_mm = load_scan_csv(INPUT_CSV)
    print(f"  Loaded {len(angles_deg)} valid points.")

    base_name   = os.path.splitext(os.path.basename(INPUT_CSV))[0]
    output_path = os.path.join(OUTPUT_DIR, f"{base_name}_pointcloud.png")

    plot_point_cloud(angles_deg, dists_mm, output_path)

    print(f"  Plot saved : {output_path}")
    print("=" * 60)


if __name__ == "__main__":
    main()