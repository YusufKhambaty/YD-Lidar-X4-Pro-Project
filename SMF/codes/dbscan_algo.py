r"""
DBSCAN Clustering for 2D LiDAR Scans
Option A — Pure Density-Based Clustering
=========================================

THEORY REFERENCE:
  Ester, M. et al. (1996) "A Density-Based Algorithm for Discovering
  Clusters in Large Spatial Databases with Noise." KDD-96.

PURPOSE:
  Implements DBSCAN exactly as described in the paper.
  No line fitting is applied. Each dense group of points becomes a
  labelled cluster, shown as a distinct colour. Isolated points
  (sparse noise / stray reflections) are shown in grey.

  This is useful to see how the scan naturally partitions into
  density regions BEFORE any geometric fitting — walls appear as
  large dense clusters, small objects as small clusters, and
  genuine noise as grey unassigned points.

COORDINATE CONVENTION (matches live GUI, SMF, RANSAC):
    x = dist * sin(angle)   right  = +X
    y = dist * cos(angle)   front  = +Y
    0 deg = motor front     CW = positive

PIPELINE:
  PRE-PROCESSING (untimed):
    1. Read raw (angle_deg, distance_mm) from CSV
       accepts both Angle_deg/angle_deg column naming
    2. Calibrate: d_cal = K_CALIB * d_raw + B_CALIB
    3. Convert to Cartesian (GUI convention)
    4. Build full pairwise Euclidean distance matrix

  EPSILON DETERMINATION (untimed):
    5. Compute MINPTS-dist for every point
       (distance to each point's MINPTS-th nearest neighbour)
    6. Sort all values descending — this is the k-dist graph
    7. Find the knee of the graph algorithmically
       (point of maximum perpendicular distance from the line
       connecting the first and last values of the normalised curve)
    8. Set Eps = value at the knee
       If EPS_OVERRIDE is not None, skip steps 5-8 and use it directly
    9. Save k-dist graph as PNG

  TIMED CORE — DBSCAN:
    10. For each unvisited point p:
          find all points within Eps (Eps-neighbourhood of p)
          if count >= MinPts: p is a core point, expand cluster
          else:               mark p as noise (may become border later)
    11. Cluster expansion follows density-reachability chains
        per the paper's expandCluster procedure exactly
    12. Any point never absorbed into a cluster stays as noise

  POST-PROCESSING (untimed):
    13. Save cluster plot PNG (each cluster distinct colour, noise grey)
    14. Save MD report

OUTPUT:
  C:\Users\Asus\Desktop\LIDAR\SMF\DBSCAN_RESULTS\{name}.png
  C:\Users\Asus\Desktop\LIDAR\SMF\DBSCAN_RESULTS\{name}_kdist.png
  C:\Users\Asus\Desktop\LIDAR\SMF\DBSCAN_RESULTS\{name}.md

INSTALL:
  pip install numpy matplotlib

RUN:
  Set CSV_FILENAME below, then: python dbscan_a_clustering.py
"""

import csv
import os
import math
import time
from datetime import datetime

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
import matplotlib.patches as mpatches

# ======================================================================
#  USER PARAMETERS
# ======================================================================

CSV_FILENAME  = "test_environment_11.csv"
INPUT_DIR     = r"C:\Users\Asus\Desktop\LIDAR\SMF\CSV"
OUTPUT_DIR    = r"C:\Users\Asus\Desktop\LIDAR\SMF\DBSCAN_RESULTS"

# -- Calibration (same as SMF / RANSAC) --------------------------------
K_CALIB = 1.0037
B_CALIB = 5.0307

# -- DBSCAN parameters -------------------------------------------------
# MinPts = k per the paper (Section 4.2).
# Paper recommends k = 4 for 2D data.
MINPTS = 4

# Eps override — set to a float (mm) to bypass the k-dist auto step.
# e.g. EPS_OVERRIDE = 80.0
# Leave as None to auto-determine from the k-dist graph knee.
EPS_OVERRIDE = None


# ======================================================================
#  COLOUR PALETTE (matches SMF/RANSAC style)
# ======================================================================

_COLOURS = [
    '#E63946', '#457B9D', '#2A9D8F', '#E9C46A', '#F4A261',
    '#6A4C93', '#1982C4', '#8AC926', '#FF595E', '#6A994E',
    '#3A86FF', '#FB5607', '#FFBE0B', '#8338EC', '#06D6A0',
    '#EF233C', '#4CC9F0', '#F72585', '#7209B7', '#560BAD',
]

def _colour(idx):
    return _COLOURS[idx % len(_COLOURS)]


# ======================================================================
#  STEP 1 — PRE-PROCESSING (untimed)
# ======================================================================

def load_and_preprocess(csv_path):
    """
    Read raw polar CSV, calibrate distances, convert to Cartesian.
    GUI convention: x = d*sin(a), y = d*cos(a).
    Accepts both Angle_deg/angle_deg and Distance_mm/distance_mm headers.
    """
    angles, dists = [], []
    with open(csv_path, 'r') as f:
        reader = csv.DictReader(f)
        fn = reader.fieldnames
        ak = 'Angle_deg'    if 'Angle_deg'    in fn else 'angle_deg'
        dk = 'Distance_mm'  if 'Distance_mm'  in fn else 'distance_mm'
        for row in reader:
            d = float(row[dk])
            if d > 0:
                angles.append(float(row[ak]))
                dists.append(d)

    angles = np.array(angles)
    dists  = np.array(dists)
    dists_cal = K_CALIB * dists + B_CALIB

    valid     = (dists_cal >= 150.0) & (dists_cal <= 4910.0)
    dists_cal = dists_cal[valid]
    rad       = np.radians(angles[valid])

    X = dists_cal * np.sin(rad)
    Y = dists_cal * np.cos(rad)
    return X, Y


# ======================================================================
#  STEP 2 — PAIRWISE DISTANCE MATRIX (untimed, shared by k-dist + DBSCAN)
# ======================================================================

def build_distance_matrix(X, Y):
    """
    Full N×N Euclidean distance matrix.
    Computed once and reused by k-dist determination and DBSCAN core.
    For typical LiDAR scans (~400 points) this is a 400×400 float64
    matrix (~1.3 MB) — negligible memory cost.
    """
    pts  = np.column_stack([X, Y])
    diff = pts[:, None, :] - pts[None, :, :]
    return np.sqrt(np.sum(diff ** 2, axis=2))


# ======================================================================
#  STEP 3 — K-DIST COMPUTATION AND KNEE DETECTION (untimed)
# ======================================================================

def compute_k_dist(dist_matrix, k):
    """
    For each point, find the distance to its k-th nearest neighbour.
    Paper calls this the "k-dist" of that point.
    k = MINPTS per Section 4.2 of the paper.
    """
    dm = dist_matrix.copy()
    np.fill_diagonal(dm, np.inf)          # exclude self-distance
    sorted_cols = np.sort(dm, axis=1)
    return sorted_cols[:, k - 1]          # k-th nearest (0-indexed: k-1)


def find_knee(k_dists_desc):
    """
    Find the knee (threshold point) of the sorted descending k-dist graph.

    Method: the point of maximum perpendicular distance from the straight
    line connecting the first and last point of the normalised curve.
    This is equivalent to finding the maximum-curvature point — exactly
    the "first valley" described in the paper (figure 4).

    Returns (knee_index, eps_value).
    """
    n = len(k_dists_desc)
    if n < 3:
        return n // 2, float(k_dists_desc[n // 2])

    x = np.arange(n, dtype=float)
    y = k_dists_desc.astype(float)

    # Normalise both axes to [0, 1]
    x_n = x / max(n - 1, 1)
    y_range = float(y[0] - y[-1])
    y_n = (y - y[-1]) / y_range if y_range > 1e-9 else np.zeros(n)

    # Line from (x_n[0], y_n[0]) to (x_n[-1], y_n[-1])
    x0, y0 = x_n[0],  y_n[0]
    x1, y1 = x_n[-1], y_n[-1]
    dx, dy  = x1 - x0, y1 - y0
    line_len = math.sqrt(dx ** 2 + dy ** 2)

    if line_len < 1e-9:
        return 0, float(y[0])

    perp = np.abs(dy * x_n - dx * y_n + x1 * y0 - y1 * x0) / line_len
    knee_idx = int(np.argmax(perp))
    return knee_idx, float(y[knee_idx])


def save_kdist_plot(k_dists_desc, knee_idx, eps, k, output_path):
    """Save the sorted k-dist graph with knee and Eps marked."""
    n = len(k_dists_desc)

    fig, ax = plt.subplots(figsize=(9, 5), facecolor='white')
    ax.set_facecolor('white')

    ax.plot(np.arange(n), k_dists_desc,
            color='#457B9D', linewidth=1.5, label=f'{k}-dist values')
    ax.axvline(knee_idx, color='#E63946', linewidth=1.5, linestyle='--',
               label=f'Knee (index {knee_idx})')
    ax.axhline(eps, color='#2A9D8F', linewidth=1.5, linestyle='--',
               label=f'Eps = {eps:.2f} mm')
    ax.scatter([knee_idx], [eps], color='#E63946', s=60, zorder=5)

    ax.set_xlabel(f'Points sorted by {k}-dist (descending — noise left, clusters right)',
                  fontsize=9)
    ax.set_ylabel(f'{k}-dist value (mm)', fontsize=9)
    ax.set_title(f'Sorted {k}-dist Graph\n'
                 f'Auto Eps = {eps:.2f} mm  |  MinPts = k = {k}',
                 fontsize=11, fontweight='bold')
    ax.legend(fontsize=9)
    ax.grid(True, color='#EEEEEE', linewidth=0.5)
    ax.set_axisbelow(True)
    for sp in ax.spines.values():
        sp.set_color('#AAAAAA')
        sp.set_linewidth(0.6)

    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches='tight', facecolor='white')
    plt.close(fig)


# ======================================================================
#  STEP 4 — DBSCAN CORE (timed)
# ======================================================================

def dbscan(dist_matrix, eps, min_pts):
    """
    DBSCAN algorithm from Ester et al. (1996), Section 4.

    For each unvisited point:
      - Find its Eps-neighbourhood (all points within Eps)
      - If the neighbourhood has >= min_pts points it is a CORE POINT
        and a new cluster is started; all density-reachable points are
        absorbed into it via the expandCluster procedure
      - Otherwise the point is provisionally marked NOISE (it may still
        become a border point if a later core point's neighbourhood
        includes it)

    Returns labels: -1 = noise, 0/1/2/... = cluster IDs.
    """
    N       = dist_matrix.shape[0]
    labels  = np.full(N, -1, dtype=int)
    visited = np.zeros(N, dtype=bool)
    cluster_id = 0

    for i in range(N):
        if visited[i]:
            continue
        visited[i] = True

        # Eps-neighbourhood of point i (includes i itself)
        neighbours = list(np.where(dist_matrix[i] <= eps)[0])

        if len(neighbours) < min_pts:
            # Noise — labels[i] stays -1 (may be overwritten as border)
            pass
        else:
            # Core point — start new cluster and expand
            labels[i] = cluster_id
            k = 0
            while k < len(neighbours):
                j = neighbours[k]
                k += 1

                if not visited[j]:
                    visited[j] = True
                    j_nb = list(np.where(dist_matrix[j] <= eps)[0])
                    if len(j_nb) >= min_pts:
                        # j is also a core point — add its unvisited
                        # neighbours to the seed set for expansion
                        for jj in j_nb:
                            if not visited[jj]:
                                neighbours.append(jj)

                # Absorb j into current cluster (whether core or border)
                if labels[j] == -1:
                    labels[j] = cluster_id

            cluster_id += 1

    return labels


# ======================================================================
#  STEP 5 — PLOT (Option A: coloured point clusters, grey noise)
# ======================================================================

def save_plot(X, Y, labels, eps, min_pts, experiment_name, output_path):
    n_clusters  = int(labels.max()) + 1 if labels.max() >= 0 else 0
    noise_mask  = labels == -1
    noise_count = int(noise_mask.sum())

    fig, ax = plt.subplots(figsize=(12, 12), facecolor='white')
    ax.set_facecolor('white')
    ax.set_axisbelow(True)

    # Axis range centred on sensor origin
    R = float(max(np.abs(X).max(), np.abs(Y).max(), 1)) * 1.18

    ax.xaxis.set_minor_locator(ticker.MultipleLocator(100))
    ax.yaxis.set_minor_locator(ticker.MultipleLocator(100))
    ax.grid(which='minor', color='#F2F2F2', linewidth=0.3, linestyle='-')
    major_step = 500 if R < 4000 else 1000
    ax.xaxis.set_major_locator(ticker.MultipleLocator(major_step))
    ax.yaxis.set_major_locator(ticker.MultipleLocator(major_step))
    ax.grid(which='major', color='#DDDDDD', linewidth=0.5, linestyle='-')

    legend_handles = []

    # Noise points — grey
    if noise_count > 0:
        ax.scatter(X[noise_mask], Y[noise_mask],
                   s=5, color='#AAAAAA', alpha=0.55, zorder=2)
        legend_handles.append(
            mpatches.Patch(facecolor='#AAAAAA', edgecolor='none',
                           label=f'Noise ({noise_count} pts)'))

    # Clustered points — one colour per cluster
    for cid in range(n_clusters):
        mask   = labels == cid
        colour = _colour(cid)
        ax.scatter(X[mask], Y[mask], s=9, color=colour, alpha=0.9, zorder=3)
        legend_handles.append(
            mpatches.Patch(facecolor=colour, edgecolor='none',
                           label=f'Cluster {cid + 1}  ({int(mask.sum())} pts)'))

    # Sensor origin
    ax.plot(0, 0, '+', color='#222222', markersize=14,
            markeredgewidth=2.0, zorder=9)
    ax.add_patch(plt.Circle((0, 0), radius=R * 0.012,
                            color='#222222', fill=False,
                            linewidth=1.5, zorder=9))
    ax.text(R * 0.015, R * 0.015, 'Sensor (0, 0)',
            fontsize=7.5, color='#444444', va='bottom', zorder=10)

    ax.set_xlim(-R, R)
    ax.set_ylim(-R, R)
    ax.set_aspect('equal')
    ax.set_xlabel('X (mm)  [right = +]', fontsize=11, labelpad=8)
    ax.set_ylabel('Y (mm)  [front = +]', fontsize=11, labelpad=8)
    ax.xaxis.set_major_formatter(ticker.FormatStrFormatter('%g'))
    ax.yaxis.set_major_formatter(ticker.FormatStrFormatter('%g'))
    ax.tick_params(axis='both', which='major', labelsize=9)
    ax.tick_params(axis='both', which='minor', labelsize=0)
    for sp in ax.spines.values():
        sp.set_linewidth(0.6)
        sp.set_color('#AAAAAA')

    ax.set_title(
        f'DBSCAN — Option A (Pure Clustering)  —  {experiment_name}\n'
        f'{n_clusters} clusters  |  '
        f'Eps = {eps:.2f} mm  |  MinPts = {min_pts}  |  Sensor at origin',
        fontsize=12, fontweight='bold', pad=14
    )

    if legend_handles:
        ax.legend(handles=legend_handles,
                  loc='upper left', bbox_to_anchor=(1.01, 1.0),
                  fontsize=8.5, frameon=True, framealpha=1.0,
                  edgecolor='#CCCCCC',
                  title='Point groups', title_fontsize=9.5)

    fig.savefig(output_path, dpi=160, bbox_inches='tight',
                facecolor='white', edgecolor='none')
    plt.close(fig)


# ======================================================================
#  STEP 6 — MARKDOWN REPORT (Option A)
# ======================================================================

def save_report(X, Y, labels, eps, min_pts, eps_source,
                exec_time_sec, csv_path, experiment_name, output_path):
    n_clusters  = int(labels.max()) + 1 if labels.max() >= 0 else 0
    noise_count = int((labels == -1).sum())
    ts          = datetime.now().strftime('%Y-%m-%d %H:%M:%S')

    with open(output_path, 'w', encoding='utf-8') as f:

        f.write("# DBSCAN Report — Option A (Pure Clustering)\n\n")
        f.write(f"**Experiment:** `{experiment_name}`\n\n")

        f.write("## Coordinate Convention\n\n")
        f.write("`x = dist * sin(angle)`,  `y = dist * cos(angle)` "
                "(0 deg = front = +Y, 90 deg = right = +X, CW positive) "
                "— matches the live GUI, SMF, and RANSAC scripts.\n\n")

        f.write("## Run Information\n\n")
        f.write("| Parameter | Value |\n|---|---|\n")
        f.write(f"| Experiment name | `{experiment_name}` |\n")
        f.write(f"| Input CSV | `{csv_path}` |\n")
        f.write(f"| Run timestamp | {ts} |\n")
        f.write(f"| Valid Cartesian points | {len(X)} |\n")
        f.write(f"| Clusters found | {n_clusters} |\n")
        f.write(f"| Noise points | {noise_count} |\n\n")

        f.write("## Algorithm Parameters\n\n")
        f.write("| Parameter | Value |\n|---|---|\n")
        f.write(f"| Calibration | d_cal = {K_CALIB} x d_raw + {B_CALIB} |\n")
        f.write(f"| MinPts (= k) | {min_pts} |\n")
        f.write(f"| Eps | {eps:.4f} mm |\n")
        f.write(f"| Eps source | {eps_source} |\n\n")

        f.write("## Execution Time\n\n")
        f.write("> Timing covers the DBSCAN core only — excludes\n")
        f.write("> preprocessing, distance matrix build, k-dist computation,\n")
        f.write("> knee detection, plotting, and report writing.\n\n")
        f.write("| Phase | Time |\n|---|---|\n")
        f.write(f"| **DBSCAN core** | **{exec_time_sec * 1000:.2f} ms** |\n\n")

        if n_clusters == 0:
            f.write("## Results\n\n_No clusters found. "
                    "Try increasing EPS_OVERRIDE or reducing MINPTS._\n")
            return

        f.write("## Cluster Summary\n\n")
        f.write("| Cluster | Points | Centroid X (mm) | Centroid Y (mm) "
                "| Spread (mm) | Sensor dist (mm) |\n")
        f.write("|---:|---:|---:|---:|---:|---:|\n")

        for cid in range(n_clusters):
            mask = labels == cid
            px   = X[mask]
            py   = Y[mask]
            cx   = float(px.mean())
            cy   = float(py.mean())
            dist = math.sqrt(cx ** 2 + cy ** 2)
            pts_arr = np.column_stack([px, py])
            spread  = float(np.max(np.sqrt(
                np.sum((pts_arr - np.array([cx, cy])) ** 2, axis=1)
            )))
            f.write(f"| {cid + 1} | {int(mask.sum())} "
                    f"| {cx:.1f} | {cy:.1f} "
                    f"| {spread:.1f} | {dist:.1f} |\n")

        f.write("\n### Column Definitions\n\n")
        f.write("| Column | Meaning |\n|---|---|\n")
        f.write("| Points | Number of points in this cluster |\n")
        f.write("| Centroid X/Y | Mean X/Y of all cluster points (mm) |\n")
        f.write("| Spread | Maximum distance from centroid to any cluster "
                "point — approximate physical size of the cluster (mm) |\n")
        f.write("| Sensor dist | Euclidean distance from sensor origin "
                "to the cluster centroid (mm) |\n")


# ======================================================================
#  MAIN
# ======================================================================

def main():
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    base_name       = os.path.splitext(CSV_FILENAME)[0]
    experiment_name = base_name + "_dbscan_a"
    csv_path        = os.path.join(INPUT_DIR, CSV_FILENAME)
    png_path        = os.path.join(OUTPUT_DIR, f"{experiment_name}.png")
    kdist_path      = os.path.join(OUTPUT_DIR, f"{experiment_name}_kdist.png")
    md_path         = os.path.join(OUTPUT_DIR, f"{experiment_name}.md")

    print("=" * 65)
    print("  DBSCAN — Option A (Pure Clustering)")
    print("=" * 65)
    print(f"  Input CSV  : {csv_path}")
    print(f"  Output dir : {OUTPUT_DIR}")
    print(f"  MinPts (k) : {MINPTS}")
    print(f"  Eps        : {'auto (k-dist knee)' if EPS_OVERRIDE is None else f'{EPS_OVERRIDE} mm (manual)'}")
    print("=" * 65)

    # ------------------------------------------------------------------
    # Pre-processing
    # ------------------------------------------------------------------
    print("\n  Pre-processing: reading, calibrating, converting...")
    X, Y = load_and_preprocess(csv_path)
    print(f"  Loaded {len(X)} valid points.")

    print("  Building pairwise distance matrix...")
    dist_matrix = build_distance_matrix(X, Y)

    # ------------------------------------------------------------------
    # Epsilon determination
    # ------------------------------------------------------------------
    if EPS_OVERRIDE is not None:
        eps        = float(EPS_OVERRIDE)
        eps_source = f"manual override ({EPS_OVERRIDE:.2f} mm)"
        print(f"  Eps (manual) : {eps:.2f} mm")
    else:
        print(f"  Computing {MINPTS}-dist values for all {len(X)} points...")
        k_dists      = compute_k_dist(dist_matrix, MINPTS)
        k_dists_desc = np.sort(k_dists)[::-1]
        knee_idx, eps = find_knee(k_dists_desc)
        eps_source   = f"auto — k-dist knee at sorted index {knee_idx}"
        print(f"  Auto Eps     : {eps:.2f} mm  (knee at index {knee_idx})")
        print("  Saving k-dist plot...")
        save_kdist_plot(k_dists_desc, knee_idx, eps, MINPTS, kdist_path)
        print(f"  K-dist plot  : {kdist_path}")

    # ------------------------------------------------------------------
    # DBSCAN — timed
    # ------------------------------------------------------------------
    print(f"\n  Running DBSCAN  (Eps={eps:.2f} mm, MinPts={MINPTS})...")
    t_start = time.time()
    labels  = dbscan(dist_matrix, eps, MINPTS)
    t_end   = time.time()
    exec_time = t_end - t_start

    n_clusters  = int(labels.max()) + 1 if labels.max() >= 0 else 0
    noise_count = int((labels == -1).sum())

    print(f"  Done in {exec_time * 1000:.2f} ms.")
    print(f"  Clusters found : {n_clusters}")
    print(f"  Noise points   : {noise_count}")

    # ------------------------------------------------------------------
    # Post-processing
    # ------------------------------------------------------------------
    print("\n  Saving cluster plot...")
    save_plot(X, Y, labels, eps, MINPTS, experiment_name, png_path)

    print("  Saving MD report...")
    save_report(X, Y, labels, eps, MINPTS, eps_source,
                exec_time, csv_path, experiment_name, md_path)

    print()
    print("=" * 65)
    print(f"  Cluster plot : {png_path}")
    if EPS_OVERRIDE is None:
        print(f"  K-dist plot  : {kdist_path}")
    print(f"  MD report    : {md_path}")
    print("=" * 65)


if __name__ == "__main__":
    main()