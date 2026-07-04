"""
SMF (Split-and-Merge Fuzzy) Line Extraction
============================================
Implements the algorithm exactly as described in:
  Borges & Aldon, "A Split-and-Merge Segmentation Algorithm
  for Line Extraction in 2D Range Images," ICPR 2000

COORDINATE CONVENTION (matches live GUI, datasheet section 2.7):
    0 deg = motor front = +Y axis
    90 deg = right = +X axis
    CW = positive angle direction
    x = dist * sin(angle)
    y = dist * cos(angle)
This matches the live point cloud viewer and the RANSAC script so
all three outputs show walls in the same orientation -- no flipping.

Takes the raw CSV from scan_collector.py and produces:
  - Console summary table
  - <EXPERIMENT_NAME>.png  -- 2D CAD-style plot
  - <EXPERIMENT_NAME>.md   -- full numerical report

All output files are saved to OUTPUT_DIR alongside the input CSV.

Pipeline:
  1. Read raw (angle_deg, distance_mm) from CSV
  2. Apply calibration in polar form: y_hat = k * mu + b
  3. Convert to Cartesian (GUI convention): x = d*sin(a), y = d*cos(a)
  4. Initialise with C = 1 line
  5. Split phase  -- split lines with dispersion > sigma_max
  6. Merge phase  -- merge lines whose combined dispersion <= sigma_max
  7. Save plot and text report

Usage:
  python smf_algorithm.py
  (set EXPERIMENT_NAME and CSV_FILENAME below before running)
"""

import numpy as np
import csv
import math
import sys
import os
import time
from datetime import datetime
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import FancyArrowPatch

# ==============================================================================
#  USER PARAMETERS -- set these before every run
# ==============================================================================

EXPERIMENT_NAME = "test_environment_11_smf"
CSV_FILENAME    = "test_environment_11.csv"
OUTPUT_DIR      = r"C:\Users\Asus\Desktop\LIDAR\SMF"

# ==============================================================================
#  CALIBRATION CONSTANTS -- Phase 1, RGB 127 reference
# ==============================================================================

K_CALIB = 1.0037
B_CALIB = 5.0307

# ==============================================================================
#  PHASE 1 NOISE MODEL -- RGB 127, 29 distance-sigma pairs
# ==============================================================================

NOISE_MODEL = [
    ( 150.0, 0.0802),  ( 320.0, 0.1735),  ( 490.0, 0.2272),
    ( 660.0, 0.2321),  ( 830.0, 0.3916),  (1000.0, 0.3409),
    (1170.0, 0.3168),  (1340.0, 0.4063),  (1510.0, 0.4695),
    (1680.0, 0.6545),  (1850.0, 0.6301),  (2020.0, 0.6777),
    (2190.0, 0.7528),  (2360.0, 0.9082),  (2530.0, 1.1180),
    (2700.0, 0.9867),  (2870.0, 1.2421),  (3040.0, 1.2604),
    (3210.0, 1.5898),  (3380.0, 2.0195),  (3550.0, 1.5696),
    (3720.0, 1.8800),  (3890.0, 2.3712),  (4060.0, 2.6372),
    (4230.0, 2.4074),  (4400.0, 2.2440),  (4570.0, 2.7630),
    (4740.0, 3.2136),  (4910.0, 3.2960),
]

NM_DISTANCES = np.array([r[0] for r in NOISE_MODEL], dtype=np.float64)
NM_SIGMAS    = np.array([r[1] for r in NOISE_MODEL], dtype=np.float64)

SIGMA_MAX = float(np.mean((3.0 * NM_SIGMAS) ** 2))

# ==============================================================================
#  ALGORITHM PARAMETERS
# ==============================================================================

M_FUZZY         = 2.0
MAX_ITER        = 150
CONVERGENCE_TOL = 1e-4
MIN_SUPPORT_PTS = 5

_COLOURS = [
    '#E63946','#457B9D','#2A9D8F','#E9C46A','#F4A261',
    '#6A4C93','#1982C4','#8AC926','#FF595E','#6A994E',
    '#3A86FF','#FB5607','#FFBE0B','#8338EC','#06D6A0',
    '#EF233C','#4CC9F0','#F72585','#7209B7','#560BAD',
]

def _colour(idx):
    return _COLOURS[idx % len(_COLOURS)]


# ==============================================================================
#  STEP 1 -- PREPROCESSING
# ==============================================================================

def load_and_preprocess(csv_path: str) -> np.ndarray:
    """
    Read raw polar CSV, apply calibration, convert to Cartesian using
    the GUI CONVENTION:  x = d*sin(angle),  y = d*cos(angle)
    Returns (N, 2) array of [x_mm, y_mm].
    """
    angles_deg = []
    distances  = []

    with open(csv_path, 'r') as f:
        reader = csv.DictReader(f)
        fieldnames = reader.fieldnames
        angle_key  = 'Angle_deg' if 'Angle_deg' in fieldnames else 'angle_deg'
        dist_key   = 'Distance_mm' if 'Distance_mm' in fieldnames else 'distance_mm'
        for row in reader:
            a = float(row[angle_key])
            d = float(row[dist_key])
            if d > 0:
                angles_deg.append(a)
                distances.append(d)

    angles_deg    = np.array(angles_deg, dtype=np.float64)
    distances     = np.array(distances,  dtype=np.float64)
    distances_cal = K_CALIB * distances + B_CALIB

    valid         = (distances_cal >= 150.0) & (distances_cal <= 4910.0)
    distances_cal = distances_cal[valid]
    angles_rad    = np.radians(angles_deg[valid])

    # GUI convention -- matches live point cloud viewer and RANSAC script
    x = distances_cal * np.sin(angles_rad)
    y = distances_cal * np.cos(angles_rad)

    return np.column_stack([x, y])


# ==============================================================================
#  STEP 2 -- FUZZY CLUSTERING ENGINE
#  Equations (1)-(10) -- coordinate-system agnostic, unchanged
# ==============================================================================

def _compute_d2(points, rho, alpha, cx, cy):
    x  = points[:, 0]
    y  = points[:, 1]
    f2 = (rho[:, None]
          - x[None, :] * np.cos(alpha[:, None])
          - y[None, :] * np.sin(alpha[:, None])) ** 2
    g2 = (x[None, :] - cx[:, None])**2 + (y[None, :] - cy[:, None])**2
    return f2 + g2


def _compute_f2(points, rho, alpha):
    """
    Perpendicular-distance-only term (no spatial penalty g^2).

    USED FOR: split/merge dispersion validation (sigma_k vs sigma_max).

    WHY SEPARATE FROM d^2 = f^2 + g^2:
    g^2 measures distance from each point to the cluster's centre of
    gravity. Its AVERAGE value grows with the SQUARE of the cluster's
    physical length (~ L^2/12 for a uniformly populated wall segment).
    A sensor-noise-derived sigma_max (a few mm^2) is therefore always
    exceeded by g^2 alone for any wall longer than a few cm, causing
    the split phase to fragment every straight wall into many tiny
    pieces regardless of how clean the actual line fit is.

    f^2 alone reflects pure line-fit quality (perpendicular noise) and
    stays small and roughly constant regardless of wall length, so it
    is the correct quantity to validate against a noise-derived
    sigma_max. g^2 remains useful for MEMBERSHIP computation (it
    discourages collinear-but-disconnected segments from merging
    across a gap) so it is kept in _compute_d2 / fuzzy_cluster's U.
    """
    x  = points[:, 0]
    y  = points[:, 1]
    f2 = (rho[:, None]
          - x[None, :] * np.cos(alpha[:, None])
          - y[None, :] * np.sin(alpha[:, None])) ** 2
    return f2


def _memberships(D2, m):
    exp    = 1.0 / (m - 1.0)
    D_safe = np.maximum(D2, 1e-10)
    ratio  = D_safe[:, None, :] / D_safe[None, :, :]
    return 1.0 / np.sum(ratio ** exp, axis=1)


def _update_prototypes(points, U, m):
    x   = points[:, 0]
    y   = points[:, 1]
    Um  = U ** m
    w   = Um.sum(axis=1) + 1e-10
    cx  = (Um @ x) / w
    cy  = (Um @ y) / w
    dx  = x[None, :] - cx[:, None]
    dy  = y[None, :] - cy[:, None]
    Sxx = (Um * dx**2).sum(axis=1)
    Syy = (Um * dy**2).sum(axis=1)
    Sxy = (Um * dx * dy).sum(axis=1)
    alpha = 0.5 * np.arctan2(-2.0 * Sxy, Syy - Sxx)
    rho   = cx * np.cos(alpha) + cy * np.sin(alpha)
    return rho, alpha, cx, cy


def fuzzy_cluster(points, C, m=M_FUZZY, max_iter=MAX_ITER, tol=CONVERGENCE_TOL):
    N = len(points)
    if N < C or N < 2:
        return None

    centroid  = points.mean(axis=0)
    cov       = np.cov(points.T) if N > 2 else np.eye(2)
    _, evecs  = np.linalg.eigh(cov)
    principal = evecs[:, -1]

    alpha_init = np.arctan2(principal[1], principal[0])
    rho_init   = centroid[0]*np.cos(alpha_init) + centroid[1]*np.sin(alpha_init)

    rng   = np.random.default_rng(42)
    alpha = alpha_init + rng.uniform(-0.15, 0.15, C)
    rho   = rho_init   + rng.uniform(-20.0, 20.0, C)
    cx    = centroid[0] + rng.uniform(-50.0, 50.0, C)
    cy    = centroid[1] + rng.uniform(-50.0, 50.0, C)

    D2 = _compute_d2(points, rho, alpha, cx, cy)
    U  = _memberships(D2, m)

    for _ in range(max_iter):
        rho_prev   = rho.copy()
        alpha_prev = alpha.copy()
        rho, alpha, cx_new, cy_new = _update_prototypes(points, U, m)

        f2 = (rho[:, None]
              - points[:, 0][None, :] * np.cos(alpha[:, None])
              - points[:, 1][None, :] * np.sin(alpha[:, None]))**2
        g2 = (points[:, 0][None, :] - cx[:, None])**2 + \
             (points[:, 1][None, :] - cy[:, None])**2
        D2 = f2 + g2
        cx = cx_new
        cy = cy_new
        U  = _memberships(D2, m)

        if (np.abs(rho - rho_prev).max() + np.abs(alpha - alpha_prev).max()) < tol:
            break

    # F2: perpendicular-distance-only, computed at the FINAL converged
    # (rho, alpha). Used downstream for split/merge dispersion checks
    # instead of the full D2 (which includes the length-dependent g^2).
    F2 = _compute_f2(points, rho, alpha)

    return rho, alpha, cx, cy, U, D2, F2


# ==============================================================================
#  STEP 3 -- DISPERSION (equation 11)
# ==============================================================================

def compute_dispersion(D2, U):
    assignments = np.argmax(U, axis=0)
    C = D2.shape[0]
    sigma = np.full(C, np.inf)
    supports = []
    for k in range(C):
        idx = np.where(assignments == k)[0]
        supports.append(idx)
        if len(idx) > 0:
            sigma[k] = D2[k, idx].mean()
    return sigma, supports


# ==============================================================================
#  STEP 4 -- SPLIT PHASE
# ==============================================================================

def split_phase(points, sigma_max=SIGMA_MAX, min_pts=MIN_SUPPORT_PTS):
    result = fuzzy_cluster(points, C=1)
    if result is None:
        return []
    rho, alpha, cx, cy, U, D2, F2 = result
    # Assignment (support set) still comes from U (full d^2 -- includes
    # g^2 -- which is appropriate for membership). Dispersion validation
    # uses F2 (f^2 only) so the threshold reflects line-fit quality,
    # not how spatially spread out the cluster is.
    _, supports = compute_dispersion(F2, U)
    lines = [{'rho': rho[0], 'alpha': alpha[0],
               'cx': cx[0],  'cy': cy[0], 'support': supports[0]}]

    converged = False
    while not converged:
        converged = True
        new_lines = []
        for line in lines:
            sup = line['support']
            sub = points[sup]
            if len(sup) < min_pts:
                new_lines.append(line)
                continue
            F2_k  = _compute_f2(sub,
                                 np.array([line['rho']]),
                                 np.array([line['alpha']]))
            sig_k = float(F2_k[0].mean())
            if sig_k <= sigma_max:
                new_lines.append(line)
            else:
                if len(sup) < 2 * min_pts:
                    new_lines.append(line)
                    continue
                result2 = fuzzy_cluster(sub, C=2)
                if result2 is None:
                    new_lines.append(line)
                    continue
                rho2, alpha2, cx2, cy2, U2, D2_2, F2_2 = result2
                _, sup2 = compute_dispersion(F2_2, U2)
                produced = False
                for k in range(2):
                    g = sup[sup2[k]]
                    if len(g) >= min_pts:
                        new_lines.append({'rho': rho2[k], 'alpha': alpha2[k],
                                          'cx': cx2[k],  'cy': cy2[k], 'support': g})
                        produced = True
                if produced:
                    converged = False
                else:
                    new_lines.append(line)
        lines = new_lines
    return lines


# ==============================================================================
#  STEP 5 -- MERGE PHASE
# ==============================================================================

def merge_phase(points, lines, sigma_max=SIGMA_MAX, min_pts=MIN_SUPPORT_PTS,
                 merge_test_max_iter=50, max_rounds=200):
    """
    PERFORMANCE FIX (vs original):

    BUG 1 -- Every round re-tested the SAME nearest-neighbour pair for
    every UNCHANGED line, even when that exact pair had already failed
    in a previous round and neither line had been touched since. Each
    test runs a full fuzzy_cluster() fit (up to 150 EM iterations), so
    this wasted enormous amounts of time re-deriving identical failures
    round after round until an entire pass produced zero merges.

    FIX: cache failed pairs by Python object id(). Lines that are NOT
    merged keep the same id() across rounds (only newly-created merged
    lines get a fresh dict/id), so a pair that failed once is skipped
    on every subsequent round UNLESS one side has since been replaced
    by a new merge (which naturally gives it a new id and clears it
    from the cache automatically).

    BUG 2 -- A trailing cleanup loop did an O(n^2) `any(nl is lines[j]
    for nl in new_lines)` identity scan every round. This was DEAD
    CODE: every line index is already correctly accounted for by the
    main loop (either skipped because it was absorbed as a merge
    partner, or appended as itself / as a new merged line). Removed.

    Additional speed-up: merge-test fits use a smaller max_iter
    (default 50 instead of 150) since we only need a "good enough" fit
    to evaluate sigma_f, not full convergence precision.
    """
    failed_pairs = set()   # set of frozenset({id(line_a), id(line_b)})

    converged = False
    rounds = 0
    while not converged and len(lines) >= 2:
        rounds += 1
        if rounds > max_rounds:
            print(f"  WARNING: merge_phase hit max_rounds={max_rounds}, "
                  f"stopping with {len(lines)} lines (may not be fully "
                  f"converged).")
            break

        converged    = True
        merged_flags = [False] * len(lines)
        new_lines    = []

        for i in range(len(lines)):
            if merged_flags[i]:
                continue
            e_i = lines[i]
            id_i = id(e_i)

            # Find nearest neighbour NOT already known to fail with e_i
            best_j, best_dist = -1, np.inf
            for j in range(len(lines)):
                if i == j or merged_flags[j]:
                    continue
                e_j  = lines[j]
                pair = frozenset((id_i, id(e_j)))
                if pair in failed_pairs:
                    continue   # skip -- already tested and failed, unchanged
                d = (e_i['cx']-e_j['cx'])**2 + (e_i['cy']-e_j['cy'])**2
                if d < best_dist:
                    best_dist = d
                    best_j    = j

            if best_j == -1:
                new_lines.append(e_i)
                continue

            e_j        = lines[best_j]
            merged_sup = np.union1d(e_i['support'], e_j['support'])
            if len(merged_sup) < min_pts:
                new_lines.append(e_i)
                continue

            result = fuzzy_cluster(points[merged_sup], C=1,
                                    max_iter=merge_test_max_iter)
            if result is None:
                new_lines.append(e_i)
                continue

            rho_f, alpha_f, cx_f, cy_f, U_f, D2_f, F2_f = result
            sigma_f, _ = compute_dispersion(F2_f, U_f)

            if sigma_f[0] <= sigma_max:
                new_lines.append({'rho': rho_f[0], 'alpha': alpha_f[0],
                                   'cx': cx_f[0],  'cy': cy_f[0],
                                   'support': merged_sup})
                merged_flags[best_j] = True
                converged = False
            else:
                # Record the failure so this exact pair is skipped on
                # every subsequent round unless one side changes id().
                failed_pairs.add(frozenset((id_i, id(e_j))))
                new_lines.append(e_i)

        lines = new_lines

    return lines


# ==============================================================================
#  STEP 6 -- ENDPOINT EXTRACTION
# ==============================================================================

def extract_endpoints(line, points):
    sup       = line['support']
    sp        = points[sup]
    direction = np.array([-np.sin(line['alpha']), np.cos(line['alpha'])])
    foot      = line['rho'] * np.array([np.cos(line['alpha']),
                                        np.sin(line['alpha'])])
    proj      = sp @ direction
    start     = foot + proj.min() * direction
    end       = foot + proj.max() * direction
    length    = float(np.linalg.norm(end - start))
    return start, end, length


# ==============================================================================
#  STEP 7 -- 2D CAD PLOT
# ==============================================================================

def save_plot(segments, points, experiment_name, output_dir,
              algorithm_name='SMF'):
    import matplotlib.ticker as ticker

    fig, ax = plt.subplots(figsize=(12, 12), facecolor='white')
    ax.set_facecolor('white')
    ax.set_axisbelow(True)

    all_coords = [[0, 0]]
    for seg in segments:
        all_coords += [list(seg['start']), list(seg['end'])]
    if len(points) > 0:
        all_coords += points.tolist()
    all_coords = np.array(all_coords)
    R = float(np.abs(all_coords).max()) * 1.18

    minor_step = 100
    ax.xaxis.set_minor_locator(ticker.MultipleLocator(minor_step))
    ax.yaxis.set_minor_locator(ticker.MultipleLocator(minor_step))
    ax.grid(which='minor', color='#F2F2F2', linewidth=0.3,
            linestyle='-', zorder=0)

    major_step = 500 if R < 4000 else 1000
    ax.xaxis.set_major_locator(ticker.MultipleLocator(major_step))
    ax.yaxis.set_major_locator(ticker.MultipleLocator(major_step))
    ax.grid(which='major', color='#DDDDDD', linewidth=0.5,
            linestyle='-', zorder=0)

    if len(points) > 0:
        ax.scatter(points[:, 0], points[:, 1],
                   s=1.2, color='#CCCCCC', zorder=1, rasterized=True)

    ax.plot(0, 0, '+', color='#222222', markersize=14,
            markeredgewidth=2.0, zorder=8)
    ax.add_patch(plt.Circle((0, 0), radius=R * 0.012,
                 color='#222222', fill=False, linewidth=1.5, zorder=8))
    ax.text(R * 0.015, R * 0.015, 'Sensor (0, 0)',
            fontsize=7.5, color='#444444', va='bottom', zorder=9)

    legend_handles = []

    for idx, seg in enumerate(segments):
        colour    = _colour(idx)
        seg_num   = idx + 1
        sx, sy    = float(seg['start'][0]), float(seg['start'][1])
        ex, ey    = float(seg['end'][0]),   float(seg['end'][1])
        mx, my    = (sx + ex) / 2,          (sy + ey) / 2

        ax.plot([sx, ex], [sy, ey],
                color=colour, linewidth=2.5, zorder=4,
                solid_capstyle='round')

        ax.plot([sx, ex], [sy, ey], 'o',
                color=colour, markersize=6, zorder=5,
                markeredgecolor='white', markeredgewidth=0.9)

        ax.text(sx, sy, f' {seg_num}',
                fontsize=9, fontweight='bold', color=colour,
                ha='left', va='bottom', zorder=9,
                bbox=dict(boxstyle='round,pad=0.15',
                          facecolor='white', edgecolor='none',
                          alpha=0.75))

        legend_handles.append(
            mpatches.Patch(
                facecolor=colour, edgecolor='none',
                label=(f"Seg {seg_num}:  "
                       f"rho={seg['rho']:.0f} mm  "
                       f"alpha={seg['alpha_deg']:.1f} deg  "
                       f"L={seg['length']:.0f} mm")))

    ax.set_xlim(-R, R)
    ax.set_ylim(-R, R)
    ax.set_aspect('equal')

    ax.set_xlabel('X (mm)  [right = +]', fontsize=11, labelpad=8)
    ax.set_ylabel('Y (mm)  [front = +]', fontsize=11, labelpad=8)
    ax.xaxis.set_major_formatter(ticker.FormatStrFormatter('%g'))
    ax.yaxis.set_major_formatter(ticker.FormatStrFormatter('%g'))
    ax.tick_params(axis='both', which='major', labelsize=9)
    ax.tick_params(axis='both', which='minor', labelsize=0)

    for spine in ax.spines.values():
        spine.set_linewidth(0.6)
        spine.set_color('#AAAAAA')

    ax.set_title(
        f'{algorithm_name} Line Extraction  --  {experiment_name}\n'
        f'{len(segments)} segments extracted  |  Sensor at origin',
        fontsize=12, fontweight='bold', pad=14
    )

    if legend_handles:
        ax.legend(handles=legend_handles,
                  loc='upper left', bbox_to_anchor=(1.01, 1.0),
                  fontsize=8.5, frameon=True, framealpha=1.0,
                  edgecolor='#CCCCCC',
                  title='Extracted surfaces', title_fontsize=9.5)

    png_path = os.path.join(output_dir, f"{experiment_name}.png")
    fig.savefig(png_path, dpi=160, bbox_inches='tight',
                facecolor='white', edgecolor='none')
    plt.close(fig)
    return png_path


# ==============================================================================
#  STEP 8 -- MARKDOWN REPORT
# ==============================================================================

def save_md(segments, csv_path, experiment_name, output_dir, n_raw_points,
            t_split_ms, t_merge_ms, t_total_ms):
    md_path = os.path.join(output_dir, f"{experiment_name}.md")
    ts      = datetime.now().strftime('%Y-%m-%d %H:%M:%S')

    with open(md_path, 'w', encoding='utf-8') as f:

        f.write(f"# SMF Line Extraction Report\n\n")
        f.write(f"**Experiment:** `{experiment_name}`\n\n")

        f.write("## Coordinate Convention\n\n")
        f.write("`x = dist * sin(angle)`, `y = dist * cos(angle)` "
                "(0 deg = front = +Y, 90 deg = right = +X, CW positive) -- "
                "matches the live point cloud viewer and RANSAC script.\n\n")

        f.write("## Run Information\n\n")
        f.write("| Parameter | Value |\n")
        f.write("|---|---|\n")
        f.write(f"| Experiment name | `{experiment_name}` |\n")
        f.write(f"| Input CSV | `{csv_path}` |\n")
        f.write(f"| Run timestamp | {ts} |\n")
        f.write(f"| Valid Cartesian points | {n_raw_points} |\n")
        f.write(f"| Segments extracted | {len(segments)} |\n")
        f.write("\n")

        f.write("## Algorithm Parameters\n\n")
        f.write("| Parameter | Value |\n")
        f.write("|---|---|\n")
        f.write(f"| Calibration model | y_hat = {K_CALIB} x mu + {B_CALIB} |\n")
        f.write(f"| sigma_max | {SIGMA_MAX:.4f} mm^2 |\n")
        f.write(f"| sigma_max derivation | mean((3 x sigma_i)^2) across 29 RGB-127 positions -- validated against f^2 (perpendicular distance) only, not full d^2 |\n")
        f.write(f"| Fuzziness exponent m | {M_FUZZY} |\n")
        f.write(f"| Min support points | {MIN_SUPPORT_PTS} |\n")
        f.write(f"| Max range | 4910 mm (calibrated envelope) |\n")
        f.write("\n")

        f.write("## Execution Time\n\n")
        f.write("> Timing covers the SMF algorithm only (split phase + merge phase).\n")
        f.write("> Preprocessing, Cartesian conversion, and file saving are excluded.\n\n")
        f.write("| Phase | Time (ms) |\n")
        f.write("|---|---:|\n")
        f.write(f"| Split phase | {t_split_ms:.1f} |\n")
        f.write(f"| Merge phase | {t_merge_ms:.1f} |\n")
        f.write(f"| **Total SMF** | **{t_total_ms:.1f}** |\n")
        f.write("\n")

        if not segments:
            f.write("## Results\n\n_No segments were extracted._\n")
            return md_path

        f.write("## Extracted Segments\n\n")
        f.write(
            "| # "
            "| rho (mm) "
            "| alpha (deg) "
            "| Start X (mm) "
            "| Start Y (mm) "
            "| End X (mm) "
            "| End Y (mm) "
            "| Length (mm) "
            "| Dist (mm) "
            "| Pts "
            "| sigma (mm^2) "
            "| Normal "
            "| Fit |\n"
        )
        f.write(
            "|---:"
            "|---:"
            "|---:"
            "|---:"
            "|---:"
            "|---:"
            "|---:"
            "|---:"
            "|---:"
            "|---:"
            "|---:"
            "|:---:"
            "|:---:|\n"
        )

        for idx, seg in enumerate(segments):
            mx   = (seg['start'][0] + seg['end'][0]) / 2
            my   = (seg['start'][1] + seg['end'][1]) / 2
            dist = math.sqrt(mx**2 + my**2)

            normal    = np.array([math.cos(seg['alpha']),
                                  math.sin(seg['alpha'])])
            to_sensor = -np.array([mx, my])
            normal_ch = "inward" if float(np.dot(normal, to_sensor)) > 0 \
                        else "outward"

            sm        = math.sqrt(max(seg['sigma'], 0))
            exp_sigma = float(np.interp(dist, NM_DISTANCES, NM_SIGMAS))
            if sm <= exp_sigma:
                grade = "EXCELLENT"
            elif sm <= 3 * exp_sigma:
                grade = "GOOD"
            else:
                grade = "MARGINAL"

            f.write(
                f"| {idx+1} "
                f"| {seg['rho']:.1f} "
                f"| {seg['alpha_deg']:.2f} "
                f"| {seg['start'][0]:.1f} "
                f"| {seg['start'][1]:.1f} "
                f"| {seg['end'][0]:.1f} "
                f"| {seg['end'][1]:.1f} "
                f"| {seg['length']:.1f} "
                f"| {dist:.1f} "
                f"| {seg['n_support']} "
                f"| {seg['sigma']:.4f} "
                f"| {normal_ch} "
                f"| {grade} |\n"
            )

        f.write("\n### Column Definitions\n\n")
        f.write("| Column | Meaning |\n")
        f.write("|---|---|\n")
        f.write("| rho | Perpendicular distance from sensor origin to the infinite line (mm) |\n")
        f.write("| alpha | Angle of the line normal vector (degrees) |\n")
        f.write("| Start X / Y | Cartesian coordinates of the first endpoint (mm) |\n")
        f.write("| End X / Y | Cartesian coordinates of the second endpoint (mm) |\n")
        f.write("| Length | Visible extent of the detected surface (mm) |\n")
        f.write("| Dist | Distance from sensor origin to segment midpoint (mm) |\n")
        f.write("| Pts | Number of raw scan points assigned to this segment |\n")
        f.write("| sigma | Mean perpendicular-distance-squared (f^2) across support points, mm^2 -- NOT the full d^2=f^2+g^2 used for fuzzy membership, since g^2 scales with wall length and would make sigma_max meaningless for split/merge validation |\n")
        f.write("| Normal | Whether the line normal points toward or away from the sensor |\n")
        f.write("| Fit | EXCELLENT = within 1-sigma noise band "
                "/ GOOD = within 3-sigma / MARGINAL = exceeds 3-sigma |\n")

    return md_path


# ==============================================================================
#  MAIN PIPELINE
# ==============================================================================

def run_smf(csv_path: str, experiment_name: str, output_dir: str) -> list:
    print("=" * 65)
    print("  SMF Line Extraction -- Borges & Aldon ICPR 2000")
    print("=" * 65)
    print(f"  Experiment  : {experiment_name}")
    print(f"  Input CSV   : {csv_path}")
    print(f"  Output dir  : {output_dir}")
    print(f"  sigma_max   : {SIGMA_MAX:.4f} mm^2")
    print(f"  Calibration : y_hat = {K_CALIB} * mu + {B_CALIB}")
    print()

    points = load_and_preprocess(csv_path)
    print(f"  Valid Cartesian points : {len(points)}")
    if len(points) < MIN_SUPPORT_PTS:
        print("  ERROR: Too few valid points.")
        return []

    print("\n  Running split phase...")
    t_smf_start = time.perf_counter()
    lines = split_phase(points)
    t_split_end = time.perf_counter()
    print(f"  After split : {len(lines)} segments")

    print("  Running merge phase...")
    lines = merge_phase(points, lines)
    t_smf_end = time.perf_counter()
    print(f"  After merge : {len(lines)} segments")

    t_split_ms = (t_split_end - t_smf_start) * 1000
    t_merge_ms = (t_smf_end  - t_split_end)  * 1000
    t_total_ms = (t_smf_end  - t_smf_start)  * 1000
    print(f"\n  Split phase : {t_split_ms:.1f} ms")
    print(f"  Merge phase : {t_merge_ms:.1f} ms")
    print(f"  SMF total   : {t_total_ms:.1f} ms")

    results = []
    print()
    print(f"  {'#':>3}  {'pts':>5}  {'rho(mm)':>10}  "
          f"{'alpha(deg)':>11}  {'length(mm)':>11}  {'sigma':>9}")
    print("  " + "-" * 56)

    for idx, line in enumerate(lines):
        if len(line['support']) < MIN_SUPPORT_PTS:
            continue
        sub  = points[line['support']]
        # f^2 only -- matches the split/merge validation metric, so the
        # reported sigma is the same quantity that was actually checked
        # against sigma_max during the algorithm.
        F2_f = _compute_f2(sub,
                            np.array([line['rho']]),
                            np.array([line['alpha']]))
        sigma     = float(F2_f[0].mean())
        start, end, length = extract_endpoints(line, points)
        alpha_deg = math.degrees(line['alpha'])

        print(f"  {idx+1:>3}  {len(line['support']):>5}  "
              f"{line['rho']:>10.1f}  {alpha_deg:>11.2f}  "
              f"{length:>11.1f}  {sigma:>9.4f}")

        results.append({
            'rho':       line['rho'],
            'alpha':     line['alpha'],
            'alpha_deg': alpha_deg,
            'cx':        line['cx'],
            'cy':        line['cy'],
            'start':     start,
            'end':       end,
            'length':    length,
            'n_support': len(line['support']),
            'sigma':     sigma,
        })

    print()
    print(f"  Extracted {len(results)} line segments.")

    os.makedirs(output_dir, exist_ok=True)

    print("\n  Saving plot...")
    png_path = save_plot(results, points, experiment_name, output_dir,
                         algorithm_name='SMF')
    print(f"  Plot saved  : {png_path}")

    print("  Saving markdown report...")
    md_path = save_md(results, csv_path, experiment_name,
                      output_dir, len(points),
                      t_split_ms, t_merge_ms, t_total_ms)
    print(f"  Report saved: {md_path}")

    print("=" * 65)
    return results


# ==============================================================================
#  ENTRY POINT
# ==============================================================================

if __name__ == "__main__":
    csv_path = os.path.join(OUTPUT_DIR, CSV_FILENAME)
    run_smf(csv_path, EXPERIMENT_NAME, OUTPUT_DIR)