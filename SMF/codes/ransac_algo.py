r"""
Sequential RANSAC for Multi-Line Extraction from 2D LiDAR Scans
==================================================================

COORDINATE CONVENTION (matches live GUI, datasheet section 2.7):
    0 deg = motor front = +Y axis
    90 deg = right = +X axis
    CW = positive angle direction
    x = dist * sin(angle)
    y = dist * cos(angle)

THEORY REFERENCE:
  Fischler, M.A. and Bolles, R.C. (1981) "Random Sample Consensus:
  A Paradigm for Model Fitting with Applications to Image Analysis
  and Automated Cartography."

PIPELINE:
  1. Read raw (angle_deg, distance_mm) from CSV
  2. Apply calibration in polar form: d_cal = K_CALIB * d_raw + B_CALIB
  3. Convert to Cartesian using GUI convention: x = d*sin(a), y = d*cos(a)
  4. [TIMER STARTS] Sequential RANSAC line extraction
  5. [TIMER STOPS]
  6. Save plot (PNG) and report (MD)

INSTALL:
  pip install numpy matplotlib

RUN:
  python ransac_line_extraction.py
"""

import csv
import os
import math
import time
import random
from datetime import datetime

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker

# ======================================================================
#  USER PARAMETERS
# ======================================================================

INPUT_CSV   = r"C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_11.csv"
OUTPUT_DIR  = r"C:\Users\Asus\Desktop\LIDAR\SMF"

K_CALIB = 1.0037
B_CALIB = 5.0307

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

N_MODEL_POINTS       = 2
TOLERANCE_SIGMA_MULT = 2.0
CONFIDENCE_Z         = 0.99
MAX_LINES            = 20
FAILURE_LIMIT        = 5
MIN_T_ABSOLUTE       = 7
T_FRACTION_OF_N      = 0.02

RANDOM_SEED = None


# ======================================================================
#  PRE-PROCESSING (NOT timed)
# ======================================================================

def read_and_prepare_scan(filepath):
    """
    Step 1: Read raw (angle_deg, distance_mm) from CSV.
    Step 2: Apply calibration  d_cal = K_CALIB * d_raw + B_CALIB.
    Step 3: Convert to Cartesian using GUI CONVENTION:
            x = d_cal * sin(angle)   (right = +X)
            y = d_cal * cos(angle)   (front = +Y)
    """
    angles = []
    dists  = []

    with open(filepath, 'r') as f:
        reader = csv.DictReader(f)
        # Accept either naming style used across our scripts
        fieldnames = reader.fieldnames
        angle_key  = 'Angle_deg' if 'Angle_deg' in fieldnames else 'angle_deg'
        dist_key   = 'Distance_mm' if 'Distance_mm' in fieldnames else 'distance_mm'
        for row in reader:
            angles.append(float(row[angle_key]))
            dists.append(float(row[dist_key]))

    angles = np.array(angles)
    dists  = np.array(dists)

    dists_cal = K_CALIB * dists + B_CALIB

    rad = np.radians(angles)
    # GUI convention -- matches live point cloud viewer exactly
    X = dists_cal * np.sin(rad)
    Y = dists_cal * np.cos(rad)

    return X, Y, dists_cal


def build_sigma_interpolator(noise_model):
    table = sorted(noise_model, key=lambda p: p[0])
    dist_vals  = np.array([p[0] for p in table])
    sigma_vals = np.array([p[1] for p in table])

    def sigma_at(distance):
        return np.interp(distance, dist_vals, sigma_vals)

    return sigma_at


# ======================================================================
#  CORE RANSAC MATH
# ======================================================================

def fit_line_two_points(x1, y1, x2, y2):
    dx = x2 - x1
    dy = y2 - y1
    length = math.hypot(dx, dy)
    if length < 1e-9:
        return None

    theta = math.atan2(dy, dx)
    alpha = theta + math.pi / 2.0
    rho   = x1 * math.cos(alpha) + y1 * math.sin(alpha)

    if rho < 0:
        rho   = -rho
        alpha = alpha + math.pi
    alpha = alpha % (2 * math.pi)

    return rho, alpha


def fit_line_least_squares(X, Y):
    cx = np.mean(X)
    cy = np.mean(Y)
    dx = X - cx
    dy = Y - cy

    Sxx = np.sum(dx ** 2)
    Syy = np.sum(dy ** 2)
    Sxy = np.sum(dx * dy)

    alpha = 0.5 * math.atan2(-2 * Sxy, (Syy - Sxx))
    rho   = cx * math.cos(alpha) + cy * math.sin(alpha)

    if rho < 0:
        rho   = -rho
        alpha = alpha + math.pi
    alpha = alpha % (2 * math.pi)

    return rho, alpha, cx, cy


def perpendicular_distance(X, Y, rho, alpha):
    return np.abs(rho - X * np.cos(alpha) - Y * np.sin(alpha))


# ======================================================================
#  ADAPTIVE TRIAL COUNT
# ======================================================================

def adaptive_k(w, n=N_MODEL_POINTS, z=CONFIDENCE_Z):
    w = min(max(w, 1e-6), 1.0 - 1e-6)
    denom = math.log(1.0 - (w ** n))
    if denom == 0:
        return 1
    k = math.log(1.0 - z) / denom
    return max(1, int(math.ceil(k)))


# ======================================================================
#  SINGLE-LINE RANSAC
# ======================================================================

def ransac_single_line(X, Y, sigma_at, t_threshold):
    N = len(X)
    if N < t_threshold:
        return None, 0, 0.0

    point_distances = np.sqrt(X ** 2 + Y ** 2)
    sigma_per_point  = sigma_at(point_distances)
    tol_per_point    = TOLERANCE_SIGMA_MULT * sigma_per_point

    best_inlier_idx = None
    best_count      = 0
    w_estimate      = 1.0 / N
    k_limit         = adaptive_k(w_estimate)

    trial = 0
    indices = np.arange(N)

    while trial < k_limit:
        trial += 1

        i1, i2 = random.sample(range(N), 2)
        fitted = fit_line_two_points(X[i1], Y[i1], X[i2], Y[i2])
        if fitted is None:
            continue
        rho, alpha = fitted

        dists_to_line = perpendicular_distance(X, Y, rho, alpha)
        inlier_mask   = dists_to_line <= tol_per_point
        inlier_idx    = indices[inlier_mask]
        count         = len(inlier_idx)

        if count > best_count:
            best_count      = count
            best_inlier_idx = inlier_idx

            w_estimate = count / N
            k_limit    = adaptive_k(w_estimate)

    if best_count >= t_threshold:
        return best_inlier_idx, trial, w_estimate
    else:
        return None, trial, w_estimate


# ======================================================================
#  SEQUENTIAL MULTI-LINE RANSAC
# ======================================================================

def sequential_ransac(X, Y, sigma_at):
    N_total = len(X)
    t_threshold = max(MIN_T_ABSOLUTE, int(T_FRACTION_OF_N * N_total))

    remaining_idx = np.arange(N_total)
    lines = []

    consecutive_failures = 0
    total_trials = 0
    line_num = 0

    while True:
        n_remaining = len(remaining_idx)

        if n_remaining < t_threshold:
            break
        if line_num >= MAX_LINES:
            break
        if consecutive_failures >= FAILURE_LIMIT:
            break

        Xr = X[remaining_idx]
        Yr = Y[remaining_idx]

        line_start_time = time.time()
        local_inlier_idx, trials_used, w_final = ransac_single_line(
            Xr, Yr, sigma_at, t_threshold
        )
        line_elapsed = time.time() - line_start_time
        total_trials += trials_used

        if local_inlier_idx is None:
            consecutive_failures += 1
            continue

        consecutive_failures = 0
        line_num += 1

        global_inlier_idx = remaining_idx[local_inlier_idx]

        rho, alpha, cx, cy = fit_line_least_squares(
            X[global_inlier_idx], Y[global_inlier_idx]
        )

        final_dists = perpendicular_distance(
            X[global_inlier_idx], Y[global_inlier_idx], rho, alpha
        )
        dispersion_rms = float(np.sqrt(np.mean(final_dists ** 2)))

        lines.append({
            'line_num'     : line_num,
            'rho'          : rho,
            'alpha_rad'    : alpha,
            'alpha_deg'    : math.degrees(alpha),
            'cx'           : cx,
            'cy'           : cy,
            'inlier_idx'   : global_inlier_idx,
            'inlier_count' : len(global_inlier_idx),
            'trials_used'  : trials_used,
            'w_final'      : w_final,
            'dispersion_rms_mm': dispersion_rms,
            'time_sec'     : line_elapsed,
        })

        remaining_mask = np.ones(len(remaining_idx), dtype=bool)
        remaining_mask[local_inlier_idx] = False
        remaining_idx = remaining_idx[remaining_mask]

    summary = {
        't_threshold'        : t_threshold,
        'n_total_points'     : N_total,
        'n_points_unassigned': len(remaining_idx),
        'total_trials'       : total_trials,
        'lines_found'        : len(lines),
        'stopped_reason'     : (
            'min_points_reached' if len(remaining_idx) < t_threshold else
            'max_lines_reached'  if len(lines) >= MAX_LINES else
            'consecutive_failures'
        ),
    }

    return lines, summary, remaining_idx


# ======================================================================
#  POST-PROCESSING -- PLOT (NOT timed)
# ======================================================================

def save_plot(X, Y, lines, unassigned_idx, output_path):
    fig, ax = plt.subplots(figsize=(12, 12), facecolor='white')
    ax.set_facecolor('white')

    if len(unassigned_idx) > 0:
        ax.scatter(
            X[unassigned_idx], Y[unassigned_idx],
            s=8, color='#999999', alpha=0.6,
            label=f'Unassigned ({len(unassigned_idx)} pts)'
        )

    color_cycle = plt.cm.tab20(np.linspace(0, 1, max(len(lines), 1)))

    for i, line in enumerate(lines):
        idx   = line['inlier_idx']
        color = color_cycle[i % len(color_cycle)]

        ax.scatter(
            X[idx], Y[idx],
            s=10, color=color,
            label=f"Line {line['line_num']} ({line['inlier_count']} pts)"
        )

        rho, alpha = line['rho'], line['alpha_rad']
        px = X[idx]
        py = Y[idx]

        if abs(math.sin(alpha)) > 1e-3:
            x_range = np.array([px.min(), px.max()])
            y_range = (rho - x_range * math.cos(alpha)) / math.sin(alpha)
        else:
            y_range = np.array([py.min(), py.max()])
            x_range = (rho - y_range * math.sin(alpha)) / math.cos(alpha)

        ax.plot(x_range, y_range, color=color, linewidth=2.0, alpha=0.9)

    ax.set_xlabel('X (mm)  [right = +]', fontsize=11, color='black')
    ax.set_ylabel('Y (mm)  [front = +]', fontsize=11, color='black')
    ax.set_title('Sequential RANSAC -- Extracted Lines', fontsize=13,
                 fontweight='bold', color='black')

    ax.grid(True, which='major', color='#aaaaaa', linewidth=0.5)
    ax.set_axisbelow(True)
    ax.xaxis.set_minor_locator(ticker.AutoMinorLocator(4))
    ax.yaxis.set_minor_locator(ticker.AutoMinorLocator(4))
    ax.tick_params(colors='black')
    for spine in ax.spines.values():
        spine.set_color('black')

    ax.axis('equal')
    ax.legend(fontsize=7, loc='upper right', facecolor='white',
              edgecolor='black', ncol=2)

    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches='tight', facecolor='white')
    plt.close(fig)


# ======================================================================
#  POST-PROCESSING -- MARKDOWN REPORT (NOT timed)
# ======================================================================

def save_report(lines, summary, exec_time_sec, output_path,
                 input_csv, t_threshold):
    with open(output_path, 'w', encoding='utf-8') as f:
        f.write("# Sequential RANSAC Line Extraction Report\n\n")
        f.write(f"**Input scan:** `{input_csv}`\n\n")
        f.write(f"**Generated:** {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n\n")

        f.write("## Coordinate Convention\n\n")
        f.write("`x = dist * sin(angle)`, `y = dist * cos(angle)` "
                "(0 deg = front = +Y, 90 deg = right = +X, CW positive) -- "
                "matches the live point cloud viewer.\n\n")

        f.write("## Algorithm Parameters\n\n")
        f.write(f"- Calibration: `d_cal = {K_CALIB} * d_raw + {B_CALIB}`\n")
        f.write(f"- Model points required (n): {N_MODEL_POINTS}\n")
        f.write(f"- Error tolerance: {TOLERANCE_SIGMA_MULT} x sigma(distance), "
                f"sigma interpolated from {len(NOISE_MODEL)}-point noise model\n")
        f.write(f"- Confidence (z): {CONFIDENCE_Z}\n")
        f.write(f"- Minimum consensus threshold (t): {t_threshold}\n")
        f.write(f"- Max lines cap: {MAX_LINES}\n")
        f.write(f"- Consecutive failure limit: {FAILURE_LIMIT}\n\n")

        f.write("## Execution Summary\n\n")
        f.write(f"- **Algorithm execution time:** {exec_time_sec:.4f} seconds "
                f"(RANSAC core only)\n")
        f.write(f"- Total points in scan: {summary['n_total_points']}\n")
        f.write(f"- Total RANSAC trials across all lines: {summary['total_trials']}\n")
        f.write(f"- Lines successfully extracted: {summary['lines_found']}\n")
        f.write(f"- Points left unassigned: {summary['n_points_unassigned']}\n")
        f.write(f"- Stopping reason: {summary['stopped_reason']}\n\n")

        f.write("## Extracted Lines\n\n")
        f.write("| Line | rho (mm) | alpha (deg) | Inliers | Trials | "
                "Final w | Dispersion RMS (mm) | Time (s) |\n")
        f.write("|---|---|---|---|---|---|---|---|\n")
        for line in lines:
            f.write(
                f"| {line['line_num']} "
                f"| {line['rho']:.2f} "
                f"| {line['alpha_deg']:.2f} "
                f"| {line['inlier_count']} "
                f"| {line['trials_used']} "
                f"| {line['w_final']:.4f} "
                f"| {line['dispersion_rms_mm']:.3f} "
                f"| {line['time_sec']:.4f} |\n"
            )


# ======================================================================
#  MAIN
# ======================================================================

def main():
    if RANDOM_SEED is not None:
        random.seed(RANDOM_SEED)

    os.makedirs(OUTPUT_DIR, exist_ok=True)

    print("=" * 65)
    print("  Sequential RANSAC Line Extraction")
    print("=" * 65)
    print(f"  Input CSV : {INPUT_CSV}")
    print("=" * 65)
    print()

    print("  Pre-processing: reading CSV, calibrating, converting to XY...")
    X, Y, dists_cal = read_and_prepare_scan(INPUT_CSV)
    sigma_at = build_sigma_interpolator(NOISE_MODEL)
    print(f"  Loaded {len(X)} points.\n")

    print("  Running sequential RANSAC...")
    t_start = time.time()
    lines, summary, unassigned_idx = sequential_ransac(X, Y, sigma_at)
    t_end = time.time()
    exec_time_sec = t_end - t_start

    print(f"  Done. {summary['lines_found']} lines found in "
          f"{exec_time_sec:.4f} seconds.\n")

    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    png_path = os.path.join(OUTPUT_DIR, f"test_environment_11_ransac_{ts}.png")
    md_path  = os.path.join(OUTPUT_DIR, f"test_environment_11_ransac_{ts}.md")

    print("  Saving plot...")
    save_plot(X, Y, lines, unassigned_idx, png_path)

    print("  Saving report...")
    save_report(lines, summary, exec_time_sec, md_path,
               INPUT_CSV, summary['t_threshold'])

    print()
    print("=" * 65)
    print(f"  PNG saved : {png_path}")
    print(f"  MD  saved : {md_path}")
    print("=" * 65)


if __name__ == "__main__":
    main()