"""
YDLIDAR X4PRO - Surface Reflectance Analyser
=============================================

WHAT THIS DOES:
  Reads a CSV produced by surface_sampler.py.
  Extracts colour and true distance from the filename.
  Computes mean, variance, standard deviation.
  Prints a results table to terminal.
  Plots a histogram with:
    - Every unique distance value on X axis (no grouping)
    - Count above every data point
    - Sigma annotation near peak
    - Side panel with experiment details
  Saves histogram as {experiment_name}_hist.png

FILENAME CONVENTION:
  {colour}_{true_distance_mm}_{timestamp}.csv
  Example: yellow_150_20260606_182913.csv

REQUIRES:
  pip install matplotlib   (numpy comes with matplotlib automatically)

RUN:
  python surface_analyser.py
"""

import csv
import os
import sys
import math
import numpy as np
from matplotlib.ticker import FixedLocator, FixedFormatter
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import matplotlib.ticker as ticker

# ======================================================================
#  USER PARAMETERS
# ======================================================================

INPUT_CSV = r"C:\Users\Asus\Desktop\LIDAR\yellow_150_20260612_013246.csv"   # <- paste your CSV path here

# ======================================================================
#  FILENAME PARSER
# ======================================================================

def extract_metadata(filepath):
    basename = os.path.basename(filepath)
    name     = os.path.splitext(basename)[0]
    parts    = name.split('_')
    if len(parts) < 2:
        raise ValueError(f"Filename must follow format: colour_distance_timestamp.csv")
    colour       = parts[0]
    true_dist_mm = float(parts[1])
    return colour, true_dist_mm


# ======================================================================
#  STATISTICS - first principles
# ======================================================================

def compute_stats(samples):
    n        = len(samples)
    mean     = sum(samples) / n
    variance = sum((x - mean) ** 2 for x in samples) / n
    std_dev  = math.sqrt(variance)
    return mean, variance, std_dev


# ======================================================================
#  MAIN
# ======================================================================

def main():

    # -- Validate -------------------------------------------------------
    if not os.path.exists(INPUT_CSV):
        print(f"ERROR: File not found: {INPUT_CSV}")
        sys.exit(1)

    try:
        colour, true_dist_mm = extract_metadata(INPUT_CSV)
    except ValueError as e:
        print(f"ERROR: {e}")
        sys.exit(1)

    # -- Output filename ------------------------------------------------
    parts     = os.path.splitext(os.path.basename(INPUT_CSV))[0].split('_')
    exp_label = f"{parts[0]}_{parts[1]}"
    hist_png  = f"{exp_label}_hist.png"

    # -- Read CSV -------------------------------------------------------
    samples = []
    with open(INPUT_CSV, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            samples.append(float(row['distance_mm']))

    if not samples:
        print("ERROR: CSV is empty.")
        sys.exit(1)

    n = len(samples)

    # -- Statistics -----------------------------------------------------
    mean, variance, std_dev = compute_stats(samples)
    error_mm  = mean - true_dist_mm
    error_pct = abs(error_mm) / true_dist_mm * 100 if true_dist_mm != 0 else 0.0

    # -- Count unique values using numpy — needed before table ----------
    arr_pre        = np.round(np.array(samples), 6)
    uv_pre, ct_pre = np.unique(arr_pre, return_counts=True)
    peak_idx_pre   = int(np.argmax(ct_pre))
    peak_val_pre   = uv_pre[peak_idx_pre]
    peak_count_pre = int(ct_pre[peak_idx_pre])

    # -- Print table ----------------------------------------------------
    col_w = 30
    val_w = 20
    sep   = "  " + "-" * (col_w + val_w + 4)

    print()
    print("  " + "=" * (col_w + val_w + 4))
    print(f"  {'EXPERIMENT RESULTS':^{col_w + val_w + 2}}")
    print(f"  {'Experiment':^{col_w + val_w + 2}}: {exp_label}")
    print("  " + "=" * (col_w + val_w + 4))
    print(f"  {'Parameter':<{col_w}}  {'Value':>{val_w}}")
    print(sep)
    print(f"  {'Colour':<{col_w}}  {colour:>{val_w}}")
    print(f"  {'Samples collected':<{col_w}}  {n:>{val_w}}")
    print(sep)
    print(f"  {'True distance':<{col_w}}  {true_dist_mm:>{val_w}.2f} mm")
    print(f"  {'Mean (u)':<{col_w}}  {mean:>{val_w}.6f} mm")
    print(f"  {'Error (u - true distance)':<{col_w}}  {error_mm:>+{val_w}.6f} mm")
    print(f"  {'Error percentage':<{col_w}}  {error_pct:>{val_w}.4f} %")
    print(sep)
    print(f"  {'Variance (s^2)':<{col_w}}  {variance:>{val_w}.6f} mm^2")
    print(f"  {'Standard deviation (s)':<{col_w}}  {std_dev:>{val_w}.6f} mm")
    print(sep)
    print(f"  {'Most frequent distance':<{col_w}}  {'{:.6f} mm'.format(peak_val_pre):>{val_w}}")
    print(f"  {'Frequency of above':<{col_w}}  {'{} times'.format(peak_count_pre):>{val_w}}")
    total_verified  = int(ct_pre.sum())
    verified_str    = f"{total_verified} / {n}"
    unique_str      = str(len(uv_pre))
    print(sep)
    print(f"  {'Unique distance values':<{col_w}}  {unique_str:>{val_w}}")
    print(f"  {'Total samples verified':<{col_w}}  {verified_str:>{val_w}}")
    print("  " + "=" * (col_w + val_w + 4))
    print()

    # -- Count unique values using numpy --------------------------------
    # numpy unique() finds every distinct value and counts occurrences
    # round to 6dp to match CSV precision — no grouping of close values
    arr = np.round(np.array(samples), 6)
    unique_vals, counts = np.unique(arr, return_counts=True)

    peak_idx   = int(np.argmax(counts))
    peak_val   = unique_vals[peak_idx]
    peak_count = int(counts[peak_idx])



    # -- X axis setup ---------------------------------------------------
    x_pad = max((unique_vals[-1] - unique_vals[0]) * 0.08, 0.05)

    # Y axis adaptive ticks
    if peak_count <= 50:
        y_major, y_minor = 10, 2
    elif peak_count <= 200:
        y_major, y_minor = 25, 5
    elif peak_count <= 500:
        y_major, y_minor = 50, 10
    elif peak_count <= 1000:
        y_major, y_minor = 100, 25
    else:
        y_major, y_minor = 200, 50

    # -- Side panel text — full table matching terminal output ----------
    total_verified_str = f"{int(ct_pre.sum())} / {n}"
    side_text = (
        f"Experiment       : {exp_label}\n"
        f"Colour           : {colour}\n"
        f"Samples          : {n}\n"
        f"\n"
        f"True distance    : {true_dist_mm:.2f} mm\n"
        f"Mean (u)         : {mean:.6f} mm\n"
        f"Error            : {error_mm:+.6f} mm\n"
        f"Error %          : {error_pct:.4f} %\n"
        f"\n"
        f"Variance (s^2)   : {variance:.6f} mm^2\n"
        f"Std dev (s)      : {std_dev:.6f} mm\n"
        f"\n"
        f"Most frequent    : {peak_val_pre:.6f} mm\n"
        f"Frequency        : {peak_count_pre} times\n"
        f"\n"
        f"Unique values    : {len(unique_vals)}\n"
        f"Total verified   : {total_verified_str}"
    )

    # -- Plot -----------------------------------------------------------
    fig = plt.figure(figsize=(18, 8), facecolor='white')
    gs  = gridspec.GridSpec(1, 2, width_ratios=[3, 1], wspace=0.05)

    ax_hist = fig.add_subplot(gs[0])
    ax_info = fig.add_subplot(gs[1])
    ax_hist.set_facecolor('white')

    # Main curve with dot markers
    ax_hist.plot(
        unique_vals, counts,
        color='#0000cc',
        linewidth=1.2,
        marker='o',
        markersize=5,
        markerfacecolor='#0000cc',
        markeredgecolor='#0000cc',
        label=f'{colour} surface'
    )

    # Mean vertical line
    ax_hist.axvline(
        mean, color='red', linewidth=1.2, linestyle='--',
        label=f'u = {mean:.4f} mm'
    )

    # True distance vertical line
    ax_hist.axvline(
        true_dist_mm, color='green', linewidth=1.5, linestyle=':',
        label=f'True = {true_dist_mm:.0f} mm'
    )

    # Sigma text near peak — no arrow
    ax_hist.text(
        peak_val + std_dev * 1.5,
        peak_count * 0.90,
        f's = {std_dev:.4f} mm',
        fontsize=10, color='#0000cc', fontweight='bold'
    )

    # Count label above every data point
    for xv, yv in zip(unique_vals, counts):
        if yv > 0:
            ax_hist.annotate(
                str(int(yv)),
                xy=(xv, yv),
                xytext=(0, 5),
                textcoords='offset points',
                ha='center', va='bottom',
                fontsize=7, color='#0000cc',
                fontweight='bold'
            )

    # -- Grid -----------------------------------------------------------
    ax_hist.grid(True, which='major', color='#aaaaaa', linewidth=0.5)
    ax_hist.grid(True, which='minor', color='#dddddd', linewidth=0.3)
    ax_hist.set_axisbelow(True)

    # -- X axis — FixedLocator at every unique value + fine minor ticks --
    # FuncFormatter receives the actual tick position (150.222 etc.)
    # and formats it directly — prevents matplotlib offset subtraction
    from matplotlib.ticker import FuncFormatter
    ax_hist.xaxis.set_major_locator(FixedLocator(unique_vals))
    ax_hist.xaxis.set_major_formatter(FuncFormatter(lambda x, p: f'{x:.3f}'))
    ax_hist.set_xlim(unique_vals[0] - x_pad, unique_vals[-1] + x_pad)
    ax_hist.tick_params(axis='x', which='major', rotation=90,
                        labelsize=8, length=6)

    # -- Y axis — halved major step for twice as many labels ------------
    y_major_fine = max(y_major // 2, 1)   # halve for finer labelling
    y_minor_fine = max(y_minor // 2, 1)   # halve minor ticks too
    ax_hist.yaxis.set_major_locator(ticker.MultipleLocator(y_major_fine))
    ax_hist.yaxis.set_minor_locator(ticker.MultipleLocator(y_minor_fine))
    ax_hist.yaxis.set_major_formatter(ticker.FormatStrFormatter('%d'))
    ax_hist.tick_params(axis='y', which='major', labelsize=9, length=6)
    ax_hist.tick_params(axis='y', which='minor', length=3)
    ax_hist.set_ylim(0, peak_count * 1.25)

    # -- Labels ---------------------------------------------------------
    ax_hist.set_xlabel('Distance (mm)', color='black', fontsize=11)
    ax_hist.set_ylabel('Number of samples', color='black', fontsize=11)
    ax_hist.set_title('Histogram', color='black',
                      fontsize=13, fontweight='bold')
    ax_hist.tick_params(axis='y', colors='black', labelsize=9)
    for spine in ax_hist.spines.values():
        spine.set_color('black')
        spine.set_linewidth(0.8)

    ax_hist.legend(
        facecolor='white', edgecolor='black',
        labelcolor='black', fontsize=9, loc='upper right'
    )

    # -- Info panel — identical to previous ----------------------------
    ax_info.set_facecolor('white')
    ax_info.set_xticks([])
    ax_info.set_yticks([])
    for spine in ax_info.spines.values():
        spine.set_color('#aaaaaa')
        spine.set_linewidth(0.5)

    ax_info.text(
        0.08, 0.95, side_text,
        transform=ax_info.transAxes,
        fontsize=9, color='black',
        verticalalignment='top',
        fontfamily='monospace',
        bbox=dict(boxstyle='round,pad=0.5',
                  facecolor='white', edgecolor='black',
                  linewidth=0.6)
    )

    plt.subplots_adjust(bottom=0.22)   # extra space for rotated X labels
    plt.savefig(hist_png, dpi=150, bbox_inches='tight', facecolor='white')
    print(f"  Histogram saved to : {hist_png}")
    plt.show()


if __name__ == "__main__":
    main()