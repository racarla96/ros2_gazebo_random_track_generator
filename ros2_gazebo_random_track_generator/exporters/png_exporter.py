"""PNG exporter: top-down track visualization using matplotlib."""

import numpy as np

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.lines import Line2D


def export_png(track_data, filepath):
    """Render a top-down view of the track and save as PNG (≥ 1024×1024 px)."""
    dpi = 102
    fig_in = 1024 / dpi  # ~10 inches → 1024 px at 102 dpi

    fig, ax = plt.subplots(figsize=(fig_in, fig_in), dpi=dpi)
    fig.patch.set_facecolor('white')
    ax.set_facecolor('white')

    center = track_data['center']
    left = track_data['left']
    right = track_data['right']
    boundary = track_data['boundary']

    # Filled track area (light gray)
    bx = np.concatenate([left[:, 0], right[::-1, 0], [left[0, 0]]])
    by = np.concatenate([left[:, 1], right[::-1, 1], [left[0, 1]]])
    ax.fill(bx, by, color='#d8d8d8', zorder=1)

    # Track borders (dark gray)
    for border, _ in [(left, None), (right, None)]:
        bx2 = np.append(border[:, 0], border[0, 0])
        by2 = np.append(border[:, 1], border[0, 1])
        ax.plot(bx2, by2, color='#333333', linewidth=1.5, zorder=2)

    # Center line (black dashed)
    cx = np.append(center[:, 0], center[0, 0])
    cy = np.append(center[:, 1], center[0, 1])
    ax.plot(cx, cy, color='black', linewidth=0.9, linestyle='--', zorder=3)

    legend_handles = [
        mpatches.Patch(color='#d8d8d8', label=f'Track  (width {track_data["track_width"]:.1f} m)'),
        Line2D([0], [0], color='black', linestyle='--', label='Center line'),
    ]

    # Cones (shown for 'cones' and 'both')
    if boundary in ('cones', 'both'):
        lc = track_data.get('left_cones')
        rc = track_data.get('right_cones')
        if lc is not None and len(lc):
            ax.scatter(lc[:, 0], lc[:, 1], c='#1a1aff', s=12, zorder=5)
            legend_handles.append(
                Line2D([0], [0], marker='o', color='w', markerfacecolor='#1a1aff',
                       markersize=6, label='Left cones (blue)')
            )
        if rc is not None and len(rc):
            ax.scatter(rc[:, 0], rc[:, 1], c='#ffd700', s=12, zorder=5,
                       edgecolors='#998800', linewidths=0.4)
            legend_handles.append(
                Line2D([0], [0], marker='o', color='w', markerfacecolor='#ffd700',
                       markersize=6, label='Right cones (yellow)')
            )

    # Info box
    info = (
        f'Length: {track_data["total_length"]:.1f} m  |  '
        f'Curves: {track_data["num_curves"]}  |  '
        f'Width: {track_data["track_width"]:.1f} m  |  '
        f'Seed: {track_data["seed"]}'
    )
    ax.text(0.02, 0.02, info, transform=ax.transAxes, fontsize=7,
            verticalalignment='bottom',
            bbox=dict(boxstyle='round,pad=0.3', facecolor='white', alpha=0.85, linewidth=0.5))

    ax.set_aspect('equal')
    ax.set_xlabel('x (m)', fontsize=9)
    ax.set_ylabel('y (m)', fontsize=9)
    ax.set_title(f'Track: {track_data["name"]}', fontsize=10)
    ax.grid(True, alpha=0.25, linewidth=0.5)
    ax.legend(handles=legend_handles, loc='upper right', fontsize=8, framealpha=0.85)

    fig.tight_layout()
    fig.savefig(filepath, dpi=dpi, bbox_inches='tight', facecolor='white')
    plt.close(fig)

    print(f'  PNG written: {filepath}')
