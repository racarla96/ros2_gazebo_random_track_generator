#!/usr/bin/env python3
"""
Generate a random 2D racing circuit and export it to PNG, CSV, YAML, and SDF.
Usable as: ros2 run ros2_gazebo_random_track_generator generate_track [args]
         or: python3 generate_track.py [args]
"""

import argparse
import os
import time

import numpy as np

from ros2_gazebo_random_track_generator.spline import generate_control_points, sample_catmull_rom, has_self_intersection
from ros2_gazebo_random_track_generator.geometry import (
    compute_arc_length, compute_tangents, compute_yaw,
    compute_curvature, compute_normals, compute_borders,
    scale_points, total_length,
)
from ros2_gazebo_random_track_generator.exporters.png_exporter import export_png
from ros2_gazebo_random_track_generator.exporters.csv_exporter import export_csv
from ros2_gazebo_random_track_generator.exporters.yaml_exporter import export_yaml
from ros2_gazebo_random_track_generator.exporters.sdf_exporter import export_sdf


def parse_args():
    p = argparse.ArgumentParser(
        description='Generate a random 2D racing circuit.',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument('--num_curves',    type=int,   default=12,     help='Control points (≈ number of curves)')
    p.add_argument('--track_width',   type=float, default=4.0,    help='Track width (m)')
    p.add_argument('--radius_min',    type=float, default=20.0,   help='Min ring radius (m)')
    p.add_argument('--radius_max',    type=float, default=50.0,   help='Max ring radius (m)')
    p.add_argument('--irregularity',  type=float, default=0.4,    help='Radial irregularity [0.0–1.0]')
    p.add_argument('--target_length', type=float, default=-1.0,   help='Desired total length in m (-1 = no scaling)')
    p.add_argument('--samples',       type=int,   default=1000,   help='Sample points along the spline')
    p.add_argument('--seed',          type=int,   default=-1,     help='Random seed (-1 = random)')
    p.add_argument('--boundary',      type=str,   default='cones',
                   choices=['cones', 'walls', 'both', 'none'],    help='Boundary element type')
    p.add_argument('--cone_spacing',  type=float, default=3.0,    help='Arc-length spacing between cones (m)')
    p.add_argument('--wall_height',   type=float, default=1.0,    help='Wall height (m)')
    p.add_argument('--output_dir',    type=str,   default='.',    help='Output directory')
    p.add_argument('--name',          type=str,   default='track',help='Base name for output files')
    p.add_argument('--max_retries',   type=int,   default=10,     help='Max retries on self-intersection')
    return p.parse_args()


def _sample_indices_at_spacing(arc_s, total_len, spacing):
    """Return unique sample indices at regular arc-length intervals."""
    targets = np.arange(0.0, total_len, spacing)
    indices = np.searchsorted(arc_s, targets)
    indices = np.clip(indices, 0, len(arc_s) - 1)
    return np.unique(indices)


def build_track_data(args, seed):
    """
    Core generation loop. Returns a dict with all track geometry and metadata.
    Raises RuntimeError if a valid (non-self-intersecting) track cannot be found.
    """
    rng = np.random.default_rng(seed)

    r_min = args.radius_min
    r_max = args.radius_max
    center_pts = None

    for attempt in range(args.max_retries):
        ctrl_seed = int(rng.integers(0, 2 ** 31))
        ctrl_rng = np.random.default_rng(ctrl_seed)
        ctrl_pts = generate_control_points(args.num_curves, r_min, r_max,
                                           args.irregularity, ctrl_rng)
        sampled = sample_catmull_rom(ctrl_pts, args.samples)

        if not has_self_intersection(sampled):
            center_pts = sampled
            break

        print(f'  [warn] Self-intersection on attempt {attempt + 1}, retrying…')

    if center_pts is None:
        new_rmin = r_min * 1.25
        new_rmax = r_max * 1.25
        print(f'  [warn] {args.max_retries} retries exhausted.')
        print(f'         Increasing radius_min → {new_rmin:.1f} m, '
              f'radius_max → {new_rmax:.1f} m and halving irregularity.')
        fallback_rng = np.random.default_rng(seed ^ 0xDEAD)
        ctrl_pts = generate_control_points(args.num_curves, new_rmin, new_rmax,
                                           args.irregularity * 0.5, fallback_rng)
        center_pts = sample_catmull_rom(ctrl_pts, args.samples)

    # Optional scaling to target length
    arc_s, length = compute_arc_length(center_pts)
    actual_length = total_length(center_pts)

    if args.target_length > 0.0:
        factor = args.target_length / actual_length
        center_pts = scale_points(center_pts, factor)
        arc_s, _ = compute_arc_length(center_pts)
        actual_length = args.target_length

    # Geometric properties
    tangents = compute_tangents(center_pts)
    yaw = compute_yaw(tangents)
    curvature = compute_curvature(center_pts, tangents)
    normals = compute_normals(tangents)
    half_w = args.track_width * 0.5
    left_border, right_border = compute_borders(center_pts, normals, half_w)

    # Cone positions (used for 'cones' and 'both')
    left_cones = np.empty((0, 2))
    right_cones = np.empty((0, 2))
    if args.boundary in ('cones', 'both'):
        idx = _sample_indices_at_spacing(arc_s, actual_length, args.cone_spacing)
        left_cones = left_border[idx]
        right_cones = right_border[idx]

    # Wall border point samples (used for 'walls' and 'both')
    left_wall_pts = np.empty((0, 2))
    right_wall_pts = np.empty((0, 2))
    if args.boundary in ('walls', 'both'):
        # Wall segment length ~= cone_spacing for consistent density
        spacing = max(1.0, args.cone_spacing)
        idx = _sample_indices_at_spacing(arc_s, actual_length, spacing)
        left_wall_pts = left_border[idx]
        right_wall_pts = right_border[idx]

    return {
        'center':        center_pts,
        'left':          left_border,
        'right':         right_border,
        'arc_s':         arc_s,
        'yaw':           yaw,
        'curvature':     curvature,
        'total_length':  actual_length,
        'left_cones':    left_cones,
        'right_cones':   right_cones,
        'left_wall_pts': left_wall_pts,
        'right_wall_pts': right_wall_pts,
        'boundary':      args.boundary,
        'num_curves':    args.num_curves,
        'track_width':   args.track_width,
        'wall_height':   args.wall_height,
        'seed':          seed,
        'name':          args.name,
    }


def main():
    args = parse_args()

    seed = args.seed if args.seed >= 0 else int(np.random.default_rng().integers(0, 2 ** 31))

    os.makedirs(args.output_dir, exist_ok=True)
    base = os.path.join(args.output_dir, args.name)

    print(f"Generating track '{args.name}' (seed={seed})…")
    t0 = time.time()
    track = build_track_data(args, seed)
    print(f'  Generation: {time.time() - t0:.2f} s')

    written = []

    png_path = base + '.png'
    export_png(track, png_path)
    written.append(png_path)

    csv_path = base + '.csv'
    export_csv(track, csv_path)
    written.append(csv_path)

    yaml_path = base + '.yaml'
    export_yaml(track, yaml_path)
    written.append(yaml_path)

    sdf_path = base + '.world'
    export_sdf(track, sdf_path, args)
    written.append(sdf_path)

    n_cones = len(track['left_cones']) + (
        len(track['right_cones']) if args.boundary == 'cones' else 0
    )
    n_wall_segs = len(track['left_wall_pts']) + len(track['right_wall_pts'])

    print('\n--- Summary ---')
    print(f'  Seed:            {seed}')
    print(f'  Total length:    {track["total_length"]:.1f} m')
    print(f'  Track width:     {track["track_width"]:.1f} m')
    print(f'  Control points:  {track["num_curves"]}')
    print(f'  Sample points:   {len(track["center"])}')
    if args.boundary in ('cones', 'both'):
        print(f'  Cones:           {n_cones}')
    if args.boundary in ('walls', 'both'):
        print(f'  Wall segments:   {n_wall_segs}')
    print('  Files written:')
    for path in written:
        print(f'    {path}')


if __name__ == '__main__':
    main()
