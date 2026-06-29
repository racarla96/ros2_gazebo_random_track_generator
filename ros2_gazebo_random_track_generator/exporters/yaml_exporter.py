"""YAML exporter: nav_msgs/Path-compatible format + track_info."""

import math


def export_yaml(track_data, filepath):
    center = track_data['center']
    yaw = track_data['yaw']

    lines = [
        'header:',
        '  frame_id: "map"',
        'poses:',
    ]

    for i in range(len(center)):
        y = float(yaw[i])
        qz = math.sin(y * 0.5)
        qw = math.cos(y * 0.5)
        lines += [
            '  - pose:',
            '      position:',
            f'        x: {center[i, 0]:.6f}',
            f'        y: {center[i, 1]:.6f}',
            '        z: 0.0',
            '      orientation:',
            '        x: 0.0',
            '        y: 0.0',
            f'        z: {qz:.8f}',
            f'        w: {qw:.8f}',
        ]

    lines += [
        'track_info:',
        f'  total_length_m: {track_data["total_length"]:.4f}',
        f'  track_width_m: {float(track_data["track_width"]):.4f}',
        f'  seed: {int(track_data["seed"])}',
        f'  num_curves: {int(track_data["num_curves"])}',
    ]

    with open(filepath, 'w') as f:
        f.write('\n'.join(lines) + '\n')

    print(f'  YAML written: {filepath}')
