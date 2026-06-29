"""CSV exporter: s, x, y, yaw, curvature, left_x, left_y, right_x, right_y."""

import csv


def export_csv(track_data, filepath):
    center = track_data['center']
    left = track_data['left']
    right = track_data['right']
    arc_s = track_data['arc_s']
    yaw = track_data['yaw']
    curvature = track_data['curvature']

    with open(filepath, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['s', 'x', 'y', 'yaw', 'curvature',
                         'left_x', 'left_y', 'right_x', 'right_y'])
        for i in range(len(center)):
            writer.writerow([
                f'{arc_s[i]:.6f}',
                f'{center[i, 0]:.6f}',
                f'{center[i, 1]:.6f}',
                f'{yaw[i]:.6f}',
                f'{curvature[i]:.6f}',
                f'{left[i, 0]:.6f}',
                f'{left[i, 1]:.6f}',
                f'{right[i, 0]:.6f}',
                f'{right[i, 1]:.6f}',
            ])

    print(f'  CSV written: {filepath}')
