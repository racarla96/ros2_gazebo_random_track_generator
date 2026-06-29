"""SDF exporter: Gazebo Harmonic world with cones and/or walls."""

import math


# ── model fragment builders ────────────────────────────────────────────────────

def _material(r, g, b):
    return (
        f'          <material>\n'
        f'            <ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>\n'
        f'            <diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>\n'
        f'            <specular>0.1 0.1 0.1 1</specular>\n'
        f'          </material>\n'
    )


def _cone_model(name, x, y, r, g, b):
    return (
        f'    <model name="{name}">\n'
        f'      <static>true</static>\n'
        f'      <pose>{x:.4f} {y:.4f} 0.25 0 0 0</pose>\n'
        f'      <link name="link">\n'
        f'        <collision name="collision">\n'
        f'          <geometry><cylinder><radius>0.15</radius><length>0.5</length></cylinder></geometry>\n'
        f'        </collision>\n'
        f'        <visual name="visual">\n'
        f'          <geometry><cylinder><radius>0.15</radius><length>0.5</length></cylinder></geometry>\n'
        + _material(r, g, b) +
        f'        </visual>\n'
        f'      </link>\n'
        f'    </model>\n'
    )


def _wall_model(name, x1, y1, x2, y2, height, r, g, b):
    dx = x2 - x1
    dy = y2 - y1
    length = math.sqrt(dx * dx + dy * dy)
    if length < 1e-6:
        return ''
    cx = (x1 + x2) * 0.5
    cy = (y1 + y2) * 0.5
    yaw = math.atan2(dy, dx)
    size = f'{length:.4f} 0.20 {height:.4f}'
    pose = f'{cx:.4f} {cy:.4f} {height * 0.5:.4f} 0 0 {yaw:.6f}'
    return (
        f'    <model name="{name}">\n'
        f'      <static>true</static>\n'
        f'      <pose>{pose}</pose>\n'
        f'      <link name="link">\n'
        f'        <collision name="collision">\n'
        f'          <geometry><box><size>{size}</size></box></geometry>\n'
        f'        </collision>\n'
        f'        <visual name="visual">\n'
        f'          <geometry><box><size>{size}</size></box></geometry>\n'
        + _material(r, g, b) +
        f'        </visual>\n'
        f'      </link>\n'
        f'    </model>\n'
    )


def _build_wall_models(prefix, pts, height, r, g, b):
    """Create closed-loop wall segments between consecutive border points."""
    n = len(pts)
    out = []
    for i in range(n):
        j = (i + 1) % n
        frag = _wall_model(f'{prefix}_{i}',
                           pts[i, 0], pts[i, 1],
                           pts[j, 0], pts[j, 1],
                           height, r, g, b)
        out.append(frag)
    return out


# ── main exporter ──────────────────────────────────────────────────────────────

_WORLD_HEADER = """\
<?xml version="1.0" ?>
<sdf version="1.10">
  <world name="track">

    <physics name="default_physics" default="true" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane><normal>0 0 1</normal><size>1000 1000</size></plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane><normal>0 0 1</normal><size>1000 1000</size></plane>
          </geometry>
          <material>
            <ambient>0.55 0.55 0.55 1</ambient>
            <diffuse>0.55 0.55 0.55 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

"""

_WORLD_FOOTER = """\
  </world>
</sdf>
"""


def export_sdf(track_data, filepath, args):
    """Write a Gazebo Harmonic SDF world file for the generated track."""
    boundary = track_data['boundary']
    wall_height = float(track_data['wall_height'])
    models = []

    if boundary == 'cones':
        # Blue cones on left border, yellow on right
        for i, (x, y) in enumerate(track_data['left_cones']):
            models.append(_cone_model(f'cone_left_{i}', x, y, 0.0, 0.0, 1.0))
        for i, (x, y) in enumerate(track_data['right_cones']):
            models.append(_cone_model(f'cone_right_{i}', x, y, 1.0, 1.0, 0.0))

    elif boundary == 'walls':
        # Continuous walls on both borders
        models += _build_wall_models(
            'wall_left', track_data['left_wall_pts'], wall_height, 0.85, 0.85, 0.85)
        models += _build_wall_models(
            'wall_right', track_data['right_wall_pts'], wall_height, 0.85, 0.85, 0.85)

    elif boundary == 'both':
        # Interior (left) cones + exterior (right) walls
        for i, (x, y) in enumerate(track_data['left_cones']):
            models.append(_cone_model(f'cone_left_{i}', x, y, 0.0, 0.0, 1.0))
        models += _build_wall_models(
            'wall_right', track_data['right_wall_pts'], wall_height, 0.85, 0.85, 0.85)

    # boundary == 'none': ground plane only

    with open(filepath, 'w') as f:
        f.write(_WORLD_HEADER)
        f.writelines(m for m in models if m)
        f.write(_WORLD_FOOTER)

    n_cones = len(track_data.get('left_cones', [])) + (
        len(track_data.get('right_cones', [])) if boundary == 'cones' else 0
    )
    n_walls = (
        len(track_data.get('left_wall_pts', [])) + len(track_data.get('right_wall_pts', []))
        if boundary in ('walls', 'both') else 0
    )
    print(f'  SDF written: {filepath}')
    if n_cones:
        print(f'    Cones: {n_cones}')
    if n_walls:
        print(f'    Wall segments: {n_walls}')
