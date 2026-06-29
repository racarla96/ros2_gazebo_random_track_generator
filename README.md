# ros2_gazebo_random_track_generator

ROS 2 (Jazzy) package that generates random closed 2D racing circuits (F1/FSM style)
and exports them as PNG, CSV, YAML, and Gazebo Harmonic SDF.

---

## Algorithm

1. **Control points** – N points are distributed angularly in a ring
   (`radius_min` … `radius_max`) around the origin. A small random jitter is applied
   to the angles before sorting them, ensuring the circuit stays topologically simple.
2. **Radial perturbation** – each radius is perturbed by ±(ring\_half\_width × irregularity),
   producing wide sweeping curves (irregularity ≈ 0) or tight, unpredictable bends
   (irregularity → 1).
3. **Catmull-Rom spline** – a closed uniform Catmull-Rom spline is fitted through the
   control points, sampled at `--samples` evenly-spaced parametric steps.
4. **Self-intersection check** – all non-adjacent segment pairs are tested for crossing
   using a vectorised cross-product sweep. If a crossing is found the track is discarded
   and a new seed is tried (up to `--max_retries` times).
5. **Scaling** – if `--target_length` is set, every point is uniformly scaled so that the
   total arc length equals the requested value.
6. **Geometric properties** – for every sample point: tangent (central difference),
   yaw (atan2), signed curvature (cross-product formula), left/right normal offset.
7. **Boundary elements** – cones or wall segments are placed at regular arc-length
   intervals along both border lines.

---

## Parameters

| Argument           | Type   | Default  | Description                                            |
|--------------------|--------|----------|--------------------------------------------------------|
| `--num_curves`     | int    | 12       | Number of control points (≈ number of turns)           |
| `--track_width`    | float  | 4.0      | Track width in metres                                  |
| `--radius_min`     | float  | 20.0     | Inner radius of the control-point ring (m)             |
| `--radius_max`     | float  | 50.0     | Outer radius of the control-point ring (m)             |
| `--irregularity`   | float  | 0.4      | Radial perturbation strength [0.0 – 1.0]               |
| `--target_length`  | float  | -1.0     | Desired total circuit length in m (-1 = no scaling)    |
| `--samples`        | int    | 1000     | Points sampled along the spline                        |
| `--seed`           | int    | -1       | Random seed (-1 = random at runtime)                   |
| `--boundary`       | string | cones    | `cones` / `walls` / `both` / `none`                   |
| `--cone_spacing`   | float  | 3.0      | Arc-length spacing between cones (m)                   |
| `--wall_height`    | float  | 1.0      | Wall height in metres                                  |
| `--output_dir`     | string | .        | Directory where output files are written               |
| `--name`           | string | track    | Base name for all output files                         |
| `--max_retries`    | int    | 10       | Max retries when self-intersection is detected         |

---

## Usage examples

```bash
# Basic circuit with cones, fixed seed
ros2 run ros2_gazebo_random_track_generator generate_track --seed 42 --num_curves 10 --boundary cones --output_dir ./tracks/basic --name track_basic

# ~300 m circuit with continuous walls
ros2 run ros2_gazebo_random_track_generator generate_track \
    --target_length 300 --boundary walls --output_dir ./tracks/300m --name track_300m

# Highly irregular circuit with cones inside + walls outside
ros2 run ros2_gazebo_random_track_generator generate_track \
    --irregularity 0.8 --boundary both --output_dir ./tracks/irregular --name track_irregular

# Minimal output (ground plane only), custom output directory
ros2 run ros2_gazebo_random_track_generator generate_track \
    --boundary none --output_dir ./tracks/minimal --name track_minimal

# Direct Python invocation (no ROS 2 required)
python3 -m ros2_gazebo_random_track_generator.generate_track --seed 7 --samples 2000
```

---

## Preview

| Basic — cones (seed 42) | ~300 m — walls |
|:-:|:-:|
| ![track_basic](doc/track_basic.png) | ![track_300m](doc/track_300m.png) |

| Irregular — cones + walls (irregularity 0.8) | Minimal — ground plane only |
|:-:|:-:|
| ![track_irregular](doc/track_irregular.png) | ![track_minimal](doc/track_minimal.png) |

---

## Output files

All files share the same base name (`--name`) in `--output_dir`.

### `<name>.png`
Top-down view on a white background. Track area in light grey, borders in dark grey,
centre line as a black dashed line. Blue dots = left cones, yellow dots = right cones
(when `--boundary cones` or `both`). Info box shows length, width, curve count, and seed.

### `<name>.csv`
One row per sample point.

| Column      | Description                                            |
|-------------|--------------------------------------------------------|
| `s`         | Cumulative arc length from start (m)                   |
| `x`, `y`   | Centre-line position (m)                               |
| `yaw`       | Heading angle in radians (atan2 of tangent)            |
| `curvature` | Signed curvature (positive = left / CCW turn)          |
| `left_x/y`  | Left border point (m)                                  |
| `right_x/y` | Right border point (m)                                 |

### `<name>.yaml`
`nav_msgs/Path`-compatible YAML with an extra `track_info` block:

```yaml
header:
  frame_id: "map"
poses:
  - pose:
      position: {x: ..., y: ..., z: 0.0}
      orientation: {x: 0.0, y: 0.0, z: <sin(yaw/2)>, w: <cos(yaw/2)>}
track_info:
  total_length_m: ...
  track_width_m: ...
  seed: ...
  num_curves: ...
```

### `<name>.world`
Gazebo Harmonic SDF 1.10 world. Contains physics, sun light, and ground plane.
Boundary elements depend on `--boundary`:

- **`cones`** – `<cylinder radius="0.15" length="0.5">` models at `--cone_spacing` intervals.
  Blue (#0000FF) on the left border, yellow (#FFD700) on the right.
- **`walls`** – `<box>` segments between consecutive wall-point pairs on both borders.
  Width 0.2 m, height = `--wall_height`.
- **`both`** – blue cones on the left (interior) border, wall segments on the right (exterior).
- **`none`** – ground plane only.

Open the world in Gazebo Harmonic:

```bash
gz sim <name>.world
```

---

## Dependencies

| Package        | Purpose                         |
|----------------|---------------------------------|
| `numpy`        | All numerical operations        |
| `matplotlib`   | PNG rendering (`Agg` backend)   |

`scipy` is **not** required — the Catmull-Rom spline is implemented from scratch.
No ROS 2 libraries are needed at runtime; ROS 2 provides only the `ros2 run` entry point.

Install Python deps if not already present:

```bash
pip install numpy matplotlib
# or via apt:
sudo apt install python3-numpy python3-matplotlib
```
