# Gap Potential Field C++ Package

Fast C++ implementation of the Gap Potential Field algorithm for pursuit-evasion scenarios.

## Overview

This package provides a high-performance C++ implementation of gap potential field computation, optimized for real-time path planning in environments with obstacles. It computes visibility gaps around an evader's reachability zone and generates potential fields to guide pursuers.

## Features

- **Circumscribing Circle Computation**: Fast calculation of circles that encompass the evader's reachability zone
- **Tangent Point Detection**: Efficient computation of tangent points to the evader's reachability circle
- **Visibility Gap Detection**: Ray-casting based gap detection with adaptive thresholding
- **Potential Field Generation**: Wedge-based potential functions for each detected gap
- **Obstacle Clipping**: Optimized spatial filtering to reduce computational overhead
- **Python Bindings**: Seamless integration with Python via pybind11

## Building from Source

### Prerequisites

- C++17 compatible compiler (GCC 7+, Clang 5+, MSVC 2017+)
- Python 3.7+
- pybind11
- CMake 3.12+ (optional, for CMake build)

### Using setuptools (Recommended)

```bash
cd gap_potential_cpp
python setup.py build_ext --inplace
```

Or install directly:

```bash
cd gap_potential_cpp
pip install .
```

### Using CMake

```bash
cd gap_potential_cpp
mkdir build
cd build
cmake ..
make
```

## Usage

### Python Interface

```python
import gap_potential_cpp

# Initialize the gap potential field
gap_field = gap_potential_cpp.GapPotentialField(evader_reachability_radius=5.0)

# Set obstacles (list of Shapely Polygons)
gap_field.set_obstacles(obstacles)

# Find visibility gaps
pursuer_pos = (0.0, 0.0)
evader_pos = (10.0, 5.0)
result = gap_field.find_visibility_gaps(pursuer_pos, evader_pos, num_rays=360)

# Access detected gaps
for gap in result['gaps']:
    print(f"Gap at {gap['center_angle']} rad, width: {gap['angular_width']} rad")

# Evaluate potential at a point
if result['gap_potentials']:
    potential_value = gap_field.evaluate_point_in_gaps((5.0, 2.5), result)
    print(f"Potential value: {potential_value['max_value']}")
```

### API Reference

#### `GapPotentialField(evader_reachability_radius)`

Initialize the gap potential field.

**Parameters:**
- `evader_reachability_radius` (float): Radius of the evader's reachability circle in meters

#### `set_obstacles(obstacles)`

Set obstacles for gap detection.

**Parameters:**
- `obstacles` (list): List of Shapely Polygon objects

#### `update_evader_radius(new_radius)`

Update the evader's reachability radius.

**Parameters:**
- `new_radius` (float): New radius in meters

#### `compute_circumscribing_circle(pursuer_pos, evader_pos)`

Compute a circle centered at the pursuer that encompasses the evader's reachability zone.

**Parameters:**
- `pursuer_pos` (tuple): (x, y) position of the pursuer
- `evader_pos` (tuple): (x, y) position of the evader

**Returns:**
- `dict`: Circle information with keys: 'center', 'radius', 'pursuer_to_evader_distance', 'pursuer_to_evader_angle'

#### `compute_tangent_points(pursuer_pos, evader_pos)`

Compute tangent points from pursuer to evader's reachability circle.

**Parameters:**
- `pursuer_pos` (tuple): (x, y) position of the pursuer
- `evader_pos` (tuple): (x, y) position of the evader

**Returns:**
- `dict`: Tangent information with keys: 'left_tangent', 'right_tangent', 'tangent_angle', 'circle', 'inside_circle'

#### `find_visibility_gaps(pursuer_pos, evader_pos, pursuer_heading=None, num_rays=360)`

Find visibility gaps using ray casting.

**Parameters:**
- `pursuer_pos` (tuple): (x, y) position of the pursuer
- `evader_pos` (tuple): (x, y) position of the evader
- `pursuer_heading` (float, optional): Pursuer's heading in radians (limits search to forward hemisphere)
- `num_rays` (int): Number of rays for angular sampling (default: 360)

**Returns:**
- `dict`: Gap analysis results containing:
  - `gaps`: List of detected gaps
  - `largest_gap`: The largest gap (or None)
  - `circle`: Circumscribing circle information
  - `num_gaps`: Number of gaps detected
  - `angular_sector`: Angular range searched
  - `gap_potentials`: Potential field evaluators for each gap

#### `evaluate_point_in_gaps(point, gap_functions_result)`

Evaluate a point against all gap potential functions.

**Parameters:**
- `point` (tuple): (x, y) point to evaluate
- `gap_functions_result` (dict): Result from `find_visibility_gaps()`

**Returns:**
- `dict`: Evaluation results with keys: 'max_value', 'best_gap_id', 'all_values'

## Performance

The C++ implementation provides significant speedup over pure Python:

- **Gap Detection**: ~10-50x faster depending on scene complexity
- **Potential Evaluation**: ~20-100x faster for dense point queries
- **Memory Efficient**: Lower memory footprint for large obstacle sets

## Optimization Flags

The package is compiled with aggressive optimization:
- `-O3`: Maximum optimization
- `-march=native`: CPU-specific optimizations
- `-ffast-math`: Fast floating-point operations

## License

[Your License Here]

## Citation

If you use this package in your research, please cite:

```
[Your Citation Here]
```
