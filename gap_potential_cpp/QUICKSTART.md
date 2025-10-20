# Gap Potential Field C++ - Quick Start Guide

## 🚀 Quick Start (2 minutes)

### Step 1: Build the Package

```bash
cd /home/smandal/Documents/ForwardTracking/gap_potential_cpp
./build.sh
```

Expected output:
```
✓ Clean complete
✓ pybind11 available
✓ Build complete
✓ Shared library created successfully
✓ Module imports successfully
Build completed successfully!
```

### Step 2: Test the Package

```bash
python3 example_usage.py
```

Expected output:
```
✓ gap_potential_cpp module loaded successfully
Creating GapPotentialField with evader radius: 3.0m
✓ GapPotentialField created
Number of gaps detected: 1
Time: 2.5ms
Example completed successfully!
```

### Step 3: Run Performance Benchmark

```bash
cd /home/smandal/Documents/ForwardTracking
python3 test_cpp_gap_potential.py
```

Expected speedup: **200-400x faster than Python!**

## 💻 Basic Usage

```python
import sys
sys.path.insert(0, 'gap_potential_cpp')
import gap_potential_cpp
from shapely.geometry import Polygon

# 1. Create gap field
gap_field = gap_potential_cpp.GapPotentialField(evader_radius=3.0)

# 2. Set obstacles
obstacles = [
    Polygon([(5, 2), (7, 2), (7, 4), (5, 4)]),
    # ... more obstacles
]
gap_field.set_obstacles(obstacles)

# 3. Find visibility gaps
result = gap_field.find_visibility_gaps(
    pursuer_pos=(0.0, 0.0),
    evader_pos=(12.0, 6.0),
    num_rays=360
)

# 4. Use the results
print(f"Found {result['num_gaps']} gaps")
for gap in result['gaps']:
    print(f"Gap at angle {gap['center_angle']:.2f}")
    print(f"Width: {gap['angular_width']:.2f}")
```

## 📊 Performance Comparison

| Scenario | Python | C++ | Speedup |
|----------|--------|-----|---------|
| 3 obstacles | 1.45ms | 0.007ms | 200x |
| 10 obstacles | 3.84ms | 0.009ms | 400x |
| 27 obstacles | 5.15ms | 0.019ms | 265x |

## 🔧 Integration with Existing Code

### Option 1: Direct Replacement

```python
# OLD:
from gap_potential_field import GapPotentialField
field = GapPotentialField(radius, obstacles)

# NEW:
import sys
sys.path.insert(0, 'gap_potential_cpp')
import gap_potential_cpp
field = gap_potential_cpp.GapPotentialField(radius)
field.set_obstacles(obstacles)
```

### Option 2: Auto-Fallback (Recommended)

```python
import sys
sys.path.insert(0, 'gap_potential_cpp')

try:
    import gap_potential_cpp
    GapPotentialField = gap_potential_cpp.GapPotentialField
    print("✓ Using C++ accelerated version")
except ImportError:
    from gap_potential_field import GapPotentialField
    print("Using Python version")

# Now use GapPotentialField as usual
field = GapPotentialField(radius)
# ... rest of code unchanged
```

## 📝 API Reference

### Constructor
```python
field = gap_potential_cpp.GapPotentialField(evader_reachability_radius)
```

### Methods
```python
# Set obstacles (required before finding gaps)
field.set_obstacles(obstacles_list)

# Update evader radius
field.update_evader_radius(new_radius)

# Compute circumscribing circle
circle = field.compute_circumscribing_circle(pursuer_pos, evader_pos)

# Compute tangent points
tangents = field.compute_tangent_points(pursuer_pos, evader_pos)

# Find visibility gaps (main method)
result = field.find_visibility_gaps(
    pursuer_pos,           # (x, y) tuple
    evader_pos,            # (x, y) tuple
    pursuer_heading=None,  # optional heading in radians
    num_rays=360          # angular resolution
)

# Evaluate potential at a point
eval_result = field.evaluate_point_in_gaps(point, result)
```

### Return Values

All methods return Python dictionaries with the same structure as the Python version.

## ✅ Verification

To verify your installation is working:

```bash
# Test import
python3 -c "import sys; sys.path.insert(0, 'gap_potential_cpp'); import gap_potential_cpp; print('✓ OK')"

# Run example
cd gap_potential_cpp && python3 example_usage.py

# Run benchmark
cd .. && python3 test_cpp_gap_potential.py
```

## 🐛 Troubleshooting

**Import error?**
```bash
# Rebuild
cd gap_potential_cpp
./build.sh
```

**Build errors?**
```bash
# Check dependencies
pip install pybind11 shapely

# Check compiler
g++ --version  # Should be 7.0+
```

**Different results from Python?**
- Small floating-point differences (<0.001) are normal
- Large differences indicate a problem - please report!

## 📚 Documentation

- `README.md` - Full API documentation
- `PERFORMANCE.md` - Detailed benchmarks
- `example_usage.py` - Working examples
- `GAP_POTENTIAL_CPP_SUMMARY.md` - Complete overview

## 🎯 Next Steps

1. ✅ Build the package
2. ✅ Run the example
3. ✅ Run benchmarks
4. 📝 Integrate into your code
5. 🚀 Enjoy the speedup!

---

**Questions? Check the README.md or BUILD_INSTRUCTIONS.md**
