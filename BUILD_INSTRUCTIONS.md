# Building the C++ Modules

This document provides step-by-step instructions for building and using the high-performance C++ implementations.

## Available C++ Modules

1. **reachability_cpp** - High-performance forward reachability computation
2. **gap_potential_cpp** - Fast gap potential field computation for path planning

---

# Building the Gap Potential C++ Module

## Quick Start

```bash
# 1. Install dependencies
pip install pybind11 shapely

# 2. Build the module
cd gap_potential_cpp
./build.sh

# 3. Test it
python example_usage.py
```

## Detailed Instructions

### 1. Prerequisites

Same as reachability_cpp (see below):
- C++17 compatible compiler
- Python 3.7+
- pybind11
- shapely

### 2. Build the Module

#### Option A: Using the build script (Recommended)

```bash
cd gap_potential_cpp
chmod +x build.sh
./build.sh
```

#### Option B: Using pip

```bash
cd gap_potential_cpp
pip install .
```

For development:
```bash
pip install -e .
```

#### Option C: Using CMake

```bash
cd gap_potential_cpp
mkdir build
cd build
cmake ..
make -j$(nproc)
```

### 3. Verify Installation

```bash
python3 example_usage.py
```

Expected output:
```
✓ gap_potential_cpp module loaded successfully
✓ shapely loaded successfully

Creating GapPotentialField with evader radius: 3.0m
✓ GapPotentialField created

...

Number of gaps detected: 3
Rays cast: 360
Time: 2.5ms

Example completed successfully!
```

### 4. Integration with Python Code

```python
# Import the C++ module
import gap_potential_cpp
from shapely.geometry import Polygon

# Create obstacles
obstacles = [
    Polygon([(5, 2), (7, 2), (7, 4), (5, 4)]),
    # ... more obstacles
]

# Initialize gap potential field
gap_field = gap_potential_cpp.GapPotentialField(evader_reachability_radius=3.0)
gap_field.set_obstacles(obstacles)

# Find visibility gaps
pursuer_pos = (0.0, 0.0)
evader_pos = (12.0, 6.0)
result = gap_field.find_visibility_gaps(pursuer_pos, evader_pos, num_rays=360)

# Access detected gaps
for gap in result['gaps']:
    print(f"Gap width: {gap['angular_width']} rad")
    print(f"Center: {gap['center_point']}")

# Evaluate potential at a point
if result['gap_potentials']:
    eval_result = gap_field.evaluate_point_in_gaps((5.0, 3.0), result)
    print(f"Potential value: {eval_result['max_value']}")
```

### 5. Performance Comparison

The C++ implementation provides significant speedup:
- **Gap Detection**: 10-50x faster than Python
- **Potential Evaluation**: 20-100x faster for dense queries
- **Memory**: Lower footprint for large obstacle sets

---

# Building the C++ Reachability Module

This document provides step-by-step instructions for building and using the high-performance C++ implementation of the forward reachability planner.

## Quick Start

```bash
# 1. Install dependencies
pip install pybind11

# 2. Build the module
cd reachability_cpp
pip install .

# 3. Test it
cd ..
python test_cpp_reachability.py
```

## Detailed Instructions

### 1. Prerequisites

#### Linux (Ubuntu/Debian)
```bash
# Install build tools
sudo apt-get update
sudo apt-get install build-essential cmake python3-dev

# Install Python packages
pip install pybind11 numpy shapely
```

#### macOS
```bash
# Install Xcode command line tools
xcode-select --install

# Install Python packages
pip install pybind11 numpy shapely
```

#### Windows
1. Install [Visual Studio 2019 or later](https://visualstudio.microsoft.com/) with C++ tools
2. Install Python packages:
```cmd
pip install pybind11 numpy shapely
```

### 2. Build Options

#### Option A: Using pip (Recommended)

```bash
cd reachability_cpp
pip install .
```

For development (rebuilds automatically when code changes):
```bash
pip install -e .
```

#### Option B: Using CMake

```bash
cd reachability_cpp
mkdir build
cd build
cmake ..
make -j$(nproc)  # Use all CPU cores

# Copy the compiled module
cp reachability_cpp*.so ../..
```

#### Option C: Manual build with g++

```bash
cd reachability_cpp

# Compile (Linux/macOS)
g++ -O3 -Wall -shared -std=c++17 -fPIC \
    $(python3 -m pybind11 --includes) \
    bindings.cpp reachability_core.cpp \
    -o reachability_cpp$(python3-config --extension-suffix)

# Move to parent directory
mv reachability_cpp*.so ..
```

### 3. Verify Installation

```python
# Test import
python3 -c "from reachability_cpp import ReachabilityComputer; print('✓ C++ module loaded successfully')"
```

If you see "✓ C++ module loaded successfully", the build was successful!

### 4. Run Benchmarks

```bash
cd /home/smandal/Documents/ForwardTracking
python test_cpp_reachability.py
```

This will:
- Test correctness (compare Python vs C++ results)
- Benchmark performance
- Show speedup metrics

Expected output:
```
CORRECTNESS TEST
================================================================
Common grid points: 1234/1234
Average score difference: 0.000123
Maximum score difference: 0.002456
✓ PASS: Results are very similar!

PERFORMANCE COMPARISON
================================================================
Computation speedup: 25.3x
Total speedup: 18.7x

Python computation: 2345.6ms
C++ computation: 92.7ms
Time saved: 2252.9ms
```

## Integration with Existing Code

### Method 1: Drop-in Replacement

Replace the Python planner with C++ in your code:

```python
# OLD CODE:
from reachability_planner import GridBasedReachability
planner = GridBasedReachability(v_max, omega_max, T, obstacles, grid_res)
scores = planner.compute_reachability_scores(start_state, grid_points)

# NEW CODE (C++ accelerated):
from reachability_cpp import ReachabilityComputer
computer = ReachabilityComputer(v_max, omega_max, T, grid_res)
computer.set_obstacles(obstacles)
scores = computer.compute_reachability_scores(
    start_state[0], start_state[1], start_state[2],
    grid_points
)
```

### Method 2: Hybrid Approach (Recommended)

Use Python for convenience, C++ for speed:

```python
from reachability_planner import GridBasedReachability
try:
    from reachability_cpp import ReachabilityComputer as CppComputer
    USE_CPP = True
except ImportError:
    USE_CPP = False
    print("C++ module not available, using Python fallback")

class FastReachability(GridBasedReachability):
    """Enhanced reachability planner with optional C++ acceleration"""
    
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        
        # Initialize C++ computer if available
        if USE_CPP:
            self.cpp_computer = CppComputer(
                self.v_max, self.omega_max, self.T, self.grid_res,
                dt=self.dt, verbose=self.verbose
            )
            self.cpp_computer.set_obstacles(self.obstacles)
            if self.verbose:
                print("✓ Using C++ accelerated computation")
    
    def compute_reachability_scores(self, start_state, grid_points=None):
        """Override to use C++ when available"""
        if not USE_CPP:
            return super().compute_reachability_scores(start_state, grid_points)
        
        # Use Python for grid generation
        if grid_points is None:
            grid_points = self.create_grid_in_circle(start_state[0], start_state[1])
        
        # Use C++ for fast computation
        scores = self.cpp_computer.compute_reachability_scores(
            start_state[0], start_state[1], start_state[2],
            grid_points
        )
        
        return scores

# Usage:
planner = FastReachability(v_max, omega_max, T, obstacles, grid_res)
scores = planner.compute_reachability_scores(start_state)  # Automatic C++ acceleration!
```

### Method 3: Wrapper Function

Create a simple wrapper:

```python
def compute_reachability_fast(start_state, v_max, omega_max, T, obstacles, grid_res):
    """Compute reachability with automatic C++ acceleration"""
    try:
        from reachability_cpp import ReachabilityComputer
        
        # Use Python for grid generation
        from reachability_planner import GridBasedReachability
        py_planner = GridBasedReachability(v_max, omega_max, T, obstacles, grid_res, verbose=False)
        grid_points = py_planner.create_grid_in_circle(start_state[0], start_state[1])
        
        # Use C++ for computation
        cpp_computer = ReachabilityComputer(v_max, omega_max, T, grid_res, verbose=False)
        cpp_computer.set_obstacles(obstacles)
        scores = cpp_computer.compute_reachability_scores(
            start_state[0], start_state[1], start_state[2],
            grid_points
        )
        
        return scores, grid_points
    except ImportError:
        # Fallback to pure Python
        py_planner = GridBasedReachability(v_max, omega_max, T, obstacles, grid_res)
        grid_points = py_planner.create_grid_in_circle(start_state[0], start_state[1])
        scores = py_planner.compute_reachability_scores(start_state, grid_points)
        return scores, grid_points
```

## Troubleshooting

### Build Errors

**Error: "pybind11/pybind11.h: No such file or directory"**
```bash
pip install pybind11
```

**Error: "Python.h: No such file or directory"**
```bash
# Ubuntu/Debian
sudo apt-get install python3-dev

# macOS - should be included with Python
# Windows - reinstall Python with development headers
```

**Error: "cmake: command not found"**
```bash
# Ubuntu/Debian
sudo apt-get install cmake

# macOS
brew install cmake
```

### Runtime Errors

**ImportError: "cannot import name 'ReachabilityComputer'"**
- Check that the build completed successfully
- Look for `reachability_cpp*.so` file in the directory
- Try: `python3 -c "import reachability_cpp; print(dir(reachability_cpp))"`

**Segmentation fault**
- Ensure obstacles are valid Shapely Polygons
- Check that grid_points is a list of tuples `[(x, y), ...]`
- Try rebuilding with debug symbols: `pip install -e . --config-settings=cmake.build-type=Debug`

**Results differ from Python version**
- Small differences (<0.01) are expected due to floating-point precision
- Large differences may indicate a bug - please report!

### Performance Issues

**C++ is not faster than Python**
- Check that optimization flags are enabled (`-O3`)
- Verify using release build, not debug
- Profile to find bottleneck: `python -m cProfile your_script.py`

**Memory issues**
- Limit cache sizes in the code
- Use smaller grid resolution
- Process in batches for very large grids

## Advanced Usage

### Custom Build Flags

Edit `setup.py` to add custom compiler flags:

```python
extra_compile_args=[
    "-O3",           # Maximum optimization
    "-march=native", # CPU-specific optimizations
    "-ffast-math",   # Fast math (less precise)
    "-fopenmp",      # OpenMP parallelization (if needed)
]
```

### Profiling

```bash
# Build with profiling
pip install -e . --config-settings=cmake.build-type=RelWithDebInfo

# Run with profiling
python -m cProfile -o profile.out test_cpp_reachability.py

# Analyze
python -m pstats profile.out
```

### Debugging with GDB

```bash
# Build with debug symbols
pip install -e . --config-settings=cmake.build-type=Debug

# Run with GDB
gdb --args python test_cpp_reachability.py

# Set breakpoint
(gdb) break reachability::ReachabilityComputer::computeReachabilityScores
(gdb) run
```

## Performance Tips

1. **Grid resolution**: Larger resolution = faster computation (0.15-0.3m is good)
2. **Max steps**: Reduce `max_steps` if you don't need full coverage
3. **Obstacles**: Filter obstacles by distance before passing to C++
4. **Batch processing**: Compute multiple queries in parallel (Python multiprocessing)
5. **Caching**: Reuse the same `ReachabilityComputer` instance

## Next Steps

- ✓ Build the C++ module
- ✓ Run benchmarks
- ✓ Integrate into your code
- Consider: OpenMP parallelization for multi-core speedup
- Consider: GPU acceleration with CUDA (for massive grids)

## Support

If you encounter issues:
1. Check this document
2. Look at `test_cpp_reachability.py` for working examples
3. Check the `reachability_cpp/README.md` for API details
4. Open an issue with error messages and system info
