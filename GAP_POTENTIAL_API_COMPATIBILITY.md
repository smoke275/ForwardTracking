# Gap Potential Field API Compatibility

## Python vs C++ Return Values

### Methods Available in BOTH:
- ✓ `compute_circumscribing_circle(pursuer_pos, evader_pos)` 
- ✓ `compute_tangent_points(pursuer_pos, evader_pos)`
- ✓ `find_visibility_gaps(pursuer_pos, evader_pos, pursuer_heading, num_rays)`
- ✓ `evaluate_point_in_gaps(point, gap_functions_result)`
- ✓ `set_obstacles(obstacles)` (C++ only)
- ✓ `update_evader_radius(new_radius)` (C++ only)

### Methods Available in Python ONLY:
- ✗ `get_gap_direction(pursuer_pos, evader_pos, prefer_left)` - Returns escape direction
- ✗ `clip_obstacles_to_circle(center, radius)` - Internal optimization
- ✗ `get_best_gap_direction(pursuer_pos, evader_pos)` - Navigation helper

### `find_visibility_gaps()` Return Dictionary

#### Keys returned by BOTH Python and C++:
- ✓ `gaps` - List of gap dictionaries
- ✓ `largest_gap` - The largest gap (or None)
- ✓ `circle` - Circumscribing circle info
- ✓ `num_gaps` - Number of gaps found
- ✓ `angular_sector` - Tuple of (start_angle, end_angle)
- ✓ `gap_potentials` - List of gap potential evaluators

#### Keys returned by Python ONLY:
- ✗ `clipped_obstacles` - List of Shapely Polygon obstacles clipped to circle
- ✗ `blocked_by` - List of blocking information for each ray
- ✗ `adaptive_threshold` - The adaptive threshold used for gap detection
- ✗ `angles_checked` - List of angles that were checked

### Gap Dictionary Keys

Each gap in the `gaps` list contains:

#### Core gap properties (BOTH):
- ✓ `start_angle` - Starting angle (radians)
- ✓ `end_angle` - Ending angle (radians)
- ✓ `angular_width` - Width in radians
- ✓ `center_angle` - Center angle (radians)
- ✓ `center_point` - (x, y) tuple on circle
- ✓ `quality` - Gap quality metric
- ✓ `score` - Combined score (width + quality)

#### Boundary points (conditionally present in BOTH):
- ✓ `left_boundary_point` - (x, y) obstacle point (if exists)
- ✓ `right_boundary_point` - (x, y) obstacle point (if exists)

#### Wedge information (conditionally present in BOTH):
- ✓ `left_wedge_in_point` - (x, y) inward wedge target
- ✓ `left_wedge_in_angle` - Inward wedge angle
- ✓ `left_wedge_out_point` - (x, y) outward wedge target
- ✓ `left_wedge_out_angle` - Outward wedge angle
- ✓ `right_wedge_in_point` - (x, y) inward wedge target
- ✓ `right_wedge_in_angle` - Inward wedge angle
- ✓ `right_wedge_out_point` - (x, y) outward wedge target
- ✓ `right_wedge_out_angle` - Outward wedge angle

### Gap Potential Dictionary Keys

Each gap potential in `gap_potentials` list contains:

#### Python version:
```python
{
    'gap_id': int,
    'gap': gap_dict,  # Reference to the gap
    'left_wedge': {
        'pivot_point': (x, y),
        'center_angle': float,
        'wedge_angle': float,
        'evaluate': function
    } or None,
    'right_wedge': {
        'pivot_point': (x, y),
        'center_angle': float,
        'wedge_angle': float,
        'evaluate': function
    } or None,
    'evaluate': function  # Combined evaluator
}
```

#### C++ version:
```python
{
    'gap_id': int,
    'evaluate': function  # Only the evaluator function
}
```

**Key difference**: C++ version does NOT include:
- ✗ `gap` - Reference to gap dictionary
- ✗ `left_wedge` - Left wedge details
- ✗ `right_wedge` - Right wedge details

## Usage Guidelines

### Safe Cross-Compatible Code

```python
# Always check if key exists before using
if 'clipped_obstacles' in gap_result:
    for obstacle in gap_result['clipped_obstacles']:
        # Use obstacle
        pass

# Or use .get() with default
obstacles = gap_result.get('clipped_obstacles', [])

# Gap potentials - use only 'evaluate' function
for gap_potential in gap_result['gap_potentials']:
    gap_id = gap_potential['gap_id']
    evaluate = gap_potential['evaluate']
    value = evaluate(x, y)
    
    # Don't assume 'left_wedge' or 'right_wedge' exist in C++
    if 'left_wedge' in gap_potential:
        left_wedge = gap_potential['left_wedge']
        # ...
```

### Visualization Compatibility

For visualization that works with both versions:

```python
# Get gaps - always available
gaps = gap_result['gaps']

# Draw from gap data directly (not from gap_potentials)
for gap in gaps:
    # These are guaranteed to exist
    start_angle = gap['start_angle']
    end_angle = gap['end_angle']
    
    # These may be None - check first
    if gap.get('left_boundary_point'):
        left_pt = gap['left_boundary_point']
        # Draw left boundary
    
    if gap.get('left_wedge_out_point'):
        wedge_pt = gap['left_wedge_out_point']
        wedge_angle = gap['left_wedge_out_angle']
        # Draw left wedge
```

## Migration from Python to C++

To enable C++ mode in your simulation:

1. Build the C++ package:
   ```bash
   cd gap_potential_cpp
   ./build.sh
   ```

2. Import detection (already in simple_sim_minimal.py):
   ```python
   try:
       sys.path.insert(0, 'gap_potential_cpp')
       import gap_potential_cpp
       CPP_GAP_POTENTIAL_AVAILABLE = True
   except ImportError:
       CPP_GAP_POTENTIAL_AVAILABLE = False
   ```

3. Conditional creation:
   ```python
   if use_cpp_gap:
       gap_field = gap_potential_cpp.GapPotentialField(radius)
       gap_field.set_obstacles(obstacles)
   else:
       gap_field = GapPotentialField(radius, obstacles)
   ```

4. API compatibility layer for `num_rays`:
   ```python
   # C++ version requires num_rays parameter
   if use_cpp_gap:
       result = gap_field.find_visibility_gaps(
           pursuer_pos, evader_pos, heading, num_rays=360
       )
   else:
       result = gap_field.find_visibility_gaps(
           pursuer_pos, evader_pos, heading
       )
   ```

5. Check for optional keys:
   ```python
   # Only available in Python
   if 'clipped_obstacles' in gap_result:
       obstacles = gap_result['clipped_obstacles']
   ```

## Performance Comparison

Typical speedup with C++ implementation: **200-400x**

| Operation | Python | C++ | Speedup |
|-----------|--------|-----|---------|
| Simple scene (5 obstacles) | 20-30ms | 0.07ms | ~350x |
| Complex scene (15 obstacles) | 40-60ms | 0.15ms | ~330x |
| Dense obstacles (25+ obstacles) | 80-120ms | 0.30ms | ~320x |

## Known Limitations

### C++ Implementation
- Does not return `clipped_obstacles` (internal optimization)
- Does not return `blocked_by` (debugging info)
- Does not return `angles_checked` (debugging info)
- Does not return `adaptive_threshold` (debugging info)
- Gap potentials only include `evaluate` function, not wedge details

### Python Implementation
- 200-400x slower than C++
- More memory overhead from Shapely operations

## Recommendation

Use C++ for production/real-time performance, Python for debugging and development where you need access to intermediate data like `clipped_obstacles` and `blocked_by`.
