# Grid-Based Forward Reachability Planner

A reusable Python library for computing forward reachability sets for differential drive robots with visualization demos.

## Project Structure

```
├── reachability_planner.py   # Core reusable library
├── sim.py                     # Matplotlib visualization demo
├── pygame_example.py          # Interactive Pygame demo
└── README_USAGE.md           # This file
```

## Core Library: `reachability_planner.py`

### Features
- Grid-based forward reachability computation
- Differential drive robot kinematics
- Obstacle avoidance
- Configurable grid resolution or target point count
- Reachability score normalization

### Usage

#### Basic Example

```python
from shapely.geometry import Polygon
from reachability_planner import GridBasedReachability

# Define obstacles
obstacles = [
    Polygon([(3, 2), (6, 2), (6, 6), (3, 6)]),
    Polygon([(8, 4), (10, 5), (9, 7)]),
]

# Create planner
planner = GridBasedReachability(
    v_max=2.0,           # Max velocity (m/s)
    omega_max=1.0,       # Max angular velocity (rad/s)
    time_horizon=3.0,    # Planning horizon (s)
    obstacles=obstacles,
    target_grid_points=2000,  # Target number of grid points
    verbose=True         # Print debug info
)

# Compute reachability from start state
start_state = (0.5, 0.5, 0.785)  # (x, y, theta)
scores, grid_points = planner.compute_reachability(start_state)

# Get reachable points above threshold
reachable = planner.get_reachable_points(start_state, threshold=0.001)

# Check if specific point is reachable
target = (2.0, 3.0)
is_reachable, score = planner.is_point_reachable(start_state, target)
```

#### API Reference

**Class: `GridBasedReachability`**

**Constructor:**
```python
GridBasedReachability(v_max, omega_max, time_horizon, obstacles, 
                     grid_resolution=0.15, target_grid_points=None, verbose=True)
```

Parameters:
- `v_max` (float): Maximum linear velocity in m/s
- `omega_max` (float): Maximum angular velocity in rad/s  
- `time_horizon` (float): Planning time horizon in seconds
- `obstacles` (list): List of Shapely Polygon objects
- `grid_resolution` (float, optional): Grid cell size in meters (default: 0.15)
- `target_grid_points` (int, optional): Target number of grid points (overrides grid_resolution)
- `verbose` (bool, optional): Print debug information (default: True)

**Methods:**

1. **`compute_reachability(start_state)`**
   - Computes full reachability set
   - Parameters: `start_state` (tuple): (x, y, theta)
   - Returns: `(scores, grid_points)` where `scores` is dict mapping points to scores, `grid_points` is list of points

2. **`get_reachable_points(start_state, threshold=0.0001)`**
   - Get list of reachable points above threshold
   - Returns: List of `((x, y), score)` tuples

3. **`is_point_reachable(start_state, target_point, threshold=0.0001)`**
   - Check if specific point is reachable
   - Returns: `(is_reachable, score)` tuple

4. **`is_state_valid(x, y)`**
   - Check if position is collision-free
   - Returns: `bool`

5. **`discretize_point(x, y)`**
   - Convert continuous coordinates to grid coordinates
   - Returns: `(x, y)` tuple

## Demo Scripts

### 1. Matplotlib Visualization (`sim.py`)

Static visualization with three plots:
1. All grid points
2. Reachability heatmap
3. Binary reachability

**Run:**
```bash
python sim.py
```

**Customize:**
Edit the `main()` function to change:
- Robot parameters (v_max, omega_max, time_horizon)
- Start state
- Grid density (target_grid_points)

### 2. Interactive Pygame Demo (`pygame_example.py`)

Real-time interactive visualization where you can move the agent.

**Install dependencies:**
```bash
pip install pygame shapely numpy
```

**Run:**
```bash
python pygame_example.py
```

**Controls:**
- **Arrow Keys**: Move agent
- **R**: Rotate left
- **T**: Rotate right  
- **SPACE**: Compute reachability

### Using in Your Own Pygame Project

```python
import pygame
import numpy as np
from shapely.geometry import Polygon
from reachability_planner import GridBasedReachability

# Initialize planner
obstacles = [Polygon([(3, 2), (6, 2), (6, 6), (3, 6)])]
planner = GridBasedReachability(
    v_max=2.0,
    omega_max=1.0,
    time_horizon=3.0,
    obstacles=obstacles,
    target_grid_points=1000,  # Fewer points for real-time
    verbose=False  # Disable prints
)

# In your game loop
agent_state = (agent_x, agent_y, agent_theta)
scores, _ = planner.compute_reachability(agent_state)

# Draw reachability
for pt, score in scores.items():
    if score > 0.001:
        screen_x, screen_y = world_to_screen(pt[0], pt[1])
        # Color by score
        color = get_color_from_score(score)
        pygame.draw.circle(screen, color, (screen_x, screen_y), 3)
```

## Configuration Tips

### Grid Density

**Option 1: Specify resolution directly**
```python
planner = GridBasedReachability(..., grid_resolution=0.2)  # 20cm grid
```

**Option 2: Specify target points (recommended)**
```python
planner = GridBasedReachability(..., target_grid_points=2000)
```

Typical values:
- **500-1000 points**: Fast, coarse (good for real-time)
- **2000-3000 points**: Balanced
- **5000-10000 points**: Dense, slower (good for analysis)

### Performance

- Computation scales with number of grid points
- Typical times: 500pts→50ms, 2000pts→200ms, 5000pts→500ms
- Set `verbose=False` for real-time applications
- Consider caching results if agent moves slowly

### Customization

To modify motion primitives, obstacle costs, or other parameters:

1. Copy `reachability_planner.py`
2. Modify methods like:
   - `get_reachable_neighbors()` - motion primitives
   - `compute_transition_cost()` - cost function
   - `compute_obstacle_cost()` - obstacle proximity cost

## Requirements

```
numpy
shapely
matplotlib (for sim.py)
pygame (for pygame_example.py)
```

Install all:
```bash
pip install numpy shapely matplotlib pygame
```

## Examples

See the demo scripts for complete examples:
- `sim.py` - Analysis and visualization
- `pygame_example.py` - Interactive real-time demo
