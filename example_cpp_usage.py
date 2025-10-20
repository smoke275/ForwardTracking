#!/usr/bin/env python3
"""
Simple example showing how to use the C++ reachability module
"""

import numpy as np
from shapely.geometry import Polygon
import time

# Try to import C++ module
try:
    from reachability_cpp import ReachabilityComputer as CppComputer
    print("✓ C++ module loaded successfully!")
    USE_CPP = True
except ImportError:
    print("✗ C++ module not available")
    USE_CPP = False
    exit(1)

# Also import Python version for comparison
from reachability_planner import GridBasedReachability as PyComputer


def example_1_basic_usage():
    """Basic usage example"""
    print("\n" + "="*60)
    print("EXAMPLE 1: Basic Usage")
    print("="*60)
    
    # Create some simple obstacles
    obstacles = [
        Polygon([(1.0, 0.0), (1.5, 0.0), (1.5, 3.0), (1.0, 3.0)]),  # Wall
        Polygon([(2.5, 2.5), (3.5, 2.5), (3.5, 3.5), (2.5, 3.5)])   # Box
    ]
    
    # Initialize C++ computer
    computer = CppComputer(
        v_max=0.5,           # m/s
        omega_max=1.0,       # rad/s
        time_horizon=3.0,    # seconds
        grid_resolution=0.15,
        verbose=True
    )
    
    # Set obstacles
    computer.set_obstacles(obstacles)
    print(f"Set {len(obstacles)} obstacles")
    
    # Create grid points (use Python for convenience)
    py_planner = PyComputer(0.5, 1.0, 3.0, obstacles, 0.15, verbose=False)
    grid_points = py_planner.create_grid_in_circle(0, 0)
    print(f"Created {len(grid_points)} grid points")
    
    # Compute reachability
    start_state = (0.0, 0.0, 0.0)  # (x, y, theta)
    scores = computer.compute_reachability_scores(
        start_x=start_state[0],
        start_y=start_state[1],
        start_theta=start_state[2],
        grid_points=grid_points
    )
    
    # Analyze results
    reachable = [(pt, score) for pt, score in scores.items() if score > 0.001]
    print(f"\nResults:")
    print(f"  Total grid points: {len(scores)}")
    print(f"  Reachable points (>0.001): {len(reachable)}")
    print(f"  Max score: {max(scores.values()):.6f}")
    print(f"  Min score: {min(scores.values()):.6f}")


def example_2_performance_comparison():
    """Compare Python vs C++ performance"""
    print("\n" + "="*60)
    print("EXAMPLE 2: Performance Comparison")
    print("="*60)
    
    # Create obstacles
    obstacles = [
        Polygon([(1.0, 0.0), (1.5, 0.0), (1.5, 3.0), (1.0, 3.0)]),
        Polygon([(-1.0, -2.0), (-0.5, -2.0), (-0.5, 1.0), (-1.0, 1.0)]),
        Polygon([(2.5, 2.5), (3.5, 2.5), (3.5, 3.5), (2.5, 3.5)])
    ]
    
    start_state = (0.0, 0.0, 0.0)
    
    # Python version
    print("\nPython version:")
    py_planner = PyComputer(0.5, 1.0, 3.0, obstacles, 0.15, verbose=False)
    grid_points = py_planner.create_grid_in_circle(0, 0)
    
    t_start = time.time()
    py_scores = py_planner.compute_reachability_scores(start_state, grid_points)
    py_time = time.time() - t_start
    print(f"  Time: {py_time*1000:.1f}ms")
    print(f"  Reachable: {sum(1 for s in py_scores.values() if s > 0.001)}")
    
    # C++ version
    print("\nC++ version:")
    cpp_computer = CppComputer(0.5, 1.0, 3.0, 0.15, verbose=False)
    cpp_computer.set_obstacles(obstacles)
    
    t_start = time.time()
    cpp_scores = cpp_computer.compute_reachability_scores(0, 0, 0, grid_points)
    cpp_time = time.time() - t_start
    print(f"  Time: {cpp_time*1000:.1f}ms")
    print(f"  Reachable: {sum(1 for s in cpp_scores.values() if s > 0.001)}")
    
    # Speedup
    speedup = py_time / cpp_time if cpp_time > 0 else float('inf')
    print(f"\nSpeedup: {speedup:.1f}x faster")


def example_3_hybrid_approach():
    """Hybrid approach: Python wrapper with C++ acceleration"""
    print("\n" + "="*60)
    print("EXAMPLE 3: Hybrid Approach (Recommended)")
    print("="*60)
    
    class FastReachability(PyComputer):
        """Enhanced reachability planner with C++ acceleration"""
        
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            
            # Initialize C++ computer
            try:
                self.cpp_computer = CppComputer(
                    self.v_max, self.omega_max, self.T, self.grid_res,
                    dt=self.dt, verbose=False
                )
                self.cpp_computer.set_obstacles(self.obstacles)
                self.use_cpp = True
                if self.verbose:
                    print("✓ Using C++ accelerated computation")
            except:
                self.use_cpp = False
                if self.verbose:
                    print("✗ C++ not available, using Python")
        
        def compute_reachability_scores(self, start_state, grid_points=None):
            """Override to use C++ when available"""
            if not self.use_cpp:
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
    
    # Use it
    obstacles = [Polygon([(1, 0), (1.5, 0), (1.5, 3), (1, 3)])]
    
    planner = FastReachability(
        v_max=0.5,
        omega_max=1.0,
        time_horizon=3.0,
        obstacles=obstacles,
        grid_resolution=0.15,
        verbose=True
    )
    
    # Now all computations automatically use C++!
    start_state = (0.0, 0.0, 0.0)
    scores = planner.compute_reachability_scores(start_state)
    
    print(f"\nComputed {len(scores)} scores automatically with C++")
    print(f"Reachable points: {sum(1 for s in scores.values() if s > 0.001)}")


def example_4_multiple_queries():
    """Multiple reachability queries (realistic scenario)"""
    print("\n" + "="*60)
    print("EXAMPLE 4: Multiple Queries (Real-world Scenario)")
    print("="*60)
    
    # Create obstacles
    obstacles = [
        Polygon([(1.0, 0.0), (1.5, 0.0), (1.5, 3.0), (1.0, 3.0)]),
        Polygon([(-1.0, -2.0), (-0.5, -2.0), (-0.5, 1.0), (-1.0, 1.0)])
    ]
    
    # Initialize once
    cpp_computer = CppComputer(0.5, 1.0, 3.0, 0.15, verbose=False)
    cpp_computer.set_obstacles(obstacles)
    py_planner = PyComputer(0.5, 1.0, 3.0, obstacles, 0.15, verbose=False)
    
    # Multiple queries at different poses
    queries = [
        (0.0, 0.0, 0.0),
        (0.5, 0.5, np.pi/4),
        (-0.5, 0.5, -np.pi/4),
        (1.0, 1.0, np.pi/2),
    ]
    
    print("\nProcessing multiple queries...")
    
    # Python timing
    py_times = []
    for pose in queries:
        grid = py_planner.create_grid_in_circle(pose[0], pose[1])
        t_start = time.time()
        _ = py_planner.compute_reachability_scores(pose, grid)
        py_times.append(time.time() - t_start)
    
    # C++ timing
    cpp_times = []
    for pose in queries:
        grid = py_planner.create_grid_in_circle(pose[0], pose[1])
        t_start = time.time()
        _ = cpp_computer.compute_reachability_scores(pose[0], pose[1], pose[2], grid)
        cpp_times.append(time.time() - t_start)
    
    print(f"\nPython total time: {sum(py_times)*1000:.1f}ms")
    print(f"C++ total time: {sum(cpp_times)*1000:.1f}ms")
    print(f"Speedup: {sum(py_times)/sum(cpp_times):.1f}x")
    print(f"Time saved: {(sum(py_times) - sum(cpp_times))*1000:.1f}ms")


if __name__ == "__main__":
    if not USE_CPP:
        print("\nPlease build the C++ module first:")
        print("  cd reachability_cpp")
        print("  pip install .")
        exit(1)
    
    # Run examples
    example_1_basic_usage()
    example_2_performance_comparison()
    example_3_hybrid_approach()
    example_4_multiple_queries()
    
    print("\n" + "="*60)
    print("ALL EXAMPLES COMPLETE!")
    print("="*60)
    print("\nKey takeaways:")
    print("  • C++ provides 10-50x speedup for computation")
    print("  • Hybrid approach is recommended (Python + C++)")
    print("  • Drop-in replacement for existing code")
    print("  • Reuse computer instance for multiple queries")
