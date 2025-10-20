#!/usr/bin/env python3
"""
Example usage of the gap_potential_cpp C++ package
Demonstrates how to use the Python bindings
"""

import sys
import time
import numpy as np

# Try to import the C++ module
try:
    import gap_potential_cpp
    print("✓ gap_potential_cpp module loaded successfully")
except ImportError as e:
    print(f"✗ Failed to import gap_potential_cpp: {e}")
    print("\nPlease build the package first:")
    print("  cd gap_potential_cpp")
    print("  python setup.py build_ext --inplace")
    sys.exit(1)

# Try to import shapely for creating obstacles
try:
    from shapely.geometry import Polygon
    print("✓ shapely loaded successfully")
except ImportError:
    print("✗ shapely not found. Install with: pip install shapely")
    sys.exit(1)


def create_sample_obstacles():
    """Create some sample obstacles for testing"""
    obstacles = [
        Polygon([(5, 2), (7, 2), (7, 4), (5, 4)]),  # Rectangle obstacle
        Polygon([(10, 8), (12, 8), (12, 10), (10, 10)]),  # Another rectangle
        Polygon([(15, 5), (17, 6), (16, 8), (14, 7)]),  # Irregular polygon
    ]
    return obstacles


def main():
    print("\n" + "="*60)
    print("Gap Potential Field C++ Example")
    print("="*60 + "\n")
    
    # Initialize gap potential field
    evader_radius = 3.0
    print(f"Creating GapPotentialField with evader radius: {evader_radius}m")
    gap_field = gap_potential_cpp.GapPotentialField(evader_radius)
    print("✓ GapPotentialField created\n")
    
    # Create obstacles
    print("Creating sample obstacles...")
    obstacles = create_sample_obstacles()
    gap_field.set_obstacles(obstacles)
    print(f"✓ Set {len(obstacles)} obstacles\n")
    
    # Define pursuer and evader positions
    pursuer_pos = (0.0, 0.0)
    evader_pos = (12.0, 6.0)
    print(f"Pursuer position: {pursuer_pos}")
    print(f"Evader position: {evader_pos}\n")
    
    # Compute circumscribing circle
    print("Computing circumscribing circle...")
    start_time = time.time()
    circle = gap_field.compute_circumscribing_circle(pursuer_pos, evader_pos)
    elapsed = (time.time() - start_time) * 1000
    print(f"  Center: {circle['center']}")
    print(f"  Radius: {circle['radius']:.2f}m")
    print(f"  Distance: {circle['pursuer_to_evader_distance']:.2f}m")
    print(f"  Angle: {circle['pursuer_to_evader_angle']:.2f} rad")
    print(f"  Time: {elapsed:.3f}ms\n")
    
    # Compute tangent points
    print("Computing tangent points...")
    start_time = time.time()
    tangents = gap_field.compute_tangent_points(pursuer_pos, evader_pos)
    elapsed = (time.time() - start_time) * 1000
    
    if tangents['inside_circle']:
        print("  Pursuer is inside evader's reachability circle!")
    else:
        print(f"  Left tangent: {tangents['left_tangent']}")
        print(f"  Right tangent: {tangents['right_tangent']}")
        print(f"  Tangent angle: {tangents['tangent_angle']:.2f} rad")
    print(f"  Time: {elapsed:.3f}ms\n")
    
    # Find visibility gaps
    print("Finding visibility gaps...")
    num_rays = 360
    start_time = time.time()
    result = gap_field.find_visibility_gaps(
        pursuer_pos, evader_pos, 
        pursuer_heading=None,  # No heading constraint
        num_rays=num_rays
    )
    elapsed = (time.time() - start_time) * 1000
    
    print(f"  Number of gaps detected: {result['num_gaps']}")
    print(f"  Rays cast: {num_rays}")
    print(f"  Angular sector: ({result['angular_sector'][0]:.2f}, {result['angular_sector'][1]:.2f}) rad")
    print(f"  Adaptive threshold: {result['adaptive_threshold']:.3f}m")
    print(f"  Time: {elapsed:.3f}ms\n")
    
    # Display gap information
    if result['gaps']:
        print(f"Detected {len(result['gaps'])} gaps:")
        for i, gap in enumerate(result['gaps']):
            print(f"\n  Gap {i+1}:")
            print(f"    Angular width: {np.degrees(gap['angular_width']):.1f}°")
            print(f"    Center angle: {np.degrees(gap['center_angle']):.1f}°")
            print(f"    Center point: {gap['center_point']}")
            print(f"    Quality: {gap['quality']:.2f}")
            print(f"    Score: {gap['score']:.2f}")
        
        if result['largest_gap']:
            print(f"\n  Largest gap:")
            print(f"    Angular width: {np.degrees(result['largest_gap']['angular_width']):.1f}°")
            print(f"    Center point: {result['largest_gap']['center_point']}")
            print(f"    Score: {result['largest_gap']['score']:.2f}")
    else:
        print("  No gaps detected (clear line of sight or fully blocked)")
    
    # Evaluate potential at sample points
    if result['gap_potentials']:
        print("\n" + "-"*60)
        print("Evaluating gap potentials at sample points...")
        
        test_points = [
            (5.0, 3.0),
            (8.0, 5.0),
            (10.0, 8.0),
        ]
        
        for point in test_points:
            start_time = time.time()
            eval_result = gap_field.evaluate_point_in_gaps(point, result)
            elapsed = (time.time() - start_time) * 1000
            
            print(f"\n  Point {point}:")
            print(f"    Max potential: {eval_result['max_value']:.3f}")
            print(f"    Best gap ID: {eval_result['best_gap_id']}")
            print(f"    Time: {elapsed:.3f}ms")
    
    print("\n" + "="*60)
    print("Example completed successfully!")
    print("="*60 + "\n")


if __name__ == "__main__":
    main()
