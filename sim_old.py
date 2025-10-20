"""
Visualization and Demo Script for Grid-Based Forward Reachability
This script demonstrates the reachability planner with matplotlib visualizations
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrow
from shapely.geometry import Polygon
import time
from reachability_planner import GridBasedReachability


# The GridBasedReachability class is now imported from reachability_planner.py
# This file only contains visualization and demo code

def _remove_legacy_class():
    """Grid-based forward reachability with scoring"""
    
    def __init__(self, v_max, omega_max, time_horizon, obstacles, grid_resolution=0.15, target_grid_points=None):
        self.v_max = v_max
        self.omega_max = omega_max
        self.T = time_horizon
        self.obstacles = obstacles
        self.max_reach = v_max * time_horizon
        
        # Auto-adjust grid resolution if target points specified
        if target_grid_points is not None:
            # Approximate grid resolution from target points
            # Area of circle = pi * r^2
            # Points ≈ Area / resolution^2
            area = np.pi * self.max_reach**2
            estimated_res = np.sqrt(area / target_grid_points)
            self.grid_res = max(0.05, min(0.5, estimated_res))  # Clamp between 5cm and 50cm
            print(f"Auto-adjusting resolution to {self.grid_res:.3f}m for ~{target_grid_points} points")
        else:
            self.grid_res = grid_resolution
        
        print(f"Grid parameters:")
        print(f"  Resolution: {self.grid_res}m")
        print(f"  Max reach: {self.max_reach}m")
        print(f"  Expected points: ~{int(np.pi * self.max_reach**2 / self.grid_res**2)}")
    
    def create_grid_in_circle(self, center_x, center_y):
        """Create grid points within reachability circle"""
        grid_points = set()
        
        x_min = center_x - self.max_reach
        x_max = center_x + self.max_reach
        y_min = center_y - self.max_reach
        y_max = center_y + self.max_reach
        
        x_coords = np.arange(x_min, x_max + self.grid_res, self.grid_res)
        y_coords = np.arange(y_min, y_max + self.grid_res, self.grid_res)
        
        for x in x_coords:
            for y in y_coords:
                dist = np.sqrt((x - center_x)**2 + (y - center_y)**2)
                if dist <= self.max_reach:
                    # Discretize to grid
                    grid_x = round(x / self.grid_res) * self.grid_res
                    grid_y = round(y / self.grid_res) * self.grid_res
                    # Use precision that matches grid resolution
                    precision = max(2, int(-np.log10(self.grid_res)) + 2)
                    grid_points.add((round(grid_x, precision), round(grid_y, precision)))
        
        grid_points = list(grid_points)
        print(f"Created {len(grid_points)} grid points")
        return grid_points
    
    def discretize_point(self, x, y):
        """Discretize a point to grid"""
        grid_x = round(x / self.grid_res) * self.grid_res
        grid_y = round(y / self.grid_res) * self.grid_res
        # Use precision that matches grid resolution
        precision = max(2, int(-np.log10(self.grid_res)) + 2)
        return (round(grid_x, precision), round(grid_y, precision))
    
    def compute_reachability_scores(self, start_state, grid_points):
        """Compute reachability scores using forward propagation"""
        x0, y0, theta0 = start_state
        
        # Create grid set for fast lookup
        grid_set = set(grid_points)
        
        # Initialize scores
        scores = {pt: 0.0 for pt in grid_points}
        start_pt = self.discretize_point(x0, y0)
        
        if start_pt not in scores:
            scores[start_pt] = 1.0
            grid_set.add(start_pt)
        else:
            scores[start_pt] = 1.0
        
        # Priority queue: (negative_score, x, y, theta, step)
        pq = [(-1.0, x0, y0, theta0, 0)]
        best_scores = {start_pt: 1.0}
        
        # Track visited with coarser discretization
        visited = set()
        theta_bins = 16  # More heading bins for better coverage
        max_steps = 25  # Increased for denser grid
        
        print("Computing forward reachability...")
        expansion_count = 0
        successful_expansions = 0
        
        while pq and expansion_count < 100000:  # Increased limit for denser grid
            neg_score, x, y, theta, step = heapq.heappop(pq)
            current_score = -neg_score
            
            if step > max_steps:
                continue
            
            # Discretize current state
            current_pt = self.discretize_point(x, y)
            theta_bin = int(round(theta / (2*np.pi) * theta_bins)) % theta_bins
            state_key = (current_pt, theta_bin, step)
            
            if state_key in visited:
                continue
            
            visited.add(state_key)
            expansion_count += 1
            
            # Update best score for this grid point
            if current_pt in grid_set:
                if current_score > best_scores.get(current_pt, 0):
                    best_scores[current_pt] = current_score
                    scores[current_pt] = current_score
            
            # Expand to neighbors
            neighbors = self.get_reachable_neighbors(x, y, theta)
            
            for (nx, ny, ntheta, transition_cost) in neighbors:
                neighbor_pt = self.discretize_point(nx, ny)
                
                # Check if in grid
                if neighbor_pt not in grid_set:
                    continue
                
                # Check collision
                if not self.is_state_valid(nx, ny):
                    continue
                
                # Compute new score
                new_score = current_score * np.exp(-transition_cost)
                
                # Only expand if score is significant
                if new_score < 0.001:
                    continue
                
                # Check if this is better
                if new_score > best_scores.get(neighbor_pt, 0):
                    best_scores[neighbor_pt] = new_score
                    scores[neighbor_pt] = new_score
                    successful_expansions += 1
                    
                    # Add to queue
                    heapq.heappush(pq, (-new_score, nx, ny, ntheta, step + 1))
        
        print(f"Total expansions: {expansion_count}")
        print(f"Successful updates: {successful_expansions}")
        print(f"Points with score > 0.001: {sum(1 for s in scores.values() if s > 0.001)}")
        
        # Normalize
        total = sum(scores.values())
        if total > 0:
            scores = {k: v/total for k, v in scores.items()}
            print(f"Scores normalized (total was {total:.4f})")
        else:
            print("WARNING: No reachable points found!")
        
        return scores
    
    def get_reachable_neighbors(self, x, y, theta):
        """Get neighboring states using motion primitives"""
        neighbors = []
        dt = 0.25  # Slightly smaller time step for denser grid
        
        # More motion primitives for better coverage
        primitives = [
            # Format: (v, omega)
            (self.v_max, 0),                      # straight
            (self.v_max, self.omega_max),         # strong left
            (self.v_max, -self.omega_max),        # strong right
            (self.v_max, self.omega_max * 0.5),   # gentle left
            (self.v_max, -self.omega_max * 0.5),  # gentle right
            (self.v_max * 0.7, self.omega_max * 0.7),   # medium left
            (self.v_max * 0.7, -self.omega_max * 0.7),  # medium right
            (self.v_max * 0.5, self.omega_max),   # slow left
            (self.v_max * 0.5, -self.omega_max),  # slow right
            (self.v_max * 0.5, 0),                # slow straight
        ]
        
        for v, omega in primitives:
            # Simulate motion
            if abs(omega) < 0.01:
                # Straight line
                nx = x + v * np.cos(theta) * dt
                ny = y + v * np.sin(theta) * dt
                ntheta = theta
            else:
                # Arc motion
                radius = v / omega
                dtheta = omega * dt
                ntheta = theta + dtheta
                
                # Arc trajectory
                nx = x + radius * (np.sin(ntheta) - np.sin(theta))
                ny = y - radius * (np.cos(ntheta) - np.cos(theta))
            
            # Normalize angle
            ntheta = self.normalize_angle(ntheta)
            
            # Compute cost
            cost = self.compute_transition_cost(x, y, theta, nx, ny, ntheta, v, omega, dt)
            
            neighbors.append((nx, ny, ntheta, cost))
        
        return neighbors
    
    def compute_transition_cost(self, x1, y1, theta1, x2, y2, theta2, v, omega, dt):
        """Compute transition cost"""
        # Control cost (lower weight)
        control_cost = 0.05 * (v**2 + omega**2) * dt
        
        # Heading alignment cost
        direction = np.arctan2(y2 - y1, x2 - x1)
        heading_error = abs(self.normalize_angle(direction - theta1))
        heading_cost = 0.3 * heading_error / np.pi
        
        # Distance cost
        distance = np.sqrt((x2 - x1)**2 + (y2 - y1)**2)
        distance_cost = 0.05 * distance
        
        # Obstacle proximity cost
        obstacle_cost = self.compute_obstacle_cost(x2, y2)
        
        total_cost = control_cost + heading_cost + distance_cost + obstacle_cost
        
        return total_cost
    
    def compute_obstacle_cost(self, x, y):
        """Cost due to obstacle proximity"""
        min_dist = float('inf')
        point = Point(x, y)
        
        for obstacle in self.obstacles:
            dist = obstacle.distance(point)
            min_dist = min(min_dist, dist)
        
        # High cost if very close to obstacles
        if min_dist < 0.3:
            return 5.0 * (0.3 - min_dist)
        
        return 0.0
    
    def is_state_valid(self, x, y):
        """Check if state is valid (not in collision)"""
        point = Point(x, y)
        
        for obstacle in self.obstacles:
            if obstacle.contains(point):
                return False
            # Small buffer around obstacles
            if obstacle.distance(point) < 0.1:
                return False
        
        return True
    
    def normalize_angle(self, angle):
        """Normalize to [-pi, pi]"""
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle
    
    def compute_full_reachability(self, start_state):
        """Complete pipeline"""
        x0, y0, theta0 = start_state
        
        print("\n" + "="*60)
        print("GRID-BASED FORWARD REACHABILITY")
        print("="*60)
        
        t_start = time.time()
        
        print("\nStep 1: Creating grid...")
        grid_points = self.create_grid_in_circle(x0, y0)
        
        print("\nStep 2: Computing scores...")
        scores = self.compute_reachability_scores(start_state, grid_points)
        
        t_end = time.time()
        print(f"\nTotal time: {(t_end - t_start)*1000:.1f}ms")
        print("="*60)
        
        return scores, grid_points


def create_environment():
    """Create test environment"""
    obstacles = [
        Polygon([(3, 2), (6, 2), (6, 6), (3, 6)]),
        Polygon([(8, 4), (10, 5), (9, 7)]),
        Polygon([(1, 8), (3, 8), (3, 9), (2, 9), (2, 10), (1, 10)]),
        Polygon([(7, 0.5), (8, 0.5), (8, 1.5), (7, 1.5)]),
    ]
    return obstacles


def visualize_grid_reachability(start_state, scores, grid_points, obstacles, planner):
    """Visualize grid-based reachability - 3 plots"""
    fig, axes = plt.subplots(1, 3, figsize=(20, 6))
    
    x0, y0, theta0 = start_state
    
    for idx, ax in enumerate(axes):
        # Plot obstacles
        for obs in obstacles:
            x_coords, y_coords = obs.exterior.xy
            ax.fill(x_coords, y_coords, color='gray', alpha=0.7,
                   edgecolor='black', linewidth=2, label='_nolegend_')
        
        # Plot start
        ax.plot(x0, y0, 'o', color='green', markersize=20,
               markeredgewidth=3, markeredgecolor='darkgreen', zorder=10)
        arrow = FancyArrow(x0, y0, 0.6*np.cos(theta0), 0.6*np.sin(theta0),
                          width=0.15, head_width=0.4, head_length=0.3,
                          fc='green', ec='darkgreen', linewidth=2, zorder=10)
        ax.add_patch(arrow)
        
        # Draw max reachability circle
        circle = Circle((x0, y0), planner.max_reach, color='blue',
                       fill=False, linestyle='--', linewidth=2,
                       alpha=0.5, label='Max Reach')
        ax.add_patch(circle)
        
        if idx == 0:
            # Plot 0: All grid points
            title = "Discrete Grid Points (High Density)"
            xs = [pt[0] for pt in grid_points]
            ys = [pt[1] for pt in grid_points]
            ax.scatter(xs, ys, c='lightblue', s=8, alpha=0.4,
                      edgecolors='blue', linewidths=0.2)
            ax.text(0.02, 0.98, f'{len(grid_points)} grid points',
                   transform=ax.transAxes, fontsize=12,
                   verticalalignment='top',
                   bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
        
        elif idx == 1:
            # Plot 1: Reachability heatmap
            title = "Reachability Scores (Heatmap)"
            reachable = [(pt, score) for pt, score in scores.items() if score > 0.0001]
            
            if reachable:
                xs = [pt[0] for pt, _ in reachable]
                ys = [pt[1] for pt, _ in reachable]
                score_vals = [score for _, score in reachable]
                
                # Use same size as grid points in first plot
                scatter = ax.scatter(xs, ys, c=score_vals, s=8, cmap='hot',
                                   alpha=0.6, vmin=0, vmax=max(score_vals),
                                   edgecolors='darkred', linewidths=0.2, zorder=5)
                cbar = plt.colorbar(scatter, ax=ax, label='Reachability Score')
                
                ax.text(0.02, 0.98, f'{len(reachable)} reachable points',
                       transform=ax.transAxes, fontsize=12,
                       verticalalignment='top',
                       bbox=dict(boxstyle='round', facecolor='lightgreen', alpha=0.8))
            else:
                ax.text(0.5, 0.5, 'No reachable points found!',
                       transform=ax.transAxes, fontsize=14, color='red',
                       ha='center', va='center',
                       bbox=dict(boxstyle='round', facecolor='yellow', alpha=0.8))
        
        else:
            # Plot 2: Binary reachability
            title = "Binary Reachability (threshold > 0.0001)"
            
            reachable_pts = [pt for pt, score in scores.items() if score > 0.0001]
            unreachable_pts = [pt for pt, score in scores.items() if score <= 0.0001]
            
            if unreachable_pts:
                xs_unreach = [pt[0] for pt in unreachable_pts]
                ys_unreach = [pt[1] for pt in unreachable_pts]
                ax.scatter(xs_unreach, ys_unreach, c='lightcoral', s=8,
                          alpha=0.3, edgecolors='red', linewidths=0.2, label='Unreachable')
            
            if reachable_pts:
                xs_reach = [pt[0] for pt in reachable_pts]
                ys_reach = [pt[1] for pt in reachable_pts]
                ax.scatter(xs_reach, ys_reach, c='lime', s=8,
                          alpha=0.6, edgecolors='darkgreen',
                          linewidths=0.2, label='Reachable', zorder=5)
            
            ax.legend(loc='upper right', fontsize=11)
        
        ax.set_xlabel('X (meters)', fontsize=12, fontweight='bold')
        ax.set_ylabel('Y (meters)', fontsize=12, fontweight='bold')
        ax.axis('equal')
        ax.set_xlim(x0 - planner.max_reach - 1, x0 + planner.max_reach + 1)
        ax.set_ylim(y0 - planner.max_reach - 1, y0 + planner.max_reach + 1)
        ax.set_title(title, fontsize=14, fontweight='bold', pad=10)
        ax.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.savefig('grid_reachability.png', dpi=150, bbox_inches='tight')
    print("\n✓ Visualization saved as 'grid_reachability.png'")
    plt.show()


def analyze_grid_scores(scores, start_state, planner):
    """Detailed analysis of reachability scores"""
    print("\n" + "="*60)
    print("REACHABILITY SCORE ANALYSIS")
    print("="*60)
    
    x0, y0, theta0 = start_state
    
    # Filter reachable points
    reachable = {pt: score for pt, score in scores.items() if score > 0.0001}
    
    if not reachable:
        print("❌ No reachable points found!")
        print("\nThis could mean:")
        print("  - Obstacles blocking all paths")
        print("  - Grid resolution too coarse")
        print("  - Collision detection too strict")
        return
    
    score_vals = np.array(list(reachable.values()))
    points = np.array(list(reachable.keys()))
    
    print(f"Total grid points: {len(scores)}")
    print(f"Reachable points: {len(reachable)} ({100*len(reachable)/len(scores):.1f}%)")
    print(f"\n✓ Score statistics:")
    print(f"  Mean: {np.mean(score_vals):.6f}")
    print(f"  Median: {np.median(score_vals):.6f}")
    print(f"  Max: {np.max(score_vals):.6f}")
    print(f"  Min: {np.min(score_vals):.6f}")
    print(f"  Std: {np.std(score_vals):.6f}")
    
    # Distance analysis
    distances = np.sqrt((points[:, 0] - x0)**2 + (points[:, 1] - y0)**2)
    
    print(f"\n✓ Distance analysis:")
    print(f"  Min distance: {np.min(distances):.2f}m")
    print(f"  Max distance: {np.max(distances):.2f}m")
    print(f"  Mean distance: {np.mean(distances):.2f}m")
    print(f"  Coverage: {np.max(distances)/planner.max_reach*100:.1f}% of max reach")
    
    # Directional analysis
    angles = np.arctan2(points[:, 1] - y0, points[:, 0] - x0)
    angle_diffs = np.abs(angles - theta0)
    angle_diffs = np.minimum(angle_diffs, 2*np.pi - angle_diffs)
    
    front = angle_diffs < np.pi/4
    sides = (angle_diffs >= np.pi/4) & (angle_diffs < 3*np.pi/4)
    back = angle_diffs >= 3*np.pi/4
    
    print(f"\n✓ Directional reachability:")
    if np.sum(front) > 0:
        print(f"  Front (±45°): {np.sum(front)} points, avg score: {np.mean(score_vals[front]):.6f}")
    if np.sum(sides) > 0:
        print(f"  Sides: {np.sum(sides)} points, avg score: {np.mean(score_vals[sides]):.6f}")
    if np.sum(back) > 0:
        print(f"  Back: {np.sum(back)} points, avg score: {np.mean(score_vals[back]):.6f}")
    
    # Top scoring points
    top_k = min(10, len(reachable))
    top_indices = np.argsort(score_vals)[-top_k:][::-1]
    
    print(f"\n✓ Top {top_k} most reachable points:")
    for i, idx in enumerate(top_indices):
        pt = points[idx]
        score = score_vals[idx]
        dist = distances[idx]
        angle = np.degrees(angles[idx])
        print(f"  {i+1}. ({pt[0]:.2f}, {pt[1]:.2f}) - score: {score:.6f}, "
              f"dist: {dist:.2f}m, angle: {angle:.1f}°")
    
    print("="*60)


def main():
    """Main execution"""
    print("="*60)
    print("GRID-BASED REACHABILITY WITH HIGH DENSITY")
    print("="*60)
    
    # Setup
    print("\nSetting up environment...")
    obstacles = create_environment()
    
    # Robot parameters
    v_max = 2.0
    omega_max = 1.0
    time_horizon = 4.0
    start_state = (0.5, 0.5, np.pi/4)
    
    print(f"\nRobot parameters:")
    print(f"  Max velocity: {v_max} m/s")
    print(f"  Max angular velocity: {omega_max} rad/s")
    print(f"  Time horizon: {time_horizon}s")
    print(f"  Start state: ({start_state[0]}, {start_state[1]}, "
          f"{np.degrees(start_state[2]):.1f}°)")
    
    # Create planner with CONTROLLED DENSITY
    # Option 1: Specify exact resolution
    # planner = GridBasedReachability(
    #     v_max=v_max,
    #     omega_max=omega_max,
    #     time_horizon=time_horizon,
    #     obstacles=obstacles,
    #     grid_resolution=0.16  # 25cm grid
    # )
    
    # # Option 2: Specify target number of grid points (RECOMMENDED)
    planner = GridBasedReachability(
        v_max=v_max,
        omega_max=omega_max,
        time_horizon=time_horizon,
        obstacles=obstacles,
        target_grid_points=5000  # ← CHANGE THIS NUMBER to control density
    )
    
    # Compute reachability
    scores, grid_points = planner.compute_full_reachability(start_state)
    
    # Analysis
    analyze_grid_scores(scores, start_state, planner)
    
    # Visualize
    print("\nGenerating visualizations...")
    visualize_grid_reachability(start_state, scores, grid_points, 
                                obstacles, planner)
    
    print("\n" + "="*60)
    print("✓ COMPLETE!")
    print("="*60)


if __name__ == "__main__":
    main()