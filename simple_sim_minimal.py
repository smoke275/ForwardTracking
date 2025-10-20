#!/usr/bin/env python3
"""
Pursuer-Evader Simulation with Reachability
A simulation with two agents: a pursuer (red) and an evader (green).
The evader shows its forward reachability set.

Controls:
- Arrow Keys: Control pursuer (Up/Down = forward/backward, Left/Right = rotate)
- WASD: Control evader (W/S = accele    print("  R: Toggle reachability visualization")
    print("  G: Toggle gap field visualization")
    print("  P: Toggle potential field visualization")
    print("  C: Toggle C++/Python computation")
    print("  S: Manually save state (autosaves every second)")
    print("  L: Save agent locations to timestamped JSON file")
    print("  I: Toggle info display")
    print("  ESC: Quit")
    print("")ke, A/D = turn)
- SPACE: Force recompute evader reachability
- R: Toggle reachability visualization
- C: Toggle C++/Python computation (if C++ available)
- S: Manually save state (autosaves every second)
- L: Save agent locations to timestamped JSON file
- I: Toggle info display
- ESC: Quit
"""

import os
import sys
import math
import pygame
import numpy as np
from shapely.geometry import Polygon, Point

# Make sure the project directory is in the path
project_root = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, project_root)

# Import only what we need
from multitrack.models.simulation_environment import SimulationEnvironment
from multitrack.models.agents.visitor_agent import UnicycleModel
from multitrack.utils.config import LEADER_LINEAR_VEL, LEADER_ANGULAR_VEL
from reachability_planner import GridBasedReachability
from gap_potential_field import GapPotentialField

# Try to import C++ accelerated versions
try:
    from reachability_cpp import ReachabilityComputer as CppReachabilityComputer
    CPP_REACHABILITY_AVAILABLE = True
    print("✓ C++ reachability module available")
except ImportError:
    CPP_REACHABILITY_AVAILABLE = False
    print("✗ C++ reachability module not available (using Python only)")
    print("  To enable C++: cd reachability_cpp && pip install .")

try:
    sys.path.insert(0, os.path.join(project_root, 'gap_potential_cpp'))
    import gap_potential_cpp
    CPP_GAP_POTENTIAL_AVAILABLE = True
    print("✓ C++ gap potential module available")
except ImportError:
    CPP_GAP_POTENTIAL_AVAILABLE = False
    print("✗ C++ gap potential module not available (using Python only)")
    print("  To enable C++: cd gap_potential_cpp && ./build.sh")

# Set combined flag for convenience
CPP_AVAILABLE = CPP_REACHABILITY_AVAILABLE


# Coordinate conversion constants
PIXELS_PER_METER = 50.0  # 50 pixels = 1 meter


def pixels_to_meters(pixels):
    """Convert pixels to meters"""
    return pixels / PIXELS_PER_METER


def meters_to_pixels(meters):
    """Convert meters to pixels"""
    return meters * PIXELS_PER_METER


def convert_walls_to_obstacles(walls):
    """Convert wall rectangles to Shapely Polygon obstacles in meter coordinates"""
    obstacles = []
    for wall in walls:
        # wall is a pygame.Rect
        x1 = pixels_to_meters(wall.left)
        y1 = pixels_to_meters(wall.top)
        x2 = pixels_to_meters(wall.right)
        y2 = pixels_to_meters(wall.bottom)
        
        # Create polygon (rectangle)
        polygon = Polygon([(x1, y1), (x2, y1), (x2, y2), (x1, y2)])
        obstacles.append(polygon)
    
    return obstacles


def save_simulation_state(filename, pursuer_state, evader_state, state_history=None):
    """Save current simulation state to JSON file"""
    import json
    import datetime
    
    state = {
        "timestamp": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "pursuer": {
            "x_pixels": float(pursuer_state[0]),
            "y_pixels": float(pursuer_state[1]),
            "x_meters": float(pixels_to_meters(pursuer_state[0])),
            "y_meters": float(pixels_to_meters(pursuer_state[1])),
            "heading_radians": float(pursuer_state[2]),
            "heading_degrees": float(math.degrees(pursuer_state[2]))
        },
        "evader": {
            "x_pixels": float(evader_state[0]),
            "y_pixels": float(evader_state[1]),
            "x_meters": float(pixels_to_meters(evader_state[0])),
            "y_meters": float(pixels_to_meters(evader_state[1])),
            "heading_radians": float(evader_state[2]),
            "heading_degrees": float(math.degrees(evader_state[2]))
        },
        "distance_pixels": float(math.sqrt((pursuer_state[0] - evader_state[0])**2 + 
                                           (pursuer_state[1] - evader_state[1])**2)),
        "distance_meters": float(pixels_to_meters(math.sqrt((pursuer_state[0] - evader_state[0])**2 + 
                                                             (pursuer_state[1] - evader_state[1])**2)))
    }
    
    if state_history is not None:
        state["history"] = state_history
    
    with open(filename, 'w') as f:
        json.dump(state, f, indent=2)


def load_simulation_state(filename):
    """Load simulation state from JSON file"""
    import json
    import os
    
    if not os.path.exists(filename):
        return None
    
    try:
        with open(filename, 'r') as f:
            state = json.load(f)
        return state
    except Exception as e:
        print(f"Error loading state: {e}")
        return None


def draw_reachability(screen, scores, grid_points, evader_pos_pixels, threshold=0.0001):
    """Draw reachability set on screen"""
    if not scores:
        return
    
    # Get reachable points
    reachable = [(pt, score) for pt, score in scores.items() if score > threshold]
    
    if not reachable:
        return
    
    # Normalize scores for coloring
    max_score = max(score for _, score in reachable)
    
    for pt, score in reachable:
        x_meters, y_meters = pt
        
        # Convert from meters to pixels
        x_pixels = meters_to_pixels(x_meters)
        y_pixels = meters_to_pixels(y_meters)
        
        # Color based on score (hot colormap) - USE BRIGHT COLORS
        normalized = score / max_score if max_score > 0 else 0
        
        # Make colors brighter and more visible
        r = int(min(255, max(0, 255 * normalized * 2)))
        g = int(min(255, max(0, 255 * (1 - normalized) * 2)))
        b = 0
        color = (r, g, b)
        
        # Draw reachable points as colored dots (same size as grid points)
        pygame.draw.circle(screen, color, (int(x_pixels), int(y_pixels)), 1, 0)


def main():
    """Main simulation loop"""
    # Initialize Pygame
    pygame.init()
    
    # Screen dimensions
    ENVIRONMENT_WIDTH = 1280
    ENVIRONMENT_HEIGHT = 720
    
    # Set up the display
    screen = pygame.display.set_mode((ENVIRONMENT_WIDTH, ENVIRONMENT_HEIGHT))
    pygame.display.set_caption("Minimal Agent Simulation")
    
    # Initialize font for basic info
    font = pygame.font.SysFont('Arial', 14)
    
    # Create the environment with walls and doors
    print("Creating simulation environment...")
    environment = SimulationEnvironment(ENVIRONMENT_WIDTH, ENVIRONMENT_HEIGHT)
    print("Environment created!")
    
    # Agent configuration
    PURSUER_LINEAR_VEL = LEADER_LINEAR_VEL  # 50.0 pixels/second
    PURSUER_ANGULAR_VEL = LEADER_ANGULAR_VEL  # 1.0 radians/second
    PURSUER_COLOR = (255, 0, 0)  # Red
    PURSUER_RADIUS = 16
    
    EVADER_LINEAR_VEL = LEADER_LINEAR_VEL  # 50.0 pixels/second
    EVADER_ANGULAR_VEL = LEADER_ANGULAR_VEL  # 1.0 radians/second
    EVADER_COLOR = (0, 255, 0)  # Green
    EVADER_RADIUS = 16
    
    # Reachability parameters for evader
    v_max_meters = pixels_to_meters(EVADER_LINEAR_VEL)  # Max velocity in m/s
    omega_max_rad = EVADER_ANGULAR_VEL  # Max angular velocity in rad/s
    time_horizon = 3.0  # 3 second planning horizon
    
    # Try to load saved state
    autosave_filename = "simulation_state.json"
    saved_state = load_simulation_state(autosave_filename)
    
    if saved_state:
        print(f"Found saved state from {saved_state['timestamp']}")
        pursuer_start = (saved_state['pursuer']['x_pixels'], saved_state['pursuer']['y_pixels'])
        pursuer_heading = saved_state['pursuer']['heading_radians']
        evader_start = (saved_state['evader']['x_pixels'], saved_state['evader']['y_pixels'])
        evader_heading = saved_state['evader']['heading_radians']
        print(f"Resuming from saved positions...")
    else:
        print("No saved state found, starting fresh...")
        pursuer_start = (200, 200)
        pursuer_heading = 0.0
        evader_start = (1000, 500)
        evader_heading = 0.0
    
    # Create the pursuer agent at a starting position
    print("Creating pursuer agent...")
    pursuer = UnicycleModel(
        initial_position=pursuer_start,
        walls=environment.get_all_walls(),
        doors=environment.get_doors()
    )
    if saved_state:
        pursuer.state[2] = pursuer_heading  # Set heading
    print(f"Pursuer created at position {pursuer_start}")
    
    # Create the evader agent at a different starting position
    print("Creating evader agent...")
    evader = UnicycleModel(
        initial_position=evader_start,
        walls=environment.get_all_walls(),
        doors=environment.get_doors()
    )
    if saved_state:
        evader.state[2] = evader_heading  # Set heading
    print(f"Evader created at position {evader_start}")
    
    # Create reachability planner for evader
    print("Creating reachability planner for evader...")
    obstacles = convert_walls_to_obstacles(environment.get_all_walls())
    
    # Flag to control which implementation to use
    use_cpp = CPP_AVAILABLE  # Default to C++ if available
    
    # Python planner (always needed for grid generation and fallback)
    evader_planner = GridBasedReachability(
        v_max=v_max_meters,
        omega_max=omega_max_rad,
        time_horizon=time_horizon,
        obstacles=obstacles,
        target_grid_points=5000,
        verbose=False
    )
    
    # C++ computer (optional, for fast computation)
    cpp_computer = None
    if CPP_AVAILABLE:
        cpp_computer = CppReachabilityComputer(
            v_max=v_max_meters,
            omega_max=omega_max_rad,
            time_horizon=time_horizon,
            grid_resolution=evader_planner.grid_res,
            verbose=False
        )
        cpp_computer.set_obstacles(obstacles)
        print("✓ C++ accelerated computation enabled!")
    
    print(f"Reachability planner created! Using: {'C++' if use_cpp else 'Python'}")
    
    # Create gap potential field with obstacles
    # Try to use C++ version if available, fallback to Python
    use_cpp_gap = CPP_GAP_POTENTIAL_AVAILABLE
    
    if use_cpp_gap:
        gap_field = gap_potential_cpp.GapPotentialField(evader_planner.max_reach)
        gap_field.set_obstacles(obstacles)
        print(f"✓ C++ gap potential field created with radius: {evader_planner.max_reach:.2f}m")
    else:
        gap_field = GapPotentialField(
            evader_reachability_radius=evader_planner.max_reach,
            obstacles=obstacles
        )
        print(f"Python gap potential field created with radius: {evader_planner.max_reach:.2f}m")
    
    print(f"Obstacles loaded: {len(obstacles)}")
    print(f"Gap computation mode: {'C++ (FAST)' if use_cpp_gap else 'Python (SLOW)'}")
    
    # Gap potential visualization flags
    show_potential_field = False  # Toggle for potential field visualization
    show_gap_reachability_overlay = False  # Toggle for gap+reachability overlay
    
    # Reachability data
    evader_scores = {}
    evader_grid_points = []  # Store all grid points
    reachability_computed = False
    show_reachability = True
    show_gap_field = True  # Toggle for gap field visualization
    last_compute_time_ms = 0  # Track last computation time
    
    # Auto-recompute parameters
    last_compute_state = None
    compute_every_frame = True  # Compute every frame for FPS testing
    
    # Autosave parameters
    autosave_interval = 60  # Save every 60 frames (1 second at 60 FPS)
    frames_since_save = 0
    state_history = []  # Track state history for replay
    
    # Clock for controlling frame rate
    clock = pygame.time.Clock()
    
    # Main simulation loop
    running = True
    show_info = True
    
    print("\nSimulation started!")
    print("Controls:")
    print("  Arrow Keys: Control pursuer (Up/Down = move, Left/Right = rotate)")
    print("  WASD: Control evader (W/S = move, A/D = rotate)")
    print("  SPACE: Force recompute evader reachability")
    print("  R: Toggle reachability visualization")
    print("  G: Toggle gap field visualization")
    print("  P: Toggle potential field visualization")
    print("  O: Toggle gap+reachability overlay")
    print("  C: Toggle reachability C++/Python computation")
    print("  B: Toggle gap potential C++/Python computation")
    print("  S: Manually save state (autosaves every second)")
    print("  L: Save agent locations to timestamped JSON file")
    print("  I: Toggle info display")
    print("  ESC: Quit")
    print("")
    
    while running:
        # Handle events
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_i:
                    show_info = not show_info
                    print(f"Info display: {'ON' if show_info else 'OFF'}")
                elif event.key == pygame.K_r:
                    show_reachability = not show_reachability
                    print(f"Reachability display: {'ON' if show_reachability else 'OFF'}")
                elif event.key == pygame.K_g:
                    show_gap_field = not show_gap_field
                    print(f"Gap field display: {'ON' if show_gap_field else 'OFF'}")
                elif event.key == pygame.K_p:
                    # Toggle potential field visualization
                    show_potential_field = not show_potential_field
                    print(f"Gap potential field visualization: {'ON' if show_potential_field else 'OFF'}")
                
                elif event.key == pygame.K_o:
                    # Toggle gap+reachability overlay
                    if not reachability_computed:
                        print("Cannot show overlay: reachability not computed yet")
                    else:
                        # Toggle overlay
                        show_gap_reachability_overlay = not show_gap_reachability_overlay
                        print(f"Gap+Reachability overlay: {'ON' if show_gap_reachability_overlay else 'OFF'}")
                elif event.key == pygame.K_c:
                    # Toggle C++/Python computation for reachability
                    if CPP_REACHABILITY_AVAILABLE:
                        use_cpp = not use_cpp
                        print(f"Reachability computation mode: {'C++ (FAST)' if use_cpp else 'Python (SLOW)'}")
                    else:
                        print("C++ reachability module not available. Install with: cd reachability_cpp && pip install .")
                elif event.key == pygame.K_b:
                    # Toggle C++/Python for gap potential field
                    if CPP_GAP_POTENTIAL_AVAILABLE:
                        use_cpp_gap = not use_cpp_gap
                        # Recreate gap field with the new mode
                        if use_cpp_gap:
                            gap_field = gap_potential_cpp.GapPotentialField(evader_planner.max_reach)
                            gap_field.set_obstacles(obstacles)
                        else:
                            gap_field = GapPotentialField(
                                evader_reachability_radius=evader_planner.max_reach,
                                obstacles=obstacles
                            )
                        print(f"Gap potential computation mode: {'C++ (FAST)' if use_cpp_gap else 'Python (SLOW)'}")
                    else:
                        print("C++ gap potential module not available. Build with: cd gap_potential_cpp && ./build.sh")
                elif event.key == pygame.K_s:
                    # Manual save
                    save_simulation_state(autosave_filename, pursuer.state, evader.state, state_history)
                    print(f"Simulation state manually saved to {autosave_filename}")
                elif event.key == pygame.K_l:
                    # Save agent locations with timestamp
                    import json
                    import datetime
                    
                    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
                    filename = f"agent_locations_{timestamp}.json"
                    
                    locations = {
                        "timestamp": timestamp,
                        "pursuer": {
                            "x_pixels": pursuer.state[0],
                            "y_pixels": pursuer.state[1],
                            "x_meters": pixels_to_meters(pursuer.state[0]),
                            "y_meters": pixels_to_meters(pursuer.state[1]),
                            "heading_radians": pursuer.state[2],
                            "heading_degrees": math.degrees(pursuer.state[2])
                        },
                        "evader": {
                            "x_pixels": evader.state[0],
                            "y_pixels": evader.state[1],
                            "x_meters": pixels_to_meters(evader.state[0]),
                            "y_meters": pixels_to_meters(evader.state[1]),
                            "heading_radians": evader.state[2],
                            "heading_degrees": math.degrees(evader.state[2])
                        },
                        "distance_pixels": math.sqrt((pursuer.state[0] - evader.state[0])**2 + 
                                                     (pursuer.state[1] - evader.state[1])**2),
                        "distance_meters": pixels_to_meters(math.sqrt((pursuer.state[0] - evader.state[0])**2 + 
                                                                       (pursuer.state[1] - evader.state[1])**2))
                    }
                    
                    with open(filename, 'w') as f:
                        json.dump(locations, f, indent=2)
                    
                    print(f"Agent locations saved to {filename}")
                elif event.key == pygame.K_SPACE:
                    # Force recompute reachability
                    print(f"Force computing reachability using {'C++' if use_cpp else 'Python'}...")
                    import time
                    evader_x_m = pixels_to_meters(evader.state[0])
                    evader_y_m = pixels_to_meters(evader.state[1])
                    evader_theta = evader.state[2]
                    start_state = (evader_x_m, evader_y_m, evader_theta)
                    
                    t_start = time.time()
                    if use_cpp and cpp_computer is not None:
                        # Use C++ for computation, Python for grid
                        evader_grid_points = evader_planner.create_grid_in_circle(evader_x_m, evader_y_m)
                        evader_scores = cpp_computer.compute_reachability_scores(
                            evader_x_m, evader_y_m, evader_theta, evader_grid_points
                        )
                    else:
                        # Use Python for everything
                        evader_scores, evader_grid_points = evader_planner.compute_reachability(start_state)
                    t_end = time.time()
                    reachability_computed = True
                    last_compute_state = start_state
                    last_compute_time_ms = (t_end - t_start) * 1000
                    num_reachable = sum(1 for s in evader_scores.values() if s > 0.0001)
                    print(f"Computed in {last_compute_time_ms:.1f}ms using {'C++' if use_cpp else 'Python'}! {num_reachable} reachable points")
                    print(f"Total grid points: {len(evader_grid_points)}")
        
        # Get current key states for continuous movement
        keys = pygame.key.get_pressed()
        
        # Pursuer control (arrow keys)
        pursuer_linear_vel = 0
        pursuer_angular_vel = 0
        if keys[pygame.K_UP]:
            pursuer_linear_vel = PURSUER_LINEAR_VEL
        if keys[pygame.K_DOWN]:
            pursuer_linear_vel = -PURSUER_LINEAR_VEL
        if keys[pygame.K_LEFT]:
            pursuer_angular_vel = -PURSUER_ANGULAR_VEL
        if keys[pygame.K_RIGHT]:
            pursuer_angular_vel = PURSUER_ANGULAR_VEL
        
        # Evader control (WASD keys)
        evader_linear_vel = 0
        evader_angular_vel = 0
        if keys[pygame.K_w]:
            evader_linear_vel = EVADER_LINEAR_VEL
        if keys[pygame.K_s]:
            evader_linear_vel = -EVADER_LINEAR_VEL
        if keys[pygame.K_a]:
            evader_angular_vel = -EVADER_ANGULAR_VEL
        if keys[pygame.K_d]:
            evader_angular_vel = EVADER_ANGULAR_VEL
        
        # Check if evader is moving
        evader_moving = evader_linear_vel != 0 or evader_angular_vel != 0
        
        # Update pursuer
        pursuer.set_controls(pursuer_linear_vel, pursuer_angular_vel)
        pursuer.update(
            dt=0.1,
            walls=environment.get_all_walls(),
            doors=environment.get_doors()
        )
        
        # Update evader
        evader.set_controls(evader_linear_vel, evader_angular_vel)
        evader.update(
            dt=0.1,
            walls=environment.get_all_walls(),
            doors=environment.get_doors()
        )
        
        # Auto-recompute reachability logic - every frame
        evader_x_m = pixels_to_meters(evader.state[0])
        evader_y_m = pixels_to_meters(evader.state[1])
        evader_theta = evader.state[2]
        current_state = (evader_x_m, evader_y_m, evader_theta)
        
        state_changed = True
        if last_compute_state is not None:
            state_changed = (
                abs(current_state[0] - last_compute_state[0]) > 0.01 or  # Any movement triggers update
                abs(current_state[1] - last_compute_state[1]) > 0.01 or
                abs(current_state[2] - last_compute_state[2]) > 0.01
            )
        
        # Compute every frame when state changes (for FPS testing)
        if state_changed:
            import time
            t_start = time.time()
            if use_cpp and cpp_computer is not None:
                # Use C++ for computation, Python for grid
                evader_grid_points = evader_planner.create_grid_in_circle(evader_x_m, evader_y_m)
                evader_scores = cpp_computer.compute_reachability_scores(
                    evader_x_m, evader_y_m, evader_theta, evader_grid_points
                )
            else:
                # Use Python for everything
                evader_scores, evader_grid_points = evader_planner.compute_reachability(current_state)
            t_end = time.time()
            reachability_computed = True
            last_compute_state = current_state
            last_compute_time_ms = (t_end - t_start) * 1000
            num_reachable = sum(1 for s in evader_scores.values() if s > 0.0001)
        
        # Autosave logic
        frames_since_save += 1
        if frames_since_save >= autosave_interval:
            # Add current state to history (keep last 100 states)
            state_snapshot = {
                "pursuer": [float(pursuer.state[0]), float(pursuer.state[1]), float(pursuer.state[2])],
                "evader": [float(evader.state[0]), float(evader.state[1]), float(evader.state[2])]
            }
            state_history.append(state_snapshot)
            if len(state_history) > 100:
                state_history.pop(0)
            
            # Save to file
            save_simulation_state(autosave_filename, pursuer.state, evader.state, state_history)
            frames_since_save = 0
        
        # Clear screen
        screen.fill((0, 0, 0))
        
        # Draw environment (walls, doors, etc.)
        environment.draw(screen, font)
        
        # Draw reachability dots BEFORE agents (so agents appear on top)
        if show_reachability and reachability_computed and not show_gap_reachability_overlay:
            # Only draw regular reachability if overlay is OFF
            draw_reachability(screen, evader_scores, evader_grid_points, (evader.state[0], evader.state[1]))
        
        # Draw gap potential field visualization
        if show_gap_field:
            # Get positions in meters
            pursuer_pos_m = (pixels_to_meters(pursuer.state[0]), pixels_to_meters(pursuer.state[1]))
            evader_pos_m = (pixels_to_meters(evader.state[0]), pixels_to_meters(evader.state[1]))
            pursuer_heading = pursuer.state[2]  # Get pursuer's heading
            
            # Find visibility gaps (works for both C++ and Python versions)
            # C++ version uses num_rays parameter, Python version doesn't need it
            if use_cpp_gap:
                gap_result = gap_field.find_visibility_gaps(
                    pursuer_pos_m, evader_pos_m, pursuer_heading, num_rays=360
                )
            else:
                gap_result = gap_field.find_visibility_gaps(
                    pursuer_pos_m, evader_pos_m, pursuer_heading
                )
            
            circle_info = gap_result['circle']
            
            # Get pursuer pixels for drawing
            pursuer_pixels = (int(pursuer.state[0]), int(pursuer.state[1]))
            
            # Draw circumscribing circle (bright cyan, thicker line)
            center_pixels = (int(meters_to_pixels(circle_info['center'][0])), 
                           int(meters_to_pixels(circle_info['center'][1])))
            radius_pixels = int(meters_to_pixels(circle_info['radius']))
            pygame.draw.circle(screen, (0, 255, 255), center_pixels, radius_pixels, 3)
            
            # Draw angular sector being checked (semi-transparent)
            if 'angular_sector' in gap_result:
                sector_start, sector_end = gap_result['angular_sector']
                
                # Draw sector boundary rays (cyan, dimmer)
                start_x = center_pixels[0] + radius_pixels * math.cos(sector_start)
                start_y = center_pixels[1] + radius_pixels * math.sin(sector_start)
                end_x = center_pixels[0] + radius_pixels * math.cos(sector_end % (2 * math.pi))
                end_y = center_pixels[1] + radius_pixels * math.sin(sector_end % (2 * math.pi))
                
                pygame.draw.line(screen, (0, 150, 150), pursuer_pixels, 
                               (int(start_x), int(start_y)), 2)
                pygame.draw.line(screen, (0, 150, 150), pursuer_pixels, 
                               (int(end_x), int(end_y)), 2)
            
            # Draw visibility gaps (bright green arcs)
            
            if gap_result['gaps']:
                for gap in gap_result['gaps']:
                    # Draw gap as a filled arc segment
                    start_angle = gap['start_angle']
                    end_angle = gap['end_angle']
                    
                    # Draw rays at gap boundaries (bright green)
                    start_x = center_pixels[0] + radius_pixels * math.cos(start_angle)
                    start_y = center_pixels[1] + radius_pixels * math.sin(start_angle)
                    end_x = center_pixels[0] + radius_pixels * math.cos(end_angle)
                    end_y = center_pixels[1] + radius_pixels * math.sin(end_angle)
                    
                    pygame.draw.line(screen, (0, 255, 0), pursuer_pixels, 
                                   (int(start_x), int(start_y)), 2)
                    pygame.draw.line(screen, (0, 255, 0), pursuer_pixels, 
                                   (int(end_x), int(end_y)), 2)
                    
                    # Draw arc for the gap (bright green)
                    num_arc_points = max(3, int(abs(end_angle - start_angle) * 20))
                    arc_points = []
                    for i in range(num_arc_points + 1):
                        angle = start_angle + (end_angle - start_angle) * i / num_arc_points
                        x = center_pixels[0] + radius_pixels * math.cos(angle)
                        y = center_pixels[1] + radius_pixels * math.sin(angle)
                        arc_points.append((int(x), int(y)))
                    
                    if len(arc_points) >= 2:
                        pygame.draw.lines(screen, (0, 255, 0), False, arc_points, 3)
                    
                    # Draw obstacle boundary points that create this gap (bright magenta circles)
                    if gap.get('left_boundary_point'):
                        left_pt_pixels = (int(meters_to_pixels(gap['left_boundary_point'][0])),
                                        int(meters_to_pixels(gap['left_boundary_point'][1])))
                        pygame.draw.circle(screen, (255, 0, 255), left_pt_pixels, 6)
                        # Draw line from pursuer to this obstacle point
                        pygame.draw.line(screen, (255, 0, 255), pursuer_pixels, left_pt_pixels, 1)
                        
                        # Draw outward wedge (away from gap) - darker cyan
                        if gap.get('left_wedge_out_point'):
                            left_wedge_out_pixels = (int(meters_to_pixels(gap['left_wedge_out_point'][0])),
                                                    int(meters_to_pixels(gap['left_wedge_out_point'][1])))
                            pygame.draw.line(screen, (0, 200, 200), left_pt_pixels, left_wedge_out_pixels, 3)
                            pygame.draw.circle(screen, (0, 200, 200), left_wedge_out_pixels, 5)
                    
                    if gap.get('right_boundary_point'):
                        right_pt_pixels = (int(meters_to_pixels(gap['right_boundary_point'][0])),
                                         int(meters_to_pixels(gap['right_boundary_point'][1])))
                        pygame.draw.circle(screen, (255, 0, 255), right_pt_pixels, 6)
                        # Draw line from pursuer to this obstacle point
                        pygame.draw.line(screen, (255, 0, 255), pursuer_pixels, right_pt_pixels, 1)
                        
                        # Draw outward wedge (away from gap) - darker cyan
                        if gap.get('right_wedge_out_point'):
                            right_wedge_out_pixels = (int(meters_to_pixels(gap['right_wedge_out_point'][0])),
                                                     int(meters_to_pixels(gap['right_wedge_out_point'][1])))
                            pygame.draw.line(screen, (0, 200, 200), right_pt_pixels, right_wedge_out_pixels, 3)
                            pygame.draw.circle(screen, (0, 200, 200), right_wedge_out_pixels, 5)
                
                # Highlight the largest gap (bright yellow)
                if gap_result['largest_gap']:
                    largest = gap_result['largest_gap']
                    center_point_pixels = (int(meters_to_pixels(largest['center_point'][0])),
                                          int(meters_to_pixels(largest['center_point'][1])))
                    
                    # Draw line to center of largest gap (bright yellow, thicker)
                    pygame.draw.line(screen, (255, 255, 0), pursuer_pixels, 
                                   center_point_pixels, 4)
                    pygame.draw.circle(screen, (255, 255, 0), center_point_pixels, 8)
            
            # Draw clipped obstacles for debugging (semi-transparent red)
            # Note: C++ version doesn't return clipped_obstacles, only Python does
            if 'clipped_obstacles' in gap_result:
                for obstacle in gap_result['clipped_obstacles']:
                    if obstacle.geom_type == 'Polygon':
                        coords = list(obstacle.exterior.coords)
                        pixel_coords = [(int(meters_to_pixels(x)), int(meters_to_pixels(y))) 
                                       for x, y in coords]
                        if len(pixel_coords) >= 3:
                            pygame.draw.polygon(screen, (255, 0, 0), pixel_coords, 2)
            
            # Draw potential field visualization if active
            if show_potential_field and gap_result is not None and 'gap_potentials' in gap_result:
                # First, draw wedge highlights (filled semi-transparent sectors)
                # DRAW ALL WEDGES from all gaps
                circle_radius_m = circle_info['radius']
                circle_center_m = circle_info['center']
                radius_pixels = int(meters_to_pixels(circle_radius_m))
                
                wedge_idx = 0
                colors = [
                    (255, 200, 0, 80),   # Yellow
                    (255, 0, 200, 80),   # Magenta
                    (0, 255, 200, 80),   # Cyan
                    (200, 255, 0, 80),   # Yellow-green
                    (200, 0, 255, 80),   # Purple
                    (0, 200, 255, 80),   # Light blue
                ]
                
                # Draw all wedges from all gaps
                # Note: Get wedge info from gaps list (compatible with both C++ and Python)
                for gap in gap_result['gaps']:
                    # Draw left wedge if it exists (using left_wedge_out data from gap)
                    if gap.get('left_boundary_point') and gap.get('left_wedge_out_angle'):
                        pivot_point = gap['left_boundary_point']
                        center_angle = gap['start_angle']
                        wedge_angle = gap['left_wedge_out_angle']
                        
                        # Convert pivot to pixels
                        pivot_pixels = (int(meters_to_pixels(pivot_point[0])), 
                                       int(meters_to_pixels(pivot_point[1])))
                        
                        # Determine angular sector (smaller arc)
                        start_angle = center_angle
                        end_angle = wedge_angle
                        angular_diff = (end_angle - start_angle) % (2 * math.pi)
                        
                        if angular_diff > math.pi:
                            start_angle, end_angle = end_angle, start_angle
                            angular_diff = 2 * math.pi - angular_diff
                        
                        if end_angle < start_angle:
                            end_angle += 2 * math.pi
                        
                        # Draw filled wedge
                        wedge_surface = pygame.Surface((ENVIRONMENT_WIDTH, ENVIRONMENT_HEIGHT), pygame.SRCALPHA)
                        num_arc_points = max(10, int(abs(end_angle - start_angle) * 30))
                        wedge_points = [pivot_pixels]
                        
                        for j in range(num_arc_points + 1):
                            angle = start_angle + (end_angle - start_angle) * j / num_arc_points
                            x = pivot_pixels[0] + radius_pixels * 2 * math.cos(angle)
                            y = pivot_pixels[1] + radius_pixels * 2 * math.sin(angle)
                            wedge_points.append((int(x), int(y)))
                        
                        wedge_points.append(pivot_pixels)
                        color = colors[wedge_idx % len(colors)]
                        pygame.draw.polygon(wedge_surface, color, wedge_points)
                        screen.blit(wedge_surface, (0, 0))
                        
                        # DEBUG rays for first wedge only
                        if wedge_idx == 0:
                            gap_ray_end_x = pivot_pixels[0] + radius_pixels * 2 * math.cos(center_angle)
                            gap_ray_end_y = pivot_pixels[1] + radius_pixels * 2 * math.sin(center_angle)
                            pygame.draw.line(screen, (0, 255, 0), pivot_pixels, 
                                           (int(gap_ray_end_x), int(gap_ray_end_y)), 2)
                            
                            wedge_ray_end_x = pivot_pixels[0] + radius_pixels * 2 * math.cos(wedge_angle)
                            wedge_ray_end_y = pivot_pixels[1] + radius_pixels * 2 * math.sin(wedge_angle)
                            pygame.draw.line(screen, (255, 0, 255), pivot_pixels, 
                                           (int(wedge_ray_end_x), int(wedge_ray_end_y)), 2)
                        
                        wedge_idx += 1
                    
                    # Draw right wedge if it exists (using right_wedge_out data from gap)
                    if gap.get('right_boundary_point') and gap.get('right_wedge_out_angle'):
                        pivot_point = gap['right_boundary_point']
                        center_angle = gap['end_angle']
                        wedge_angle = gap['right_wedge_out_angle']
                        
                        # Convert pivot to pixels
                        pivot_pixels = (int(meters_to_pixels(pivot_point[0])), 
                                       int(meters_to_pixels(pivot_point[1])))
                        
                        # Determine angular sector (smaller arc)
                        start_angle = wedge_angle
                        end_angle = center_angle
                        angular_diff = (end_angle - start_angle) % (2 * math.pi)
                        
                        if angular_diff > math.pi:
                            start_angle, end_angle = end_angle, start_angle
                            angular_diff = 2 * math.pi - angular_diff
                        
                        if end_angle < start_angle:
                            end_angle += 2 * math.pi
                        
                        # Draw filled wedge
                        wedge_surface = pygame.Surface((ENVIRONMENT_WIDTH, ENVIRONMENT_HEIGHT), pygame.SRCALPHA)
                        num_arc_points = max(10, int(abs(end_angle - start_angle) * 30))
                        wedge_points = [pivot_pixels]
                        
                        for j in range(num_arc_points + 1):
                            angle = start_angle + (end_angle - start_angle) * j / num_arc_points
                            x = pivot_pixels[0] + radius_pixels * 2 * math.cos(angle)
                            y = pivot_pixels[1] + radius_pixels * 2 * math.sin(angle)
                            wedge_points.append((int(x), int(y)))
                        
                        wedge_points.append(pivot_pixels)
                        color = colors[wedge_idx % len(colors)]
                        pygame.draw.polygon(wedge_surface, color, wedge_points)
                        screen.blit(wedge_surface, (0, 0))
                        
                        wedge_idx += 1
                
                # Discretize points throughout the circle area
                # Create a grid of points to sample
                grid_resolution_m = 0.1  # 10cm resolution
                
                # Calculate bounding box
                min_x = circle_center_m[0] - circle_radius_m
                max_x = circle_center_m[0] + circle_radius_m
                min_y = circle_center_m[1] - circle_radius_m
                max_y = circle_center_m[1] + circle_radius_m
                
                # Sample grid points throughout the circle
                y_m = min_y
                while y_m <= max_y:
                    x_m = min_x
                    while x_m <= max_x:
                        # Check if point is inside the circle
                        dx = x_m - circle_center_m[0]
                        dy = y_m - circle_center_m[1]
                        dist_from_center = math.sqrt(dx**2 + dy**2)
                        
                        if dist_from_center <= circle_radius_m:
                            # Evaluate potential at this point using gap_result
                            result = gap_field.evaluate_point_in_gaps((x_m, y_m), gap_result)
                            value = result['max_value']
                            
                            if value > 0:
                                # Color based on potential value
                                # 0.85 (center) -> blue-ish
                                # 1.0 (boundary) -> red-ish
                                normalized = (value - 0.85) / (1.0 - 0.85) if value > 0.85 else 0
                                normalized = max(0, min(1, normalized))
                                
                                # Color gradient: blue (0.85) -> cyan -> green -> yellow -> red (1.0)
                                if normalized < 0.25:
                                    # Blue to cyan
                                    t = normalized / 0.25
                                    color = (0, int(100 + 155 * t), int(200 + 55 * t))
                                elif normalized < 0.5:
                                    # Cyan to green
                                    t = (normalized - 0.25) / 0.25
                                    color = (0, int(255 - 55 * t), int(255 - 155 * t))
                                elif normalized < 0.75:
                                    # Green to yellow
                                    t = (normalized - 0.5) / 0.25
                                    color = (int(255 * t), int(200 + 55 * t), 0)
                                else:
                                    # Yellow to red
                                    t = (normalized - 0.75) / 0.25
                                    color = (255, int(255 - 155 * t), 0)
                                
                                # Draw the point
                                x_pixels = int(meters_to_pixels(x_m))
                                y_pixels = int(meters_to_pixels(y_m))
                                pygame.draw.circle(screen, color, (x_pixels, y_pixels), 3)
                        
                        x_m += grid_resolution_m
                    y_m += grid_resolution_m
                
                # Draw text showing potential function info
                info_y = 400
                for gap in gap_result['gaps']:
                    gap_idx = gap_result['gaps'].index(gap)
                    # Count wedges for this gap
                    wedge_count = 0
                    if gap.get('left_wedge_out_angle'):
                        wedge_count += 1
                    if gap.get('right_wedge_out_angle'):
                        wedge_count += 1
                    text = f"Gap {gap_idx}: {wedge_count} wedge(s)"
                    text_surface = font.render(text, True, (255, 255, 0))
                    screen.blit(text_surface, (ENVIRONMENT_WIDTH - 280, info_y))
                    info_y += 20
            
            # Compute and draw tangent points (for comparison)
            tangents = gap_field.compute_tangent_points(pursuer_pos_m, evader_pos_m)
            
            if not tangents['inside_circle']:
                # Draw tangent lines from pursuer to tangent points (dimmer yellow)
                if tangents['left_tangent']:
                    left_tangent_pixels = (int(meters_to_pixels(tangents['left_tangent'][0])),
                                          int(meters_to_pixels(tangents['left_tangent'][1])))
                    pygame.draw.line(screen, (128, 128, 0), pursuer_pixels, left_tangent_pixels, 1)
                    pygame.draw.circle(screen, (128, 128, 0), left_tangent_pixels, 4)
                
                if tangents['right_tangent']:
                    right_tangent_pixels = (int(meters_to_pixels(tangents['right_tangent'][0])),
                                           int(meters_to_pixels(tangents['right_tangent'][1])))
                    pygame.draw.line(screen, (128, 128, 0), pursuer_pixels, right_tangent_pixels, 1)
                    pygame.draw.circle(screen, (128, 128, 0), right_tangent_pixels, 4)
            else:
                # Draw escape direction if pursuer is inside circle
                # Note: get_gap_direction only available in Python version
                if hasattr(gap_field, 'get_gap_direction'):
                    gap_dir = gap_field.get_gap_direction(pursuer_pos_m, evader_pos_m)
                    if gap_dir['target_point']:
                        target_pixels = (int(meters_to_pixels(gap_dir['target_point'][0])),
                                       int(meters_to_pixels(gap_dir['target_point'][1])))
                        pursuer_pixels = (int(pursuer.state[0]), int(pursuer.state[1]))
                        pygame.draw.line(screen, (255, 128, 0), pursuer_pixels, target_pixels, 4)
                        pygame.draw.circle(screen, (255, 128, 0), target_pixels, 8)
        
        # Draw pursuer
        pursuer_x = int(pursuer.state[0])
        pursuer_y = int(pursuer.state[1])
        pursuer_theta = pursuer.state[2]
        
        # Draw pursuer as a circle
        pygame.draw.circle(screen, PURSUER_COLOR, (pursuer_x, pursuer_y), PURSUER_RADIUS)
        
        # Draw direction indicator (a line showing which way the pursuer is facing)
        direction_length = PURSUER_RADIUS + 10
        end_x = pursuer_x + direction_length * math.cos(pursuer_theta)
        end_y = pursuer_y + direction_length * math.sin(pursuer_theta)
        pygame.draw.line(screen, (255, 255, 255), (pursuer_x, pursuer_y), (int(end_x), int(end_y)), 3)
        
        # Draw evader
        evader_x = int(evader.state[0])
        evader_y = int(evader.state[1])
        evader_theta = evader.state[2]
        
        # Draw evader as a circle
        pygame.draw.circle(screen, EVADER_COLOR, (evader_x, evader_y), EVADER_RADIUS)
        
        # Draw direction indicator (a line showing which way the evader is facing)
        end_x = evader_x + direction_length * math.cos(evader_theta)
        end_y = evader_y + direction_length * math.sin(evader_theta)
        pygame.draw.line(screen, (255, 255, 255), (evader_x, evader_y), (int(end_x), int(end_y)), 3)
        
        # Draw max reachability circle around evader
        if show_reachability and reachability_computed:
            max_reach_pixels = int(meters_to_pixels(evader_planner.max_reach))
            pygame.draw.circle(screen, (0, 150, 255), (evader_x, evader_y), max_reach_pixels, 2)
        
        # Draw gap+reachability overlay LAST (on top of everything except info)
        # This allows 'O' to work independently of 'P' visualization
        if show_gap_reachability_overlay and reachability_computed and gap_result is not None and 'gap_potentials' in gap_result:
            # Get reachable points
            reachable = [(pt, score) for pt, score in evader_scores.items() if score > 0.0001]
            
            if reachable:
                # Normalize reachability scores to [0, 1]
                max_reach_score = max(score for _, score in reachable)
                min_reach_score = min(score for _, score in reachable)
                score_range = max_reach_score - min_reach_score if max_reach_score > min_reach_score else 1.0
                
                # Evaluate each reachable point through gap potentials
                for pt, reach_score in reachable:
                    x_meters, y_meters = pt
                    
                    # Normalize reachability score
                    normalized_reach = (reach_score - min_reach_score) / score_range
                    
                    # Evaluate gap potentials for each gap independently
                    gap_values = []
                    for gap_potential in gap_result['gap_potentials']:
                        gap_val = gap_potential['evaluate'](x_meters, y_meters)
                        gap_values.append(gap_val)
                    
                    # Get max gap potential across all gaps
                    max_gap_value = max(gap_values) if gap_values else 0.0
                    
                    # Color based on gap potential value
                    if max_gap_value > 0:
                        # Normalize gap value from [0.85, 1.0] to [0, 1]
                        normalized_gap = (max_gap_value - 0.85) / (1.0 - 0.85) if max_gap_value > 0.85 else 0
                        normalized_gap = max(0, min(1, normalized_gap))
                        
                        # Color gradient based on gap potential
                        # Blue (low gap value) -> Green -> Yellow -> Red (high gap value)
                        if normalized_gap < 0.33:
                            # Blue to green
                            t = normalized_gap / 0.33
                            color = (0, int(100 + 155 * t), int(255 - 155 * t))
                        elif normalized_gap < 0.67:
                            # Green to yellow
                            t = (normalized_gap - 0.33) / 0.34
                            color = (int(255 * t), 255, 0)
                        else:
                            # Yellow to red
                            t = (normalized_gap - 0.67) / 0.33
                            color = (255, int(255 - 255 * t), 0)
                        
                        # Modulate brightness by reachability score
                        brightness = 0.5 + 0.5 * normalized_reach
                        color = (int(color[0] * brightness), int(color[1] * brightness), int(color[2] * brightness))
                        
                        # Draw larger point for overlay
                        x_pixels = int(meters_to_pixels(x_meters))
                        y_pixels = int(meters_to_pixels(y_meters))
                        pygame.draw.circle(screen, color, (x_pixels, y_pixels), 4)
        
        # Draw info overlay if enabled
        if show_info:
            # Calculate distance between pursuer and evader
            distance = math.sqrt((pursuer.state[0] - evader.state[0])**2 + 
                               (pursuer.state[1] - evader.state[1])**2)
            
            num_reachable = sum(1 for s in evader_scores.values() if s > 0.0001) if evader_scores else 0
            
            # Get gap info for display
            gap_info_text = []
            if show_gap_field:
                pursuer_pos_m = (pixels_to_meters(pursuer.state[0]), pixels_to_meters(pursuer.state[1]))
                evader_pos_m = (pixels_to_meters(evader.state[0]), pixels_to_meters(evader.state[1]))
                pursuer_heading = pursuer.state[2]
                
                # Call find_visibility_gaps appropriately for C++ vs Python
                if use_cpp_gap:
                    gap_result = gap_field.find_visibility_gaps(
                        pursuer_pos_m, evader_pos_m, pursuer_heading, num_rays=360
                    )
                else:
                    gap_result = gap_field.find_visibility_gaps(
                        pursuer_pos_m, evader_pos_m, pursuer_heading
                    )
                
                gap_info_text.append(f"Visibility Gaps: {gap_result['num_gaps']}")
                if 'clipped_obstacles' in gap_result:
                    gap_info_text.append(f"Clipped Obstacles: {len(gap_result['clipped_obstacles'])}")
                
                if 'angular_sector' in gap_result:
                    sector_start, sector_end = gap_result['angular_sector']
                    sector_width_deg = math.degrees((sector_end - sector_start) % (2 * math.pi))
                    gap_info_text.append(f"Sector Width: {sector_width_deg:.1f}°")
                
                if gap_result['largest_gap']:
                    angular_width_deg = math.degrees(gap_result['largest_gap']['angular_width'])
                    gap_info_text.append(f"Largest Gap: {angular_width_deg:.1f}°")
            
            info_lines = [
                "Pursuer-Evader Simulation w/ Reachability",
                "",
                f"Pursuer (Red): ({pursuer.state[0]:.1f}, {pursuer.state[1]:.1f})",
                f"Pursuer Heading: {math.degrees(pursuer.state[2]):.1f}°",
                "",
                f"Evader (Green): ({evader.state[0]:.1f}, {evader.state[1]:.1f})",
                f"Evader Heading: {math.degrees(evader.state[2]):.1f}°",
                "",
                f"Distance: {distance:.1f} px ({pixels_to_meters(distance):.2f} m)",
                f"FPS: {int(clock.get_fps())}",
                "",
                f"Reachable Points: {num_reachable}" if reachability_computed else "Computing...",
                f"Computation Time: {last_compute_time_ms:.1f}ms" if reachability_computed else "N/A",
                f"Reachability Mode: {'C++ (FAST)' if use_cpp else 'Python'}",
                f"Gap Potential Mode: {'C++ (FAST)' if use_cpp_gap else 'Python'}",
                f"Reachability: {'ON' if show_reachability else 'OFF'}",
                f"Gap Field: {'ON' if show_gap_field else 'OFF'}",
            ]
            
            # Add gap info
            if gap_info_text:
                info_lines.append("")
                info_lines.extend(gap_info_text)
            
            info_lines.extend([
                "",
                f"Potential Field: {'ON' if show_potential_field else 'OFF'}",
                f"Gap+Reach Overlay: {'ON' if show_gap_reachability_overlay else 'OFF'}",
                "",
                "Controls:",
                "  Arrow Keys: Pursuer (Up/Down = move, Left/Right = rotate)",
                "  WASD: Evader (W/S = move, A/D = rotate)",
                "  SPACE: Force recompute reachability",
                "  R: Toggle reachability display",
                "  G: Toggle gap field display",
                "  P: Toggle potential field visualization",
                "  O: Toggle gap+reachability overlay",
                "  C: Toggle reachability C++/Python mode",
                "  B: Toggle gap potential C++/Python mode",
                "  S: Manually save state",
                "  L: Save to timestamped file",
                "  I: Toggle this info",
                "  ESC: Quit",
            ])
            
            # Draw semi-transparent background for info
            info_height = len(info_lines) * 20 + 10
            info_surface = pygame.Surface((300, info_height), pygame.SRCALPHA)
            info_surface.fill((0, 0, 0, 180))
            screen.blit(info_surface, (10, 10))
            
            # Draw info text
            y_offset = 15
            for line in info_lines:
                text_surface = font.render(line, True, (255, 255, 255))
                screen.blit(text_surface, (15, y_offset))
                y_offset += 20
        
        # Update display
        pygame.display.flip()
        
        # Control frame rate (60 FPS)
        clock.tick(60)
    
    # Clean up
    pygame.quit()
    print("\nSimulation ended. Goodbye!")


if __name__ == "__main__":
    main()
