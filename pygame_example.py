"""
Pygame Interactive Reachability Demo
Use arrow keys to move the agent and see the reachability set update in real-time
"""

import pygame
import numpy as np
from shapely.geometry import Polygon
from reachability_planner import GridBasedReachability

# Colors
WHITE = (255, 255, 255)
BLACK = (0, 0, 0)
RED = (255, 0, 0)
GREEN = (0, 255, 0)
BLUE = (0, 100, 255)
YELLOW = (255, 255, 0)
GRAY = (150, 150, 150)
LIGHT_BLUE = (173, 216, 230)

# Screen settings
SCREEN_WIDTH = 1200
SCREEN_HEIGHT = 800
SCALE = 50  # pixels per meter
OFFSET_X = 100
OFFSET_Y = 100


def world_to_screen(x, y):
    """Convert world coordinates to screen coordinates"""
    screen_x = int(x * SCALE + OFFSET_X)
    screen_y = int(SCREEN_HEIGHT - (y * SCALE + OFFSET_Y))
    return screen_x, screen_y


def screen_to_world(screen_x, screen_y):
    """Convert screen coordinates to world coordinates"""
    x = (screen_x - OFFSET_X) / SCALE
    y = (SCREEN_HEIGHT - screen_y - OFFSET_Y) / SCALE
    return x, y


def create_environment():
    """Create obstacles"""
    obstacles = [
        Polygon([(3, 2), (6, 2), (6, 6), (3, 6)]),
        Polygon([(8, 4), (10, 5), (9, 7)]),
        Polygon([(1, 8), (3, 8), (3, 9), (2, 9), (2, 10), (1, 10)]),
        Polygon([(7, 0.5), (8, 0.5), (8, 1.5), (7, 1.5)]),
    ]
    return obstacles


def draw_obstacles(screen, obstacles):
    """Draw obstacles on screen"""
    for obstacle in obstacles:
        points = [world_to_screen(x, y) for x, y in obstacle.exterior.coords]
        pygame.draw.polygon(screen, GRAY, points)
        pygame.draw.polygon(screen, BLACK, points, 2)


def draw_agent(screen, x, y, theta, color=GREEN):
    """Draw the agent"""
    screen_x, screen_y = world_to_screen(x, y)
    
    # Draw body
    pygame.draw.circle(screen, color, (screen_x, screen_y), 15, 0)
    pygame.draw.circle(screen, BLACK, (screen_x, screen_y), 15, 2)
    
    # Draw heading indicator
    end_x = screen_x + int(25 * np.cos(theta))
    end_y = screen_y - int(25 * np.sin(theta))
    pygame.draw.line(screen, BLACK, (screen_x, screen_y), (end_x, end_y), 3)


def draw_reachability(screen, scores, threshold=0.0001):
    """Draw reachability set"""
    if not scores:
        return
    
    # Get reachable points
    reachable = [(pt, score) for pt, score in scores.items() if score > threshold]
    
    if not reachable:
        return
    
    # Normalize scores for coloring
    max_score = max(score for _, score in reachable)
    
    for pt, score in reachable:
        x, y = pt
        screen_x, screen_y = world_to_screen(x, y)
        
        # Color based on score (hot colormap)
        normalized = score / max_score if max_score > 0 else 0
        
        # Ensure values are clamped to [0, 255]
        r = int(min(255, max(0, 255 * normalized * 2)))
        g = int(min(255, max(0, 255 * (1 - normalized) * 2)))
        b = 0
        color = (r, g, b)
        
        pygame.draw.circle(screen, color, (screen_x, screen_y), 3)


def draw_info(screen, font, agent_state, reachability_computed, num_reachable):
    """Draw information text"""
    x, y, theta = agent_state
    
def draw_info(screen, font, agent_state, agent_v, agent_omega, reachability_computed, num_reachable):
    """Draw information text"""
    x, y, theta = agent_state
    
    texts = [
        f"Position: ({x:.2f}, {y:.2f}) m",
        f"Heading: {np.degrees(theta):.1f}°",
        f"Velocity: {agent_v:.2f} m/s",
        f"Turn Rate: {np.degrees(agent_omega):.1f}°/s",
        f"",
        "Controls:",
        "  UP/DOWN: Accelerate/Brake",
        "  LEFT/RIGHT: Turn",
        "  SPACE: Force Recompute",
        f"",
        f"Reachable Points: {num_reachable}" if reachability_computed else "Auto-computing...",
        "(Auto-computes when you stop)",
    ]
    
    y_offset = 10
    for text in texts:
        text_surface = font.render(text, True, BLACK)
        screen.blit(text_surface, (10, y_offset))
        y_offset += 25


def main():
    pygame.init()
    screen = pygame.display.set_mode((SCREEN_WIDTH, SCREEN_HEIGHT))
    pygame.display.set_caption("Forward Reachability - Interactive Demo")
    clock = pygame.time.Clock()
    font = pygame.font.Font(None, 24)
    
    # Create environment
    obstacles = create_environment()
    
    # Robot parameters
    v_max = 2.0
    omega_max = 2.0
    time_horizon = 3.0
    
    # Create planner
    planner = GridBasedReachability(
        v_max=v_max,
        omega_max=omega_max,
        time_horizon=time_horizon,
        obstacles=obstacles,
        target_grid_points=2000,
        verbose=False  # Disable prints for real-time use
    )
    
    # Agent state
    agent_x = 0.5
    agent_y = 0.5
    agent_theta = np.pi / 4
    
    # Robot velocity state
    agent_v = 0.0  # Linear velocity
    agent_omega = 0.0  # Angular velocity
    
    # Reachability data
    scores = {}
    reachability_computed = False
    
    # Control parameters
    v_accel = 0.5  # Linear acceleration (m/s^2)
    omega_accel = 2.0  # Angular acceleration (rad/s^2)
    dt = 1.0 / 30.0  # Time step (30 FPS)
    
    # Auto-recompute parameters
    last_compute_state = (agent_x, agent_y, agent_theta)
    frames_since_move = 0
    compute_delay_frames = 5  # Wait 5 frames after movement stops before recomputing
    
    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    # Manual compute reachability
                    print("Computing reachability...")
                    import time
                    t_start = time.time()
                    start_state = (agent_x, agent_y, agent_theta)
                    scores, _ = planner.compute_reachability(start_state)
                    t_end = time.time()
                    reachability_computed = True
                    last_compute_state = start_state
                    compute_time_ms = (t_end - t_start) * 1000
                    print(f"Computed in {compute_time_ms:.1f}ms! {sum(1 for s in scores.values() if s > 0.0001)} reachable points")
        
        # Handle continuous key presses - Control velocity
        keys = pygame.key.get_pressed()
        
        # Control linear velocity
        if keys[pygame.K_UP]:
            agent_v += v_accel * dt
            agent_v = min(agent_v, v_max)  # Clamp to max velocity
        elif keys[pygame.K_DOWN]:
            agent_v -= v_accel * dt
            agent_v = max(agent_v, -v_max)  # Allow reverse
        else:
            # Apply friction/deceleration when no input
            if abs(agent_v) > 0.01:
                agent_v *= 0.95  # Exponential decay
            else:
                agent_v = 0.0
        
        # Control angular velocity
        if keys[pygame.K_LEFT]:
            agent_omega += omega_accel * dt
            agent_omega = min(agent_omega, omega_max)
        elif keys[pygame.K_RIGHT]:
            agent_omega -= omega_accel * dt
            agent_omega = max(agent_omega, -omega_max)
        else:
            # Apply friction when no input
            if abs(agent_omega) > 0.01:
                agent_omega *= 0.9  # Exponential decay
            else:
                agent_omega = 0.0
        
        # Update position using differential drive kinematics
        moved = abs(agent_v) > 0.01 or abs(agent_omega) > 0.01
        
        if moved:
            # Update orientation
            agent_theta += agent_omega * dt
            
            # Update position
            agent_x += agent_v * np.cos(agent_theta) * dt
            agent_y += agent_v * np.sin(agent_theta) * dt
        
        # Normalize angle
        agent_theta = planner.normalize_angle(agent_theta)
        
        # Auto-recompute logic
        if moved:
            frames_since_move = 0  # Reset counter when moving
        else:
            frames_since_move += 1
        
        # Check if agent has moved significantly from last compute
        current_state = (agent_x, agent_y, agent_theta)
        state_changed = (
            abs(current_state[0] - last_compute_state[0]) > 0.3 or  # 30cm position change
            abs(current_state[1] - last_compute_state[1]) > 0.3 or
            abs(current_state[2] - last_compute_state[2]) > 0.2     # ~11 degree heading change
        )
        
        # Auto-recompute after agent stops moving for a bit
        if not moved and frames_since_move == compute_delay_frames and state_changed:
            print("Auto-computing reachability...")
            import time
            t_start = time.time()
            scores, _ = planner.compute_reachability(current_state)
            t_end = time.time()
            reachability_computed = True
            last_compute_state = current_state
            compute_time_ms = (t_end - t_start) * 1000
            print(f"Computed in {compute_time_ms:.1f}ms! {sum(1 for s in scores.values() if s > 0.0001)} reachable points")
        
        # Draw everything
        screen.fill(WHITE)
        
        # Draw reachability set (if computed)
        if reachability_computed:
            draw_reachability(screen, scores)
        
        # Draw obstacles
        draw_obstacles(screen, obstacles)
        
        # Draw agent
        draw_agent(screen, agent_x, agent_y, agent_theta)
        
        # Draw max reach circle
        screen_x, screen_y = world_to_screen(agent_x, agent_y)
        pygame.draw.circle(screen, BLUE, (screen_x, screen_y), 
                          int(planner.max_reach * SCALE), 2)
        
        # Draw info
        num_reachable = sum(1 for s in scores.values() if s > 0.0001) if scores else 0
        draw_info(screen, font, (agent_x, agent_y, agent_theta), 
                 agent_v, agent_omega, reachability_computed, num_reachable)
        
        pygame.display.flip()
        clock.tick(30)  # 30 FPS
    
    pygame.quit()


if __name__ == "__main__":
    main()
