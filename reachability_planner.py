"""
Grid-Based Forward Reachability Planner
Reusable library for computing forward reachability sets for differential drive robots
"""

import numpy as np
import heapq
from shapely.geometry import Point


class GridBasedReachability:
    """Grid-based forward reachability with scoring"""
    
    def __init__(self, v_max, omega_max, time_horizon, obstacles, 
                 grid_resolution=0.15, target_grid_points=None, verbose=True):
        """
        Initialize the reachability planner.
        
        Parameters:
        -----------
        v_max : float
            Maximum linear velocity (m/s)
        omega_max : float
            Maximum angular velocity (rad/s)
        time_horizon : float
            Planning time horizon (s)
        obstacles : list of shapely.geometry.Polygon
            List of obstacle polygons
        grid_resolution : float, optional
            Grid cell size in meters (default: 0.15)
        target_grid_points : int, optional
            Target number of grid points (overrides grid_resolution if provided)
        verbose : bool, optional
            Print debug information (default: True)
        """
        self.v_max = v_max
        self.omega_max = omega_max
        self.T = time_horizon
        self.obstacles = obstacles
        self.max_reach = v_max * time_horizon
        self.verbose = verbose
        
        # Auto-adjust grid resolution if target points specified
        if target_grid_points is not None:
            area = np.pi * self.max_reach**2
            estimated_res = np.sqrt(area / target_grid_points)
            self.grid_res = max(0.05, min(0.5, estimated_res))
            if self.verbose:
                print(f"Auto-adjusting resolution to {self.grid_res:.3f}m for ~{target_grid_points} points")
        else:
            self.grid_res = grid_resolution
        
        # Precompute sin/cos lookup tables for faster computation
        self.theta_bins = 360  # 1 degree resolution
        self.sin_table = np.sin(np.linspace(0, 2*np.pi, self.theta_bins))
        self.cos_table = np.cos(np.linspace(0, 2*np.pi, self.theta_bins))
        
        # Cache for grid points and obstacle checks (static data)
        self._grid_cache = {}  # Maps center position to grid points
        self._obstacle_cost_cache = {}  # Cache obstacle costs
        self._filtered_obstacles_cache = {}  # Cache filtered obstacles per center
        
        # Spatial hashing for fast grid lookup
        self._spatial_hash = {}  # Maps hash key to list of grid points
        self._spatial_hash_cell_size = None  # Will be set based on grid resolution
        self._current_grid_points = None  # Store current grid points set
        
        # Precompute Signed Distance Field (SDF) if obstacles don't change
        self.use_sdf = False  # Will enable when we have a fixed center
        self.sdf_grid = None
        self.sdf_origin = None
        self.sdf_resolution = 0.1  # 10cm resolution for SDF
        self.sdf_size = None
        
        # Precompute motion primitives (these don't change)
        self.dt = 0.25
        self.motion_primitives = [
            (self.v_max, 0),
            (self.v_max, self.omega_max),
            (self.v_max, -self.omega_max),
            (self.v_max, self.omega_max * 0.5),
            (self.v_max, -self.omega_max * 0.5),
            (self.v_max * 0.7, self.omega_max * 0.7),
            (self.v_max * 0.7, -self.omega_max * 0.7),
            (self.v_max * 0.5, self.omega_max),
            (self.v_max * 0.5, -self.omega_max),
            (self.v_max * 0.5, 0),
        ]
        
        if self.verbose:
            print(f"Grid parameters:")
            print(f"  Resolution: {self.grid_res}m")
            print(f"  Max reach: {self.max_reach}m")
            print(f"  Expected points: ~{int(np.pi * self.max_reach**2 / self.grid_res**2)}")
            print(f"  Precomputed sin/cos table with {self.theta_bins} bins")
            print(f"  Precomputed {len(self.motion_primitives)} motion primitives")
    
    def fast_sin(self, angle):
        """Fast sin lookup using precomputed table"""
        # Normalize angle to [0, 2*pi]
        angle = angle % (2 * np.pi)
        index = int(angle / (2 * np.pi) * self.theta_bins) % self.theta_bins
        return self.sin_table[index]
    
    def fast_cos(self, angle):
        """Fast cos lookup using precomputed table"""
        # Normalize angle to [0, 2*pi]
        angle = angle % (2 * np.pi)
        index = int(angle / (2 * np.pi) * self.theta_bins) % self.theta_bins
        return self.cos_table[index]
    
    def filter_obstacles_by_radius(self, center_x, center_y, radius_margin=1.0):
        """
        Filter obstacles to only those within reachability radius + margin.
        This significantly reduces collision checks.
        
        Parameters:
        -----------
        center_x : float
            X coordinate of center
        center_y : float
            Y coordinate of center
        radius_margin : float
            Extra margin beyond max_reach (default: 1.0m)
            
        Returns:
        --------
        list
            Filtered list of obstacles
        """
        from shapely.geometry import Point as ShapelyPoint
        
        # Create cache key
        cache_res = self.grid_res * 2
        cache_key = (round(center_x / cache_res) * cache_res, 
                     round(center_y / cache_res) * cache_res)
        
        # Check cache
        if cache_key in self._filtered_obstacles_cache:
            return self._filtered_obstacles_cache[cache_key]
        
        # Filter obstacles
        center_point = ShapelyPoint(center_x, center_y)
        search_radius = self.max_reach + radius_margin
        
        filtered = []
        for obstacle in self.obstacles:
            # Check if obstacle is within search radius
            dist = obstacle.distance(center_point)
            if dist < search_radius:
                filtered.append(obstacle)
        
        # Cache the result
        if len(self._filtered_obstacles_cache) < 100:
            self._filtered_obstacles_cache[cache_key] = filtered
        
        if self.verbose and len(filtered) < len(self.obstacles):
            print(f"Filtered obstacles: {len(filtered)}/{len(self.obstacles)} within radius")
        
        return filtered
    
    def build_sdf(self, center_x, center_y):
        """
        Build a Signed Distance Field (SDF) for fast distance queries.
        SDF is a grid where each cell contains the distance to nearest obstacle.
        
        Parameters:
        -----------
        center_x : float
            X coordinate of center
        center_y : float
            Y coordinate of center
        """
        from shapely.geometry import Point as ShapelyPoint
        
        # Define SDF grid extent (cover reachability area + margin)
        margin = 1.0
        extent = self.max_reach + margin
        
        self.sdf_origin = (center_x - extent, center_y - extent)
        grid_size = int(2 * extent / self.sdf_resolution) + 1
        self.sdf_size = grid_size
        
        # Get filtered obstacles for this region
        filtered_obstacles = self.filter_obstacles_by_radius(center_x, center_y)
        
        if len(filtered_obstacles) == 0:
            # No obstacles nearby - create empty SDF
            self.sdf_grid = np.ones((grid_size, grid_size)) * extent
            self.use_sdf = True
            if self.verbose:
                print(f"Built SDF: {grid_size}x{grid_size} grid (no obstacles nearby)")
            return
        
        # Initialize SDF grid
        self.sdf_grid = np.zeros((grid_size, grid_size))
        
        # Compute distance for each grid cell
        for i in range(grid_size):
            for j in range(grid_size):
                x = self.sdf_origin[0] + i * self.sdf_resolution
                y = self.sdf_origin[1] + j * self.sdf_resolution
                point = ShapelyPoint(x, y)
                
                # Find minimum distance to any obstacle
                min_dist = float('inf')
                for obstacle in filtered_obstacles:
                    dist = obstacle.distance(point)
                    if dist < min_dist:
                        min_dist = dist
                
                self.sdf_grid[i, j] = min_dist
        
        self.use_sdf = True
        if self.verbose:
            print(f"Built SDF: {grid_size}x{grid_size} grid for {len(filtered_obstacles)} obstacles")
    
    def query_sdf(self, x, y):
        """
        Query the SDF for distance to nearest obstacle.
        
        Parameters:
        -----------
        x : float
            X coordinate
        y : float
            Y coordinate
            
        Returns:
        --------
        float
            Distance to nearest obstacle (uses bilinear interpolation)
        """
        if not self.use_sdf or self.sdf_grid is None:
            return None
        
        # Convert to grid coordinates
        grid_x = (x - self.sdf_origin[0]) / self.sdf_resolution
        grid_y = (y - self.sdf_origin[1]) / self.sdf_resolution
        
        # Check bounds
        if grid_x < 0 or grid_x >= self.sdf_size - 1 or \
           grid_y < 0 or grid_y >= self.sdf_size - 1:
            return None
        
        # Bilinear interpolation
        x0 = int(grid_x)
        y0 = int(grid_y)
        x1 = x0 + 1
        y1 = y0 + 1
        
        fx = grid_x - x0
        fy = grid_y - y0
        
        # Interpolate
        d00 = self.sdf_grid[x0, y0]
        d10 = self.sdf_grid[x1, y0]
        d01 = self.sdf_grid[x0, y1]
        d11 = self.sdf_grid[x1, y1]
        
        d0 = d00 * (1 - fx) + d10 * fx
        d1 = d01 * (1 - fx) + d11 * fx
        dist = d0 * (1 - fy) + d1 * fy
        
        return dist
    
    def create_grid_in_circle(self, center_x, center_y):
        """
        Create grid points within reachability circle.
        Uses cache to avoid recomputing for nearby centers.
        
        Parameters:
        -----------
        center_x : float
            X coordinate of circle center
        center_y : float
            Y coordinate of circle center
            
        Returns:
        --------
        list of tuples
            List of (x, y) grid point coordinates
        """
        # Create cache key (discretize center to reduce cache misses)
        cache_res = self.grid_res * 2  # Cache granularity
        cache_key = (round(center_x / cache_res) * cache_res, 
                     round(center_y / cache_res) * cache_res)
        
        # Check cache first
        if cache_key in self._grid_cache:
            if self.verbose:
                print(f"Using cached grid ({len(self._grid_cache[cache_key])} points)")
            return self._grid_cache[cache_key]
        
        # Compute new grid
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
                    grid_x = round(x / self.grid_res) * self.grid_res
                    grid_y = round(y / self.grid_res) * self.grid_res
                    precision = max(2, int(-np.log10(self.grid_res)) + 2)
                    grid_points.add((round(grid_x, precision), round(grid_y, precision)))
        
        grid_points = list(grid_points)
        
        # Store in cache (limit cache size to prevent memory issues)
        if len(self._grid_cache) < 100:
            self._grid_cache[cache_key] = grid_points
        
        if self.verbose:
            print(f"Created {len(grid_points)} grid points (cached)")
        return grid_points
    
    def discretize_point(self, x, y):
        """
        Discretize a continuous point to grid coordinates.
        
        Parameters:
        -----------
        x : float
            X coordinate
        y : float
            Y coordinate
            
        Returns:
        --------
        tuple
            (x, y) discretized grid coordinates
        """
        grid_x = round(x / self.grid_res) * self.grid_res
        grid_y = round(y / self.grid_res) * self.grid_res
        precision = max(2, int(-np.log10(self.grid_res)) + 2)
        return (round(grid_x, precision), round(grid_y, precision))
    
    def compute_reachability_scores(self, start_state, grid_points=None):
        """
        Compute reachability scores using forward propagation.
        
        Parameters:
        -----------
        start_state : tuple
            (x, y, theta) starting state
        grid_points : list of tuples, optional
            Pre-computed grid points. If None, will create new grid.
            
        Returns:
        --------
        dict
            Dictionary mapping grid points to reachability scores [0, 1]
        """
        x0, y0, theta0 = start_state
        
        # Create grid if not provided
        if grid_points is None:
            grid_points = self.create_grid_in_circle(x0, y0)
        
        # Build spatial hash for O(1) grid lookups
        self.build_spatial_hash(grid_points)
        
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
        
        visited = set()
        theta_bins = 16
        max_steps = 25
        
        if self.verbose:
            print("Computing forward reachability...")
        
        expansion_count = 0
        successful_expansions = 0
        
        while pq and expansion_count < 100000:
            neg_score, x, y, theta, step = heapq.heappop(pq)
            current_score = -neg_score
            
            if step > max_steps:
                continue
            
            current_pt = self.discretize_point(x, y)
            theta_bin = int(round(theta / (2*np.pi) * theta_bins)) % theta_bins
            state_key = (current_pt, theta_bin, step)
            
            if state_key in visited:
                continue
            
            visited.add(state_key)
            expansion_count += 1
            
            if current_pt in grid_set:
                if current_score > best_scores.get(current_pt, 0):
                    best_scores[current_pt] = current_score
                    scores[current_pt] = current_score
            
            neighbors = self.get_reachable_neighbors(x, y, theta)
            
            for (nx, ny, ntheta, transition_cost) in neighbors:
                neighbor_pt = self.discretize_point(nx, ny)
                
                if neighbor_pt not in grid_set:
                    continue
                
                if not self.is_state_valid(nx, ny):
                    continue
                
                new_score = current_score * np.exp(-transition_cost)
                
                if new_score < 0.001:
                    continue
                
                if new_score > best_scores.get(neighbor_pt, 0):
                    best_scores[neighbor_pt] = new_score
                    scores[neighbor_pt] = new_score
                    successful_expansions += 1
                    heapq.heappush(pq, (-new_score, nx, ny, ntheta, step + 1))
        
        if self.verbose:
            print(f"Total expansions: {expansion_count}")
            print(f"Successful updates: {successful_expansions}")
            print(f"Points with score > 0.001: {sum(1 for s in scores.values() if s > 0.001)}")
        
        # Normalize
        total = sum(scores.values())
        if total > 0:
            scores = {k: v/total for k, v in scores.items()}
            if self.verbose:
                print(f"Scores normalized (total was {total:.4f})")
        else:
            if self.verbose:
                print("WARNING: No reachable points found!")
        
        return scores
    
    def get_reachable_neighbors(self, x, y, theta):
        """Get neighboring states using precomputed motion primitives"""
        neighbors = []
        
        # Use precomputed motion primitives
        for v, omega in self.motion_primitives:
            if abs(omega) < 0.01:
                # Use fast lookup tables
                cos_theta = self.fast_cos(theta)
                sin_theta = self.fast_sin(theta)
                nx = x + v * cos_theta * self.dt
                ny = y + v * sin_theta * self.dt
                ntheta = theta
            else:
                radius = v / omega
                dtheta = omega * self.dt
                ntheta = theta + dtheta
                # Use fast lookup tables
                sin_ntheta = self.fast_sin(ntheta)
                sin_theta = self.fast_sin(theta)
                cos_ntheta = self.fast_cos(ntheta)
                cos_theta = self.fast_cos(theta)
                nx = x + radius * (sin_ntheta - sin_theta)
                ny = y - radius * (cos_ntheta - cos_theta)
            
            ntheta = self.normalize_angle(ntheta)
            cost = self.compute_transition_cost(x, y, theta, nx, ny, ntheta, v, omega, self.dt)
            neighbors.append((nx, ny, ntheta, cost))
        
        return neighbors
    
    def compute_transition_cost(self, x1, y1, theta1, x2, y2, theta2, v, omega, dt):
        """Compute transition cost"""
        control_cost = 0.05 * (v**2 + omega**2) * dt
        
        direction = np.arctan2(y2 - y1, x2 - x1)
        heading_error = abs(self.normalize_angle(direction - theta1))
        heading_cost = 0.3 * heading_error / np.pi
        
        distance = np.sqrt((x2 - x1)**2 + (y2 - y1)**2)
        distance_cost = 0.05 * distance
        
        obstacle_cost = self.compute_obstacle_cost(x2, y2)
        
        return control_cost + heading_cost + distance_cost + obstacle_cost
    
    def compute_obstacle_cost(self, x, y):
        """Cost due to obstacle proximity (with caching and SDF)"""
        # Try SDF first (fastest)
        if self.use_sdf:
            min_dist = self.query_sdf(x, y)
            if min_dist is not None:
                if min_dist < 0.3:
                    return 5.0 * (0.3 - min_dist)
                else:
                    return 0.0
        
        # Fall back to cache
        cache_key = self.discretize_point(x, y)
        if cache_key in self._obstacle_cost_cache:
            return self._obstacle_cost_cache[cache_key]
        
        # Compute obstacle cost (last resort - slowest)
        min_dist = float('inf')
        point = Point(x, y)
        
        # Use filtered obstacles if available
        obstacles_to_check = self.obstacles
        
        for obstacle in obstacles_to_check:
            dist = obstacle.distance(point)
            min_dist = min(min_dist, dist)
        
        if min_dist < 0.3:
            cost = 5.0 * (0.3 - min_dist)
        else:
            cost = 0.0
        
        # Store in cache (limit cache size)
        if len(self._obstacle_cost_cache) < 10000:
            self._obstacle_cost_cache[cache_key] = cost
        
        return cost
    
    def is_state_valid(self, x, y):
        """
        Check if state is valid (not in collision).
        Uses SDF for fast collision checking when available.
        
        Parameters:
        -----------
        x : float
            X coordinate
        y : float
            Y coordinate
            
        Returns:
        --------
        bool
            True if valid, False if in collision
        """
        # Try SDF first (fastest)
        if self.use_sdf:
            dist = self.query_sdf(x, y)
            if dist is not None:
                return dist >= 0.1
        
        # Fall back to geometric checks
        point = Point(x, y)
        
        for obstacle in self.obstacles:
            if obstacle.contains(point):
                return False
            if obstacle.distance(point) < 0.1:
                return False
        
        return True
    
    def normalize_angle(self, angle):
        """Normalize angle to [-pi, pi]"""
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle
    
    def clear_caches(self):
        """Clear all caches (useful if obstacles change or to free memory)"""
        self._grid_cache.clear()
        self._obstacle_cost_cache.clear()
        self._filtered_obstacles_cache.clear()
        self._spatial_hash.clear()
        self._current_grid_points = None
        self._spatial_hash_cell_size = None
        self.use_sdf = False
        self.sdf_grid = None
        if self.verbose:
            print("Caches cleared (including SDF and spatial hash)")
    
    def get_cache_stats(self):
        """Get statistics about cache usage"""
        return {
            'grid_cache_size': len(self._grid_cache),
            'obstacle_cache_size': len(self._obstacle_cost_cache),
            'filtered_obstacles_cache_size': len(self._filtered_obstacles_cache),
            'spatial_hash_cells': len(self._spatial_hash),
            'spatial_hash_cell_size': self._spatial_hash_cell_size,
            'sdf_enabled': self.use_sdf,
            'sdf_size': f"{self.sdf_size}x{self.sdf_size}" if self.sdf_size else None
        }
    
    def compute_reachability(self, start_state, use_sdf=True):
        """
        Complete reachability computation pipeline.
        
        Parameters:
        -----------
        start_state : tuple
            (x, y, theta) starting state
        use_sdf : bool, optional
            Whether to build and use SDF (default: True)
            
        Returns:
        --------
        tuple
            (scores, grid_points) where scores is a dict and grid_points is a list
        """
        x0, y0, theta0 = start_state
        
        if self.verbose:
            print("\n" + "="*60)
            print("GRID-BASED FORWARD REACHABILITY")
            print("="*60)
        
        # Build SDF for fast distance queries
        if use_sdf and len(self.obstacles) > 0:
            import time
            t_start = time.time()
            self.build_sdf(x0, y0)
            t_end = time.time()
            if self.verbose:
                print(f"SDF built in {(t_end - t_start)*1000:.1f}ms")
        
        grid_points = self.create_grid_in_circle(x0, y0)
        scores = self.compute_reachability_scores(start_state, grid_points)
        
        if self.verbose:
            print("="*60)
        
        return scores, grid_points
    
    def get_reachable_points(self, start_state, threshold=0.0001):
        """
        Get list of reachable points above threshold.
        
        Parameters:
        -----------
        start_state : tuple
            (x, y, theta) starting state
        threshold : float, optional
            Minimum score threshold (default: 0.0001)
            
        Returns:
        --------
        list of tuples
            List of ((x, y), score) for reachable points
        """
        scores, _ = self.compute_reachability(start_state)
        reachable = [(pt, score) for pt, score in scores.items() if score > threshold]
        return reachable
    
    def is_point_reachable(self, start_state, target_point, threshold=0.0001):
        """
        Check if a specific point is reachable from start state.
        
        Parameters:
        -----------
        start_state : tuple
            (x, y, theta) starting state
        target_point : tuple
            (x, y) target point
        threshold : float, optional
            Minimum score threshold (default: 0.0001)
            
        Returns:
        --------
        tuple
            (reachable, score) where reachable is bool and score is float
        """
        scores, _ = self.compute_reachability(start_state)
        target_discrete = self.discretize_point(target_point[0], target_point[1])
        score = scores.get(target_discrete, 0.0)
        return (score > threshold, score)
    
    def build_spatial_hash(self, grid_points, cell_size=None):
        """
        Build a spatial hash map for fast grid point lookup.
        
        Spatial hashing divides space into cells and maps each cell to grid points within it.
        This allows O(1) lookup of nearby points instead of O(n) linear search.
        
        Parameters:
        -----------
        grid_points : list of tuples
            List of (x, y) grid point coordinates
        cell_size : float, optional
            Size of spatial hash cells. If None, uses 3x grid resolution.
            Larger cells = fewer lookups but more points per cell.
            Smaller cells = more lookups but fewer points per cell.
        """
        # Use 3x grid resolution as default cell size for good balance
        if cell_size is None:
            cell_size = self.grid_res * 3
        
        self._spatial_hash_cell_size = cell_size
        self._spatial_hash.clear()
        self._current_grid_points = set(grid_points)
        
        # Hash each grid point into spatial cells
        for point in grid_points:
            hash_key = self._get_spatial_hash_key(point[0], point[1])
            if hash_key not in self._spatial_hash:
                self._spatial_hash[hash_key] = []
            self._spatial_hash[hash_key].append(point)
        
        if self.verbose:
            num_cells = len(self._spatial_hash)
            avg_points = len(grid_points) / num_cells if num_cells > 0 else 0
            print(f"Spatial hash built: {num_cells} cells, avg {avg_points:.1f} points/cell")
    
    def _get_spatial_hash_key(self, x, y):
        """
        Compute spatial hash key for a point.
        
        Parameters:
        -----------
        x : float
            X coordinate
        y : float
            Y coordinate
            
        Returns:
        --------
        tuple
            (cell_x, cell_y) hash key
        """
        if self._spatial_hash_cell_size is None:
            return (0, 0)
        
        cell_x = int(np.floor(x / self._spatial_hash_cell_size))
        cell_y = int(np.floor(y / self._spatial_hash_cell_size))
        return (cell_x, cell_y)
    
    def is_in_grid_spatial(self, x, y):
        """
        Fast check if point is in grid using spatial hashing.
        
        Parameters:
        -----------
        x : float
            X coordinate
        y : float
            Y coordinate
            
        Returns:
        --------
        bool
            True if point is in grid
        """
        if not self._spatial_hash or self._current_grid_points is None:
            # Fall back to set lookup if spatial hash not built
            if self._current_grid_points is not None:
                discrete_pt = self.discretize_point(x, y)
                return discrete_pt in self._current_grid_points
            return False
        
        # Discretize point to match grid
        discrete_pt = self.discretize_point(x, y)
        
        # Use spatial hash for O(1) lookup
        return discrete_pt in self._current_grid_points
    
    def get_nearby_grid_points(self, x, y, radius=None):
        """
        Get grid points near a location using spatial hashing.
        
        This is much faster than checking all grid points when you need
        to find points within a certain radius.
        
        Parameters:
        -----------
        x : float
            X coordinate of query point
        y : float
            Y coordinate of query point
        radius : float, optional
            Search radius. If None, returns points in same cell.
            
        Returns:
        --------
        list of tuples
            List of (x, y) grid points near the query point
        """
        if not self._spatial_hash:
            return []
        
        nearby_points = []
        
        if radius is None:
            # Just return points in same cell
            hash_key = self._get_spatial_hash_key(x, y)
            nearby_points = self._spatial_hash.get(hash_key, [])
        else:
            # Search all cells that overlap with radius
            cell_size = self._spatial_hash_cell_size
            num_cells = int(np.ceil(radius / cell_size))
            
            center_cell = self._get_spatial_hash_key(x, y)
            
            for dx in range(-num_cells, num_cells + 1):
                for dy in range(-num_cells, num_cells + 1):
                    cell_key = (center_cell[0] + dx, center_cell[1] + dy)
                    cell_points = self._spatial_hash.get(cell_key, [])
                    
                    # Filter by actual distance
                    for point in cell_points:
                        dist = np.sqrt((point[0] - x)**2 + (point[1] - y)**2)
                        if dist <= radius:
                            nearby_points.append(point)
        
        return nearby_points
