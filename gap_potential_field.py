#!/usr/bin/env python3
"""
Gap Potential Field
Computes a circle that circumscribes the evader's reachability circle
based on the positions of the pursuer and evader.
Finds visibility gaps in obstacles for fastest path planning.
"""

import math
import numpy as np
from shapely.geometry import Point, LineString, Polygon, box
from shapely.ops import unary_union


class GapPotentialField:
    """
    A class that computes a circumscribing circle around the evader's 
    reachability circle based on pursuer and evader positions.
    
    The circumscribing circle represents the boundary that the pursuer
    should consider when planning to intercept the evader.
    
    Efficiently finds visibility gaps by clipping obstacles to the bounding
    box of the circumscribing circle.
    """
    
    def __init__(self, evader_reachability_radius, obstacles=None):
        """
        Initialize the Gap Potential Field.
        
        Args:
            evader_reachability_radius (float): The radius of the evader's 
                                                reachability circle in meters
            obstacles (list): List of Shapely Polygon obstacles in meter coordinates
        """
        self.evader_reach_radius = evader_reachability_radius
        self.obstacles = obstacles if obstacles is not None else []
    
    def compute_circumscribing_circle(self, pursuer_pos, evader_pos):
        """
        Compute a circle centered at the pursuer that circumscribes the evader's reachability circle.
        
        The circumscribing circle is centered at the pursuer's position with a radius
        large enough to fully encompass the evader's reachability circle.
        
        Args:
            pursuer_pos (tuple): (x, y) position of the pursuer in meters
            evader_pos (tuple): (x, y) position of the evader in meters
        
        Returns:
            dict: A dictionary containing:
                - 'center': (x, y) center of the circumscribing circle (at pursuer)
                - 'radius': radius of the circumscribing circle
                - 'pursuer_to_evader_distance': distance between pursuer and evader
                - 'pursuer_to_evader_angle': angle from pursuer to evader (radians)
        """
        pursuer_x, pursuer_y = pursuer_pos
        evader_x, evader_y = evader_pos
        
        # Calculate distance and angle from pursuer to evader
        dx = evader_x - pursuer_x
        dy = evader_y - pursuer_y
        distance = math.sqrt(dx**2 + dy**2)
        angle = math.atan2(dy, dx)
        
        # The circumscribing circle is centered at the pursuer
        circumscribing_center = (pursuer_x, pursuer_y)
        
        # The radius must be large enough to encompass the entire evader reachability circle
        # This is the distance from pursuer to evader PLUS the evader's reachability radius
        circumscribing_radius = distance + self.evader_reach_radius
        
        return {
            'center': circumscribing_center,
            'radius': circumscribing_radius,
            'pursuer_to_evader_distance': distance,
            'pursuer_to_evader_angle': angle
        }
    
    def compute_tangent_points(self, pursuer_pos, evader_pos):
        """
        Compute the tangent points from the pursuer to the evader's reachability circle.
        
        These tangent points represent potential gap navigation points for the
        pursuer to move around the evader's reachability zone.
        
        Args:
            pursuer_pos (tuple): (x, y) position of the pursuer in meters
            evader_pos (tuple): (x, y) position of the evader in meters
        
        Returns:
            dict: A dictionary containing:
                - 'left_tangent': (x, y) left tangent point
                - 'right_tangent': (x, y) right tangent point
                - 'tangent_angle': angle of the tangent lines (radians)
                - 'circle': the circumscribing circle info
        """
        circle = self.compute_circumscribing_circle(pursuer_pos, evader_pos)
        
        pursuer_x, pursuer_y = pursuer_pos
        evader_x, evader_y = evader_pos
        
        # We compute tangents to the evader's reachability circle (not the circumscribing circle)
        # The evader's reachability circle is centered at the evader with radius = evader_reach_radius
        radius = self.evader_reach_radius
        
        # Distance from pursuer to evader (center of reachability circle)
        d = circle['pursuer_to_evader_distance']
        
        # Check if pursuer is inside the evader's reachability circle
        if d < radius:
            # Pursuer is inside the reachability circle - no tangent points
            return {
                'left_tangent': None,
                'right_tangent': None,
                'tangent_angle': None,
                'circle': circle,
                'inside_circle': True
            }
        
        # Angle from pursuer to evader (center of reachability circle)
        base_angle = circle['pursuer_to_evader_angle']
        
        # Angle of the tangent line (using right triangle geometry)
        # sin(tangent_angle) = radius / distance
        tangent_angle = math.asin(radius / d)
        
        # Calculate the two tangent points on the evader's reachability circle
        # Left tangent (counter-clockwise)
        left_angle = base_angle + tangent_angle
        
        # Right tangent (clockwise)
        right_angle = base_angle - tangent_angle
        
        # Tangent points on the evader's reachability circle
        # The tangent point is perpendicular to the line from center to pursuer
        left_tangent_x = evader_x + radius * math.cos(left_angle + math.pi/2)
        left_tangent_y = evader_y + radius * math.sin(left_angle + math.pi/2)
        
        right_tangent_x = evader_x + radius * math.cos(right_angle - math.pi/2)
        right_tangent_y = evader_y + radius * math.sin(right_angle - math.pi/2)
        
        return {
            'left_tangent': (left_tangent_x, left_tangent_y),
            'right_tangent': (right_tangent_x, right_tangent_y),
            'tangent_angle': tangent_angle,
            'circle': circle,
            'inside_circle': False
        }
    
    def update_evader_radius(self, new_radius):
        """
        Update the evader's reachability radius.
        
        Args:
            new_radius (float): New radius in meters
        """
        self.evader_reach_radius = new_radius
    
    def set_obstacles(self, obstacles):
        """
        Update the obstacles list.
        
        Args:
            obstacles (list): List of Shapely Polygon obstacles in meter coordinates
        """
        self.obstacles = obstacles
    
    def clip_obstacles_to_circle(self, circle_center, circle_radius):
        """
        Clip obstacles to the bounding box of a circle for faster processing.
        Only returns obstacles that intersect with the circle's bounding box.
        
        Args:
            circle_center (tuple): (x, y) center of the circle in meters
            circle_radius (float): Radius of the circle in meters
        
        Returns:
            list: List of clipped Shapely Polygon obstacles
        """
        if not self.obstacles:
            return []
        
        # Create bounding box for the circle
        cx, cy = circle_center
        bbox = box(
            cx - circle_radius,
            cy - circle_radius,
            cx + circle_radius,
            cy + circle_radius
        )
        
        # Clip obstacles to bounding box
        clipped_obstacles = []
        for obstacle in self.obstacles:
            if obstacle.intersects(bbox):
                # Clip the obstacle to the bounding box
                try:
                    clipped = obstacle.intersection(bbox)
                    if not clipped.is_empty:
                        # Handle MultiPolygon results
                        if clipped.geom_type == 'Polygon':
                            clipped_obstacles.append(clipped)
                        elif clipped.geom_type == 'MultiPolygon':
                            clipped_obstacles.extend(list(clipped.geoms))
                except Exception as e:
                    # If clipping fails, include the whole obstacle if it's in the bbox
                    if obstacle.within(bbox) or obstacle.intersects(bbox):
                        clipped_obstacles.append(obstacle)
        
        return clipped_obstacles
    
    def find_visibility_gaps(self, pursuer_pos, evader_pos, pursuer_heading=None, num_rays=360):
        """
        Find visibility gaps from pursuer to the circumscribing circle.
        
        Uses angular sweep with ray casting to accurately detect all blocked sectors.
        Optimized with obstacle clipping and angular sector limiting (only checks 
        angles between tangents to evader's circle when outside, and limited to
        forward hemisphere based on pursuer's heading).
        
        Args:
            pursuer_pos (tuple): (x, y) position of the pursuer in meters
            evader_pos (tuple): (x, y) position of the evader in meters
            pursuer_heading (float): Pursuer's heading in radians (optional, for forward hemisphere limiting)
            num_rays (int): Number of rays to cast for angular sampling (default 360 = 1° resolution)
        
        Returns:
            dict: Dictionary containing:
                - 'gaps': List of gap dictionaries, each with:
                    - 'start_angle': Starting angle of the gap (radians)
                    - 'end_angle': Ending angle of the gap (radians)
                    - 'angular_width': Width of the gap (radians)
                    - 'center_angle': Center angle of the gap (radians)
                    - 'center_point': (x, y) point on circle at center of gap
                - 'largest_gap': The largest gap dictionary
                - 'clipped_obstacles': Obstacles used for computation
                - 'circle': The circumscribing circle info
                - 'angular_sector': (start_angle, end_angle) of the relevant sector
        """
        # Compute circumscribing circle
        circle = self.compute_circumscribing_circle(pursuer_pos, evader_pos)
        
        # Compute tangent points to determine angular sector
        tangents = self.compute_tangent_points(pursuer_pos, evader_pos)
        
        # Clip obstacles to circle bounding box for faster processing
        clipped_obstacles = self.clip_obstacles_to_circle(
            circle['center'], 
            circle['radius']
        )
        
        pursuer_x, pursuer_y = pursuer_pos
        circle_cx, circle_cy = circle['center']
        circle_radius = circle['radius']
        
        # Determine reference direction (pursuer to evader)
        # This will be used to define "forward" (toward evader)
        reference_heading = circle['pursuer_to_evader_angle']
        
        # Determine angular sector to check
        if tangents['inside_circle']:
            # If inside evader circle, check full 360 degrees
            min_angle = 0.0
            max_angle = 2 * math.pi
            angular_sector = (min_angle, max_angle)
        else:
            # If outside, only check between tangent angles
            left_tangent = tangents['left_tangent']
            right_tangent = tangents['right_tangent']
            
            # Compute angles from pursuer to tangent points
            left_angle = math.atan2(left_tangent[1] - pursuer_y, left_tangent[0] - pursuer_x)
            right_angle = math.atan2(right_tangent[1] - pursuer_y, right_tangent[0] - pursuer_x)
            
            # Normalize to [0, 2*pi)
            left_angle = left_angle % (2 * math.pi)
            right_angle = right_angle % (2 * math.pi)
            
            # Determine which is min/max (handle wraparound)
            # The sector goes from right tangent to left tangent (counter-clockwise)
            min_angle = right_angle
            max_angle = left_angle
            
            # Handle wraparound case
            if max_angle < min_angle:
                max_angle += 2 * math.pi
            
            angular_sector = (min_angle, max_angle)
        
        # Always limit to forward hemisphere (toward evader), excluding semicircle behind pursuer
        # Use pursuer_heading if provided, otherwise use direction toward evader
        effective_heading = pursuer_heading if pursuer_heading is not None else reference_heading
        
        # Normalize effective heading to [0, 2*pi)
        effective_heading = effective_heading % (2 * math.pi)
        
        # Forward hemisphere is ±90° from effective heading
        # Compute in the range that avoids wraparound issues
        forward_min = effective_heading - math.pi / 2
        forward_max = effective_heading + math.pi / 2
        
        # Intersect the angular sector with the forward hemisphere
        # Use a simpler approach: normalize everything to the same range
        # Move everything to [forward_min, forward_min + 2*pi) range
        def normalize_to_range(angle, base):
            """Normalize angle to [base, base + 2*pi)"""
            while angle < base:
                angle += 2 * math.pi
            while angle >= base + 2 * math.pi:
                angle -= 2 * math.pi
            return angle
        
        # Normalize current sector bounds to forward_min range
        current_min = normalize_to_range(min_angle, forward_min)
        current_max = normalize_to_range(max_angle, forward_min)
        
        # Handle wraparound in current sector
        if current_max < current_min:
            current_max += 2 * math.pi
        
        # Normalize forward hemisphere bounds
        forward_max_normalized = forward_max
        
        # Compute intersection
        min_angle = max(current_min, forward_min)
        max_angle = min(current_max, forward_max_normalized)
        
        # If no overlap, use forward hemisphere only
        if min_angle >= max_angle:
            min_angle = forward_min
            max_angle = forward_max_normalized
        
        angular_sector = (min_angle, max_angle)
        
        # Sample angles within the relevant sector only
        # Always use the angular sector (which has been limited to forward hemisphere)
        sector_width = max_angle - min_angle
        num_samples = max(10, int(num_rays * sector_width / (2 * math.pi)))  # Scale samples to sector
        angles = [min_angle + sector_width * i / num_samples for i in range(num_samples + 1)]
        
        # For each angle, track the ray distance (to obstacle or circle boundary)
        ray_distances = []
        ray_endpoints = []  # Track where each ray ends (obstacle or circle boundary)
        blocked_by = []  # Track blocking info for visualization
        
        for angle in angles:
            # Point on circle boundary at this angle
            target_x = circle_cx + circle_radius * math.cos(angle)
            target_y = circle_cy + circle_radius * math.sin(angle)
            target_point = Point(target_x, target_y)
            target_dist = math.sqrt((target_x - pursuer_x)**2 + (target_y - pursuer_y)**2)
            
            # First check if the target point itself is inside an obstacle
            is_blocked = False
            blocking_info = None
            ray_dist = target_dist  # Default: ray reaches circle boundary
            ray_endpoint = (target_x, target_y)
            
            for obs_idx, obstacle in enumerate(clipped_obstacles):
                if obstacle.contains(target_point) or obstacle.intersects(target_point):
                    # Target point is inside or on obstacle boundary
                    is_blocked = True
                    ray_dist = target_dist
                    ray_endpoint = (target_x, target_y)
                    blocking_info = {
                        'obstacle_idx': obs_idx,
                        'point': (target_x, target_y),
                        'distance': ray_dist
                    }
                    break
            
            # If target is clear, check if ray from pursuer to circle boundary is blocked
            if not is_blocked:
                # Create ray from pursuer to circle boundary
                ray = LineString([pursuer_pos, (target_x, target_y)])
                closest_dist = float('inf')
                
                for obs_idx, obstacle in enumerate(clipped_obstacles):
                    if ray.intersects(obstacle):
                        # Check if intersection is actually blocking (not just touching)
                        intersection = ray.intersection(obstacle)
                        if not intersection.is_empty:
                            # Get distance from pursuer to intersection
                            if intersection.geom_type == 'Point':
                                int_dist = Point(pursuer_pos).distance(intersection)
                                int_point = (intersection.x, intersection.y)
                            elif intersection.geom_type in ['LineString', 'MultiPoint', 'MultiLineString']:
                                int_dist = Point(pursuer_pos).distance(intersection)
                                # Get the closest point from intersection
                                nearest = intersection.interpolate(0)  # First point
                                int_point = (nearest.x, nearest.y) if hasattr(nearest, 'x') else None
                            else:
                                int_dist = 0
                                int_point = None
                            
                            # If intersection is before target, ray is blocked
                            if int_dist < target_dist - 0.001:  # Small tolerance
                                # Track the closest blocking point
                                if int_dist < closest_dist and int_point is not None:
                                    is_blocked = True
                                    closest_dist = int_dist
                                    ray_dist = int_dist
                                    ray_endpoint = int_point
                                    blocking_info = {
                                        'obstacle_idx': obs_idx,
                                        'point': int_point,
                                        'distance': int_dist
                                    }
            
            ray_distances.append(ray_dist)
            ray_endpoints.append(ray_endpoint)
            blocked_by.append(blocking_info)
        
        # Find gaps based on adaptive discontinuities in ray length
        # Use statistical analysis to determine significant changes
        gaps = []
        num_angles = len(angles)
        
        if num_angles < 3:
            # Not enough data to detect gaps
            largest_gap = None
            return {
                'gaps': gaps,
                'largest_gap': largest_gap,
                'clipped_obstacles': clipped_obstacles,
                'circle': circle,
                'num_gaps': len(gaps),
                'angular_sector': angular_sector,
                'angles_checked': angles,
                'blocked_by': blocked_by
            }
        
        # Compute adaptive threshold based on ray distance statistics
        # 1. Calculate local differences between consecutive rays
        distance_diffs = []
        for i in range(num_angles):
            prev_idx = (i - 1) % num_angles
            diff = ray_distances[i] - ray_distances[prev_idx]
            distance_diffs.append(diff)
        
        # 2. Calculate statistics on absolute differences (ignore direction for now)
        abs_diffs = [abs(d) for d in distance_diffs]
        if len(abs_diffs) > 0:
            mean_diff = sum(abs_diffs) / len(abs_diffs)
            # Calculate standard deviation
            variance = sum((d - mean_diff) ** 2 for d in abs_diffs) / len(abs_diffs)
            std_diff = math.sqrt(variance)
            
            # Adaptive threshold: use mean + 1.5*std (less conservative)
            # This is more sensitive to detect gaps
            adaptive_threshold = mean_diff + 1.5 * std_diff
            
            # Use a reasonable minimum threshold
            min_threshold = 0.2  # 20cm minimum gap
            adaptive_threshold = max(adaptive_threshold, min_threshold)
            
            # Cap maximum threshold to ensure we detect obvious gaps
            max_threshold = 2.0  # 2 meters max
            adaptive_threshold = min(adaptive_threshold, max_threshold)
        else:
            adaptive_threshold = 0.3
        
        # 3. Use original ray distances (no smoothing for now - it was hiding real gaps)
        # If we have noise issues, we'll add back light smoothing
        
        # 4. Detect gaps using the adaptive threshold
        in_gap = False
        gap_start_idx = None
        
        for i in range(num_angles):
            prev_idx = (i - 1) % num_angles
            curr_dist = ray_distances[i]
            prev_dist = ray_distances[prev_idx]
            
            dist_change = curr_dist - prev_dist
            
            # Detect start of gap: ray becomes significantly longer
            if not in_gap and dist_change > adaptive_threshold:
                # Verify this is a real gap by checking if the distance actually increased
                # and that the new distance is substantially longer (not just noise)
                if curr_dist > prev_dist * 1.3:  # At least 30% longer
                    in_gap = True
                    gap_start_idx = i
            
            # Detect end of gap: ray becomes significantly shorter
            elif in_gap and dist_change < -adaptive_threshold:
                # Verify this is a real gap end
                if curr_dist < prev_dist * 0.77:  # At least 23% shorter (1/1.3)
                    gap_end_idx = i
                    
                    # Check if gap spans at least 4 ray samples
                    num_rays_in_gap = gap_end_idx - gap_start_idx
                    if num_rays_in_gap < 4:
                        # Gap too narrow - not enough rays between boundary points
                        in_gap = False
                        gap_start_idx = None
                        continue
                    
                    gap_start_angle = angles[gap_start_idx]
                    gap_end_angle = angles[gap_end_idx]
                    
                    # Calculate angular width
                    angular_width = gap_end_angle - gap_start_angle
                    if angular_width < 0:
                        angular_width += 2 * math.pi
                    
                    # Verify this is a real gap by checking multiple criteria
                    min_angular_width = 0.035  # ~2 degrees minimum
                    
                    # Calculate gap depth (how much deeper the gap is)
                    avg_gap_dist = sum(ray_distances[gap_start_idx:gap_end_idx+1]) / max(1, gap_end_idx - gap_start_idx + 1)
                    surrounding_dist = (ray_distances[max(0, gap_start_idx-1)] + 
                                      ray_distances[min(num_angles-1, gap_end_idx+1)]) / 2
                    gap_depth_ratio = avg_gap_dist / surrounding_dist if surrounding_dist > 0.01 else 1.0
                    
                    # Only include gaps that are:
                    # 1. Wide enough (> 2 degrees)
                    # 2. Deep enough (at least 20%
                    # 3. Have substantial absolute depth (at least 30cm deeper)
                    min_depth_ratio = 1.2  # 20% deeper
                    min_absolute_depth = 0.3  # 30cm
                    
                    gap_depth_absolute = avg_gap_dist - surrounding_dist
                    
                    if (angular_width > min_angular_width and 
                        gap_depth_ratio >= min_depth_ratio and 
                        gap_depth_absolute >= min_absolute_depth):
                        
                        center_angle = (gap_start_angle + gap_end_angle) / 2
                        if gap_end_angle < gap_start_angle:
                            center_angle = (gap_start_angle + gap_end_angle + 2 * math.pi) / 2
                        center_angle = center_angle % (2 * math.pi)
                        
                        center_x = circle_cx + circle_radius * math.cos(center_angle)
                        center_y = circle_cy + circle_radius * math.sin(center_angle)
                        
                        # Find the obstacle points that create this gap
                        left_boundary_point = None
                        right_boundary_point = None
                        
                        # Left boundary: obstacle point just before gap starts
                        if gap_start_idx > 0:
                            prev_boundary_idx = gap_start_idx - 1
                            if prev_boundary_idx < len(ray_endpoints):
                                left_boundary_point = ray_endpoints[prev_boundary_idx]
                        
                        # Right boundary: obstacle point where gap ends
                        if gap_end_idx < len(ray_endpoints):
                            right_boundary_point = ray_endpoints[gap_end_idx]
                        
                        # Filter out gaps where boundary points are too close together
                        # (indicates spurious detection or too-narrow gap)
                        # Check BOTH angular separation AND physical distance
                        if left_boundary_point and right_boundary_point:
                            # Check physical distance between boundary points
                            dx = left_boundary_point[0] - right_boundary_point[0]
                            dy = left_boundary_point[1] - right_boundary_point[1]
                            boundary_separation = math.sqrt(dx**2 + dy**2)
                            min_boundary_separation = 0.3  # 30cm minimum separation
                            
                            # Check angular width
                            min_valid_angular_width = 0.087  # ~5 degrees minimum
                            
                            # Skip if BOTH conditions are violated (too close in both angle and distance)
                            # This indicates a false detection on the same obstacle edge
                            if (boundary_separation < min_boundary_separation and 
                                angular_width < min_valid_angular_width):
                                # Boundary points too close both physically and angularly - skip this gap
                                in_gap = False
                                gap_start_idx = None
                                continue
                        
                        # Calculate wedge target points by rotating into the unseen region
                        wedge_rotation = math.radians(15)  # ~15 degree rotation
                        
                        # Left boundary wedges (from left obstacle point)
                        # Inward wedge: rotate counter-clockwise into gap
                        left_wedge_in_angle = gap_start_angle + wedge_rotation
                        left_wedge_in_point = (
                            circle_cx + circle_radius * math.cos(left_wedge_in_angle),
                            circle_cy + circle_radius * math.sin(left_wedge_in_angle)
                        )
                        # Outward wedge: rotate clockwise away from gap
                        left_wedge_out_angle = gap_start_angle - wedge_rotation
                        left_wedge_out_point = (
                            circle_cx + circle_radius * math.cos(left_wedge_out_angle),
                            circle_cy + circle_radius * math.sin(left_wedge_out_angle)
                        )
                        
                        # Right boundary wedges (from right obstacle point)
                        # Inward wedge: rotate clockwise into gap
                        right_wedge_in_angle = gap_end_angle - wedge_rotation
                        right_wedge_in_point = (
                            circle_cx + circle_radius * math.cos(right_wedge_in_angle),
                            circle_cy + circle_radius * math.sin(right_wedge_in_angle)
                        )
                        # Outward wedge: rotate counter-clockwise away from gap
                        right_wedge_out_angle = gap_end_angle + wedge_rotation
                        right_wedge_out_point = (
                            circle_cx + circle_radius * math.cos(right_wedge_out_angle),
                            circle_cy + circle_radius * math.sin(right_wedge_out_angle)
                        )
                        
                        gaps.append({
                            'start_angle': gap_start_angle,
                            'end_angle': gap_end_angle,
                            'angular_width': angular_width,
                            'center_angle': center_angle,
                            'center_point': (center_x, center_y),
                            'left_boundary_point': left_boundary_point,
                            'right_boundary_point': right_boundary_point,
                            'left_wedge_in_point': left_wedge_in_point,
                            'left_wedge_in_angle': left_wedge_in_angle,
                            'left_wedge_out_point': left_wedge_out_point,
                            'left_wedge_out_angle': left_wedge_out_angle,
                            'right_wedge_in_point': right_wedge_in_point,
                            'right_wedge_in_angle': right_wedge_in_angle,
                            'right_wedge_out_point': right_wedge_out_point,
                            'right_wedge_out_angle': right_wedge_out_angle,
                            'quality': gap_depth_ratio  # Higher = deeper gap
                        })
                    
                    in_gap = False
                    gap_start_idx = None
        
        # Handle gap that extends to the end (wraparound case)
        if in_gap and gap_start_idx is not None:
            gap_end_idx = num_angles - 1
            
            # Check if gap spans at least 4 ray samples
            num_rays_in_gap = gap_end_idx - gap_start_idx
            if num_rays_in_gap >= 4:  # Only process if gap has enough rays
                gap_start_angle = angles[gap_start_idx]
                gap_end_angle = angles[gap_end_idx]
                
                angular_width = gap_end_angle - gap_start_angle
                if angular_width < 0:
                    angular_width += 2 * math.pi
                
                # Apply same strict filtering as regular gaps
                min_angular_width = 0.035  # ~2 degrees
                
                # Calculate gap depth
                avg_gap_dist = sum(ray_distances[gap_start_idx:]) / max(1, len(ray_distances[gap_start_idx:]))
                surrounding_dist = ray_distances[max(0, gap_start_idx-1)] if gap_start_idx > 0 else avg_gap_dist
                gap_depth_ratio = avg_gap_dist / surrounding_dist if surrounding_dist > 0.01 else 1.0
                gap_depth_absolute = avg_gap_dist - surrounding_dist
                gap_quality = gap_depth_ratio  # Quality metric for sorting
                
                min_depth_ratio = 1.2  # 20% deeper
                min_absolute_depth = 0.3  # 30cm
                
                if (angular_width > min_angular_width and 
                    gap_depth_ratio >= min_depth_ratio and 
                    gap_depth_absolute >= min_absolute_depth):
                    
                    center_angle = (gap_start_angle + gap_end_angle) / 2 % (2 * math.pi)
                    center_x = circle_cx + circle_radius * math.cos(center_angle)
                    center_y = circle_cy + circle_radius * math.sin(center_angle)
                    
                    # Find boundary points
                    left_boundary_point = None
                    right_boundary_point = None
                    
                    if gap_start_idx > 0:
                        prev_boundary_idx = gap_start_idx - 1
                        if prev_boundary_idx < len(ray_endpoints):
                            left_boundary_point = ray_endpoints[prev_boundary_idx]
                    
                    # Last ray's endpoint
                    if len(ray_endpoints) > 0:
                        right_boundary_point = ray_endpoints[-1]
                    
                    # Filter out wraparound gaps where boundary points are too close together
                    # Check BOTH angular separation AND physical distance
                    skip_wraparound_gap = False
                    if left_boundary_point and right_boundary_point:
                        # Check physical distance between boundary points
                        dx = left_boundary_point[0] - right_boundary_point[0]
                        dy = left_boundary_point[1] - right_boundary_point[1]
                        boundary_separation = math.sqrt(dx**2 + dy**2)
                        min_boundary_separation = 0.3  # 30cm minimum separation
                        
                        # Check angular width
                        min_valid_angular_width = 0.087  # ~5 degrees minimum
                        
                        # Skip if BOTH conditions are violated (too close in both angle and distance)
                        if (boundary_separation < min_boundary_separation and 
                            angular_width < min_valid_angular_width):
                            # Don't add this wraparound gap - it's a false detection
                            skip_wraparound_gap = True
                    
                    # Only add if it passed the filter
                    if not skip_wraparound_gap:
                        # Calculate wedge target points by rotating into the unseen region
                        wedge_rotation = math.radians(15)  # ~15 degree rotation
                        
                        # Left boundary wedges (from left obstacle point)
                        # Inward wedge: rotate counter-clockwise into gap
                        left_wedge_in_angle = gap_start_angle + wedge_rotation
                        left_wedge_in_point = (
                            circle_cx + circle_radius * math.cos(left_wedge_in_angle),
                            circle_cy + circle_radius * math.sin(left_wedge_in_angle)
                        )
                        # Outward wedge: rotate clockwise away from gap
                        left_wedge_out_angle = gap_start_angle - wedge_rotation
                        left_wedge_out_point = (
                            circle_cx + circle_radius * math.cos(left_wedge_out_angle),
                            circle_cy + circle_radius * math.sin(left_wedge_out_angle)
                        )
                        
                        # Right boundary wedges (from right obstacle point)
                        # Inward wedge: rotate clockwise into gap
                        right_wedge_in_angle = gap_end_angle - wedge_rotation
                        right_wedge_in_point = (
                            circle_cx + circle_radius * math.cos(right_wedge_in_angle),
                            circle_cy + circle_radius * math.sin(right_wedge_in_angle)
                        )
                        # Outward wedge: rotate counter-clockwise away from gap
                        right_wedge_out_angle = gap_end_angle + wedge_rotation
                        right_wedge_out_point = (
                            circle_cx + circle_radius * math.cos(right_wedge_out_angle),
                            circle_cy + circle_radius * math.sin(right_wedge_out_angle)
                        )
                        
                        gaps.append({
                            'start_angle': gap_start_angle,
                            'end_angle': gap_end_angle,
                            'angular_width': angular_width,
                            'center_angle': center_angle,
                            'center_point': (center_x, center_y),
                            'left_boundary_point': left_boundary_point,
                            'right_boundary_point': right_boundary_point,
                            'left_wedge_in_point': left_wedge_in_point,
                            'left_wedge_in_angle': left_wedge_in_angle,
                            'left_wedge_out_point': left_wedge_out_point,
                            'left_wedge_out_angle': left_wedge_out_angle,
                            'right_wedge_in_point': right_wedge_in_point,
                            'right_wedge_in_angle': right_wedge_in_angle,
                            'right_wedge_out_point': right_wedge_out_point,
                            'right_wedge_out_angle': right_wedge_out_angle,
                            'quality': gap_quality
                        })
        
        # Filter out gaps that are too close together (merge or remove spurious gaps)
        if len(gaps) > 1:
            # Sort gaps by start angle
            gaps.sort(key=lambda g: g['start_angle'])
            
            filtered_gaps = []
            min_gap_separation = 0.3  # Minimum 0.3 radians (~17 degrees) between gaps - enough for ~5-6 rays at typical resolution
            
            i = 0
            while i < len(gaps):
                current_gap = gaps[i]
                
                # Check if next gap is too close
                if i + 1 < len(gaps):
                    next_gap = gaps[i + 1]
                    separation = next_gap['start_angle'] - current_gap['end_angle']
                    
                    # Handle wraparound case
                    if separation < 0:
                        separation += 2 * math.pi
                    
                    if separation < min_gap_separation:
                        # Gaps are too close - merge them by choosing the better quality one
                        # or the wider one if qualities are similar
                        if next_gap['quality'] > current_gap['quality'] * 1.1 or \
                           (abs(next_gap['quality'] - current_gap['quality']) < 0.1 and 
                            next_gap['angular_width'] > current_gap['angular_width']):
                            # Skip current gap, keep next one
                            i += 1
                            continue
                        else:
                            # Keep current gap, skip next one
                            filtered_gaps.append(current_gap)
                            i += 2
                            continue
                
                # Keep this gap
                filtered_gaps.append(current_gap)
                i += 1
            
            gaps = filtered_gaps
        
        # Adjust wedge endpoints to prevent intersections between consecutive gaps
        if len(gaps) > 1:
            for i in range(len(gaps)):
                current_gap = gaps[i]
                next_gap = gaps[(i + 1) % len(gaps)]  # Wraparound to first gap
                
                # Check if right wedge of current gap would intersect with left wedge of next gap
                # This happens when the right outward wedge angle is greater than the left outward wedge angle
                right_out_angle = current_gap['right_wedge_out_angle']
                next_left_out_angle = next_gap['left_wedge_out_angle']
                
                # Calculate angular distance between the two gaps' endpoints
                angular_dist = (next_gap['start_angle'] - current_gap['end_angle']) % (2 * math.pi)
                
                # If gaps are close enough that wedges might intersect
                if angular_dist < 2 * wedge_rotation:
                    # Create a midpoint between the two gap boundaries
                    midpoint_angle = (current_gap['end_angle'] + next_gap['start_angle']) / 2
                    # Handle wraparound
                    if next_gap['start_angle'] < current_gap['end_angle']:
                        midpoint_angle = ((current_gap['end_angle'] + next_gap['start_angle'] + 2 * math.pi) / 2) % (2 * math.pi)
                    
                    midpoint = (
                        circle_cx + circle_radius * math.cos(midpoint_angle),
                        circle_cy + circle_radius * math.sin(midpoint_angle)
                    )
                    
                    # Update both wedges to point to this midpoint
                    current_gap['right_wedge_out_point'] = midpoint
                    current_gap['right_wedge_out_angle'] = midpoint_angle
                    next_gap['left_wedge_out_point'] = midpoint
                    next_gap['left_wedge_out_angle'] = midpoint_angle
        
        # Find best gap using a combination of angular width and quality
        # Prefer wider gaps, but also consider gap quality (distance ratio)
        largest_gap = None
        if gaps:
            # Score each gap: combine angular width and quality
            # Width is more important, so weight it higher
            for gap in gaps:
                gap['score'] = gap['angular_width'] * 0.7 + gap['quality'] * 0.3
            
            # Choose gap with highest score
            largest_gap = max(gaps, key=lambda g: g['score'])
        
        # Create gap potential evaluators for all gaps
        gap_potentials = []
        center_value = 0.85  # Value along gap boundary
        boundary_value = 1.0  # Value at wedge boundary
        
        for gap_id, gap in enumerate(gaps):
            gap_potential = {
                'gap_id': gap_id,
                'gap': gap,
                'left_wedge': None,
                'right_wedge': None
            }
            
            wedge_evaluators = []
            
            # Create left wedge function
            if gap.get('left_boundary_point') and gap.get('left_wedge_out_angle'):
                left_pivot = gap['left_boundary_point']
                left_gap_angle = gap['start_angle']
                left_wedge_angle = gap['left_wedge_out_angle']
                
                left_evaluator = self._make_wedge_evaluator(
                    left_pivot, left_gap_angle, left_wedge_angle, 
                    center_value, boundary_value
                )
                
                gap_potential['left_wedge'] = {
                    'pivot_point': left_pivot,
                    'center_angle': left_gap_angle,
                    'wedge_angle': left_wedge_angle,
                    'evaluate': left_evaluator
                }
                wedge_evaluators.append(left_evaluator)
            
            # Create right wedge function
            if gap.get('right_boundary_point') and gap.get('right_wedge_out_angle'):
                right_pivot = gap['right_boundary_point']
                right_gap_angle = gap['end_angle']
                right_wedge_angle = gap['right_wedge_out_angle']
                
                right_evaluator = self._make_wedge_evaluator(
                    right_pivot, right_gap_angle, right_wedge_angle,
                    center_value, boundary_value, is_right=True
                )
                
                gap_potential['right_wedge'] = {
                    'pivot_point': right_pivot,
                    'center_angle': right_gap_angle,
                    'wedge_angle': right_wedge_angle,
                    'evaluate': right_evaluator
                }
                wedge_evaluators.append(right_evaluator)
            
            # Create combined evaluator for this gap (max of its wedges)
            def make_gap_evaluator(evaluators):
                def evaluate(x, y):
                    if not evaluators:
                        return 0.0
                    return max(ev(x, y) for ev in evaluators)
                return evaluate
            
            gap_potential['evaluate'] = make_gap_evaluator(wedge_evaluators)
            gap_potentials.append(gap_potential)
        
        return {
            'gaps': gaps,
            'largest_gap': largest_gap,
            'clipped_obstacles': clipped_obstacles,
            'circle': circle,
            'num_gaps': len(gaps),
            'angular_sector': angular_sector,
            'angles_checked': angles,  # Return angles for visualization
            'blocked_by': blocked_by,  # Return blocking info for visualization
            'adaptive_threshold': adaptive_threshold if num_angles >= 3 else None,  # For debugging
            'gap_potentials': gap_potentials  # Include gap potential evaluators
        }
    
    def get_best_gap_direction(self, pursuer_pos, evader_pos):
        """
        Get the best gap direction for the pursuer to navigate toward the evader.
        
        Args:
            pursuer_pos (tuple): (x, y) position of the pursuer in meters
            evader_pos (tuple): (x, y) position of the evader in meters
        
        Returns:
            dict: Dictionary containing:
                - 'target_point': (x, y) recommended target point
                - 'direction_angle': angle to the target point (radians)
                - 'gap_info': gap analysis results
                - 'strategy': 'gap' or 'direct' or 'tangent'
        """
        # Find visibility gaps using angular sweep
        gap_info = self.find_visibility_gaps(pursuer_pos, evader_pos)
        
        # If there's a large gap, use it
        if gap_info['largest_gap'] is not None:
            largest_gap = gap_info['largest_gap']
            
            # Target the center of the largest gap
            target_point = largest_gap['center_point']
            direction_angle = largest_gap['center_angle']
            
            return {
                'target_point': target_point,
                'direction_angle': direction_angle,
                'gap_info': gap_info,
                'strategy': 'gap'
            }
        
        # No gaps found, fall back to tangent strategy
        tangents = self.compute_tangent_points(pursuer_pos, evader_pos)
        
        if tangents['inside_circle']:
            # If inside, recommend moving directly away from evader
            dx = pursuer_pos[0] - evader_pos[0]
            dy = pursuer_pos[1] - evader_pos[1]
            angle = math.atan2(dy, dx)
            
            # Target point is along the away direction, outside the circle
            evader_x, evader_y = evader_pos
            target_x = evader_x + (self.evader_reach_radius + 1.0) * math.cos(angle)
            target_y = evader_y + (self.evader_reach_radius + 1.0) * math.sin(angle)
            
            return {
                'target_point': (target_x, target_y),
                'direction_angle': angle,
                'gap_info': gap_info,
                'strategy': 'escape'
            }
        
        # Use left tangent as default
        target_point = tangents['left_tangent']
        dx = target_point[0] - pursuer_pos[0]
        dy = target_point[1] - pursuer_pos[1]
        direction_angle = math.atan2(dy, dx)
        
        return {
            'target_point': target_point,
            'direction_angle': direction_angle,
            'gap_info': gap_info,
            'strategy': 'tangent'
        }
    
    def get_gap_direction(self, pursuer_pos, evader_pos, prefer_left=True):
        """
        Get the recommended gap direction for the pursuer to navigate around
        the evader's reachability zone.
        
        Args:
            pursuer_pos (tuple): (x, y) position of the pursuer in meters
            evader_pos (tuple): (x, y) position of the evader in meters
            prefer_left (bool): If True, prefer left tangent, else right
        
        Returns:
            dict: A dictionary containing:
                - 'target_point': (x, y) recommended target point
                - 'direction_angle': angle to the target point (radians)
                - 'tangents': tangent point information
        """
        tangents = self.compute_tangent_points(pursuer_pos, evader_pos)
        
        if tangents['inside_circle']:
            # If inside, recommend moving directly away from evader
            dx = pursuer_pos[0] - evader_pos[0]
            dy = pursuer_pos[1] - evader_pos[1]
            angle = math.atan2(dy, dx)
            
            # Target point is along the away direction, outside the circle
            target_x = evader_pos[0] + (self.evader_reach_radius + 1.0) * math.cos(angle)
            target_y = evader_pos[1] + (self.evader_reach_radius + 1.0) * math.sin(angle)
            
            return {
                'target_point': (target_x, target_y),
                'direction_angle': angle,
                'tangents': tangents,
                'strategy': 'escape'
            }
        
        # Choose tangent point based on preference
        if prefer_left:
            target_point = tangents['left_tangent']
        else:
            target_point = tangents['right_tangent']
        
        # Calculate direction to target point
        dx = target_point[0] - pursuer_pos[0]
        dy = target_point[1] - pursuer_pos[1]
        direction_angle = math.atan2(dy, dx)
        
        return {
            'target_point': target_point,
            'direction_angle': direction_angle,
            'tangents': tangents,
            'strategy': 'tangent'
        }
    
    def create_individual_gap_potentials(self, pursuer_pos, evader_pos, pursuer_heading=None,
                                        center_value=0.85, boundary_value=1.0):
        """
        Create INDEPENDENT potential field functions for each detected gap.
        
        Each gap gets its own potential function that evaluates points independently.
        Unlike the unified version, these functions can be evaluated separately.
        
        Args:
            pursuer_pos (tuple): (x, y) position of the pursuer in meters
            evader_pos (tuple): (x, y) position of the evader in meters
            pursuer_heading (float): Pursuer's heading in radians (optional)
            center_value (float): Value along the gap boundary line (default 0.85)
            boundary_value (float): Value at the wedge boundaries (default 1.0)
        
        Returns:
            dict: Dictionary containing:
                - 'gap_potentials': List of independent gap potential dictionaries, each with:
                    - 'gap_id': Index of the gap
                    - 'gap': Full gap information
                    - 'left_wedge': Left wedge function info (if exists)
                    - 'right_wedge': Right wedge function info (if exists)
                    - 'evaluate': Function(x, y) that returns max value across this gap's wedges
                - 'gaps_info': Full gap detection results
                - 'circle': The circumscribing circle info
        """
        # Find all gaps
        gaps_info = self.find_visibility_gaps(pursuer_pos, evader_pos, pursuer_heading)
        
        gap_potentials = []
        
        if not gaps_info['gaps']:
            return {
                'gap_potentials': gap_potentials,
                'gaps_info': gaps_info,
                'circle': gaps_info['circle']
            }
        
        for gap_idx, gap in enumerate(gaps_info['gaps']):
            gap_potential = {
                'gap_id': gap_idx,
                'gap': gap,
                'left_wedge': None,
                'right_wedge': None
            }
            
            wedge_evaluators = []
            
            # Create left wedge function
            if gap.get('left_boundary_point') and gap.get('left_wedge_out_angle'):
                left_pivot = gap['left_boundary_point']
                left_gap_angle = gap['start_angle']
                left_wedge_angle = gap['left_wedge_out_angle']
                
                left_evaluator = self._make_wedge_evaluator(
                    left_pivot, left_gap_angle, left_wedge_angle, 
                    center_value, boundary_value
                )
                
                gap_potential['left_wedge'] = {
                    'pivot_point': left_pivot,
                    'center_angle': left_gap_angle,
                    'wedge_angle': left_wedge_angle,
                    'evaluate': left_evaluator
                }
                wedge_evaluators.append(left_evaluator)
            
            # Create right wedge function
            if gap.get('right_boundary_point') and gap.get('right_wedge_out_angle'):
                right_pivot = gap['right_boundary_point']
                right_gap_angle = gap['end_angle']
                right_wedge_angle = gap['right_wedge_out_angle']
                
                right_evaluator = self._make_wedge_evaluator(
                    right_pivot, right_gap_angle, right_wedge_angle,
                    center_value, boundary_value, is_right=True
                )
                
                gap_potential['right_wedge'] = {
                    'pivot_point': right_pivot,
                    'center_angle': right_gap_angle,
                    'wedge_angle': right_wedge_angle,
                    'evaluate': right_evaluator
                }
                wedge_evaluators.append(right_evaluator)
            
            # Create combined evaluator for this gap (max of its wedges)
            def make_gap_evaluator(evaluators):
                def evaluate(x, y):
                    if not evaluators:
                        return 0.0
                    return max(ev(x, y) for ev in evaluators)
                return evaluate
            
            gap_potential['evaluate'] = make_gap_evaluator(wedge_evaluators)
            gap_potentials.append(gap_potential)
        
        return {
            'gap_potentials': gap_potentials,
            'gaps_info': gaps_info,
            'circle': gaps_info['circle']
        }
    
    def _make_wedge_evaluator(self, pivot, gap_angle, wedge_angle, center_value, boundary_value, is_right=False):
        """Helper method to create a wedge evaluator function."""
        
        def evaluate(x, y):
            # Calculate angle from pivot point to query point
            dx = x - pivot[0]
            dy = y - pivot[1]
            
            if abs(dx) < 1e-9 and abs(dy) < 1e-9:
                return 0.0
            
            point_angle = math.atan2(dy, dx)
            
            # Normalize angles to [-pi, pi]
            def normalize_angle(angle):
                while angle > math.pi:
                    angle -= 2 * math.pi
                while angle < -math.pi:
                    angle += 2 * math.pi
                return angle
            
            point_angle = normalize_angle(point_angle)
            gap_ang = normalize_angle(gap_angle)
            wedge_ang = normalize_angle(wedge_angle)
            
            # Calculate angular difference
            if is_right:
                angular_diff = (gap_ang - wedge_ang) % (2 * math.pi)
            else:
                angular_diff = (wedge_ang - gap_ang) % (2 * math.pi)
            
            # Determine start and end angles for the wedge sector
            if angular_diff > math.pi:
                if is_right:
                    start_angle = gap_ang
                    end_angle = wedge_ang
                    reverse_interpolation = False
                else:
                    start_angle = wedge_ang
                    end_angle = gap_ang
                    reverse_interpolation = True
                angular_diff = 2 * math.pi - angular_diff
            else:
                if is_right:
                    start_angle = wedge_ang
                    end_angle = gap_ang
                    reverse_interpolation = True
                else:
                    start_angle = gap_ang
                    end_angle = wedge_ang
                    reverse_interpolation = False
            
            # Normalize to [0, 2*pi) for sector checking
            start_norm = start_angle % (2 * math.pi)
            end_norm = end_angle % (2 * math.pi)
            point_norm = point_angle % (2 * math.pi)
            
            # Check if point is in sector and calculate interpolation parameter
            if start_norm <= end_norm:
                if not (start_norm <= point_norm <= end_norm):
                    return 0.0
                t = (point_norm - start_norm) / (end_norm - start_norm) if (end_norm - start_norm) > 1e-9 else 0
            else:
                # Sector wraps around 0/2π
                if point_norm >= start_norm:
                    total_angle = (2 * math.pi - start_norm) + end_norm
                    t = (point_norm - start_norm) / total_angle if total_angle > 1e-9 else 0
                elif point_norm <= end_norm:
                    total_angle = (2 * math.pi - start_norm) + end_norm
                    t = ((2 * math.pi - start_norm) + point_norm) / total_angle if total_angle > 1e-9 else 0
                else:
                    return 0.0
            
            # Interpolate value
            if reverse_interpolation:
                value = boundary_value + t * (center_value - boundary_value)
            else:
                value = center_value + t * (boundary_value - center_value)
            
            return value
        
        return evaluate
    
    def create_gap_potential_functions(self, pursuer_pos, evader_pos, pursuer_heading=None, 
                                      center_value=0.85, boundary_value=1.0):
        """
        Create potential field functions for each detected gap.
        
        DEPRECATED: Use create_individual_gap_potentials() for independent gap evaluation.
        
        For each gap, creates a function that:
        - Returns center_value (default 0.85) along the green gap boundary line (from gap point to circle)
        - Increases to boundary_value (1.0) as you rotate toward the dark cyan wedge lines
        - Returns 0.0 for points outside the wedge regions
        
        The rotation is pivoted at the gap boundary points (obstacle edges), not the pursuer.
        Creates separate wedge functions for left and right boundaries of each gap.
        
        Args:
            pursuer_pos (tuple): (x, y) position of the pursuer in meters
            evader_pos (tuple): (x, y) position of the evader in meters
            pursuer_heading (float): Pursuer's heading in radians (optional)
            center_value (float): Value along the gap boundary line (default 0.85)
            boundary_value (float): Value at the wedge boundaries (default 1.0)
        
        Returns:
            dict: Dictionary containing:
                - 'gap_functions': List of gap function dictionaries, each with:
                    - 'gap_id': Index of the gap
                    - 'side': 'left' or 'right' boundary
                    - 'evaluate': Function that takes (x, y) and returns potential value
                    - 'pivot_point': The gap boundary point where rotation is pivoted
                    - 'center_angle': Angle of the gap boundary line (green)
                    - 'wedge_angle': Angle of the wedge boundary (dark cyan)
                - 'gaps_info': Full gap detection results
                - 'circle': The circumscribing circle info
        """
        # Find all gaps
        gaps_info = self.find_visibility_gaps(pursuer_pos, evader_pos, pursuer_heading)
        
        gap_functions = []
        
        if not gaps_info['gaps']:
            return {
                'gap_functions': gap_functions,
                'gaps_info': gaps_info,
                'circle': gaps_info['circle']
            }
        
        for gap_idx, gap in enumerate(gaps_info['gaps']):
            # Create functions for left boundary wedge
            if gap.get('left_boundary_point') and gap.get('left_wedge_out_angle'):
                left_pivot = gap['left_boundary_point']
                left_gap_angle = gap['start_angle']  # Green line angle
                left_wedge_angle = gap['left_wedge_out_angle']  # Dark cyan line angle
                
                def make_left_evaluator(pivot, gap_angle, wedge_angle, c_val, b_val):
                    def evaluate(x, y):
                        # Calculate angle from pivot point to query point
                        dx = x - pivot[0]
                        dy = y - pivot[1]
                        
                        if abs(dx) < 1e-9 and abs(dy) < 1e-9:
                            return 0.0
                        
                        point_angle = math.atan2(dy, dx)
                        
                        # Normalize angles to [-pi, pi] for consistent comparisons
                        def normalize_angle(angle):
                            while angle > math.pi:
                                angle -= 2 * math.pi
                            while angle < -math.pi:
                                angle += 2 * math.pi
                            return angle
                        
                        point_angle = normalize_angle(point_angle)
                        gap_ang = normalize_angle(gap_angle)
                        wedge_ang = normalize_angle(wedge_angle)
                        
                        # Calculate angular difference between gap and wedge angles
                        angular_diff = (wedge_ang - gap_ang) % (2 * math.pi)
                        
                        # If the difference is greater than pi, use the shorter arc
                        if angular_diff > math.pi:
                            # Swap to get the shorter arc in the opposite direction
                            start_angle = wedge_ang
                            end_angle = gap_ang
                            angular_diff = 2 * math.pi - angular_diff
                            # For interpolation: at start (wedge) = b_val, at end (gap) = c_val
                            reverse_interpolation = True
                        else:
                            start_angle = gap_ang
                            end_angle = wedge_ang
                            # For interpolation: at start (gap) = c_val, at end (wedge) = b_val
                            reverse_interpolation = False
                        
                        # Normalize to [0, 2*pi) for sector checking
                        start_norm = start_angle % (2 * math.pi)
                        end_norm = end_angle % (2 * math.pi)
                        point_norm = point_angle % (2 * math.pi)
                        
                        # Calculate angular position within sector
                        if start_norm <= end_norm:
                            # Normal case: sector doesn't wrap around
                            if start_norm <= point_norm <= end_norm:
                                # Calculate normalized position [0, 1] from start to end
                                t = (point_norm - start_norm) / (end_norm - start_norm) if (end_norm - start_norm) > 1e-9 else 0
                            else:
                                return 0.0  # Outside wedge
                        else:
                            # Sector wraps around 0/2π
                            if point_norm >= start_norm:
                                # Point is in the first part (before wrap)
                                total_angle = (2 * math.pi - start_norm) + end_norm
                                point_offset = point_norm - start_norm
                                t = point_offset / total_angle if total_angle > 1e-9 else 0
                            elif point_norm <= end_norm:
                                # Point is in the second part (after wrap)
                                total_angle = (2 * math.pi - start_norm) + end_norm
                                point_offset = (2 * math.pi - start_norm) + point_norm
                                t = point_offset / total_angle if total_angle > 1e-9 else 0
                            else:
                                return 0.0  # Outside wedge
                        
                        # Interpolate value based on position
                        if reverse_interpolation:
                            # From wedge (b_val) to gap (c_val)
                            value = b_val + t * (c_val - b_val)
                        else:
                            # From gap (c_val) to wedge (b_val)
                            value = c_val + t * (b_val - c_val)
                        
                        return value
                    
                    return evaluate
                
                evaluator = make_left_evaluator(left_pivot, left_gap_angle, left_wedge_angle, 
                                               center_value, boundary_value)
                
                gap_functions.append({
                    'gap_id': gap_idx,
                    'side': 'left',
                    'evaluate': evaluator,
                    'pivot_point': left_pivot,
                    'center_angle': left_gap_angle,
                    'wedge_angle': left_wedge_angle,
                    'gap': gap
                })
            
            # Create functions for right boundary wedge
            if gap.get('right_boundary_point') and gap.get('right_wedge_out_angle'):
                right_pivot = gap['right_boundary_point']
                right_gap_angle = gap['end_angle']  # Green line angle
                right_wedge_angle = gap['right_wedge_out_angle']  # Dark cyan line angle
                
                def make_right_evaluator(pivot, gap_angle, wedge_angle, c_val, b_val):
                    def evaluate(x, y):
                        # Calculate angle from pivot point to query point
                        dx = x - pivot[0]
                        dy = y - pivot[1]
                        
                        if abs(dx) < 1e-9 and abs(dy) < 1e-9:
                            return 0.0
                        
                        point_angle = math.atan2(dy, dx)
                        
                        # Normalize angles to [-pi, pi] for consistent comparisons
                        def normalize_angle(angle):
                            while angle > math.pi:
                                angle -= 2 * math.pi
                            while angle < -math.pi:
                                angle += 2 * math.pi
                            return angle
                        
                        point_angle = normalize_angle(point_angle)
                        gap_ang = normalize_angle(gap_angle)
                        wedge_ang = normalize_angle(wedge_angle)
                        
                        # Calculate angular difference between wedge and gap angles
                        angular_diff = (gap_ang - wedge_ang) % (2 * math.pi)
                        
                        # If the difference is greater than pi, use the shorter arc
                        if angular_diff > math.pi:
                            # Swap to get the shorter arc in the opposite direction
                            start_angle = gap_ang
                            end_angle = wedge_ang
                            angular_diff = 2 * math.pi - angular_diff
                            # For interpolation: at start (gap) = c_val, at end (wedge) = b_val
                            reverse_interpolation = False
                        else:
                            start_angle = wedge_ang
                            end_angle = gap_ang
                            # For interpolation: at start (wedge) = b_val, at end (gap) = c_val
                            reverse_interpolation = True
                        
                        # Normalize to [0, 2*pi) for sector checking
                        start_norm = start_angle % (2 * math.pi)
                        end_norm = end_angle % (2 * math.pi)
                        point_norm = point_angle % (2 * math.pi)
                        
                        # Calculate angular position within sector
                        if start_norm <= end_norm:
                            # Normal case: sector doesn't wrap around
                            if start_norm <= point_norm <= end_norm:
                                # Calculate normalized position [0, 1] from start to end
                                t = (point_norm - start_norm) / (end_norm - start_norm) if (end_norm - start_norm) > 1e-9 else 0
                            else:
                                return 0.0  # Outside wedge
                        else:
                            # Sector wraps around 0/2π
                            if point_norm >= start_norm:
                                # Point is in the first part (before wrap)
                                total_angle = (2 * math.pi - start_norm) + end_norm
                                point_offset = point_norm - start_norm
                                t = point_offset / total_angle if total_angle > 1e-9 else 0
                            elif point_norm <= end_norm:
                                # Point is in the second part (after wrap)
                                total_angle = (2 * math.pi - start_norm) + end_norm
                                point_offset = (2 * math.pi - start_norm) + point_norm
                                t = point_offset / total_angle if total_angle > 1e-9 else 0
                            else:
                                return 0.0  # Outside wedge
                        
                        # Interpolate value based on position
                        if reverse_interpolation:
                            # From wedge (b_val) to gap (c_val)
                            value = b_val + t * (c_val - b_val)
                        else:
                            # From gap (c_val) to wedge (b_val)
                            value = c_val + t * (b_val - c_val)
                        
                        return value
                    
                    return evaluate
                
                evaluator = make_right_evaluator(right_pivot, right_gap_angle, right_wedge_angle,
                                                 center_value, boundary_value)
                
                gap_functions.append({
                    'gap_id': gap_idx,
                    'side': 'right',
                    'evaluate': evaluator,
                    'pivot_point': right_pivot,
                    'center_angle': right_gap_angle,
                    'wedge_angle': right_wedge_angle,
                    'gap': gap
                })
        
        return {
            'gap_functions': gap_functions,
            'gaps_info': gaps_info,
            'circle': gaps_info['circle']
        }
    
    def evaluate_point_in_gaps(self, point, gap_functions_result):
        """
        Evaluate a point against all gap potential functions and return the maximum value.
        
        Args:
            point (tuple): (x, y) point to evaluate in meters
            gap_functions_result (dict): Result from create_gap_potential_functions()
        
        Returns:
            dict: Dictionary containing:
                - 'max_value': Maximum potential value across all gaps
                - 'best_gap_id': ID of the gap that gave the maximum value (None if all are 0)
                - 'all_values': List of values from each gap function
        """
        x, y = point
        
        # Support both old and new structure for backward compatibility
        if 'gap_potentials' in gap_functions_result:
            # New structure: independent gap potentials
            gap_potentials = gap_functions_result['gap_potentials']
            
            if not gap_potentials:
                return {
                    'max_value': 0.0,
                    'best_gap_id': None,
                    'all_values': []
                }
            
            all_values = []
            max_value = 0.0
            best_gap_id = None
            
            for gap_potential in gap_potentials:
                value = gap_potential['evaluate'](x, y)
                all_values.append({
                    'gap_id': gap_potential['gap_id'],
                    'value': value
                })
                
                if value > max_value:
                    max_value = value
                    best_gap_id = gap_potential['gap_id']
            
            return {
                'max_value': max_value,
                'best_gap_id': best_gap_id,
                'all_values': all_values
            }
        
        else:
            # Old structure: gap_functions (deprecated but still supported)
            gap_functions = gap_functions_result['gap_functions']
            
            if not gap_functions:
                return {
                    'max_value': 0.0,
                    'best_gap_id': None,
                    'all_values': []
                }
            
            all_values = []
            max_value = 0.0
            best_gap_id = None
            
            for gap_func in gap_functions:
                value = gap_func['evaluate'](x, y)
                all_values.append({
                    'gap_id': gap_func['gap_id'],
                    'value': value
                })
                
                if value > max_value:
                    max_value = value
                    best_gap_id = gap_func['gap_id']
            
            return {
                'max_value': max_value,
                'best_gap_id': best_gap_id,
                'all_values': all_values
            }
    
    def create_unified_potential_function(self, pursuer_pos, evader_pos, pursuer_heading=None,
                                          center_value=0.85, boundary_value=1.0):
        """
        Create a single unified potential field function that returns the maximum value
        across all gap wedge functions.
        
        For any point (x, y):
        - Returns a value between 0.85 and 1.0 if the point is inside any wedge
        - Returns 0.0 if the point is outside all wedges
        
        Args:
            pursuer_pos (tuple): (x, y) position of the pursuer in meters
            evader_pos (tuple): (x, y) position of the evader in meters
            pursuer_heading (float): Pursuer's heading in radians (optional)
            center_value (float): Value along the gap boundary line (default 0.85)
            boundary_value (float): Value at the wedge boundaries (default 1.0)
        
        Returns:
            function: A callable function(x, y) that returns the potential value at that point
        """
        gap_functions_result = self.create_gap_potential_functions(
            pursuer_pos, evader_pos, pursuer_heading, center_value, boundary_value
        )
        
        gap_functions = gap_functions_result['gap_functions']
        
        def potential_field(x, y):
            """Evaluate potential field at (x, y), returns max across all wedges or 0"""
            if not gap_functions:
                return 0.0
            
            max_value = 0.0
            for gap_func in gap_functions:
                value = gap_func['evaluate'](x, y)
                if value > max_value:
                    max_value = value
            
            return max_value
        
        potential_field.gap_functions_result = gap_functions_result
        potential_field.num_wedges = len(gap_functions)
        
        return potential_field
    
    def sample_gap_potential_field(self, gap_functions_result, resolution=0.1):
        """
        Sample the gap potential field on a grid for visualization or analysis.
        
        Args:
            gap_functions_result (dict): Result from create_gap_potential_functions()
            resolution (float): Grid resolution in meters (default 0.1m = 10cm)
        
        Returns:
            dict: Dictionary containing:
                - 'grid_points': List of (x, y) grid points
                - 'values': List of potential values at each grid point
                - 'max_value': Maximum value in the field
                - 'extent': (min_x, max_x, min_y, max_y) extent of the grid
        """
        circle = gap_functions_result['circle']
        cx, cy = circle['center']
        radius = circle['radius']
        
        # Create grid around the circle
        min_x = cx - radius - 1.0
        max_x = cx + radius + 1.0
        min_y = cy - radius - 1.0
        max_y = cy + radius + 1.0
        
        grid_points = []
        values = []
        max_value = 0.0
        
        y = min_y
        while y <= max_y:
            x = min_x
            while x <= max_x:
                point = (x, y)
                result = self.evaluate_point_in_gaps(point, gap_functions_result)
                
                grid_points.append(point)
                values.append(result['max_value'])
                max_value = max(max_value, result['max_value'])
                
                x += resolution
            y += resolution
        
        return {
            'grid_points': grid_points,
            'values': values,
            'max_value': max_value,
            'extent': (min_x, max_x, min_y, max_y)
        }
