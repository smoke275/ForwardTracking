#include "gap_potential_core.hpp"
#include <iostream>
#include <limits>
#include <algorithm>
#include <cmath>

namespace gap_potential {

const double PI = M_PI;
const double TWO_PI = 2.0 * M_PI;
const double EPSILON = 1e-9;

// Polygon methods
bool Polygon::contains(double x, double y) const {
    if (vertices.size() < 3) return false;
    
    // Ray casting algorithm
    int crossings = 0;
    int n = vertices.size();
    
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        
        double x1 = vertices[i].x;
        double y1 = vertices[i].y;
        double x2 = vertices[j].x;
        double y2 = vertices[j].y;
        
        // Check if ray crosses edge
        if ((y1 <= y && y < y2) || (y2 <= y && y < y1)) {
            double x_intersect = x1 + (y - y1) * (x2 - x1) / (y2 - y1);
            if (x < x_intersect) {
                crossings++;
            }
        }
    }
    
    return (crossings % 2) == 1;
}

bool Polygon::intersectsBox(double minX, double minY, double maxX, double maxY) const {
    // Check if any vertex is inside the box
    for (const auto& v : vertices) {
        if (v.x >= minX && v.x <= maxX && v.y >= minY && v.y <= maxY) {
            return true;
        }
    }
    
    // Check if box corners are inside polygon
    if (contains(minX, minY) || contains(maxX, minY) ||
        contains(minX, maxY) || contains(maxX, maxY)) {
        return true;
    }
    
    // Check if any edge intersects box edges
    // (Simplified check - could be more thorough)
    return true;  // Conservative: assume intersection
}

Polygon Polygon::clipToBox(double minX, double minY, double maxX, double maxY) const {
    // Simplified implementation - just return original if it intersects
    // A full implementation would use Sutherland-Hodgman algorithm
    if (intersectsBox(minX, minY, maxX, maxY)) {
        return *this;
    }
    return Polygon();  // Empty polygon if no intersection
}

// GapPotentialField constructor
GapPotentialField::GapPotentialField(double evader_reachability_radius)
    : evader_reach_radius_(evader_reachability_radius) {
}

void GapPotentialField::setObstacles(const std::vector<Polygon>& obstacles) {
    obstacles_ = obstacles;
}

void GapPotentialField::updateEvaderRadius(double new_radius) {
    evader_reach_radius_ = new_radius;
}

double GapPotentialField::normalizeAngle(double angle) {
    while (angle > PI) angle -= TWO_PI;
    while (angle < -PI) angle += TWO_PI;
    return angle;
}

double GapPotentialField::normalizeAngleToRange(double angle, double base) {
    while (angle < base) angle += TWO_PI;
    while (angle >= base + TWO_PI) angle -= TWO_PI;
    return angle;
}

CircleInfo GapPotentialField::computeCircumscribingCircle(
    const Point2D& pursuer_pos, const Point2D& evader_pos) const {
    
    CircleInfo result;
    
    double dx = evader_pos.x - pursuer_pos.x;
    double dy = evader_pos.y - pursuer_pos.y;
    double distance = std::sqrt(dx * dx + dy * dy);
    double angle = std::atan2(dy, dx);
    
    result.center = pursuer_pos;
    result.radius = distance + evader_reach_radius_;
    result.pursuer_to_evader_distance = distance;
    result.pursuer_to_evader_angle = angle;
    
    return result;
}

TangentInfo GapPotentialField::computeTangentPoints(
    const Point2D& pursuer_pos, const Point2D& evader_pos) const {
    
    TangentInfo result;
    result.circle = computeCircumscribingCircle(pursuer_pos, evader_pos);
    
    double d = result.circle.pursuer_to_evader_distance;
    double radius = evader_reach_radius_;
    
    // Check if pursuer is inside the evader's reachability circle
    if (d < radius) {
        result.inside_circle = true;
        return result;
    }
    
    result.inside_circle = false;
    double base_angle = result.circle.pursuer_to_evader_angle;
    double tangent_angle = std::asin(radius / d);
    
    // Left tangent (counter-clockwise)
    double left_angle = base_angle + tangent_angle;
    
    // Right tangent (clockwise)
    double right_angle = base_angle - tangent_angle;
    
    // Tangent points on the evader's reachability circle
    result.left_tangent.x = evader_pos.x + radius * std::cos(left_angle + PI/2);
    result.left_tangent.y = evader_pos.y + radius * std::sin(left_angle + PI/2);
    
    result.right_tangent.x = evader_pos.x + radius * std::cos(right_angle - PI/2);
    result.right_tangent.y = evader_pos.y + radius * std::sin(right_angle - PI/2);
    
    result.tangent_angle = tangent_angle;
    
    return result;
}

std::vector<Polygon> GapPotentialField::clipObstaclesToCircle(
    const Point2D& circle_center, double circle_radius) const {
    
    std::vector<Polygon> clipped;
    
    double minX = circle_center.x - circle_radius;
    double minY = circle_center.y - circle_radius;
    double maxX = circle_center.x + circle_radius;
    double maxY = circle_center.y + circle_radius;
    
    for (const auto& obstacle : obstacles_) {
        if (obstacle.intersectsBox(minX, minY, maxX, maxY)) {
            Polygon clipped_obs = obstacle.clipToBox(minX, minY, maxX, maxY);
            if (!clipped_obs.vertices.empty()) {
                clipped.push_back(clipped_obs);
            }
        }
    }
    
    return clipped;
}

bool GapPotentialField::checkLineIntersectsObstacle(
    const Point2D& start, const Point2D& end,
    const Polygon& obstacle,
    Point2D& intersection_point,
    double& intersection_distance) const {
    
    if (obstacle.vertices.size() < 2) return false;
    
    double min_dist = std::numeric_limits<double>::infinity();
    bool found_intersection = false;
    Point2D closest_point;
    
    int n = obstacle.vertices.size();
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        
        const Point2D& p1 = obstacle.vertices[i];
        const Point2D& p2 = obstacle.vertices[j];
        
        // Line segment intersection using parametric form
        double dx1 = end.x - start.x;
        double dy1 = end.y - start.y;
        double dx2 = p2.x - p1.x;
        double dy2 = p2.y - p1.y;
        
        double denom = dx1 * dy2 - dy1 * dx2;
        
        if (std::abs(denom) < EPSILON) continue;  // Parallel lines
        
        double t1 = ((p1.x - start.x) * dy2 - (p1.y - start.y) * dx2) / denom;
        double t2 = ((p1.x - start.x) * dy1 - (p1.y - start.y) * dx1) / denom;
        
        // Check if intersection occurs within both segments
        if (t1 >= 0 && t1 <= 1 && t2 >= 0 && t2 <= 1) {
            Point2D int_point;
            int_point.x = start.x + t1 * dx1;
            int_point.y = start.y + t1 * dy1;
            
            double dist = start.distanceTo(int_point);
            
            if (dist < min_dist) {
                min_dist = dist;
                closest_point = int_point;
                found_intersection = true;
            }
        }
    }
    
    if (found_intersection) {
        intersection_point = closest_point;
        intersection_distance = min_dist;
        return true;
    }
    
    return false;
}

WedgeEvaluator GapPotentialField::createWedgeEvaluator(
    const Point2D& pivot, double gap_angle, double wedge_angle,
    double center_value, double boundary_value, bool is_right) const {
    
    return [pivot, gap_angle, wedge_angle, center_value, boundary_value, is_right](double x, double y) -> double {
        // Calculate angle from pivot point to query point
        double dx = x - pivot.x;
        double dy = y - pivot.y;
        
        if (std::abs(dx) < EPSILON && std::abs(dy) < EPSILON) {
            return 0.0;
        }
        
        double point_angle = std::atan2(dy, dx);
        
        // Normalize angles to [-pi, pi]
        auto normalize = [](double angle) {
            while (angle > PI) angle -= TWO_PI;
            while (angle < -PI) angle += TWO_PI;
            return angle;
        };
        
        point_angle = normalize(point_angle);
        double gap_ang = normalize(gap_angle);
        double wedge_ang = normalize(wedge_angle);
        
        // Calculate angular difference
        double angular_diff;
        if (is_right) {
            angular_diff = std::fmod(gap_ang - wedge_ang + TWO_PI, TWO_PI);
        } else {
            angular_diff = std::fmod(wedge_ang - gap_ang + TWO_PI, TWO_PI);
        }
        
        // Determine start and end angles for the wedge sector
        double start_angle, end_angle;
        bool reverse_interpolation;
        
        if (angular_diff > PI) {
            if (is_right) {
                start_angle = gap_ang;
                end_angle = wedge_ang;
                reverse_interpolation = false;
            } else {
                start_angle = wedge_ang;
                end_angle = gap_ang;
                reverse_interpolation = true;
            }
            angular_diff = TWO_PI - angular_diff;
        } else {
            if (is_right) {
                start_angle = wedge_ang;
                end_angle = gap_ang;
                reverse_interpolation = true;
            } else {
                start_angle = gap_ang;
                end_angle = wedge_ang;
                reverse_interpolation = false;
            }
        }
        
        // Normalize to [0, 2*pi) for sector checking
        double start_norm = std::fmod(start_angle + TWO_PI, TWO_PI);
        double end_norm = std::fmod(end_angle + TWO_PI, TWO_PI);
        double point_norm = std::fmod(point_angle + TWO_PI, TWO_PI);
        
        // Check if point is in sector and calculate interpolation parameter
        double t;
        if (start_norm <= end_norm) {
            if (!(point_norm >= start_norm && point_norm <= end_norm)) {
                return 0.0;
            }
            t = (end_norm - start_norm) > EPSILON ? 
                (point_norm - start_norm) / (end_norm - start_norm) : 0.0;
        } else {
            // Sector wraps around 0/2π
            if (point_norm >= start_norm) {
                double total_angle = (TWO_PI - start_norm) + end_norm;
                t = total_angle > EPSILON ? (point_norm - start_norm) / total_angle : 0.0;
            } else if (point_norm <= end_norm) {
                double total_angle = (TWO_PI - start_norm) + end_norm;
                t = total_angle > EPSILON ? 
                    ((TWO_PI - start_norm) + point_norm) / total_angle : 0.0;
            } else {
                return 0.0;
            }
        }
        
        // Interpolate value
        double value;
        if (reverse_interpolation) {
            value = boundary_value + t * (center_value - boundary_value);
        } else {
            value = center_value + t * (boundary_value - center_value);
        }
        
        return value;
    };
}

VisibilityGapsResult GapPotentialField::findVisibilityGaps(
    const Point2D& pursuer_pos, const Point2D& evader_pos,
    double pursuer_heading, bool use_heading, int num_rays) {
    
    VisibilityGapsResult result;
    
    // Compute circumscribing circle
    result.circle = computeCircumscribingCircle(pursuer_pos, evader_pos);
    
    // Compute tangent points
    TangentInfo tangents = computeTangentPoints(pursuer_pos, evader_pos);
    
    // Clip obstacles
    result.clipped_obstacles = clipObstaclesToCircle(
        result.circle.center, result.circle.radius);
    
    // Determine angular sector
    double min_angle, max_angle;
    
    if (tangents.inside_circle) {
        min_angle = 0.0;
        max_angle = TWO_PI;
    } else {
        double left_angle = std::atan2(
            tangents.left_tangent.y - pursuer_pos.y,
            tangents.left_tangent.x - pursuer_pos.x);
        double right_angle = std::atan2(
            tangents.right_tangent.y - pursuer_pos.y,
            tangents.right_tangent.x - pursuer_pos.x);
        
        left_angle = std::fmod(left_angle + TWO_PI, TWO_PI);
        right_angle = std::fmod(right_angle + TWO_PI, TWO_PI);
        
        min_angle = right_angle;
        max_angle = left_angle;
        
        if (max_angle < min_angle) {
            max_angle += TWO_PI;
        }
    }
    
    // Limit to forward hemisphere if heading is provided
    if (use_heading) {
        double effective_heading = std::fmod(pursuer_heading + TWO_PI, TWO_PI);
        double forward_min = effective_heading - PI / 2;
        double forward_max = effective_heading + PI / 2;
        
        double current_min = normalizeAngleToRange(min_angle, forward_min);
        double current_max = normalizeAngleToRange(max_angle, forward_min);
        
        if (current_max < current_min) {
            current_max += TWO_PI;
        }
        
        min_angle = std::max(current_min, forward_min);
        max_angle = std::min(current_max, forward_max);
        
        if (min_angle >= max_angle) {
            min_angle = forward_min;
            max_angle = forward_max;
        }
    }
    
    result.angular_sector = {min_angle, max_angle};
    
    // Sample angles
    double sector_width = max_angle - min_angle;
    int num_samples = std::max(10, static_cast<int>(num_rays * sector_width / TWO_PI));
    
    std::vector<double> angles;
    std::vector<double> ray_distances;
    std::vector<Point2D> ray_endpoints;
    
    for (int i = 0; i <= num_samples; i++) {
        double angle = min_angle + sector_width * i / num_samples;
        angles.push_back(angle);
        
        // Target point on circle
        Point2D target;
        target.x = result.circle.center.x + result.circle.radius * std::cos(angle);
        target.y = result.circle.center.y + result.circle.radius * std::sin(angle);
        
        double target_dist = pursuer_pos.distanceTo(target);
        
        // Check for obstacles
        bool is_blocked = false;
        double ray_dist = target_dist;
        Point2D ray_endpoint = target;
        
        // Check if target is inside obstacle
        for (const auto& obstacle : result.clipped_obstacles) {
            if (obstacle.contains(target.x, target.y)) {
                is_blocked = true;
                break;
            }
        }
        
        // Check ray intersection with obstacles
        if (!is_blocked) {
            double closest_dist = std::numeric_limits<double>::infinity();
            
            for (const auto& obstacle : result.clipped_obstacles) {
                Point2D int_point;
                double int_dist;
                
                if (checkLineIntersectsObstacle(pursuer_pos, target, obstacle, 
                                               int_point, int_dist)) {
                    if (int_dist < target_dist - 0.001 && int_dist < closest_dist) {
                        is_blocked = true;
                        closest_dist = int_dist;
                        ray_dist = int_dist;
                        ray_endpoint = int_point;
                    }
                }
            }
        }
        
        ray_distances.push_back(ray_dist);
        ray_endpoints.push_back(ray_endpoint);
    }
    
    result.angles_checked = angles;
    
    // Detect gaps using adaptive threshold
    int num_angles = angles.size();
    
    if (num_angles < 3) {
        result.num_gaps = 0;
        return result;
    }
    
    // Calculate adaptive threshold
    std::vector<double> abs_diffs;
    for (int i = 1; i < num_angles; i++) {
        double diff = std::abs(ray_distances[i] - ray_distances[i-1]);
        abs_diffs.push_back(diff);
    }
    
    double mean_diff = 0.0;
    for (double d : abs_diffs) mean_diff += d;
    mean_diff /= abs_diffs.size();
    
    double variance = 0.0;
    for (double d : abs_diffs) {
        variance += (d - mean_diff) * (d - mean_diff);
    }
    variance /= abs_diffs.size();
    double std_diff = std::sqrt(variance);
    
    double adaptive_threshold = mean_diff + 1.5 * std_diff;
    adaptive_threshold = std::max(0.2, std::min(2.0, adaptive_threshold));
    result.adaptive_threshold = adaptive_threshold;
    
    // Detect gaps
    bool in_gap = false;
    int gap_start_idx = -1;
    double wedge_rotation = PI / 12.0;  // ~15 degrees
    
    for (int i = 1; i < num_angles; i++) {
        double dist_change = ray_distances[i] - ray_distances[i-1];
        
        // Start of gap
        if (!in_gap && dist_change > adaptive_threshold) {
            if (ray_distances[i] > ray_distances[i-1] * 1.3) {
                in_gap = true;
                gap_start_idx = i;
            }
        }
        // End of gap
        else if (in_gap && dist_change < -adaptive_threshold) {
            if (ray_distances[i] < ray_distances[i-1] * 0.77) {
                int gap_end_idx = i;
                
                if (gap_end_idx - gap_start_idx >= 4) {
                    Gap gap;
                    gap.start_angle = angles[gap_start_idx];
                    gap.end_angle = angles[gap_end_idx];
                    gap.angular_width = gap.end_angle - gap.start_angle;
                    if (gap.angular_width < 0) gap.angular_width += TWO_PI;
                    
                    // Calculate quality
                    double avg_gap_dist = 0.0;
                    for (int j = gap_start_idx; j <= gap_end_idx; j++) {
                        avg_gap_dist += ray_distances[j];
                    }
                    avg_gap_dist /= (gap_end_idx - gap_start_idx + 1);
                    
                    double surrounding_dist = (ray_distances[std::max(0, gap_start_idx-1)] + 
                                              ray_distances[std::min(num_angles-1, gap_end_idx+1)]) / 2.0;
                    
                    double gap_depth_ratio = surrounding_dist > 0.01 ? 
                                            avg_gap_dist / surrounding_dist : 1.0;
                    double gap_depth_absolute = avg_gap_dist - surrounding_dist;
                    
                    gap.quality = gap_depth_ratio;
                    
                    // Filter gaps
                    if (gap.angular_width > 0.035 && gap_depth_ratio >= 1.2 && 
                        gap_depth_absolute >= 0.3) {
                        
                        gap.center_angle = (gap.start_angle + gap.end_angle) / 2.0;
                        if (gap.end_angle < gap.start_angle) {
                            gap.center_angle = std::fmod((gap.start_angle + gap.end_angle + TWO_PI) / 2.0, TWO_PI);
                        }
                        
                        gap.center_point.x = result.circle.center.x + 
                                            result.circle.radius * std::cos(gap.center_angle);
                        gap.center_point.y = result.circle.center.y + 
                                            result.circle.radius * std::sin(gap.center_angle);
                        
                        // Boundary points
                        if (gap_start_idx > 0) {
                            gap.left_boundary_point = ray_endpoints[gap_start_idx - 1];
                            gap.has_left_boundary = true;
                        }
                        
                        gap.right_boundary_point = ray_endpoints[gap_end_idx];
                        gap.has_right_boundary = true;
                        
                        // Wedge points
                        double left_wedge_in_angle = gap.start_angle + wedge_rotation;
                        gap.left_wedge_in_point.x = result.circle.center.x + 
                                                    result.circle.radius * std::cos(left_wedge_in_angle);
                        gap.left_wedge_in_point.y = result.circle.center.y + 
                                                    result.circle.radius * std::sin(left_wedge_in_angle);
                        gap.left_wedge_in_angle = left_wedge_in_angle;
                        
                        double left_wedge_out_angle = gap.start_angle - wedge_rotation;
                        gap.left_wedge_out_point.x = result.circle.center.x + 
                                                     result.circle.radius * std::cos(left_wedge_out_angle);
                        gap.left_wedge_out_point.y = result.circle.center.y + 
                                                     result.circle.radius * std::sin(left_wedge_out_angle);
                        gap.left_wedge_out_angle = left_wedge_out_angle;
                        
                        double right_wedge_in_angle = gap.end_angle - wedge_rotation;
                        gap.right_wedge_in_point.x = result.circle.center.x + 
                                                     result.circle.radius * std::cos(right_wedge_in_angle);
                        gap.right_wedge_in_point.y = result.circle.center.y + 
                                                     result.circle.radius * std::sin(right_wedge_in_angle);
                        gap.right_wedge_in_angle = right_wedge_in_angle;
                        
                        double right_wedge_out_angle = gap.end_angle + wedge_rotation;
                        gap.right_wedge_out_point.x = result.circle.center.x + 
                                                      result.circle.radius * std::cos(right_wedge_out_angle);
                        gap.right_wedge_out_point.y = result.circle.center.y + 
                                                      result.circle.radius * std::sin(right_wedge_out_angle);
                        gap.right_wedge_out_angle = right_wedge_out_angle;
                        
                        gap.score = gap.angular_width * 0.7 + gap.quality * 0.3;
                        
                        result.gaps.push_back(gap);
                    }
                }
                
                in_gap = false;
                gap_start_idx = -1;
            }
        }
    }
    
    result.num_gaps = result.gaps.size();
    
    // Find largest gap
    if (!result.gaps.empty()) {
        result.largest_gap = *std::max_element(result.gaps.begin(), result.gaps.end(),
            [](const Gap& a, const Gap& b) { return a.score < b.score; });
        result.has_largest_gap = true;
    }
    
    // Create gap potential evaluators
    double center_value = 0.85;
    double boundary_value = 1.0;
    
    for (size_t i = 0; i < result.gaps.size(); i++) {
        const Gap& gap = result.gaps[i];
        GapPotential gp;
        gp.gap_id = i;
        gp.gap = gap;
        
        std::vector<WedgeEvaluator> evaluators;
        
        // Left wedge
        if (gap.has_left_boundary) {
            auto left_eval = createWedgeEvaluator(
                gap.left_boundary_point, gap.start_angle, gap.left_wedge_out_angle,
                center_value, boundary_value, false);
            
            auto left_wedge = std::make_shared<WedgeInfo>();
            left_wedge->pivot_point = gap.left_boundary_point;
            left_wedge->center_angle = gap.start_angle;
            left_wedge->wedge_angle = gap.left_wedge_out_angle;
            left_wedge->evaluate = left_eval;
            
            gp.left_wedge = left_wedge;
            evaluators.push_back(left_eval);
        }
        
        // Right wedge
        if (gap.has_right_boundary) {
            auto right_eval = createWedgeEvaluator(
                gap.right_boundary_point, gap.end_angle, gap.right_wedge_out_angle,
                center_value, boundary_value, true);
            
            auto right_wedge = std::make_shared<WedgeInfo>();
            right_wedge->pivot_point = gap.right_boundary_point;
            right_wedge->center_angle = gap.end_angle;
            right_wedge->wedge_angle = gap.right_wedge_out_angle;
            right_wedge->evaluate = right_eval;
            
            gp.right_wedge = right_wedge;
            evaluators.push_back(right_eval);
        }
        
        // Combined evaluator
        gp.evaluate = [evaluators](double x, double y) -> double {
            if (evaluators.empty()) return 0.0;
            double max_val = 0.0;
            for (const auto& ev : evaluators) {
                max_val = std::max(max_val, ev(x, y));
            }
            return max_val;
        };
        
        result.gap_potentials.push_back(gp);
    }
    
    return result;
}

} // namespace gap_potential
