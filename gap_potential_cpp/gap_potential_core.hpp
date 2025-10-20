#ifndef GAP_POTENTIAL_CORE_HPP
#define GAP_POTENTIAL_CORE_HPP

#include <vector>
#include <cmath>
#include <memory>
#include <functional>
#include <algorithm>

namespace gap_potential {

// Simple 2D point structure
struct Point2D {
    double x, y;
    Point2D(double x_ = 0.0, double y_ = 0.0) : x(x_), y(y_) {}
    
    double distanceTo(const Point2D& other) const {
        double dx = x - other.x;
        double dy = y - other.y;
        return std::sqrt(dx * dx + dy * dy);
    }
};

// Simple polygon structure for obstacles
struct Polygon {
    std::vector<Point2D> vertices;
    
    // Check if point is inside polygon using ray casting
    bool contains(double x, double y) const;
    
    // Check if polygon intersects with a bounding box
    bool intersectsBox(double minX, double minY, double maxX, double maxY) const;
    
    // Clip polygon to bounding box (simplified - returns original if intersects)
    Polygon clipToBox(double minX, double minY, double maxX, double maxY) const;
};

// Circle information
struct CircleInfo {
    Point2D center;
    double radius;
    double pursuer_to_evader_distance;
    double pursuer_to_evader_angle;
    
    CircleInfo() : center(0, 0), radius(0), pursuer_to_evader_distance(0), 
                   pursuer_to_evader_angle(0) {}
};

// Tangent points information
struct TangentInfo {
    Point2D left_tangent;
    Point2D right_tangent;
    double tangent_angle;
    CircleInfo circle;
    bool inside_circle;
    
    TangentInfo() : tangent_angle(0), inside_circle(false) {}
};

// Gap structure
struct Gap {
    double start_angle;
    double end_angle;
    double angular_width;
    double center_angle;
    Point2D center_point;
    Point2D left_boundary_point;
    Point2D right_boundary_point;
    Point2D left_wedge_in_point;
    double left_wedge_in_angle;
    Point2D left_wedge_out_point;
    double left_wedge_out_angle;
    Point2D right_wedge_in_point;
    double right_wedge_in_angle;
    Point2D right_wedge_out_point;
    double right_wedge_out_angle;
    double quality;
    double score;
    bool has_left_boundary;
    bool has_right_boundary;
    
    Gap() : start_angle(0), end_angle(0), angular_width(0), center_angle(0),
            quality(0), score(0), has_left_boundary(false), has_right_boundary(false) {}
};

// Wedge evaluator function type
using WedgeEvaluator = std::function<double(double, double)>;

// Wedge information
struct WedgeInfo {
    Point2D pivot_point;
    double center_angle;
    double wedge_angle;
    WedgeEvaluator evaluate;
};

// Gap potential information
struct GapPotential {
    int gap_id;
    Gap gap;
    std::shared_ptr<WedgeInfo> left_wedge;
    std::shared_ptr<WedgeInfo> right_wedge;
    WedgeEvaluator evaluate;
};

// Visibility gaps result
struct VisibilityGapsResult {
    std::vector<Gap> gaps;
    Gap largest_gap;
    bool has_largest_gap;
    std::vector<Polygon> clipped_obstacles;
    CircleInfo circle;
    int num_gaps;
    std::pair<double, double> angular_sector;
    std::vector<double> angles_checked;
    double adaptive_threshold;
    std::vector<GapPotential> gap_potentials;
    
    VisibilityGapsResult() : has_largest_gap(false), num_gaps(0), adaptive_threshold(0) {}
};

// Main gap potential field class
class GapPotentialField {
public:
    GapPotentialField(double evader_reachability_radius);
    
    // Set/update parameters
    void setObstacles(const std::vector<Polygon>& obstacles);
    void updateEvaderRadius(double new_radius);
    
    // Core computation functions
    CircleInfo computeCircumscribingCircle(const Point2D& pursuer_pos, 
                                          const Point2D& evader_pos) const;
    
    TangentInfo computeTangentPoints(const Point2D& pursuer_pos, 
                                    const Point2D& evader_pos) const;
    
    std::vector<Polygon> clipObstaclesToCircle(const Point2D& circle_center, 
                                               double circle_radius) const;
    
    VisibilityGapsResult findVisibilityGaps(const Point2D& pursuer_pos,
                                           const Point2D& evader_pos,
                                           double pursuer_heading = 0.0,
                                           bool use_heading = false,
                                           int num_rays = 360);
    
    // Utility functions
    static double normalizeAngle(double angle);
    static double normalizeAngleToRange(double angle, double base);
    
private:
    double evader_reach_radius_;
    std::vector<Polygon> obstacles_;
    
    // Helper functions
    WedgeEvaluator createWedgeEvaluator(const Point2D& pivot, 
                                       double gap_angle,
                                       double wedge_angle,
                                       double center_value,
                                       double boundary_value,
                                       bool is_right = false) const;
    
    bool checkLineIntersectsObstacle(const Point2D& start, const Point2D& end,
                                     const Polygon& obstacle,
                                     Point2D& intersection_point,
                                     double& intersection_distance) const;
};

} // namespace gap_potential

#endif // GAP_POTENTIAL_CORE_HPP
