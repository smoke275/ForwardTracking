#ifndef REACHABILITY_CORE_HPP
#define REACHABILITY_CORE_HPP

#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include <cmath>
#include <algorithm>
#include <memory>

namespace reachability {

// Hash function for std::pair<double, double>
struct PairHash {
    std::size_t operator()(const std::pair<double, double>& p) const {
        // Combine hashes of both components
        std::size_t h1 = std::hash<double>{}(p.first);
        std::size_t h2 = std::hash<double>{}(p.second);
        return h1 ^ (h2 << 1);
    }
};

// Simple 2D point structure
struct Point2D {
    double x, y;
    Point2D(double x_ = 0.0, double y_ = 0.0) : x(x_), y(y_) {}
};

// State structure for reachability computation
struct State {
    double x, y, theta;
    double score;
    int step;
    
    State(double x_ = 0.0, double y_ = 0.0, double theta_ = 0.0, 
          double score_ = 1.0, int step_ = 0)
        : x(x_), y(y_), theta(theta_), score(score_), step(step_) {}
};

// Priority queue comparator (max heap based on score)
struct StateComparator {
    bool operator()(const State& a, const State& b) const {
        return a.score < b.score;  // Max heap
    }
};

// Motion primitive structure
struct MotionPrimitive {
    double v;      // Linear velocity
    double omega;  // Angular velocity
    
    MotionPrimitive(double v_ = 0.0, double omega_ = 0.0) 
        : v(v_), omega(omega_) {}
};

// Simple polygon structure for obstacles
struct Polygon {
    std::vector<Point2D> vertices;
    
    // Check if point is inside polygon using ray casting
    bool contains(double x, double y) const;
    
    // Compute distance from point to polygon
    double distance(double x, double y) const;
};

// Main reachability computation class
class ReachabilityComputer {
public:
    ReachabilityComputer(
        double v_max,
        double omega_max,
        double time_horizon,
        double grid_resolution,
        double dt = 0.25,
        int theta_bins = 360,
        bool verbose = false
    );
    
    // Set obstacles
    void setObstacles(const std::vector<Polygon>& obstacles);
    
    // Core computation function
    std::unordered_map<std::pair<double, double>, double, PairHash> 
    computeReachabilityScores(
        double start_x,
        double start_y, 
        double start_theta,
        const std::vector<std::pair<double, double>>& grid_points,
        int max_steps = 25,
        int max_expansions = 100000
    );
    
    // Utility functions
    std::pair<double, double> discretizePoint(double x, double y) const;
    double normalizeAngle(double angle) const;
    bool isStateValid(double x, double y) const;
    
    // Fast trig functions using lookup tables
    double fastSin(double angle) const;
    double fastCos(double angle) const;
    
private:
    // Parameters
    double v_max_;
    double omega_max_;
    double T_;
    double grid_res_;
    double max_reach_;
    double dt_;
    int theta_bins_;
    bool verbose_;
    
    // Precomputed data
    std::vector<double> sin_table_;
    std::vector<double> cos_table_;
    std::vector<MotionPrimitive> motion_primitives_;
    std::vector<Polygon> obstacles_;
    
    // Cache for obstacle costs
    mutable std::unordered_map<std::pair<double, double>, double, PairHash> obstacle_cost_cache_;
    
    // Helper functions
    std::vector<State> getReachableNeighbors(double x, double y, double theta) const;
    double computeTransitionCost(
        double x1, double y1, double theta1,
        double x2, double y2, double theta2,
        double v, double omega, double dt
    ) const;
    double computeObstacleCost(double x, double y) const;
    void initializeLookupTables();
    void initializeMotionPrimitives();
};

} // namespace reachability

#endif // REACHABILITY_CORE_HPP
