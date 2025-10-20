#include "reachability_core.hpp"
#include <iostream>
#include <iomanip>
#include <limits>
#include <cmath>

namespace reachability {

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

double Polygon::distance(double x, double y) const {
    if (vertices.empty()) return std::numeric_limits<double>::infinity();
    
    // If point is inside, distance is 0
    if (contains(x, y)) return 0.0;
    
    double min_dist = std::numeric_limits<double>::infinity();
    int n = vertices.size();
    
    // Compute distance to each edge
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        
        double x1 = vertices[i].x;
        double y1 = vertices[i].y;
        double x2 = vertices[j].x;
        double y2 = vertices[j].y;
        
        // Vector from v1 to v2
        double dx = x2 - x1;
        double dy = y2 - y1;
        double len_sq = dx*dx + dy*dy;
        
        if (len_sq < 1e-10) {
            // Degenerate edge - just a point
            double dist = std::sqrt((x - x1)*(x - x1) + (y - y1)*(y - y1));
            min_dist = std::min(min_dist, dist);
            continue;
        }
        
        // Project point onto line segment
        double t = std::max(0.0, std::min(1.0, ((x - x1)*dx + (y - y1)*dy) / len_sq));
        
        // Closest point on segment
        double proj_x = x1 + t * dx;
        double proj_y = y1 + t * dy;
        
        // Distance to closest point
        double dist = std::sqrt((x - proj_x)*(x - proj_x) + (y - proj_y)*(y - proj_y));
        min_dist = std::min(min_dist, dist);
    }
    
    return min_dist;
}

// ReachabilityComputer constructor
ReachabilityComputer::ReachabilityComputer(
    double v_max,
    double omega_max,
    double time_horizon,
    double grid_resolution,
    double dt,
    int theta_bins,
    bool verbose
) : v_max_(v_max),
    omega_max_(omega_max),
    T_(time_horizon),
    grid_res_(grid_resolution),
    dt_(dt),
    theta_bins_(theta_bins),
    verbose_(verbose)
{
    max_reach_ = v_max_ * T_;
    initializeLookupTables();
    initializeMotionPrimitives();
    
    if (verbose_) {
        std::cout << "C++ ReachabilityComputer initialized:" << std::endl;
        std::cout << "  v_max: " << v_max_ << " m/s" << std::endl;
        std::cout << "  omega_max: " << omega_max_ << " rad/s" << std::endl;
        std::cout << "  time_horizon: " << T_ << " s" << std::endl;
        std::cout << "  max_reach: " << max_reach_ << " m" << std::endl;
        std::cout << "  grid_resolution: " << grid_res_ << " m" << std::endl;
        std::cout << "  motion_primitives: " << motion_primitives_.size() << std::endl;
    }
}

void ReachabilityComputer::initializeLookupTables() {
    sin_table_.resize(theta_bins_);
    cos_table_.resize(theta_bins_);
    
    for (int i = 0; i < theta_bins_; i++) {
        double angle = 2.0 * M_PI * i / theta_bins_;
        sin_table_[i] = std::sin(angle);
        cos_table_[i] = std::cos(angle);
    }
}

void ReachabilityComputer::initializeMotionPrimitives() {
    motion_primitives_.clear();
    
    // Same primitives as Python version
    motion_primitives_.push_back(MotionPrimitive(v_max_, 0.0));
    motion_primitives_.push_back(MotionPrimitive(v_max_, omega_max_));
    motion_primitives_.push_back(MotionPrimitive(v_max_, -omega_max_));
    motion_primitives_.push_back(MotionPrimitive(v_max_, omega_max_ * 0.5));
    motion_primitives_.push_back(MotionPrimitive(v_max_, -omega_max_ * 0.5));
    motion_primitives_.push_back(MotionPrimitive(v_max_ * 0.7, omega_max_ * 0.7));
    motion_primitives_.push_back(MotionPrimitive(v_max_ * 0.7, -omega_max_ * 0.7));
    motion_primitives_.push_back(MotionPrimitive(v_max_ * 0.5, omega_max_));
    motion_primitives_.push_back(MotionPrimitive(v_max_ * 0.5, -omega_max_));
    motion_primitives_.push_back(MotionPrimitive(v_max_ * 0.5, 0.0));
}

void ReachabilityComputer::setObstacles(const std::vector<Polygon>& obstacles) {
    obstacles_ = obstacles;
    obstacle_cost_cache_.clear();
    
    if (verbose_) {
        std::cout << "Set " << obstacles_.size() << " obstacles" << std::endl;
    }
}

double ReachabilityComputer::fastSin(double angle) const {
    // Normalize angle to [0, 2*pi]
    angle = std::fmod(angle, 2.0 * M_PI);
    if (angle < 0) angle += 2.0 * M_PI;
    
    int index = static_cast<int>(angle / (2.0 * M_PI) * theta_bins_) % theta_bins_;
    return sin_table_[index];
}

double ReachabilityComputer::fastCos(double angle) const {
    // Normalize angle to [0, 2*pi]
    angle = std::fmod(angle, 2.0 * M_PI);
    if (angle < 0) angle += 2.0 * M_PI;
    
    int index = static_cast<int>(angle / (2.0 * M_PI) * theta_bins_) % theta_bins_;
    return cos_table_[index];
}

double ReachabilityComputer::normalizeAngle(double angle) const {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

std::pair<double, double> ReachabilityComputer::discretizePoint(double x, double y) const {
    double grid_x = std::round(x / grid_res_) * grid_res_;
    double grid_y = std::round(y / grid_res_) * grid_res_;
    
    // Round to appropriate precision to match Python
    // Python does: precision = max(2, int(-np.log10(grid_res)) + 2)
    int precision = std::max(2, static_cast<int>(-std::log10(grid_res_)) + 2);
    double factor = std::pow(10.0, precision);
    
    grid_x = std::round(grid_x * factor) / factor;
    grid_y = std::round(grid_y * factor) / factor;
    
    return {grid_x, grid_y};
}

bool ReachabilityComputer::isStateValid(double x, double y) const {
    for (const auto& obstacle : obstacles_) {
        if (obstacle.contains(x, y)) return false;
        if (obstacle.distance(x, y) < 0.1) return false;
    }
    return true;
}

double ReachabilityComputer::computeObstacleCost(double x, double y) const {
    auto discrete_pt = discretizePoint(x, y);
    
    // Check cache
    auto it = obstacle_cost_cache_.find(discrete_pt);
    if (it != obstacle_cost_cache_.end()) {
        return it->second;
    }
    
    // Compute minimum distance to obstacles
    double min_dist = std::numeric_limits<double>::infinity();
    for (const auto& obstacle : obstacles_) {
        double dist = obstacle.distance(x, y);
        min_dist = std::min(min_dist, dist);
    }
    
    double cost = 0.0;
    if (min_dist < 0.3) {
        cost = 5.0 * (0.3 - min_dist);
    }
    
    // Cache result (limit cache size)
    if (obstacle_cost_cache_.size() < 10000) {
        obstacle_cost_cache_[discrete_pt] = cost;
    }
    
    return cost;
}

double ReachabilityComputer::computeTransitionCost(
    double x1, double y1, double theta1,
    double x2, double y2, double theta2,
    double v, double omega, double dt
) const {
    // Control cost
    double control_cost = 0.05 * (v*v + omega*omega) * dt;
    
    // Heading cost
    double direction = std::atan2(y2 - y1, x2 - x1);
    double heading_error = std::abs(normalizeAngle(direction - theta1));
    double heading_cost = 0.3 * heading_error / M_PI;
    
    // Distance cost
    double distance = std::sqrt((x2 - x1)*(x2 - x1) + (y2 - y1)*(y2 - y1));
    double distance_cost = 0.05 * distance;
    
    // Obstacle cost
    double obstacle_cost = computeObstacleCost(x2, y2);
    
    return control_cost + heading_cost + distance_cost + obstacle_cost;
}

std::vector<State> ReachabilityComputer::getReachableNeighbors(
    double x, double y, double theta
) const {
    std::vector<State> neighbors;
    neighbors.reserve(motion_primitives_.size());
    
    for (const auto& prim : motion_primitives_) {
        double v = prim.v;
        double omega = prim.omega;
        
        double nx, ny, ntheta;
        
        if (std::abs(omega) < 0.01) {
            // Straight line motion
            double cos_theta = fastCos(theta);
            double sin_theta = fastSin(theta);
            nx = x + v * cos_theta * dt_;
            ny = y + v * sin_theta * dt_;
            ntheta = theta;
        } else {
            // Arc motion
            double radius = v / omega;
            double dtheta = omega * dt_;
            ntheta = theta + dtheta;
            
            double sin_ntheta = fastSin(ntheta);
            double sin_theta = fastSin(theta);
            double cos_ntheta = fastCos(ntheta);
            double cos_theta = fastCos(theta);
            
            nx = x + radius * (sin_ntheta - sin_theta);
            ny = y - radius * (cos_ntheta - cos_theta);
        }
        
        ntheta = normalizeAngle(ntheta);
        double transition_cost = computeTransitionCost(x, y, theta, nx, ny, ntheta, v, omega, dt_);
        
        // Store the transition cost in the score field (will be used to compute actual score later)
        neighbors.push_back(State(nx, ny, ntheta, transition_cost, 0));
    }
    
    return neighbors;
}

std::unordered_map<std::pair<double, double>, double, PairHash>
ReachabilityComputer::computeReachabilityScores(
    double start_x,
    double start_y,
    double start_theta,
    const std::vector<std::pair<double, double>>& grid_points,
    int max_steps,
    int max_expansions
) {
    if (verbose_) {
        std::cout << "Computing reachability for " << grid_points.size() 
                  << " grid points..." << std::endl;
    }
    
    // Discretize all grid points to ensure consistency
    std::vector<std::pair<double, double>> discretized_grid;
    for (const auto& pt : grid_points) {
        discretized_grid.push_back(discretizePoint(pt.first, pt.second));
    }
    
    // Create grid set for fast lookup using discretized points
    std::unordered_set<std::pair<double, double>, PairHash> grid_set(
        discretized_grid.begin(), discretized_grid.end()
    );
    
    if (verbose_) {
        std::cout << "Grid set has " << grid_set.size() << " points" << std::endl;
        // Show first few points
        int count = 0;
        for (const auto& pt : grid_set) {
            if (count < 10) {
                std::cout << "  (" << std::setprecision(17) << pt.first << ", " << pt.second << ")" << std::endl;
                count++;
            }
        }
        // Check if (0.15, 0.0) is in set
        std::pair<double, double> test_pt = {0.15, 0.0};
        std::cout << "  Looking for: (" << std::setprecision(17) << test_pt.first << ", " << test_pt.second << ")" << std::endl;
        if (grid_set.count(test_pt)) {
            std::cout << "  (0.15, 0.0) IS in grid_set" << std::endl;
        } else {
            std::cout << "  (0.15, 0.0) NOT in grid_set" << std::endl;
            // Find points close to (0.15, 0.0)
            for (const auto& pt : grid_set) {
                if (std::abs(pt.first - 0.15) < 0.001 && std::abs(pt.second) < 0.001) {
                    std::cout << "    Found close point: (" << std::setprecision(17) << pt.first << ", " << pt.second << ")" << std::endl;
                }
            }
        }
    }
    
    // Initialize scores
    std::unordered_map<std::pair<double, double>, double, PairHash> scores;
    for (const auto& pt : grid_points) {
        scores[pt] = 0.0;
    }
    
    auto start_pt = discretizePoint(start_x, start_y);
    scores[start_pt] = 1.0;
    
    // Best scores for each grid point
    std::unordered_map<std::pair<double, double>, double, PairHash> best_scores;
    best_scores[start_pt] = 1.0;
    
    // Priority queue
    std::priority_queue<State, std::vector<State>, StateComparator> pq;
    pq.push(State(start_x, start_y, start_theta, 1.0, 0));
    
    // Visited states (discretized by position, theta, and step)
    std::unordered_set<std::string> visited;
    
    int expansion_count = 0;
    int successful_expansions = 0;
    int theta_bins = 16;
    
    while (!pq.empty() && expansion_count < max_expansions) {
        State current = pq.top();
        pq.pop();
        
        if (current.step > max_steps) continue;
        
        auto current_pt = discretizePoint(current.x, current.y);
        int theta_bin = static_cast<int>(
            std::round(current.theta / (2.0 * M_PI) * theta_bins)
        ) % theta_bins;
        
        // Create state key
        std::string state_key = std::to_string(current_pt.first) + "," +
                               std::to_string(current_pt.second) + "," +
                               std::to_string(theta_bin) + "," +
                               std::to_string(current.step);
        
        if (visited.count(state_key)) continue;
        visited.insert(state_key);
        
        expansion_count++;
        
        // Update score if in grid
        if (grid_set.count(current_pt)) {
            if (current.score > best_scores[current_pt]) {
                best_scores[current_pt] = current.score;
                scores[current_pt] = current.score;
            }
        }
        
        // Expand neighbors
        auto neighbors = getReachableNeighbors(current.x, current.y, current.theta);
        
        if (verbose_ && expansion_count <= 2) {
            std::cout << "Expanding state (" << current.x << ", " << current.y << ", " << current.theta 
                      << ") with score " << current.score << " at step " << current.step << std::endl;
            std::cout << "  Generated " << neighbors.size() << " neighbors" << std::endl;
        }
        
        for (const auto& neighbor : neighbors) {
            auto neighbor_pt = discretizePoint(neighbor.x, neighbor.y);
            
            if (verbose_ && expansion_count <= 2) {
                std::cout << "  Neighbor: (" << neighbor.x << ", " << neighbor.y << ") -> discrete: (" 
                          << neighbor_pt.first << ", " << neighbor_pt.second << ")" << std::endl;
            }
            
            if (!grid_set.count(neighbor_pt)) {
                if (verbose_ && expansion_count <= 2) {
                    std::cout << "    SKIP: not in grid" << std::endl;
                }
                continue;
            }
            if (!isStateValid(neighbor.x, neighbor.y)) {
                if (verbose_ && expansion_count <= 2) {
                    std::cout << "    SKIP: not valid" << std::endl;
                }
                continue;
            }
            
            // neighbor.score actually contains the transition cost
            double transition_cost = neighbor.score;
            double new_score = current.score * std::exp(-transition_cost);
            
            if (verbose_ && expansion_count <= 2) {
                std::cout << "    Transition cost: " << transition_cost << ", new score: " << new_score << std::endl;
            }
            
            if (new_score < 0.001) {
                if (verbose_ && expansion_count <= 2) {
                    std::cout << "    SKIP: score too low" << std::endl;
                }
                continue;
            }
            
            // Get current best score for this point (default to 0 if not found)
            double current_best = (best_scores.find(neighbor_pt) != best_scores.end()) 
                                  ? best_scores[neighbor_pt] : 0.0;
            
            if (new_score > current_best) {
                if (verbose_ && expansion_count <= 2) {
                    std::cout << "    ACCEPT: better than current best (" << current_best << ")" << std::endl;
                }
                best_scores[neighbor_pt] = new_score;
                scores[neighbor_pt] = new_score;
                successful_expansions++;
                pq.push(State(neighbor.x, neighbor.y, neighbor.theta, 
                            new_score, current.step + 1));
            } else {
                if (verbose_ && expansion_count <= 2) {
                    std::cout << "    SKIP: not better than current best (" << current_best << ")" << std::endl;
                }
            }
        }
    }
    
    if (verbose_) {
        std::cout << "Total expansions: " << expansion_count << std::endl;
        std::cout << "Successful updates: " << successful_expansions << std::endl;
        
        int points_above_threshold = 0;
        for (const auto& [pt, score] : scores) {
            if (score > 0.001) points_above_threshold++;
        }
        std::cout << "Points with score > 0.001: " << points_above_threshold << std::endl;
    }
    
    // Normalize scores
    double total = 0.0;
    for (const auto& [pt, score] : scores) {
        total += score;
    }
    
    if (total > 0) {
        for (auto& [pt, score] : scores) {
            score /= total;
        }
        if (verbose_) {
            std::cout << "Scores normalized (total was " << total << ")" << std::endl;
        }
    } else {
        if (verbose_) {
            std::cout << "WARNING: No reachable points found!" << std::endl;
        }
    }
    
    return scores;
}

} // namespace reachability
