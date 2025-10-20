#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/numpy.h>
#include "reachability_core.hpp"

namespace py = pybind11;
using namespace reachability;

// Convert Python list of polygons to C++ Polygon vector
std::vector<Polygon> convertObstacles(py::list py_obstacles) {
    std::vector<Polygon> obstacles;
    
    for (auto py_obstacle : py_obstacles) {
        // Each obstacle should have an 'exterior.coords' attribute (Shapely Polygon)
        try {
            auto exterior = py_obstacle.attr("exterior");
            auto coords = exterior.attr("coords");
            auto coords_list = py::cast<py::list>(coords);
            
            Polygon polygon;
            for (auto coord : coords_list) {
                py::tuple coord_tuple = py::cast<py::tuple>(coord);
                if (coord_tuple.size() >= 2) {
                    double x = py::cast<double>(coord_tuple[0]);
                    double y = py::cast<double>(coord_tuple[1]);
                    polygon.vertices.push_back(Point2D(x, y));
                }
            }
            
            obstacles.push_back(polygon);
        } catch (const std::exception& e) {
            // Skip invalid obstacles
            continue;
        }
    }
    
    return obstacles;
}

// Python wrapper class
class PyReachabilityComputer {
public:
    PyReachabilityComputer(
        double v_max,
        double omega_max,
        double time_horizon,
        double grid_resolution,
        double dt = 0.25,
        int theta_bins = 360,
        bool verbose = false
    ) : computer_(v_max, omega_max, time_horizon, grid_resolution, 
                  dt, theta_bins, verbose) {}
    
    void setObstacles(py::list py_obstacles) {
        auto obstacles = convertObstacles(py_obstacles);
        computer_.setObstacles(obstacles);
    }
    
    py::dict computeReachabilityScores(
        double start_x,
        double start_y,
        double start_theta,
        py::list py_grid_points,
        int max_steps = 25,
        int max_expansions = 100000
    ) {
        // Convert Python grid points to C++ vector
        std::vector<std::pair<double, double>> grid_points;
        for (auto py_pt : py_grid_points) {
            // Cast to tuple first
            py::tuple pt_tuple = py::cast<py::tuple>(py_pt);
            if (pt_tuple.size() >= 2) {
                double x = py::cast<double>(pt_tuple[0]);
                double y = py::cast<double>(pt_tuple[1]);
                grid_points.push_back({x, y});
            }
        }
        
        // Compute reachability
        auto scores = computer_.computeReachabilityScores(
            start_x, start_y, start_theta, grid_points, max_steps, max_expansions
        );
        
        // Convert back to Python dict
        py::dict py_scores;
        for (const auto& [pt, score] : scores) {
            py::tuple py_pt = py::make_tuple(pt.first, pt.second);
            py_scores[py_pt] = score;
        }
        
        return py_scores;
    }
    
    py::tuple discretizePoint(double x, double y) {
        auto pt = computer_.discretizePoint(x, y);
        return py::make_tuple(pt.first, pt.second);
    }
    
    bool isStateValid(double x, double y) {
        return computer_.isStateValid(x, y);
    }

private:
    ReachabilityComputer computer_;
};

PYBIND11_MODULE(reachability_cpp, m) {
    m.doc() = "Fast C++ implementation of forward reachability computation";
    
    py::class_<PyReachabilityComputer>(m, "ReachabilityComputer")
        .def(py::init<double, double, double, double, double, int, bool>(),
             py::arg("v_max"),
             py::arg("omega_max"),
             py::arg("time_horizon"),
             py::arg("grid_resolution"),
             py::arg("dt") = 0.25,
             py::arg("theta_bins") = 360,
             py::arg("verbose") = false,
             "Initialize the reachability computer")
        .def("set_obstacles", &PyReachabilityComputer::setObstacles,
             py::arg("obstacles"),
             "Set obstacle polygons (list of Shapely Polygons)")
        .def("compute_reachability_scores", 
             &PyReachabilityComputer::computeReachabilityScores,
             py::arg("start_x"),
             py::arg("start_y"),
             py::arg("start_theta"),
             py::arg("grid_points"),
             py::arg("max_steps") = 25,
             py::arg("max_expansions") = 100000,
             "Compute reachability scores for grid points")
        .def("discretize_point", &PyReachabilityComputer::discretizePoint,
             py::arg("x"), py::arg("y"),
             "Discretize a continuous point to grid coordinates")
        .def("is_state_valid", &PyReachabilityComputer::isStateValid,
             py::arg("x"), py::arg("y"),
             "Check if state is valid (not in collision)");
}
