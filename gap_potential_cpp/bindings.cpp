#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/functional.h>
#include "gap_potential_core.hpp"

namespace py = pybind11;
using namespace gap_potential;

// Convert Python list of polygons to C++ Polygon vector
std::vector<Polygon> convertObstacles(py::list py_obstacles) {
    std::vector<Polygon> obstacles;
    
    for (auto py_obstacle : py_obstacles) {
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
            continue;
        }
    }
    
    return obstacles;
}

// Python wrapper class
class PyGapPotentialField {
public:
    PyGapPotentialField(double evader_reachability_radius)
        : field_(evader_reachability_radius) {}
    
    void setObstacles(py::list py_obstacles) {
        auto obstacles = convertObstacles(py_obstacles);
        field_.setObstacles(obstacles);
    }
    
    void updateEvaderRadius(double new_radius) {
        field_.updateEvaderRadius(new_radius);
    }
    
    py::dict computeCircumscribingCircle(py::tuple pursuer_pos, py::tuple evader_pos) {
        Point2D pursuer(py::cast<double>(pursuer_pos[0]), 
                       py::cast<double>(pursuer_pos[1]));
        Point2D evader(py::cast<double>(evader_pos[0]), 
                      py::cast<double>(evader_pos[1]));
        
        CircleInfo circle = field_.computeCircumscribingCircle(pursuer, evader);
        
        py::dict result;
        result["center"] = py::make_tuple(circle.center.x, circle.center.y);
        result["radius"] = circle.radius;
        result["pursuer_to_evader_distance"] = circle.pursuer_to_evader_distance;
        result["pursuer_to_evader_angle"] = circle.pursuer_to_evader_angle;
        
        return result;
    }
    
    py::dict computeTangentPoints(py::tuple pursuer_pos, py::tuple evader_pos) {
        Point2D pursuer(py::cast<double>(pursuer_pos[0]), 
                       py::cast<double>(pursuer_pos[1]));
        Point2D evader(py::cast<double>(evader_pos[0]), 
                      py::cast<double>(evader_pos[1]));
        
        TangentInfo tangents = field_.computeTangentPoints(pursuer, evader);
        
        py::dict result;
        result["inside_circle"] = tangents.inside_circle;
        
        if (!tangents.inside_circle) {
            result["left_tangent"] = py::make_tuple(tangents.left_tangent.x, 
                                                    tangents.left_tangent.y);
            result["right_tangent"] = py::make_tuple(tangents.right_tangent.x, 
                                                     tangents.right_tangent.y);
            result["tangent_angle"] = tangents.tangent_angle;
        }
        
        // Add circle info
        py::dict circle_dict;
        circle_dict["center"] = py::make_tuple(tangents.circle.center.x, 
                                              tangents.circle.center.y);
        circle_dict["radius"] = tangents.circle.radius;
        circle_dict["pursuer_to_evader_distance"] = tangents.circle.pursuer_to_evader_distance;
        circle_dict["pursuer_to_evader_angle"] = tangents.circle.pursuer_to_evader_angle;
        result["circle"] = circle_dict;
        
        return result;
    }
    
    py::dict findVisibilityGaps(py::tuple pursuer_pos, py::tuple evader_pos,
                                py::object pursuer_heading = py::none(),
                                int num_rays = 360) {
        Point2D pursuer(py::cast<double>(pursuer_pos[0]), 
                       py::cast<double>(pursuer_pos[1]));
        Point2D evader(py::cast<double>(evader_pos[0]), 
                      py::cast<double>(evader_pos[1]));
        
        bool use_heading = !pursuer_heading.is_none();
        double heading = use_heading ? py::cast<double>(pursuer_heading) : 0.0;
        
        VisibilityGapsResult gaps_result = field_.findVisibilityGaps(
            pursuer, evader, heading, use_heading, num_rays);
        
        py::dict result;
        
        // Convert gaps
        py::list gaps_list;
        for (const auto& gap : gaps_result.gaps) {
            py::dict gap_dict;
            gap_dict["start_angle"] = gap.start_angle;
            gap_dict["end_angle"] = gap.end_angle;
            gap_dict["angular_width"] = gap.angular_width;
            gap_dict["center_angle"] = gap.center_angle;
            gap_dict["center_point"] = py::make_tuple(gap.center_point.x, gap.center_point.y);
            gap_dict["quality"] = gap.quality;
            gap_dict["score"] = gap.score;
            
            if (gap.has_left_boundary) {
                gap_dict["left_boundary_point"] = py::make_tuple(gap.left_boundary_point.x, 
                                                                gap.left_boundary_point.y);
                gap_dict["left_wedge_in_point"] = py::make_tuple(gap.left_wedge_in_point.x,
                                                                gap.left_wedge_in_point.y);
                gap_dict["left_wedge_in_angle"] = gap.left_wedge_in_angle;
                gap_dict["left_wedge_out_point"] = py::make_tuple(gap.left_wedge_out_point.x,
                                                                 gap.left_wedge_out_point.y);
                gap_dict["left_wedge_out_angle"] = gap.left_wedge_out_angle;
            }
            
            if (gap.has_right_boundary) {
                gap_dict["right_boundary_point"] = py::make_tuple(gap.right_boundary_point.x,
                                                                 gap.right_boundary_point.y);
                gap_dict["right_wedge_in_point"] = py::make_tuple(gap.right_wedge_in_point.x,
                                                                 gap.right_wedge_in_point.y);
                gap_dict["right_wedge_in_angle"] = gap.right_wedge_in_angle;
                gap_dict["right_wedge_out_point"] = py::make_tuple(gap.right_wedge_out_point.x,
                                                                  gap.right_wedge_out_point.y);
                gap_dict["right_wedge_out_angle"] = gap.right_wedge_out_angle;
            }
            
            gaps_list.append(gap_dict);
        }
        result["gaps"] = gaps_list;
        
        // Largest gap
        if (gaps_result.has_largest_gap) {
            py::dict lg_dict;
            const Gap& lg = gaps_result.largest_gap;
            lg_dict["start_angle"] = lg.start_angle;
            lg_dict["end_angle"] = lg.end_angle;
            lg_dict["angular_width"] = lg.angular_width;
            lg_dict["center_angle"] = lg.center_angle;
            lg_dict["center_point"] = py::make_tuple(lg.center_point.x, lg.center_point.y);
            lg_dict["quality"] = lg.quality;
            lg_dict["score"] = lg.score;
            result["largest_gap"] = lg_dict;
        } else {
            result["largest_gap"] = py::none();
        }
        
        // Circle info
        py::dict circle_dict;
        circle_dict["center"] = py::make_tuple(gaps_result.circle.center.x, 
                                              gaps_result.circle.center.y);
        circle_dict["radius"] = gaps_result.circle.radius;
        circle_dict["pursuer_to_evader_distance"] = gaps_result.circle.pursuer_to_evader_distance;
        circle_dict["pursuer_to_evader_angle"] = gaps_result.circle.pursuer_to_evader_angle;
        result["circle"] = circle_dict;
        
        result["num_gaps"] = gaps_result.num_gaps;
        result["angular_sector"] = py::make_tuple(gaps_result.angular_sector.first,
                                                 gaps_result.angular_sector.second);
        
        // Convert angles_checked to list
        py::list angles_list;
        for (double angle : gaps_result.angles_checked) {
            angles_list.append(angle);
        }
        result["angles_checked"] = angles_list;
        result["adaptive_threshold"] = gaps_result.adaptive_threshold;
        
        // Gap potentials
        py::list gap_potentials_list;
        for (const auto& gp : gaps_result.gap_potentials) {
            py::dict gp_dict;
            gp_dict["gap_id"] = gp.gap_id;
            
            // Store the evaluator as a Python callable
            auto evaluator_func = gp.evaluate;
            gp_dict["evaluate"] = py::cpp_function([evaluator_func](double x, double y) {
                return evaluator_func(x, y);
            });
            
            gap_potentials_list.append(gp_dict);
        }
        result["gap_potentials"] = gap_potentials_list;
        
        return result;
    }
    
    py::dict evaluatePointInGaps(py::tuple point, py::dict gap_functions_result) {
        double x = py::cast<double>(point[0]);
        double y = py::cast<double>(point[1]);
        
        py::list gap_potentials = py::cast<py::list>(gap_functions_result["gap_potentials"]);
        
        double max_value = 0.0;
        int best_gap_id = -1;
        py::list all_values;
        
        for (size_t i = 0; i < gap_potentials.size(); i++) {
            py::dict gp = py::cast<py::dict>(gap_potentials[i]);
            py::function evaluate = py::cast<py::function>(gp["evaluate"]);
            
            double value = py::cast<double>(evaluate(x, y));
            all_values.append(value);
            
            if (value > max_value) {
                max_value = value;
                best_gap_id = py::cast<int>(gp["gap_id"]);
            }
        }
        
        py::dict result;
        result["max_value"] = max_value;
        if (best_gap_id >= 0) {
            result["best_gap_id"] = py::int_(best_gap_id);
        } else {
            result["best_gap_id"] = py::none();
        }
        result["all_values"] = all_values;
        
        return result;
    }

private:
    GapPotentialField field_;
};

PYBIND11_MODULE(gap_potential_cpp, m) {
    m.doc() = "Fast C++ implementation of gap potential field computation";
    
    py::class_<PyGapPotentialField>(m, "GapPotentialField")
        .def(py::init<double>(),
             py::arg("evader_reachability_radius"),
             "Initialize the Gap Potential Field")
        .def("set_obstacles", &PyGapPotentialField::setObstacles,
             py::arg("obstacles"),
             "Set obstacles (list of Shapely Polygons)")
        .def("update_evader_radius", &PyGapPotentialField::updateEvaderRadius,
             py::arg("new_radius"),
             "Update the evader's reachability radius")
        .def("compute_circumscribing_circle", &PyGapPotentialField::computeCircumscribingCircle,
             py::arg("pursuer_pos"),
             py::arg("evader_pos"),
             "Compute circumscribing circle")
        .def("compute_tangent_points", &PyGapPotentialField::computeTangentPoints,
             py::arg("pursuer_pos"),
             py::arg("evader_pos"),
             "Compute tangent points")
        .def("find_visibility_gaps", &PyGapPotentialField::findVisibilityGaps,
             py::arg("pursuer_pos"),
             py::arg("evader_pos"),
             py::arg("pursuer_heading") = py::none(),
             py::arg("num_rays") = 360,
             "Find visibility gaps")
        .def("evaluate_point_in_gaps", &PyGapPotentialField::evaluatePointInGaps,
             py::arg("point"),
             py::arg("gap_functions_result"),
             "Evaluate a point against all gap potential functions");
}
