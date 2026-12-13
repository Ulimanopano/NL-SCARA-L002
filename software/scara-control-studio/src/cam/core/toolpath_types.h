#pragma once
#include <cstddef>
#include <vector>
#include <QString>

struct ToolPathPoint {
    double x, y, z;
    double theta1 = 0.0;  // Joint 1 angle (degrees)
    double theta2 = 0.0;  // Joint 2 angle (degrees)
    double feedrate = 1000.0;
    bool is_cutting = true;
    int laser_power = 0;  // Potencia del láser; el exportador emite M4 S{n} o G1 ... S{n} (S de FluidNC: 0-1000)
    bool move_xy = true;  // false: la línea no lleva X/Y (movimiento solo en Z)
    bool move_z = true;   // false: la línea no lleva Z (conserva la altura)

    ToolPathPoint() : x(0), y(0), z(0) {}
    ToolPathPoint(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
};

struct ToolPathArc {
    ToolPathPoint start, end, center;
    bool clockwise = false;
    double feedrate = 1000.0;
};

class ToolPath {
private:
    std::vector<ToolPathPoint> points;
    std::vector<ToolPathArc> arcs;
    
public:
    ToolPath() = default;
    
    void add_point(const ToolPathPoint& point) {
        points.push_back(point);
    }
    
    void add_arc(const ToolPathArc& arc) {
        arcs.push_back(arc);
    }
    
    const std::vector<ToolPathPoint>& get_points() const {
        return points;
    }
    
    const std::vector<ToolPathArc>& get_arcs() const {
        return arcs;
    }
    
    bool empty() const {
        return points.empty() && arcs.empty();
    }
    
    void clear() {
        points.clear();
        arcs.clear();
    }
    
    size_t size() const {
        return points.size();
    }
};

struct GCodeConfig {
    double feedrate = 1000.0;
    double travel_feedrate = 3000.0;
    double laser_power = 255.0;
    double safe_z = 5.0;
    double work_z = 0.0;
    bool use_arcs = true;
    bool use_joint_angles = false;  // If true, output A/B angles instead of X/Y/Z
};