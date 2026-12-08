#pragma once
#include <cmath>

// Mathematical constants (use standard library)
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace RobotConstants {
    // Tolerances and thresholds
    constexpr double MICRON_TOLERANCE = 0.001;
    constexpr double MM_TOLERANCE = 0.05;
    constexpr double EPSILON = 1e-6;
    constexpr double GRADIENT_THRESHOLD = 50.0;
    constexpr double FEEDRATE_GROUPING_THRESHOLD = 50.0;
    
    // Trajectory validation
    constexpr double THETA1_JUMP_THRESHOLD = 90.0;  // Unified threshold
    constexpr double THETA1_MIN_SAFE = 45.0;        // Unified safe angles
    constexpr double THETA1_MAX_SAFE = 135.0;
    
    // Arc optimization
    constexpr double ARC_RATIO_MIN = 1.1;
    constexpr double ARC_RATIO_MAX = 2.0;
    constexpr double CORNER_ANGLE_THRESHOLD = 45.0;
    constexpr double SPEED_REDUCTION_FACTOR = 135.0;
    constexpr double MIN_SPEED_FACTOR = 0.3;
    
    // Distance thresholds for feedrate optimization
    constexpr double LONG_MOVE_THRESHOLD = 10.0;
    constexpr double MEDIUM_MOVE_THRESHOLD = 5.0;
    constexpr double SHORT_MOVE_THRESHOLD = 1.0;
    
    // Sampling parameters
    constexpr int SAFETY_SAMPLES = 20;
    constexpr int ARC_SEGMENTS = 180;
    constexpr int MOVEMENT_STEPS = 30;
    constexpr int TRAJECTORY_SKIP_LARGE = 5000;

    // Quality parameters
    constexpr int MAX_IMAGE_PIXELS_HIGH = 50 * 1024 * 1024;    // 50MP for high quality
    constexpr int MAX_IMAGE_PIXELS_ULTRA = 100 * 1024 * 1024;  // 100MP for ultra quality
    constexpr int BEZIER_SEGMENTS_MIN = 50;                     // Minimum Bézier segments
    constexpr int BEZIER_SEGMENTS_HIGH = 100;                   // High quality Bézier segments
    constexpr int BEZIER_SEGMENTS_ULTRA = 200;                  // Ultra quality Bézier segments
    constexpr double CONTOUR_SIMPLIFICATION_DRAFT = 0.5;       // Draft simplification tolerance
    constexpr double CONTOUR_SIMPLIFICATION_HIGH = 0.1;         // High quality simplification
    constexpr double CONTOUR_SIMPLIFICATION_ULTRA = 0.05;       // Ultra quality simplification
    
    // Raster parameters
    constexpr int MAX_RASTER_LINES = 500;
    constexpr int MAX_RASTER_WIDTH = 300;
    constexpr int DEFAULT_THRESHOLD = 128;
    
    // Contour parameters
    constexpr int MIN_CONTOUR_SIZE = 5;
    constexpr int SMALL_CONTOUR_SIZE = 10;
    constexpr int MEDIUM_CONTOUR_SIZE = 20;
    constexpr double MAX_OFFSET = 50.0;
    
    // Optimization parameters
    constexpr double OPTIMIZATION_TOLERANCE = 0.05;
    constexpr double MIN_SEGMENT_LENGTH = 0.2;
    constexpr double MERGE_DISTANCE = 1.0;
    
    // Timing (milliseconds)
    constexpr int CALIBRATION_STEP_MS = 1000;
    constexpr int MOVEMENT_STEP_MS = 20;
    constexpr int TIMER_INIT_MS = 100;
    
    // Scale factors
    constexpr double SCALE_FACTOR_SMALL = 1.2;
    constexpr double SCALE_FACTOR_MEDIUM = 1.6;
    constexpr double SCALE_FACTOR_LARGE = 1.8;
    
    // Grid spacing
    constexpr double GRID_SPACING_2D = 50.0;
    constexpr double GRID_SPACING_3D = 500.0;
}

namespace MathUtils {
    // Unified angle conversions
    inline double deg_to_rad(double degrees) {
        return degrees * M_PI / 180.0;
    }
    
    inline double rad_to_deg(double radians) {
        return radians * 180.0 / M_PI;
    }
    
    // Unified distance calculations
    inline double distance_2d(double x1, double y1, double x2, double y2) {
        double dx = x2 - x1;
        double dy = y2 - y1;
        return std::sqrt(dx * dx + dy * dy);
    }
    
    inline double distance_3d(double x1, double y1, double z1, double x2, double y2, double z2) {
        double dx = x2 - x1;
        double dy = y2 - y1;
        double dz = z2 - z1;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    }
    
    // Unified trajectory validation
    inline bool is_theta1_jump_safe(double current_theta1, double target_theta1) {
        double diff = std::abs(target_theta1 - current_theta1);
        if (diff <= RobotConstants::THETA1_JUMP_THRESHOLD) return true;
        
        // Check dangerous cross-workspace jumps
        return !((current_theta1 < RobotConstants::THETA1_MIN_SAFE && target_theta1 > RobotConstants::THETA1_MAX_SAFE) ||
                 (current_theta1 > RobotConstants::THETA1_MAX_SAFE && target_theta1 < RobotConstants::THETA1_MIN_SAFE));
    }
}