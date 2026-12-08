#include "scara_model.h"

#include <cmath>
#include <cstdint>
#include <cstring>

namespace scara_model {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

std::array<double, 3> Pose::apply(double px, double py, double pz) const {
    const double a = yaw_deg * kPi / 180.0;
    return {std::cos(a) * px - std::sin(a) * py + x,
            std::sin(a) * px + std::cos(a) * py + y,
            pz + z};
}

double z_travel(double z_app, double z_home) {
    return kZSwitchTravelMm - (z_home - z_app);
}

Pose body_pose(Body body, double theta1_math_deg, double theta2_math_deg, double z_travel_mm) {
    switch (body) {
    case Body::Base:
        return {90.0, 0.0, 0.0, 0.0};
    case Body::Column:
        return {theta1_math_deg, 0.0, 0.0, 0.0};
    case Body::Arm1:
        return {theta1_math_deg, 0.0, 0.0, z_travel_mm};
    case Body::Arm2: {
        // Gira (theta2 - 90) alrededor de J2, que a su vez gira theta1 alrededor de J1
        const double yaw = theta1_math_deg + theta2_math_deg - 90.0;
        const double a1 = theta1_math_deg * kPi / 180.0;
        const double a = yaw * kPi / 180.0;
        return {yaw,
                kLink1Mm * (std::cos(a1) - std::cos(a)),
                kLink1Mm * (std::sin(a1) - std::sin(a)),
                z_travel_mm};
    }
    }
    return {0.0, 0.0, 0.0, 0.0};
}

const char* body_name(Body body) {
    switch (body) {
    case Body::Base:   return "base";
    case Body::Column: return "column";
    case Body::Arm1:   return "arm1";
    case Body::Arm2:   return "arm2";
    }
    return "";
}

const char* material_name(Material material) {
    switch (material) {
    case Material::Printed:     return "printed";
    case Material::Metal:       return "metal";
    case Material::Motor:       return "motor";
    case Material::Belt:        return "belt";
    case Material::Electronics: return "electronics";
    }
    return "";
}

std::array<float, 3> material_color(Material material) {
    switch (material) {
    case Material::Printed:     return {0.93f, 0.55f, 0.16f};
    case Material::Metal:       return {0.74f, 0.76f, 0.80f};
    case Material::Motor:       return {0.30f, 0.31f, 0.34f};
    case Material::Belt:        return {0.22f, 0.22f, 0.22f};
    case Material::Electronics: return {0.16f, 0.62f, 0.34f};
    }
    return {1.0f, 1.0f, 1.0f};
}

bool parse_binary_stl(const char* data, std::size_t size, std::vector<Triangle>& out) {
    constexpr std::size_t kHeader = 84;
    constexpr std::size_t kRecord = 50;
    out.clear();
    if (data == nullptr || size < kHeader) return false;

    std::uint32_t count = 0;
    std::memcpy(&count, data + 80, sizeof(count)); // little-endian
    if ((size - kHeader) / kRecord != count || (size - kHeader) % kRecord != 0) return false;

    static_assert(sizeof(Triangle) == 12 * sizeof(float), "Triangle sin relleno");
    out.resize(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        std::memcpy(&out[i], data + kHeader + i * kRecord, sizeof(Triangle));
    }
    return true;
}

} // namespace scara_model
