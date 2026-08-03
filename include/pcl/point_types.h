#ifndef AVOID_MPC_PCL_POINT_TYPES_H
#define AVOID_MPC_PCL_POINT_TYPES_H

#include <cstdint>

namespace pcl {

struct PointXYZ {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};

    PointXYZ() = default;
    PointXYZ(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {
    }
};

struct PointXYZRGB {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
    std::uint8_t r{0};
    std::uint8_t g{0};
    std::uint8_t b{0};
};

} // namespace pcl

#endif
