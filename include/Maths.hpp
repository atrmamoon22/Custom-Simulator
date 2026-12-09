#ifndef MATHS_HPP
#define MATHS_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace Math {

    using vec3 = Eigen::Vector3d;
    using vec6 = Eigen::Matrix<double, 6, 1>;
    using vec8 = Eigen::Matrix<double, 8, 1>;
    using vec12 = Eigen::Matrix<double, 12, 1>;


    using mat3 = Eigen::Matrix3d;
    using mat6 = Eigen::Matrix<double, 6, 6>;
    using mat68 = Eigen::Matrix<double, 6, 8>;
    using mat86 = Eigen::Matrix<double, 8, 6>;
    using mat12 = Eigen::Matrix<double, 12, 12>;
    using mat126 = Eigen::Matrix<double, 12, 6>;

    using quat = Eigen::Quaterniond;
    using quatf = Eigen::Quaternionf;

    inline constexpr float PI = 3.14159265358979323846f;
    inline constexpr float TWO_PI = 2 * PI;
    inline constexpr float HALF_PI = PI / 2.0f;
    inline constexpr float SQRT2 = 1.41421356237f;
    inline constexpr float INV_SQRT2 = 0.70710678118f;

    inline constexpr float WATER_DENSITY = 1000;        // in (kg per meters cube)
    inline constexpr float AIR_DENSITY = 1.225f;
    inline constexpr float TIMESTEP = 0.01;
};
#endif