#ifndef VEHICLE_CONFIG_HPP
#define VEHICLE_CONFIG_HPP

#include <Eigen/Dense>
#include <Eigen/SVD>
#include <Eigen/Geometry>

using namespace Math;

namespace VehicleConfig {

    // Thrusters

    inline constexpr double MAX_FOR_THRUST = 3.5f;      // in kgf
    inline constexpr double MAX_REV_THRUST = 2.5f;      // in kgf

    inline constexpr float THRUSTERS_POS[8][3] = {
        {0.2319f, -0.2319f, 0.0f},
        {0.2319f, 0.2319f, 0.0f},
        {-0.2319f, -0.2319f, 0.0f},
        {-0.2319f, 0.2319f, 0.0f},
        {0.1200f, -0.1580f, 0.0f},
        {0.1200f, 0.1580f, 0.0f},
        {-0.1200f, -0.1580f, 0.0f},
        {-0.1200f, 0.1580f, 0.0f}
    };
    inline constexpr int THRUSTERS_DIRECTION[8][3] = {
        {1, 1, 0},
        {1, -1, 0},
        {-1, 1, 0},
        {-1, -1, 0},
        {0, 0, 1},
        {0, 0, 1},
        {0, 0, 1}
    }; // Direction of positive force

    // Inertia

    inline constexpr float VEHICLE_MASS = 17.3f;
    inline constexpr float VEHICLE_Ixx = 0.8043058f;
    inline constexpr float VEHICLE_Iyy = 1.0919833f;
    inline constexpr float VEHICLE_Izz = 1.6520058f;

    // Volume displaced
    inline constexpr float VOLUME_DISPLACED_WATER = 0.02f;

    // Hydrodynamic constants

    inline constexpr float xDotU = 0.0f;
    inline constexpr float yDotV = 0.0f;
    inline constexpr float zDotW = 0.0f;

    inline constexpr float kDotP = 0.0f;
    inline constexpr float mDotQ = 0.0f;
    inline constexpr float nDotR = 0.0f;

    inline constexpr float xUabsU = -67.43f;
    inline constexpr float xU = -2.023f;

    inline constexpr float yVabsV = -56.43f;
    inline constexpr float yV = -1.69f;

    inline constexpr float zWabsW = -116.4f;
    inline constexpr float zW = -3.492f;

    inline constexpr float kPabsP = -5.18f;
    inline constexpr float kP = -0.21f;

    inline constexpr float mQabsQ = -5.228f;
    inline constexpr float mQ = -0.226f;

    inline constexpr float nRabsR = -9.00f;
    inline constexpr float nR = -0.45f;

    // Thruster Allocation

    inline const mat68 T = [] {
        mat68 mat = mat68::Zero();
        float moment[8][3];
        for (int i = 0; i < 8; i++) {                                                                                           // manual cross-product
            moment[i][0] = THRUSTERS_POS[i][1] * THRUSTERS_DIRECTION[i][2] - THRUSTERS_POS[i][2] * THRUSTERS_DIRECTION[i][1];
            moment[i][1] = THRUSTERS_POS[i][2] * THRUSTERS_DIRECTION[i][0] - THRUSTERS_POS[i][0] * THRUSTERS_DIRECTION[i][2];
            moment[i][2] = THRUSTERS_POS[i][0] * THRUSTERS_DIRECTION[i][1] - THRUSTERS_POS[i][1] * THRUSTERS_DIRECTION[i][0];
        }

        for (int i = 0; i < 8; i++) {                                                                                           // each col = [di rixdi]_transpose
            mat.col(i) << THRUSTERS_DIRECTION[i][0], THRUSTERS_DIRECTION[i][1], THRUSTERS_DIRECTION[i][2],
                        moment[i][0], moment[i][1], moment[i][2];
        }

        return mat;
    }();

    inline const mat86 T_plus = [] {                                        // SVD Pseudoinverse
        Eigen::JacobiSVD<mat68> svd(
            T, Eigen::ComputeFullU | Eigen::ComputeFullV
        );                                                                  // T = U*sigma*V_transpose

        const auto& S = svd.singularValues();                               // S = sigma

        mat86 S_plus = mat86::Zero();                                       // S+ = 0

        const double epsilon = 1e-6 * S(0);                                 // threshold for inversion

        for (int i = 0; i < 6; ++i)
        {
            if (S(i) > epsilon)
                S_plus(i, i) = 1.0 / S(i);                                  // S+ = 1/S if > epsilon
        }

        return (svd.matrixV() * S_plus * svd.matrixU().transpose()).eval(); // T+ = V*S+*U_transpose
    }();

}

#endif