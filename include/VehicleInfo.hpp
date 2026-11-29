#ifndef VEHICLE_INFO_HPP
#define VEHICLE_INFO_HPP

namespace VehicleInfo {

    inline constexpr int HOR_THRUSTERS_QUADRANT[4][2] = {
        {1, 1},
        {1, -1},
        {-1, 1},
        {-1, -1}
    }; // Quadrant of direction of positive force

    inline constexpr float VEHICLE_MASS = 17.3f;
    inline constexpr float VEHICLE_Ixx = 0.8043058f;
    inline constexpr float VEHICLE_Iyy = 1.0919833f;
    inline constexpr float VEHICLE_Izz = 1.6520058f;

    inline constexpr float VOLUME_DISPLACED_WATER = 0.0173f;
    inline constexpr float HOR_THRUSTERS_DIST_FROM_Z_AXIS = 0.328f;

    inline constexpr float VER_THRUSTERS_POS[4][2] = {
        {0.1200f, -0.1580f},
        {0.1200f, 0.1580f},
        {-0.1200f, -0.1580f},
        {-0.1200f, 0.1580f}
    };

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

}

#endif