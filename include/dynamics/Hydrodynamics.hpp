#ifndef HYDRODYNAMICS_HPP
#define HYDRODYNAMICS_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "Maths.hpp"
#include <iostream>
#include <cmath>
#include "VehicleConfig.hpp"

using namespace Math;

class Hydrodynamics {
    public:
        static vec3 calculateLinearDrag(vec3 vel);

        static vec3 calculateQuadraticDrag(vec3 vel);

        static vec3 calculateCorriolisA(vec3 vel, vec3 ang_vel, bool torque);

        static vec3 calculateCorriolisRB(vec3 vel, vec3 ang_vel, bool torque);
};
#endif