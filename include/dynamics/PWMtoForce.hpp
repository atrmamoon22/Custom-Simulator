#ifndef PWM_TO_FORCE_HPP
#define PWM_TO_FORCE_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "Maths.hpp"
#include <cmath>
#include <iostream>
#include "VehicleConfig.hpp"

using namespace Math;

class PWMtoForce {
    public:
        vec3 calculateNetForce();

        vec3 calculateNetTorque();

        double pwmToForce(float pwm);

        void populateThrusterForces(float pwms[]);

    private:
        double thrusterForces[8] = {};
};
#endif