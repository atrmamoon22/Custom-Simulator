#ifndef LINEARIZATION_HPP
#define LINEARIZATION_HPP

#include "Maths.hpp"
#include "State.hpp"
#include "dynamics/Tools.hpp"
#include "VehicleConfig.hpp"
#include <iostream>
#include "FiniteDifference.hpp"

using namespace Math;
class Linearization {
    public:
        float to_pwm(double thrust);
        
        Euler_State f(vec12 x, vec6 u);             // xdot = f(x,u)

        mat12 calculateA(const vec12& x0, const vec6& u0);
        mat126 calculateB(const vec12& x0, const vec6& u0);
};
#endif