#ifndef TOOLS_HPP
#define TOOLS_HPP

#include "State.hpp"
#include "dynamics/Hydrodynamics.hpp"
#include "VehicleConfig.hpp"
#include "dynamics/PWMtoForce.hpp"
#include <iostream>
#include "Maths.hpp"

using namespace VehicleConfig;
using namespace Math;

class Tools {
    public:
        static void f(State* s, float* pwm);				// replaces the value in s with its derivative
        static void Runge_Kutta4(State* s, void (*f)(State*, float*), float* pwm);
};
#endif