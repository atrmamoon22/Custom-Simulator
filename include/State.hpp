#ifndef STATE_HPP
#define STATE_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "Maths.hpp"

using namespace Math;

struct State {
    vec3 position;
    vec3 velocity;
    quat orientation;
    vec3 angular_velocity;

    void operator*(double h);
    void operator+(const State& s1);
    State& operator+=(const State& s2);
    State& operator*=(double h);
};
#endif