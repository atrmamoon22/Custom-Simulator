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

struct Euler_State {
    vec3 position;
    vec3 velocity;
    vec3 euler_angles;
    vec3 angular_velocity;
};

State eulerToState(const Euler_State& es);
Euler_State stateToEuler(const State& s);
vec12 eulerToVector(const Euler_State& es);
State vectorToState(const vec12& v);

#endif