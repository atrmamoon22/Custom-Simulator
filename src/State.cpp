#include "State.hpp"

/*
void State::operator*(double h) {
    this->position *= h;
    this->velocity *= h;
    this->orientation.coeffs() *= h;
    this->angular_velocity *= h;
}

void State::operator+(const State& s1) {
    this->position += s1.position;
    this->velocity += s1.velocity;
    this->orientation.coeffs() += s1.orientation.coeffs();
    this->angular_velocity += s1.angular_velocity;
}
*/

State& State::operator+=(const State& s2) {
    position += s2.position;
    velocity += s2.velocity;
    orientation.coeffs() += s2.orientation.coeffs();
    angular_velocity += s2.angular_velocity;

    return *this;
}

State& State::operator*=(double h) {
    position *= h;
    velocity *= h;
    orientation.coeffs() *= h;
    angular_velocity *= h;

    return *this;
}

State eulerToState(const Euler_State& es) {
    State s;

    s.position = es.position;
    s.velocity = es.velocity;
    s.angular_velocity = es.angular_velocity;

    s.orientation =
        Eigen::AngleAxisd(es.euler_angles[2], vec3::UnitZ()) *
        Eigen::AngleAxisd(es.euler_angles[1], vec3::UnitY()) *
        Eigen::AngleAxisd(es.euler_angles[0], vec3::UnitX());

    return s;
}

Euler_State stateToEuler(const State& s) {
    Euler_State es;

    es.position = s.position;
    es.velocity = s.velocity;
    es.angular_velocity = s.angular_velocity;

    es.euler_angles = s.orientation.normalized().toRotationMatrix().eulerAngles(2, 1, 0).reverse();

    return es;
}

vec12 eulerToVector(const Euler_State& es) {
    vec12 v;

    v.segment<3>(0) = es.position;
    v.segment<3>(3) = es.velocity;
    v.segment<3>(6) = es.euler_angles;
    v.segment<3>(9) = es.angular_velocity;

    return v;
}

State vectorToState(const vec12& v) {
    State s;

    s.position = v.segment<3>(0);
    s.velocity = v.segment<3>(3);

    s.orientation =
        Eigen::AngleAxisd(v[8], vec3::UnitZ()) *
        Eigen::AngleAxisd(v[7], vec3::UnitY()) *
        Eigen::AngleAxisd(v[6], vec3::UnitX());

    s.angular_velocity = v.segment<3>(9);

    return s;
}