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