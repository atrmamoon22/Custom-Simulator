#include "linearization/Linearization.hpp"

Euler_State Linearization::f(vec12 x, vec6 u){
    Euler_State es;
    es.position         = x.segment<3>(0);
    es.velocity         = x.segment<3>(3);
    es.euler_angles     = x.segment<3>(6);
    es.angular_velocity = x.segment<3>(9);

    State s = eulerToState(es);

    vec8 thrusts = T_plus * u;

    double max_thrust = thrusts.cwiseAbs().maxCoeff();

    if (max_thrust > 1.0) {
        thrusts /= max_thrust;
    }

    float pwm[8];
    for (int i = 0; i < 8; i++) {
        pwm[i] = to_pwm(thrusts[i]);
    }

    Tools tools;
    tools.f(&s, pwm);               // nonlinear dynamics

    Euler_State dx;
    dx.position = s.position;
    dx.velocity = s.velocity;
    dx.angular_velocity = s.angular_velocity;

    // Calculate Euler angle rates using ORIGINAL state
    const double roll  = es.euler_angles[0];
    const double pitch = es.euler_angles[1];

    const vec3 omega_body = eulerToState(es).orientation.conjugate() * es.angular_velocity;

    const double p = omega_body[0];
    const double q = omega_body[1];
    const double r = omega_body[2];

    dx.euler_angles[0] = p + q * std::sin(roll) * std::tan(pitch) + r * std::cos(roll) * std::tan(pitch);

    dx.euler_angles[1] = q * std::cos(roll) - r * std::sin(roll);

    dx.euler_angles[2] = (q * std::sin(roll) + r * std::cos(roll)) / std::cos(pitch);

    return dx;
}

mat12 Linearization::calculateA(const vec12& x0, const vec6& u0) {

    return centralDifference<12>(
        x0,
        [&](const vec12& x) {
            return eulerToVector(f(x, u0));
        }
    );
}

mat126 Linearization::calculateB(const vec12& x0, const vec6& u0) {

    return centralDifference<6>(
        u0,
        [&](const vec6& u) {
            return eulerToVector(f(x0, u));
        }
    );
}

float Linearization::to_pwm(double thrust){
	thrust = thrust*2.35;
	float pwm;
	if(std::abs(thrust)<0.01){
		return 1500.0f;
	}
	else if(thrust<0){
		pwm = (4.58585333)*(std::pow(thrust, 3)) + (35.21660561)*(std::pow(thrust, 2)) + (169.73509491)*(thrust) + 1464.33710736;
	}
	else if(thrust>0){
		pwm = (2.22716503)*(std::pow(thrust, 3)) - (22.22716503)*(std::pow(thrust, 2)) + (135.44774899)*(thrust) + 1535.90291842;
	}
	return pwm;
}