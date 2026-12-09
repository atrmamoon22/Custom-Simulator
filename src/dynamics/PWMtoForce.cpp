#include "dynamics/PWMtoForce.hpp"

using namespace VehicleConfig;

void PWMtoForce::populateThrusterForces(float pwm[]) {
    for (int i = 0; i < 8; i++) {                       // from T1 to T8
        thrusterForces[i] = pwmToForce(pwm[i]);
        // std::cout<<thrusterForces[i]<<",";
    }
    // std::cout<<'\n';
}

double PWMtoForce::pwmToForce(float pwm) {
    double force = 0.0;
    if (pwm <= 1470) {
        force = -(1.76039251e-08)*(std::pow(pwm, 3)) + (5.61838863e-05)*(std::pow(pwm, 2)) - (4.68876355e-02)*(pwm) + 3.43221934e+00;  // in kgf
    } else if (pwm >= 1530) {
        pwm = 3000 - pwm;
        // force = -(1.80258467e-08)*(std::pow(pwm, 3)) + (1.09184800e-04)*(std::pow(pwm, 2)) - (2.02323186e-01)*(pwm) + 1.18530182e+02;  // in kgf
        force = (1.76039251e-08)*(std::pow(pwm, 3)) - (5.61838863e-05)*(std::pow(pwm, 2)) + (4.68876355e-02)*(pwm) - 3.43221934e+00;
    } else {
        force = 0;
    }

    return force * 9.80665;     // in Newtons
}

vec3 PWMtoForce::calculateNetForce() {             // in NED Frame
    double x = 0.0, y = 0.0, z = 0.0;
    for (int i = 0; i < 4; i++) {                       // Horizontal plane thrusters
        x += THRUSTERS_DIRECTION[i][0] * thrusterForces[i] * INV_SQRT2;
        y += THRUSTERS_DIRECTION[i][1] * thrusterForces[i] * INV_SQRT2;
    }
    for (int i = 4; i < 8; i++) {                       // Vertical thrusters
        z -= thrusterForces[i];
    }
    return vec3(x, y, z);
}

vec3 PWMtoForce::calculateNetTorque() {            // in NED Frame
    double x = 0.0, y = 0.0, z = 0.0;
    for (int i = 0; i < 4; i++) {                       // Horizontal plane thrusters
        z += (THRUSTERS_DIRECTION[i][0] * THRUSTERS_DIRECTION[i][1]) * thrusterForces[i] * THRUSTERS_POS[0][0]*SQRT2;
    }
    for (int i = 4; i < 8; i++) {                       // Vertical thrusters
        x += thrusterForces[i] * THRUSTERS_POS[i][1];
        y -= thrusterForces[i] * THRUSTERS_POS[i][0];
    }

    return vec3(x, y, z);
}