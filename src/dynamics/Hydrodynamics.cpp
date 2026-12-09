#include "dynamics/Hydrodynamics.hpp"

using namespace VehicleConfig;

vec3 Hydrodynamics::calculateQuadraticDrag(vec3 vel) {
    // std::cout<<vel.x<<","<<vel.y<<","<<vel.z<<std::endl;
    double x = 0.0f, y = 0.0f, z = 0.0f;
    x = xUabsU * std::abs(vel.x()) * vel.x();
    y = yVabsV * std::abs(vel.y()) * vel.y();
    z = zWabsW * std::abs(vel.z()) * vel.z();
    // std::cout<<x<<","<<y<<","<<z<<std::endl;
    return vec3(x, y, z);
}

vec3 Hydrodynamics::calculateLinearDrag(vec3 vel) {
    double x = 0.0f, y = 0.0f, z = 0.0f;
    x = xU * vel.x();
    y = yV * vel.y();
    z = zW * vel.z();
    // std::cout<<x<<","<<y<<","<<z<<std::endl;
    return vec3(x, y, z);
}

vec3 Hydrodynamics::calculateCorriolisA(vec3 vel, vec3 ang_vel, bool torque) {
    vec3 M_A_linear = vec3(xDotU, yDotV, zDotW);
    vec3 p = M_A_linear.cwiseProduct(vel);
   
    if (!torque) {
        vec3 test = ang_vel.cross(p);
        // std::cout<<test.x<<","<<test.y<<","<<test.z<<std::endl;
        return test;
    } else {
        vec3 M_A_angular = vec3(kDotP, mDotQ, nDotR);
        vec3 h = M_A_angular.cwiseProduct(ang_vel);
        return (ang_vel.cross(h) + vel.cross(p));
    }
}

vec3 Hydrodynamics::calculateCorriolisRB(vec3 vel, vec3 ang_vel, bool torque) {
    vec3 p = VEHICLE_MASS * vel;        // if center of gravity is not at center, add vel.cross(rB), where rB is distance between center of gravity and body center
   
    if (!torque) {
        vec3 test = ang_vel.cross(p);
        // std::cout<<test.x<<","<<test.y<<","<<test.z<<std::endl;
        return test;
    } else {
        vec3 MomentOfInertia = vec3(VEHICLE_Ixx, VEHICLE_Iyy, VEHICLE_Izz);
        vec3 h = MomentOfInertia.cwiseProduct(ang_vel);
        return ang_vel.cross(h);        // if center of gravity is not at center, add vel.cross(p), where p is new p
    }
}