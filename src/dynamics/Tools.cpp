#include "dynamics/Tools.hpp"

void Tools::f(State* s, float* pwm) {
    const quat q  = s->orientation.normalized();
    const vec3 vb = q.conjugate() * s->velocity;          // world -> body
    const vec3 wb = q.conjugate() * s->angular_velocity;  // world -> body

    PWMtoForce pwmtoforce;
    pwmtoforce.populateThrusterForces(pwm);

    vec3 force = pwmtoforce.calculateNetForce();
    force += Hydrodynamics::calculateLinearDrag(vb);
    force += Hydrodynamics::calculateQuadraticDrag(vb);
    force += Hydrodynamics::calculateCorriolisA(vb, wb, false);
    force += Hydrodynamics::calculateCorriolisRB(vb, wb, false);
    force += q.conjugate() * vec3(0, 0, VEHICLE_MASS * 9.81);
	if(s->position.z()>=0.0){
    	force += q.conjugate() * vec3(0, 0, -WATER_DENSITY * VOLUME_DISPLACED_WATER * 9.81);
	}else{
		force += q.conjugate() * vec3(0, 0, -AIR_DENSITY * VOLUME_DISPLACED_WATER * 9.81);
	}

    vec3 torque = pwmtoforce.calculateNetTorque();
    torque += Hydrodynamics::calculateLinearDrag(wb);
    torque += Hydrodynamics::calculateQuadraticDrag(wb);
    torque += Hydrodynamics::calculateCorriolisA(vb, wb, true);
    torque += Hydrodynamics::calculateCorriolisRB(vb, wb, true);

    const vec3 totalMass_linear = vec3(VEHICLE_MASS + xDotU, VEHICLE_MASS + yDotV, VEHICLE_MASS + zDotW);
    const vec3 totalInertia     = vec3(VEHICLE_Ixx + kDotP, VEHICLE_Iyy + mDotQ, VEHICLE_Izz + nDotR);

    const vec3 H    = totalInertia.cwiseProduct(wb);
    const vec3 wdot = (torque - wb.cross(H)).cwiseQuotient(totalInertia);

    quat omega(0.0, s->angular_velocity.x(), s->angular_velocity.y(), s->angular_velocity.z());
    quat qdot;
    qdot.coeffs() = 0.5 * (omega * q).coeffs();

    s->position         = s->velocity;   // must stay before the velocity write
    s->velocity         = q * force.cwiseQuotient(totalMass_linear);
    s->angular_velocity = q * wdot;
    s->orientation      = qdot;
}

void Tools::Runge_Kutta4(State* s, void (*f)(State*, float*), float* pwm) {
    const double h = TIMESTEP;
    State s0 = *s;                                                   // original state

    f(s, pwm); *s *= h;                              State ds = *s;  // k1
    *s *= 0.5;  *s += s0; f(s, pwm); *s *= 2.0 * h;  ds += *s;       // + 2k2
    *s *= 0.25; *s += s0; f(s, pwm); *s *= 2.0 * h;  ds += *s;       // + 2k3
    *s *= 0.5;  *s += s0; f(s, pwm); *s *= h;        ds += *s;       // + k4

    ds *= 1.0 / 6.0;
    s0 += ds;
    s0.orientation.normalize();
    *s = s0;
}