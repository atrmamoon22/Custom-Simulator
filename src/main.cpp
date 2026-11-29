#include <iostream>
#include <fstream>
#include "Hydrodynamics.hpp"
#include "VehicleInfo.hpp"
#include "PWMtoForce.hpp"
#include "Tools.hpp"
#include "State.hpp"
#include <chrono>

using namespace VehicleInfo;
using namespace Math;
using Clock = std::chrono::steady_clock;

void f(State* s, float* pwm);				// replaces the value in s with its derivative
void csv(std::ofstream& file, vec3 pos, vec3 vel, int step);        // store position and velocity in a csv file

int main() {

	int i = 0;
	State s{vec3(0, 0, 0),        // position
		 vec3(0, 0, 0),		   // velocity
		  quat(1, 0, 0, 0),	   // orientation
		   vec3(0, 0, 0)};	       // angular velocity
	float pwm[8] = {1600, 1600, 1400, 1400, 1500, 1500, 1500, 1500};

	//std::ofstream file("pose.csv");

	while(i < 1000000) {

		//csv(file, s.position, s.velocity, i);
		std::cout<<"seconds: "<<(0.01f*i)<<std::endl;
		std::cout<<"xyz: "<<s.position.x()<<","<<s.position.y()<<","<<s.position.z()<<std::endl;
		std::cout<<"uvw: "<<s.velocity.x()<<","<<s.velocity.y()<<","<<s.velocity.z()<<std::endl;
		//vec3 rpy = glm::eulerAngles(s.orientation);
		vec3 rpy = s.orientation.toRotationMatrix().eulerAngles(0, 1, 2);
		std::cout<<"rpy: "<<rpy.x()<<","<<rpy.y()<<","<<rpy.z()<<std::endl;
		std::cout<<"pqr: "<<s.angular_velocity.x()<<","<<s.angular_velocity.y()<<","<<s.angular_velocity.z()<<std::endl;
		// glm::quat q = glm::normalize(glm::quat(1,0,0,0));
		// std::cout<<q.w<<","<<q.x<<","<<q.y<<","<<q.z<<std::endl;
		std::cout<<"-------------------------------------------------"<<std::endl;
		Tools::Runge_Kutta4(&s, f, pwm);
		i++;
		
	}
	return 0;
}

void csv(std::ofstream& file, vec3 pos, vec3 vel, int step) {
	
	file << 0.01f*step << ","
		 << pos.x() << ","
		 << pos.y() << ","
		 << pos.z() << ","
		 << vel.x() << ","
		 << vel.y() << ","
		 << vel.z()
		 << "\n";
}

void f(State* s, float* pwm) {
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
    force += q.conjugate() * vec3(0, 0, -WATER_DENSITY * VOLUME_DISPLACED_WATER * 9.81);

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

/*void f(State* s, float* pwm) {
	// Calculate forces and torques. Input v and w in body frame. Use glm overload for (q^-1)vq to convert from world frame to body frame

	PWMtoForce pwmtoforce;
	pwmtoforce.populateThrusterForces(pwm);

	vec3 force = pwmtoforce.calculateNetForce();
	// std::cout<<force.x<<","<<force.y<<","<<force.z<<std::endl;
	// glm::vec3 test = s->velocity * s->orientation;
	// std::cout<<s->velocity.x<<","<<s->velocity.y<<","<<s->velocity.z<<" | "<<s->orientation.w<<","<<s->orientation.x<<","<<s->orientation.y<<","<<s->orientation.z<<" | "<<test.x<<","<<test.y<<","<<test.z<<std::endl;
	force += Hydrodynamics::calculateLinearDrag(s->velocity * s->orientation);
	// std::cout<<force.x<<","<<force.y<<","<<force.z<<std::endl;
	force += Hydrodynamics::calculateQuadraticDrag(s->velocity * s->orientation);
	// std::cout<<force.x<<","<<force.y<<","<<force.z<<std::endl;
	force += Hydrodynamics::calculateCorriolisA(s->velocity * s->orientation, s->angular_velocity * s->orientation, false);
	/// std::cout<<force.x<<","<<force.y<<","<<force.z<<std::endl;
	force += Hydrodynamics::calculateCorriolisRB(s->velocity * s->orientation, s->angular_velocity * s->orientation, false);
	// std::cout<<force.x<<","<<force.y<<","<<force.z<<std::endl;
	//force += glm::vec3(0, 0, VEHICLE_MASS * 9.81) * s->orientation;        // gravity in body frame. Using glm overload for (q^-1)vq
	force += s->orientation.conjugate() * vec3(0, 0, VEHICLE_MASS * 9.81);
	// std::cout<<force.x<<","<<force.y<<","<<force.z<<std::endl;
	//force += glm::vec3(0, 0, -WATER_DENSITY * VOLUME_DISPLACED_WATER * 9.81) * s->orientation;        // bouyancy in body frame. Using glm overload for (q^-1)vq
	force += s->orientation.conjugate() * vec3(0, 0, -WATER_DENSITY * VOLUME_DISPLACED_WATER * 9.81);
	// std::cout<<force.x<<","<<force.y<<","<<force.z<<std::endl;

	vec3 torque = pwmtoforce.calculateNetTorque();
	// std::cout<<torque.x<<","<<torque.y<<","<<torque.z<<std::endl;
	torque += Hydrodynamics::calculateLinearDrag(s->angular_velocity * s->orientation);
	torque += Hydrodynamics::calculateQuadraticDrag(s->angular_velocity * s->orientation);
	torque += Hydrodynamics::calculateCorriolisA(s->velocity * s->orientation, s->angular_velocity * s->orientation, true);
	torque += Hydrodynamics::calculateCorriolisRB(s->velocity * s->orientation, s->angular_velocity * s->orientation, true);
	// std::cout<<force.x<<","<<force.y<<","<<force.z<<" | "<<torque.x<<","<<torque.y<<","<<torque.z<<std::endl;

	s->position = s->velocity;
	vec3 totalMass_linear = vec3(VEHICLE_MASS + xDotU, VEHICLE_MASS + yDotV, VEHICLE_MASS + zDotW);
	//s->velocity = s->orientation * (force / totalMass_linear);        // convert accel_body to accel_world. Using glm overload for qv(q^-1)
	s->velocity = s->orientation * (force.cwiseQuotient(totalMass_linear));

	//glm::quat orientationDot = 0.5f * (glm::quat(0, s->angular_velocity.x, s->angular_velocity.y, s->angular_velocity.z) * s->orientation);        // qDot = 1/2 * w_world * q
	quat omega(
		0.0,
		s->angular_velocity.x(),
		s->angular_velocity.y(),
		s->angular_velocity.z()
	);
	quat orientationDot = 0.5 * (omega * s->orientation);
	vec3 totalInertia = vec3(VEHICLE_Ixx + kDotP, VEHICLE_Iyy + mDotQ, VEHICLE_Izz + nDotR);
	//glm::vec3 H = totalInertia * (s->angular_velocity * s->orientation);        // calculate H_body. Using glm overload for (q^-1)vq
	vec3 H = totalInertia.cwiseProduct(s->orientation.conjugate() * s->angular_velocity);
	//glm::vec3 angular_velocityDot = (torque - glm::cross(s->angular_velocity * s->orientation, H)) / totalInertia;        // calculate wDot in body frame
	vec3 angular_velocityDot = (torque - (s->angular_velocity * s->orientation) .cross(H)).cwiseQuotient(totalInertia);
	s->angular_velocity = s->orientation * angular_velocityDot;        // convert back to world frame and store

	s->orientation = orientationDot;
	// std::cout<<s->orientation.w<<","<<s->orientation.x<<","<<s->orientation.y<<","<<s->orientation.z<<std::endl;
}*/