#include <iostream>
#include <fstream>
#include "Hydrodynamics.hpp"
#include "VehicleInfo.hpp"
#include "PWMtoForce.hpp"
#include "Tools.hpp"
#include "State.hpp"
#include <cmath>
#include <chrono>

using namespace VehicleInfo;
using namespace Math;
using Clock = std::chrono::steady_clock;

void f(State* s, float* pwm);				// replaces the value in s with its derivative
void csv(std::ofstream& file, vec3 pos, vec3 vel, int step);        // store position and velocity in a csv file
float to_pwm(double thrust);

int main() {

	int i = 0;
	State s{vec3(0, 0, 5),        // position
		 vec3(0, 0, 0),		   // velocity
		  quat(1, 0, 0, 0),	   // orientation
		   vec3(0, 0, 0)};	       // angular velocity

	vec6 desired_wrench = vec6(0, 0, 0, 0, 0, 5);

	mat6 shouldbeidentity = T * T_plus;
	std::cout << T << std::endl;
	std::cout << T_plus << std::endl;
	std::cout << shouldbeidentity <<std::endl;

	vec8 thrusts = T_plus * desired_wrench;
	double max_thrust = thrusts.cwiseAbs().maxCoeff();
	if (max_thrust > 1.0)
		thrusts /= max_thrust;
	float pwm[8];

	for(int i=0; i<8; i++){
		pwm[i] = to_pwm(thrusts[i]);
	}

	for (int i = 0; i < 8; i++) {
		std::cout << thrusts(i) << std::endl;
	}
	for (int i = 0; i < 8; i++) {
		std::cout << pwm[i] << std::endl;
	}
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

float to_pwm(double thrust){
	thrust = thrust*2.35;
	float pwm;
	if(abs(thrust)<0.01){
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