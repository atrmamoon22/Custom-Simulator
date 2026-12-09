#include <iostream>
#include <fstream>
#include "dynamics/Tools.hpp"
#include "State.hpp"
#include "VehicleConfig.hpp"
#include "linearization/Linearization.hpp"
#include <cmath>
#include <chrono>

using Clock = std::chrono::steady_clock;

void csv(std::ofstream& file, vec3 pos, vec3 vel, int step);        // store position and velocity in a csv file

int main() {

	int i = 0;
	vec12 x0 = vec12(0, 0, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0);
	vec6 u0 = vec6(0, 0, 0, 0, 0, 0);

	/*std::cout << T << std::endl;
	std::cout << T_plus << std::endl;
	std::cout << T * T_plus <<std::endl;*/			// should be identity

	Linearization linearization;
	mat12 A = linearization.calculateA(x0, u0);
	mat126 B = linearization.calculateB(x0, u0);

	std::cout << A << std::endl;
	std::cout << B << std::endl;

	vec8 thrusts = T_plus * u0;

    double max_thrust = thrusts.cwiseAbs().maxCoeff();

    if (max_thrust > 1.0) {
        thrusts /= max_thrust;
    }

    float pwm[8];
    for (int i = 0; i < 8; i++) {
        pwm[i] = linearization.to_pwm(thrusts[i]);
    }

	State s = vectorToState(x0);
 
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
		Tools::Runge_Kutta4(&s, Tools::f, pwm);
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