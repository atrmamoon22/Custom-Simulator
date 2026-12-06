#include "Tools.hpp"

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