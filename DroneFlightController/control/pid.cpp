#include "pid.hpp"
#include <algorithm>


PID::PID(double kp, double ki, double kd, double max_integral)
    : kp_(kp), ki_(ki), kd_(kd), max_integral_(max_integral), 
      integral_error_(0.0), prev_measured_(0.0) {}

double PID::compute(double setpoint, double measured, double dt) {
    double error = setpoint - measured;

    // Proportional term
    double P = kp_ * error;

    // Integral term (with accumulation and clamping)
    integral_error_ += error * dt;
    
    // dt safety
    if (dt <= 0) {
        return P;
    }

    // Anti-windup
    if (max_integral_ > 0.0) {
        integral_error_ = std::clamp(integral_error_, -max_integral_, max_integral_);
    }
    
    double I = ki_ * integral_error_;

    // Derivative term (on measurement to avoid derivative kick)
    double derivative = (measured - prev_measured_) / dt;
    double D = -kd_ * derivative;

    prev_measured_ = measured;

    double output = P + I + D;
    
    // Clamp output to reasonable control effort scale [-1.0, 1.0] generally expected
    return std::clamp(output, -1.0, 1.0);
}

void PID::reset() {
    integral_error_ = 0.0;
    prev_measured_ = 0.0;
}
