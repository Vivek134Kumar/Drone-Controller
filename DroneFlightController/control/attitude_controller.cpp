#include "attitude_controller.hpp"
#include <algorithm> // for clamp

AttitudeController::AttitudeController()
    // Outer Loop Tunings (Angle PIDs) - Moderate P to pull it slowly to flat 0
    : roll_angle_pid(1.5, 0.0, 0.0),   
      pitch_angle_pid(1.5, 0.0, 0.0),
      yaw_angle_pid(2.0, 0.0, 0.0),
      
      // Inner Loop Tunings (Rate PIDs) - Moderate P, High D to kill momentum
      roll_rate_pid(0.08, 0.005, 0.003, 0.2), 
      pitch_rate_pid(0.08, 0.005, 0.003, 0.2),
      yaw_rate_pid(0.1, 0.0, 0.0, 0.2)
{
}

void AttitudeController::set_targets(double target_roll, double target_pitch, double target_yaw) {
    target_roll_ = target_roll;
    target_pitch_ = target_pitch;
    target_yaw_ = target_yaw;
}

ControlOutput AttitudeController::update(const DroneState& state, double dt) {
    ControlOutput out;
    
    // --- ROLL AXIS ---
    // 1. Calculate desired rate from angle error
    double roll_rate_setpoint = roll_angle_pid.compute(target_roll_, state.roll, dt);
    
    // 2. Calculate control effort from rate error
    // Note: In real flight code, we would use gyro data, not state.p directly if distinct.
    // For simulation, state.p is our "measured" value (or passed from IMU).
    // Assuming 'state' here contains the IMU readings (simulated).
    out.roll_effort = roll_rate_pid.compute(roll_rate_setpoint, state.p, dt);
    
    // --- PITCH AXIS ---
    double pitch_rate_setpoint = pitch_angle_pid.compute(target_pitch_, state.pitch, dt);
    out.pitch_effort = pitch_rate_pid.compute(pitch_rate_setpoint, state.q, dt);
    
    // --- YAW AXIS ---
    double yaw_rate_setpoint = yaw_angle_pid.compute(target_yaw_, state.yaw, dt);
    out.yaw_effort = yaw_rate_pid.compute(yaw_rate_setpoint, state.r, dt);
    
    // Normalize/Clamp outputs to [-1, 1] for the mixer
    out.roll_effort   = std::clamp(out.roll_effort, -1.0, 1.0);
    out.pitch_effort  = std::clamp(out.pitch_effort, -1.0, 1.0);
    out.yaw_effort    = std::clamp(out.yaw_effort, -1.0, 1.0);
    
    return out;
}
