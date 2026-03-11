#include "physics_engine.hpp"
#include <cmath>

PhysicsEngine::PhysicsEngine() {
    mass_ = 1.0; // kg
    gravity_ = 9.81; // m/s^2

    // Torque Factors (Sensitivity)
    ROLL_POWER = 5.0;
    PITCH_POWER = 5.0;
    YAW_POWER = 2.0;

    // Rotational inertia
    IXX = 0.02;
    IYY = 0.02;
    IZZ = 0.04;

    // Aerodynamic damping
    DRAG_FACTOR = 0.5;
}

DroneState PhysicsEngine::integrate(const DroneState& state, const MotorCommand& motors, double dt) {
    DroneState next_state = state;

    double m1 = motors.motors[0];
    double m2 = motors.motors[1];
    double m3 = motors.motors[2];
    double m4 = motors.motors[3];

    // Compute total thrust
    // Nominal hover is throttle=0.5 -> 4 * 0.5 = 2.0 units total command.
    // Assume nominal thrust = mass * gravity / 2.0 so 0.5 throttle maintains hover.
    double thrust_scale = (mass_ * gravity_) / 2.0;
    double total_thrust = (m1 + m2 + m3 + m4) * thrust_scale;

    // Compute Torques
    double roll_torque = (m2 + m3) - (m1 + m4);
    double pitch_torque = (m1 + m3) - (m2 + m4);
    double yaw_torque = (m3 + m4) - (m1 + m2);

    // Angular accelerations
    double p_dot = (roll_torque * ROLL_POWER) / IXX;
    double q_dot = (pitch_torque * PITCH_POWER) / IYY;
    double r_dot = (yaw_torque * YAW_POWER) / IZZ;

    // Apply drag to angular accelerations
    p_dot -= state.p * DRAG_FACTOR;
    q_dot -= state.q * DRAG_FACTOR;
    r_dot -= state.r * DRAG_FACTOR;

    // Update body rates
    next_state.p += p_dot * dt;
    next_state.q += q_dot * dt;
    next_state.r += r_dot * dt;

    // Update Attitude
    double phi = state.roll * M_PI / 180.0;
    double theta = state.pitch * M_PI / 180.0;

    double p_rad = state.p * M_PI / 180.0;
    double q_rad = state.q * M_PI / 180.0;
    double r_rad = state.r * M_PI / 180.0;

    double phi_dot = p_rad + q_rad * sin(phi) * tan(theta) + r_rad * cos(phi) * tan(theta);
    double theta_dot = q_rad * cos(phi) - r_rad * sin(phi);
    double psi_dot = r_rad * cos(phi) / cos(theta) + q_rad * sin(phi) / cos(theta);

    next_state.roll += phi_dot * dt * 180.0 / M_PI;
    next_state.pitch += theta_dot * dt * 180.0 / M_PI;
    next_state.yaw += psi_dot * dt * 180.0 / M_PI;

    // Translational dynamics
    // Approximate Z-Y-X rotation matrix for Z-axis thrust vector
    double ax = (total_thrust / mass_) * (cos(state.yaw * M_PI / 180.0) * sin(theta) * cos(phi) + sin(state.yaw * M_PI / 180.0) * sin(phi));
    double ay = (total_thrust / mass_) * (sin(state.yaw * M_PI / 180.0) * sin(theta) * cos(phi) - cos(state.yaw * M_PI / 180.0) * sin(phi));
    double az = (total_thrust / mass_) * (cos(theta) * cos(phi)) - gravity_;

    // Update velocities
    next_state.vx += ax * dt;
    next_state.vy += ay * dt;
    next_state.vz += az * dt;

    // Add drag damping for translation
    next_state.vx -= next_state.vx * 0.1 * dt;
    next_state.vy -= next_state.vy * 0.1 * dt;
    next_state.vz -= next_state.vz * 0.1 * dt;

    // Update positions
    next_state.x += next_state.vx * dt;
    next_state.y += next_state.vy * dt;
    next_state.z += next_state.vz * dt;

    // Simple ground floor
    if (next_state.z < 0.0) {
        next_state.z = 0.0;
        next_state.vz = 0.0;
    }

    return next_state;
}
