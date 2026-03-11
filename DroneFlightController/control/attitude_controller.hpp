#ifndef ATTITUDE_CONTROLLER_HPP
#define ATTITUDE_CONTROLLER_HPP

#include "pid.hpp"
#include "flight_controller.hpp"
#include "../physics/drone_state.hpp"

class AttitudeController : public FlightController {
public:
    AttitudeController();

    void set_targets(double target_roll, double target_pitch, double target_yaw);

    /**
     * @brief Compute control efforts based on target attitude and current state.
     * 
     * @param state Current estimated state (angles and rates)
     * @param dt Time step
     * @return ControlOutput Normalized control efforts [-1, 1]
     */
    ControlOutput update(const DroneState& state, double dt) override;

private:
    double target_roll_ = 0.0;
    double target_pitch_ = 0.0;
    double target_yaw_ = 0.0;

    // Cascaded PIDs for each axis
    // Outer Loop: Angle -> Rate
    PID roll_angle_pid;
    PID pitch_angle_pid;
    PID yaw_angle_pid;
    
    // Inner Loop: Rate -> Control Output
    PID roll_rate_pid;
    PID pitch_rate_pid;
    PID yaw_rate_pid;
};

#endif // ATTITUDE_CONTROLLER_HPP
