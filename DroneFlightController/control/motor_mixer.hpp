#ifndef MOTOR_MIXER_HPP
#define MOTOR_MIXER_HPP

#include <array>

struct MotorCommand {
    std::array<double, 4> motors; // front_left, front_right, rear_right, rear_left
};

class MotorMixer {
public:
    /**
     * @brief Mixes roll, pitch, yaw, and throttle commands into motor outputs for a Quad-X configuration.
     * 
     * @param throttle Desired throttle [0.0, 1.0]
     * @param roll_cmd Roll control effort [-1.0, 1.0]
     * @param pitch_cmd Pitch control effort [-1.0, 1.0]
     * @param yaw_cmd Yaw control effort [-1.0, 1.0]
     * @return MotorCommand Containing 4 motor values
     */
    MotorCommand mix(double throttle, double roll_cmd, double pitch_cmd, double yaw_cmd);
};

#endif // MOTOR_MIXER_HPP
