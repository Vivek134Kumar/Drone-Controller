#include "motor_mixer.hpp"
#include <algorithm>

MotorCommand MotorMixer::mix(double throttle, double roll_cmd, double pitch_cmd, double yaw_cmd) {
    MotorCommand cmd;
    
    // Quad-X Mixing Configuration
    // Layout:
    //  3   1    (CW   CCW)
    //    X
    //  2   4    (CCW  CW)
    //
    // Note: Signs depend on motor rotation direction and frame reference.
    // Standard assignments often vary, but a common one for X configuration:
    // Front Right (1): -Roll, +Pitch, -Yaw
    // Rear Left   (2): +Roll, -Pitch, -Yaw
    // Front Left  (3): +Roll, +Pitch, +Yaw
    // Rear Right  (4): -Roll, -Pitch, +Yaw
    
    // Let's us a simple verifyable mix:
    // Roll: Right motors decrease, Left motors increase to roll right.
    // Pitch: Front motors increase, Rear motors decrease to pitch back.
    // Yaw: CW motors increase, CCW motors decrease to yaw right.

    // Motor 1 (Front Right, CCW): 
    double m1 = throttle - roll_cmd + pitch_cmd - yaw_cmd;
    
    // Motor 2 (Rear Left, CCW):
    double m2 = throttle + roll_cmd - pitch_cmd - yaw_cmd;
    
    // Motor 3 (Front Left, CW):
    double m3 = throttle + roll_cmd + pitch_cmd + yaw_cmd;
    
    // Motor 4 (Rear Right, CW):
    double m4 = throttle - roll_cmd - pitch_cmd + yaw_cmd;

    // Clap values to [0.0, 1.0]
    cmd.motors[0] = std::clamp(m1, 0.0, 1.0);
    cmd.motors[1] = std::clamp(m2, 0.0, 1.0);
    cmd.motors[2] = std::clamp(m3, 0.0, 1.0);
    cmd.motors[3] = std::clamp(m4, 0.0, 1.0);

    return cmd;
}
