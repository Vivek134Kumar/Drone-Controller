#ifndef DRONE_STATE_HPP
#define DRONE_STATE_HPP

struct DroneState {
    // Position (meters)
    double x = 0.0;
    double y = 0.0;
    double z = 0.0; // Altitude, positive up

    // Velocity (meters/second)
    double vx = 0.0;
    double vy = 0.0;
    double vz = 0.0;

    // Attitude (degrees)
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;

    // Angular Velocity (degrees/second)
    // Body frame rates: p (roll rate), q (pitch rate), r (yaw rate)
    double p = 0.0;
    double q = 0.0;
    double r = 0.0;
};

#endif // DRONE_STATE_HPP
