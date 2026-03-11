#include "imu_simulator.hpp"
#include <chrono>

IMUSimulator::IMUSimulator(double noise_std_dev_deg_s)
    : gen_(std::chrono::system_clock::now().time_since_epoch().count()),
      noise_dist_(0.0, noise_std_dev_deg_s) 
{
}

SensorData IMUSimulator::generateData(const DroneState& true_state) {
    SensorData data;
    // Add Gaussian noise to true rates
    data.gyro_x = true_state.p + noise_dist_(gen_);
    data.gyro_y = true_state.q + noise_dist_(gen_);
    data.gyro_z = true_state.r + noise_dist_(gen_);
    
    // Assume Z is standard gravity for a static drone.
    // An advanced model would rotate the earth Z gravity vector by body orientation.
    data.accel_x = 0.0;
    data.accel_y = 0.0;
    data.accel_z = -9.81; 
    return data;
}
