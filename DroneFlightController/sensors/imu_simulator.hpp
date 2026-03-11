#ifndef IMU_SIMULATOR_HPP
#define IMU_SIMULATOR_HPP

#include <random>
#include "../physics/drone_state.hpp"
#include "sensor_model.hpp"

class IMUSimulator : public SensorModel {
public:
    IMUSimulator(double noise_std_dev_deg_s);

    /**
     * @brief Generates noisy gyro measurements
     */
    SensorData generateData(const DroneState& true_state) override;

private:
    std::mt19937 gen_;
    std::normal_distribution<double> noise_dist_;
};

#endif // IMU_SIMULATOR_HPP
