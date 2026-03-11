#ifndef SENSOR_MODEL_HPP
#define SENSOR_MODEL_HPP

#include "../physics/drone_state.hpp"

struct SensorData {
    double gyro_x;
    double gyro_y;
    double gyro_z;
    
    double accel_x;
    double accel_y;
    double accel_z;
};

class SensorModel {
public:
    virtual ~SensorModel() = default;

    /**
     * @brief Generate sensor readings from true system state
     */
    virtual SensorData generateData(const DroneState& true_state) = 0;
};

#endif // SENSOR_MODEL_HPP
