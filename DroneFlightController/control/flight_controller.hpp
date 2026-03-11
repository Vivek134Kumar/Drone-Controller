#ifndef FLIGHT_CONTROLLER_HPP
#define FLIGHT_CONTROLLER_HPP

#include "../physics/drone_state.hpp"

struct ControlOutput {
    double roll_effort;
    double pitch_effort;
    double yaw_effort;
};

class FlightController {
public:
    virtual ~FlightController() = default;

    /**
     * @brief Compute control efforts based on estimated state.
     */
    virtual ControlOutput update(const DroneState& estimated_state, double dt) = 0;
};

#endif // FLIGHT_CONTROLLER_HPP
