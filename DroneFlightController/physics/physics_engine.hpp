#ifndef PHYSICS_ENGINE_HPP
#define PHYSICS_ENGINE_HPP

#include "drone_state.hpp"
#include "../control/motor_mixer.hpp"

class PhysicsEngine {
public:
    PhysicsEngine();

    /**
     * @brief Integrates the physics for one time step and returns the updated state.
     */
    DroneState integrate(const DroneState& state, const MotorCommand& forces, double dt);

private:
    double mass_;
    double gravity_;

    // Torque Factors (Sensitivity)
    double ROLL_POWER;
    double PITCH_POWER;
    double YAW_POWER;

    // Rotational inertia
    double IXX;
    double IYY;
    double IZZ;

    // Aerodynamic damping
    double DRAG_FACTOR;
};

#endif // PHYSICS_ENGINE_HPP
