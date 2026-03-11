cmake_minimum_required(VERSION 3.10)
project(DroneController)


set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


# Include directories
include_directories(.)

# Source files
set(SOURCES
    main.cpp
    utils/logger.cpp
    physics/physics_engine.cpp
    sensors/imu_simulator.cpp
    control/pid.cpp
    control/motor_mixer.cpp
    control/attitude_controller.cpp
    simulation/simulation_loop.cpp
)

# Executable
add_executable(DroneController ${SOURCES})
