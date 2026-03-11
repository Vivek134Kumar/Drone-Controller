# C++ Drone Flight Controller Simulation

A professional-grade, modular flight controller simulation written in C++17. This project demonstrates a **Cascaded PID control architecture**, varying physics simulation, and realistic sensor noise handling—designed for strict constraints (no external libraries, purely standard C++).

## 🚀 Key Features

*   **Cascaded Control System**:
    *   **Outer Loop**: Angle Controller (Stabilizes drone orientation).
    *   **Inner Loop**: Rate Controller (Stabilizes angular velocity).
*   **Physics-Based Simulation**: Implements rotational dynamics (Torque -> Acceleration -> Velocity -> Position) with detailed motor mixing.
*   **Sensor Noise**: Simulates MEMS Gyroscope imperfections using Gaussian noise distributions.
*   **Quad-X Mixing**: Standard motor mixing algorithm for X-configuration quadcopters.
*   **Dependency-Free**: Pure C++17 / STL.

## 🏗 System Architecture

The project follows a strict separation of concerns, mimicking real embedded firmware structures:

```
.
├── control/           # Control Algorithms
│   ├── pid.hpp        # Robust PID with anti-windup
│   ├── attitude.hpp   # Cascaded Roll/Pitch/Yaw controller
│   └── mixer.hpp      # Motor mixing matrix
├── sensors/           # Hardware Abstraction
│   └── imu.hpp        # Simulated Gyroscope with noise model
├── physics/           # Environment Simulation
│   └── state.hpp      # Drone kinematics & dynamics state
├── simulation/        # Orchestration
│   └── loop.hpp       # Main simulation timeline
└── utils/             # Utilities (Logger)
```

## 🛠 Building and Running

### Prerequisites
*   C++17 compliant compiler (GCC, Clang, MSVC)
*   CMake 3.10+

### Build Steps
```bash
# 1. Generate Build System
cmake -S . -B build

# 2. Compile
cmake --build build

# 3. Run Simulation
./build/DroneController
```


# Visualization

```bash
python3 visualize.py
```

## 🧠 Control Theory Implementation

### Cascaded PID
We use a standard industry approach for stability:
1.  **Angle P-Controller**: Computes a *desired rotation rate* based on the angular error. (e.g., "I'm tilted 10 degrees, I need to rotate 20 deg/s back").
2.  **Rate PID-Controller**: Computes *motor moments* to achieve that desired rate. (e.g., "I need 20 deg/s, currently at 5 deg/s, apply torque!").

### Why Cascaded?
*   Allows distinct tuning for response speed (Inner Loop) vs. stability/overshoot (Outer Loop).
*   Correctly handles physical constraints (rate limits).
*   Is robust against external disturbances (wind gusts affect rate immediately, corrected by inner loop before angle deviates significantly).

## 📊 Simulation Output
The simulation initializes the drone with a disturbance (Roll: 10°, Pitch: -5°, Yaw: 30°) and runs the control loop to stabilize it to level flight (0, 0, 0).
Output logs include simulated time, true angular state, and motor outputs.

---
*Created for Advanced C++ Robotics Demonstration.*
