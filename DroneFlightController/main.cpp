//
//  main.cpp
//  DroneController
//
//  Created by Vivek Kumar.
//

#include <iostream>
#include "simulation/simulation_loop.hpp"


int main(int argc, const char * argv[]) {
    std::cout << "============================================" << std::endl;
    std::cout << "   Drone Flight Controller Simulation (v2.0)   " << std::endl;
    std::cout << "============================================" << std::endl;
    
    // Simulation Time Step (e.g., 200 Hz = 0.005s)
    double dt = 0.005;
    
    // Duration
    double duration = 5.0; // seconds
    
    SimulationLoop sim(dt);
    try {
        sim.run(duration);
    } catch (const std::exception& e) {
        std::cerr << "Simulation Error: " << e.what() << std::endl;
        return 1;
    }
    
    return 0;
}
