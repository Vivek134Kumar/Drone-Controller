#include "simulation_loop.hpp"
#include "../utils/logger.hpp"
#include "../control/attitude_controller.hpp"
#include <iostream>
#include <iomanip>
#include <fstream>
#include <thread>
#include <chrono>

SimulationLoop::SimulationLoop(double dt) 
    : dt_(dt), controller_(std::make_unique<AttitudeController>()) { 
    
    Logger::init("simulation_log.txt");

    vizFile_.open("drone_state.csv");
    if (!vizFile_.is_open()) {
        throw std::runtime_error("Failed to open drone_state.csv");
    }

    // Setup UDP Socket
    sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd_ < 0) {
        throw std::runtime_error("Failed to create socket");
    }

    struct sockaddr_in my_addr;
    memset(&my_addr, 0, sizeof(my_addr));
    my_addr.sin_family = AF_INET;
    my_addr.sin_addr.s_addr = INADDR_ANY;
    my_addr.sin_port = htons(9001); // C++ Controller listens on 9001

    if (bind(sockfd_, (const struct sockaddr *)&my_addr, sizeof(my_addr)) < 0) {
        throw std::runtime_error("Failed to bind socket");
    }

    memset(&sim_addr_, 0, sizeof(sim_addr_));
    sim_addr_.sin_family = AF_INET;
    sim_addr_.sin_port = htons(9000); // Simulator listens on 9000
    inet_pton(AF_INET, "127.0.0.1", &sim_addr_.sin_addr);
}

SimulationLoop::~SimulationLoop() {
    if (sockfd_ >= 0) close(sockfd_);
}

void SimulationLoop::run(double duration_sec) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;
    int total_steps = static_cast<int>(duration_sec / dt_);
    
    std::cout << "Starting Simulation (" << total_steps << " steps)..." << std::endl;
    std::cout << "Time(s) | Roll(deg) | Pitch(deg) | Yaw(deg) | Motor 1 | Motor 2 | Motor 3 | Motor 4" << std::endl;

    for (int step = 0; step < total_steps; ++step) {
        double time = step * dt_;
        
        // 1. SENSE: Block and wait for UDP data from PyBullet Simulator
        SimToCtrlPacket packet;
        socklen_t len = sizeof(sim_addr_);
        int n = recvfrom(sockfd_, &packet, sizeof(packet), 0, (struct sockaddr *)&sim_addr_, &len);
        
        if (n != sizeof(packet)) {
            continue; // Skip if invalid packet
        }

        // Map to internal DroneState
        true_state_.x = packet.x;
        true_state_.y = packet.y;
        true_state_.z = packet.z;
        true_state_.vx = packet.vx;
        true_state_.vy = packet.vy;
        true_state_.vz = packet.vz;
        true_state_.roll = packet.roll;
        true_state_.pitch = packet.pitch;
        true_state_.yaw = packet.yaw;
        true_state_.p = packet.p;
        true_state_.q = packet.q;
        true_state_.r = packet.r;

        DroneState measured_state = true_state_; 
        measured_state.p = packet.gyro_x;
        measured_state.q = packet.gyro_y;
        measured_state.r = packet.gyro_z;

        // 2. CONTROL: Run Attitude Controller
        ControlOutput control = controller_->update(measured_state, dt_);
        
        // Altitude Hold (Z-Axis P-Controller)
        double target_z = 0.5; // Hover at 0.5 meters
        double z_error = target_z - true_state_.z;
        double z_p_gain = 0.2; // Proportional gain for altitude
        
        // Hover throttle assumed 0.5 for neutral buoyancy in simulation
        double base_throttle = 0.5 + (z_error * z_p_gain);
        base_throttle = std::clamp(base_throttle, 0.0, 1.0);
        
        // 3. ACTUATE: Mix to motors
        MotorCommand motors = mixer_.mix(base_throttle, control.roll_effort, control.pitch_effort, control.yaw_effort);
        
        // 4. Send motors to Simulator
        CtrlToSimPacket out_packet = {motors.motors[0], motors.motors[1], motors.motors[2], motors.motors[3]};
        sendto(sockfd_, &out_packet, sizeof(out_packet), 0, (const struct sockaddr *)&sim_addr_, sizeof(sim_addr_));

        vizFile_ << true_state_.roll * DEG2RAD << ","
                 << true_state_.pitch * DEG2RAD << ","
                 << true_state_.yaw * DEG2RAD << ","
                 << true_state_.x << ","
                 << true_state_.y << ","
                 << true_state_.z << "\n";

        vizFile_.flush();
        
        if (step % 10 == 0) { // Log every 10th step
             std::cout << std::fixed << std::setprecision(2)
                       << time << " | "
                       << true_state_.roll << " " << true_state_.pitch << " " << true_state_.yaw << " | "
                       << true_state_.p << " " << true_state_.q << " " << true_state_.r << " | "
                       << control.roll_effort << " " << control.pitch_effort << " " << control.yaw_effort << " | "
                       << motors.motors[0] << " " << motors.motors[1] << " " << motors.motors[2] << " " << motors.motors[3]
                       << "\r";
        }
        
        // File Log: Time,Ang(R,P,Y),Rate(P,Q,R),Ctrl(R,P,Y),Mot(1,2,3,4)
        Logger::log(LogLevel::INFO, std::to_string(time) + "," + 
                                    std::to_string(true_state_.roll) + "," + std::to_string(true_state_.pitch) + "," + std::to_string(true_state_.yaw) + "," +
                                    std::to_string(true_state_.p) + "," + std::to_string(true_state_.q) + "," + std::to_string(true_state_.r) + "," +
                                    std::to_string(control.roll_effort) + "," + std::to_string(control.pitch_effort) + "," + std::to_string(control.yaw_effort) + "," +
                                    std::to_string(motors.motors[0]) + "," + std::to_string(motors.motors[1]) + "," + std::to_string(motors.motors[2]) + "," + std::to_string(motors.motors[3]));
    }
    std::cout << std::endl << "Simulation Complete." << std::endl;
}
