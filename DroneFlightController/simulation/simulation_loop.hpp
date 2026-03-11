#ifndef SIMULATION_LOOP_HPP
#define SIMULATION_LOOP_HPP

#include "../physics/drone_state.hpp"
#include "../control/flight_controller.hpp"
#include "../control/motor_mixer.hpp"
#include <fstream>
#include <memory>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

#pragma pack(push, 1)
struct SimToCtrlPacket {
    double x, y, z;
    double vx, vy, vz;
    double roll, pitch, yaw;
    double p, q, r;
    double gyro_x, gyro_y, gyro_z;
    double accel_x, accel_y, accel_z;
};

struct CtrlToSimPacket {
    double m1, m2, m3, m4;
};
#pragma pack(pop)

class SimulationLoop {
public:
    SimulationLoop(double dt);
    ~SimulationLoop();
    
    void run(double duration_sec);

private:
    double dt_;
    DroneState true_state_;
    std::unique_ptr<FlightController> controller_;
    MotorMixer mixer_;

    std::ofstream vizFile_;  

    int sockfd_;
    struct sockaddr_in sim_addr_;
};



#endif // SIMULATION_LOOP_HPP
