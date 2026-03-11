import pybullet as p
import pybullet_data
import time
import os
import argparse
from physics import DronePhysics
from sensors import SensorModel
from telemetry import Telemetry

def main():
    parser = argparse.ArgumentParser(description="3D Quadcopter Simulator")
    parser.add_argument('--gui', action='store_true', default=True, help="Enable PyBullet GUI")
    args = parser.parse_args()

    # Initialize PyBullet
    physicsClient = p.connect(p.GUI if args.gui else p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    
    # Setup environment
    p.setGravity(0, 0, -9.81)
    planeId = p.loadURDF("plane.urdf")
    
    # Load 3D Drone Model
    # Assumes run from project root: python simulator/drone_simulator.py
    urdf_path = os.path.join(os.path.dirname(__file__), 'drone.urdf')
    startPos = [0, 0, 0.3] # start at 0.3m hovering near ground
    startOrientation = p.getQuaternionFromEuler([0, 0, 0])
    droneId = p.loadURDF(urdf_path, startPos, startOrientation)
    
    # Initialize Simulation Modules
    physics = DronePhysics(droneId)
    sensors = SensorModel(droneId)
    telemetry = Telemetry(recv_port=9000, send_port=9001)

    hz = 240
    dt = 1.0 / hz
    p.setTimeStep(dt)

    print("Drone Simulator Started. Listening on UDP 9000, Sending to UDP 9001...")
    
    motor_speeds = [0.0, 0.0, 0.0, 0.0]

    # Camera settings
    p.resetDebugVisualizerCamera(cameraDistance=1.5, cameraYaw=45, cameraPitch=-30, cameraTargetPosition=startPos)

    last_time = time.time()
    last_udp_time = None
    
    try:
        while True:
            # 1. Physics Step
            p.stepSimulation()
            
            # Sync to real time roughly
            current_time = time.time()
            elapsed = current_time - last_time
            if elapsed < dt:
                time.sleep(dt - elapsed)
            last_time = time.time()
            
            # Center camera on drone
            pos, _ = p.getBasePositionAndOrientation(droneId)
            p.resetDebugVisualizerCamera(cameraDistance=1.5, cameraYaw=45, cameraPitch=-30, cameraTargetPosition=pos)

            # 2. Read Sensors (True state + Noise)
            state, sensor_data = sensors.read_sensors()

            # 3. Send Telemetry to C++ Controller
            telemetry.send_state_and_sensors(state, sensor_data)

            # 4. Receive Motor Commands from C++
            motors_received = telemetry.receive_motor_commands()
            if motors_received is not None:
                motor_speeds = motors_received
                last_udp_time = current_time

            # Auto-exit if C++ controller disconnects/finishes its simulation loop
            if last_udp_time is not None and (current_time - last_udp_time) > 2.0:
                print("C++ Controller finished (no UDP for 2s). Exiting Simulation...")
                break

            # 5. Apply Forces for next step
            # Note: the control loop in C++ runs at 200Hz, we run at 240Hz.
            # We just apply the most recently received motor command.
            physics.apply_motor_forces(motor_speeds)
            physics.apply_aerodynamics_and_disturbances()
                
    except KeyboardInterrupt:
        print("Simulator Terminated.")
    finally:
        p.disconnect()

if __name__ == '__main__':
    main()
