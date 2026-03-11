import pybullet as p
import numpy as np

class SensorModel:
    def __init__(self, drone_id):
        self.drone_id = drone_id
        
        # Sensor biases and noise
        self.gyro_bias = np.array([0.01, -0.01, 0.02])
        self.gyro_noise_std = 0.005
        
        self.accel_bias = np.array([0.05, -0.05, 0.05])
        self.accel_noise_std = 0.02

    def read_sensors(self):
        """
        Reads ideal state from PyBullet and adds realistic noise
        Returns a dictionary representing DroneState and SensorData
        """
        pos, ori = p.getBasePositionAndOrientation(self.drone_id)
        lin_vel, ang_vel = p.getBaseVelocity(self.drone_id)
        
        # Convert quaternion to euler (roll, pitch, yaw) in radians
        euler = p.getEulerFromQuaternion(ori)
        
        # The true state mapping: (pybullet uses x,y,z and roll, pitch, yaw)
        # Note: PyBullet orientation is [roll, pitch, yaw]. We convert to degrees for C++ if necessary, 
        # but C++ controller might expect degrees? Yes, true_state in C++ is degrees.
        
        roll_deg = np.degrees(euler[0])
        pitch_deg = np.degrees(euler[1])
        yaw_deg = np.degrees(euler[2])
        
        p_deg = np.degrees(ang_vel[0])
        q_deg = np.degrees(ang_vel[1])
        r_deg = np.degrees(ang_vel[2])

        # Generate fake accelerometer reading (body frame acceleration)
        # We don't have true acceleration directly easily from PyBullet without finite difference, 
        # so we'll approximate gravity vector + linear acceleration.
        # For simplicity, let's just use finite differences on linear vel or mock it.
        # Since the C++ controller actually only uses gyro rates for the AttitudeController currently,
        # we'll focus on passing accurate gyro and true states.
        
        gyro_meas = np.array([p_deg, q_deg, r_deg]) + self.gyro_bias + np.random.normal(0, self.gyro_noise_std, 3)
        accel_meas = np.array([0, 0, 9.81]) + self.accel_bias + np.random.normal(0, self.accel_noise_std, 3)

        state_data = {
            'x': pos[0], 'y': pos[1], 'z': pos[2],
            'vx': lin_vel[0], 'vy': lin_vel[1], 'vz': lin_vel[2],
            'roll': roll_deg, 'pitch': pitch_deg, 'yaw': yaw_deg,  # Pybullet is radians, C++ is degrees
            'p': p_deg, 'q': q_deg, 'r': r_deg
        }
        
        sensor_data = {
            'gyro_x': gyro_meas[0],
            'gyro_y': gyro_meas[1],
            'gyro_z': gyro_meas[2],
            'accel_x': accel_meas[0],
            'accel_y': accel_meas[1],
            'accel_z': accel_meas[2]
        }
        
        return state_data, sensor_data
