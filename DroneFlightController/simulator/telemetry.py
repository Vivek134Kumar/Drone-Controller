import socket
import struct

class Telemetry:
    def __init__(self, recv_port=9000, send_port=9001):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Bind Python to receive to port 9000
        self.recv_address = ('127.0.0.1', recv_port)
        self.send_address = ('127.0.0.1', send_port)
        
        self.sock.bind(self.recv_address)
        self.sock.setblocking(False)

    def send_state_and_sensors(self, state, sensors):
        """
        Sends 18 doubles to C++:
        State: x, y, z, vx, vy, vz, roll, pitch, yaw, p, q, r
        Sensors: gyro_x, y, z, accel_x, y, z
        """
        # Pack 18 doubles (144 bytes) for the C++ side.
        try:
            packet = struct.pack('18d', 
                                state['x'], state['y'], state['z'],
                                state['vx'], state['vy'], state['vz'],
                                state['roll'], state['pitch'], state['yaw'],
                                state['p'], state['q'], state['r'],
                                sensors['gyro_x'], sensors['gyro_y'], sensors['gyro_z'],
                                sensors['accel_x'], sensors['accel_y'], sensors['accel_z'])
            self.sock.sendto(packet, self.send_address)
        except Exception as e:
            print(f"UDP Send Error: {e}")

    def receive_motor_commands(self):
        """
        Receives 4 doubles from C++:
        Motor1, Motor2, Motor3, Motor4
        Returns a tuple of 4 floats, or None if no packet is ready
        """
        try:
            data, addr = self.sock.recvfrom(32) # 4 doubles * 8 bytes
            if len(data) == 32:
                motors = struct.unpack('4d', data)
                return motors
        except BlockingIOError:
            pass # No data available right now
        except Exception as e:
            print(f"UDP Receive Error: {e}")
        return None
