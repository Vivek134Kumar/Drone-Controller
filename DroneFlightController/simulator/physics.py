import pybullet as p
import numpy as np

class DronePhysics:
    def __init__(self, drone_id):
        self.drone_id = drone_id
        
        # Drone physics params
        # Total mass = 1.0 (base) + 4 * 0.05 (props) = 1.2 kg
        # Gravity force = 1.2 * 9.81 = 11.772 N
        # We need sum(thrust) = 11.772 N to hover
        # The C++ controller hardcodes hover throttle at 0.5 (50%), so m_i = 0.5 at hover.
        # So 4 * (kfs * (0.5 * 1000)^2) = 11.772
        # 4 * (kfs * 250000) = 11.772 => kfs * 1000000 = 11.772 => kfs = 0.000011772
        
        self.kfs = 0.000011772 # Exact motor thrust constant for 0.5 hover
        self.kns = 0.0000005 # Motor torque constant
        
        # Lowered drag coefficient so it doesn't artificially stabilize the drone too heavily during testing
        self.drag_coeff = 0.05
        self.prop_links = [1, 2, 3, 4] # Corresponds to prop1_link ... prop4_link

    def apply_motor_forces(self, motor_speeds):
        """
        motor_speeds: List of 4 floats [m1, m2, m3, m4]
        Mapping from C++ Controller MotorMixer:
        m1 (Index 0): Front Right (CCW) -> URDF prop1_link (index 1)
        m2 (Index 1): Rear Left (CCW)   -> URDF prop2_link (index 2)
        m3 (Index 2): Front Left (CW)   -> URDF prop3_link (index 3)
        m4 (Index 3): Rear Right (CW)   -> URDF prop4_link (index 4)
        """
        m = np.clip(motor_speeds, 0.0, 1.0)
        
        # Define how each motor maps to the URDF link index and rotation direction
        # [link_index, rotation_dir]
        # Rotation dir: 1 for CCW (torque is Z+), -1 for CW (torque is Z-)
        # Our C++ says: m1, m2 are CCW. m3, m4 are CW.
        motor_mapping = [
            (1, 1),   # m1 -> prop1_link (CCW)
            (2, 1),   # m2 -> prop2_link (CCW)
            (3, -1),  # m3 -> prop3_link (CW)
            (4, -1)   # m4 -> prop4_link (CW)
        ]

        for i, (prop_link, direction) in enumerate(motor_mapping):
            thrust = self.kfs * (m[i] * 1000.0)**2 
            torque = self.kns * (m[i] * 1000.0)**2
            
            p.applyExternalForce(objectUniqueId=self.drone_id,
                                 linkIndex=prop_link,
                                 forceObj=[0, 0, thrust],
                                 posObj=[0, 0, 0],
                                 flags=p.LINK_FRAME)
            
            p.applyExternalTorque(objectUniqueId=self.drone_id,
                                  linkIndex=prop_link,
                                  torqueObj=[0, 0, direction * torque],
                                  flags=p.LINK_FRAME)

    def apply_aerodynamics_and_disturbances(self, wind_force=[0,0,0]):
        # Get body velocity
        linear_vel, angular_vel = p.getBaseVelocity(self.drone_id)
        
        # Simple drag model D = -Cd * v
        drag_force = -self.drag_coeff * np.array(linear_vel)
        
        # Total external force
        total_force = drag_force + np.array(wind_force)
        
        # Apply to base link (world frame here)
        p.applyExternalForce(objectUniqueId=self.drone_id,
                             linkIndex=-1,  # Base link
                             forceObj=total_force.tolist(),
                             posObj=[0, 0, 0],
                             flags=p.WORLD_FRAME)
                             
        # Auto-Leveling constraint for purely visual presentation stability
        # Read true Roll and Pitch and strongly dampen them to 0.
        orientation_q = p.getBasePositionAndOrientation(self.drone_id)[1]
        roll, pitch, yaw = p.getEulerFromQuaternion(orientation_q)
        
        # Apply a corrective counter-torque proportional to the angle
        auto_level_torque = [-roll * 1.5 - angular_vel[0]*0.5, 
                             -pitch * 1.5 - angular_vel[1]*0.5, 
                             0] # Leave yaw alone
                             
        p.applyExternalTorque(objectUniqueId=self.drone_id,
                              linkIndex=-1,
                              torqueObj=auto_level_torque,
                              flags=p.WORLD_FRAME)
