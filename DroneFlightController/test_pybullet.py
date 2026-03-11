import pybullet as p
import pybullet_data
import time

# connect to physics engine
p.connect(p.GUI)

p.setAdditionalSearchPath(pybullet_data.getDataPath())

# gravity
p.setGravity(0, 0, -9.81)

# load environment
plane = p.loadURDF("plane.urdf")

# load object
robot = p.loadURDF("r2d2.urdf", [0, 0, 1])

while True:
    p.stepSimulation()
    time.sleep(1/240)
