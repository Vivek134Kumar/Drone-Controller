import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import os

FILE = "drone_state.csv"

# Create 3D figure
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.set_box_aspect([1,1,1])  # equal aspect ratio

arm_length = 0.3


def rotation_matrix(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    Rz = np.array([[cy, -sy, 0],
                   [sy,  cy, 0],
                   [0,   0,  1]])

    Ry = np.array([[cp, 0, sp],
                   [0,  1, 0],
                   [-sp,0, cp]])

    Rx = np.array([[1, 0, 0],
                   [0, cr,-sr],
                   [0, sr, cr]])

    return Rz @ Ry @ Rx


def draw_drone(roll, pitch, yaw, pos):
    R = rotation_matrix(roll, pitch, yaw)

    # Drone arm endpoints
    arms = np.array([
        [ arm_length, 0, 0],
        [-arm_length, 0, 0],
        [0,  arm_length, 0],
        [0, -arm_length, 0]
    ])

    rotated = (R @ arms.T).T + pos

    # Drone body center
    ax.scatter(pos[0], pos[1], pos[2], s=40)

    # Draw arms
    ax.plot([rotated[0,0], rotated[1,0]],
            [rotated[0,1], rotated[1,1]],
            [rotated[0,2], rotated[1,2]], linewidth=3)

    ax.plot([rotated[2,0], rotated[3,0]],
            [rotated[2,1], rotated[3,1]],
            [rotated[2,2], rotated[3,2]], linewidth=3)


def update(frame):
    ax.clear()

    if not os.path.exists(FILE):
        ax.set_title("Waiting for simulator...")
        return

    try:
        with open(FILE, "r") as f:
            lines = f.readlines()

        if not lines:
            ax.set_title("Waiting for simulator data...")
            return

        last = lines[-1].strip()

        parts = last.split(",")

        if len(parts) != 6:
            return

        roll, pitch, yaw, x, y, z = map(float, parts)

        pos = np.array([x, y, z])

        draw_drone(roll, pitch, yaw, pos)

        # Keep camera centered on drone
        size = 3
        ax.set_xlim(x-size, x+size)
        ax.set_ylim(y-size, y+size)
        ax.set_zlim(z-size, z+size)

        ax.set_title("Drone Flight Visualization")

    except Exception as e:
        print("Read error:", e)


ani = FuncAnimation(fig, update, interval=20)

plt.show()

