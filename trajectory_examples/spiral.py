import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from src.kin_lib.robot import RobotArm
from src.kin_lib.robot_configs import UR5_PARAMS, KUKA_KR6_PARAMS, ABB_IRB120_PARAMS

# --- CONFIGURATION SELECTOR ---
# Switch between: UR5_PARAMS, KUKA_KR6_PARAMS, or ABB_IRB120_PARAMS
SELECTED_CONFIG = ABB_IRB120_PARAMS 
ROBOT_NAME = "ABB_IRB120" # Change to "ABB_IRB120" or "UR5" or "KUKA_KR6"accordingly

def main():
    arm = RobotArm(SELECTED_CONFIG)

    # 1. Trajectory Parameters
    # Starting pose (Safe mid-range angles)
    start_angles = [0, -30, 60, 0, 0, 0] 
    start_pose = arm.forward_kinematics(start_angles)
    
    # Center the spiral 20cm forward from the start position
    center_pos = start_pose[:3, 3] + np.array([0.2, 0.0, 0.0])
    
    radius = 0.12 
    total_height = 0.25 # Vertical climb
    num_points = 120    # Density for smoothness
    
    # 2. Generate 3D Spiral Waypoints
    waypoints = []
    for i in range(num_points):
        # 3 Full Rotations (6 * pi)
        angle = 6 * np.pi * i / num_points 
        x = center_pos[0] + radius * np.cos(angle)
        y = center_pos[1] + radius * np.sin(angle)
        z = center_pos[2] + (total_height * (i / num_points))
        waypoints.append(np.array([x, y, z]))

    # 3. Solve IK
    trajectory_q = []
    current_q = start_angles
    for pt in waypoints:
        sol = arm.inverse_kinematics(pt, initial_guess=current_q, tol=1e-6)
        trajectory_q.append(sol)
        current_q = sol

    # 4. Visualization & Animation
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')
    
    line, = ax.plot([], [], [], 'o-', lw=5, color='#2c3e50', markersize=6)
    path_line, = ax.plot([], [], [], '-', color='orange', alpha=0.7, lw=2)
    
    ee_x, ee_y, ee_z = [], [], []

    def init():
        ax.set_xlim(-0.8, 0.8)
        ax.set_ylim(-0.8, 0.8)
        ax.set_zlim(0, 1.2)
        ax.set_box_aspect([1, 1, 1])
        ax.set_title(f"3D Spiral Trajectory: {ROBOT_NAME}")
        return line, path_line

    def update(frame):
        joints = arm.get_all_joint_positions(trajectory_q[frame])
        line.set_data(joints[:, 0], joints[:, 1])
        line.set_3d_properties(joints[:, 2])
        
        ee_x.append(joints[-1, 0])
        ee_y.append(joints[-1, 1])
        ee_z.append(joints[-1, 2])
        path_line.set_data(ee_x, ee_y)
        path_line.set_3d_properties(ee_z)
        return line, path_line

    ani = FuncAnimation(fig, update, frames=len(trajectory_q), 
                        init_func=init, blit=True, interval=30)

    # 5. HTML Saving Function
    filename = f"{ROBOT_NAME.lower()}_spiral.html"
    try:
        print(f"Saving {ROBOT_NAME} animation to {filename}...")
        ani.save(filename, writer='html')
        print("Success!")
    except Exception as e:
        print(f"Failed to save HTML: {e}")

    plt.show()

if __name__ == "__main__":
    main()