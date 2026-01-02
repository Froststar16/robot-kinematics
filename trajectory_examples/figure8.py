import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from src.kin_lib.robot import RobotArm
from src.kin_lib.robot_configs import UR5_PARAMS, KUKA_KR6_PARAMS, ABB_IRB120_PARAMS

# --- CONFIGURATION SELECTOR ---
SELECTED_CONFIG = ABB_IRB120_PARAMS  # Change to ABB_IRB120_PARAMS or UR5_PARAMS or KUKA_KR6
ROBOT_NAME = "ABB_IRB120"           # Change label accordingly

def main():
    arm = RobotArm(SELECTED_CONFIG)

    # 1. Define Figure-8 Parameters
    start_angles = [0, -30, 60, 0, 0, 0] 
    start_pose = arm.forward_kinematics(start_angles)
    
    # Center point offset forward from robot base
    center_pos = start_pose[:3, 3] + np.array([0.2, 0.0, 0.0])
    
    scale = 0.2       # Size of the figure-8
    num_points = 120  # High density for smooth curves
    
    # 2. Generate Figure-8 Waypoints (Lemniscate of Bernoulli)
    waypoints = []
    t_vals = np.linspace(0, 2 * np.pi, num_points)
    
    for t in t_vals:
        # Parametric equations for the infinity shape
        denom = 1 + np.sin(t)**2
        dx = (scale * np.cos(t)) / denom
        dy = (scale * np.sin(t) * np.cos(t)) / denom
        
        x = center_pos[0] + dx
        y = center_pos[1] + dy
        z = center_pos[2] # Constant height
        waypoints.append(np.array([x, y, z]))

    # 3. Solve IK for the trajectory
    trajectory_q = []
    current_q = start_angles
    for pt in waypoints:
        # Using tight tolerance for precision in high-curvature turns
        sol = arm.inverse_kinematics(pt, initial_guess=current_q, tol=1e-6)
        trajectory_q.append(sol)
        current_q = sol

    # 4. Animation and Visualization
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')
    
    line, = ax.plot([], [], [], 'o-', lw=5, color='#2c3e50', markersize=6)
    path_line, = ax.plot([], [], [], '-', color='magenta', alpha=0.7, lw=2)
    
    ee_x, ee_y, ee_z = [], [], []

    def init():
        ax.set_xlim(-0.8, 0.8)
        ax.set_ylim(-0.8, 0.8)
        ax.set_zlim(0, 1.2)
        ax.set_box_aspect([1, 1, 1]) # Equal scaling for geometric accuracy
        ax.set_title(f"Figure-8 Trajectory: {ROBOT_NAME}")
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
    filename = f"{ROBOT_NAME.lower()}_figure8.html"
    try:
        print(f"Saving {ROBOT_NAME} figure-8 animation to {filename}...")
        ani.save(filename, writer='html')
        print("Export Success!")
    except Exception as e:
        print(f"Failed to save HTML: {e}")

    plt.show()

if __name__ == "__main__":
    main()