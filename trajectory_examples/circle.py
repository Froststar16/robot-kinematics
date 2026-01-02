import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from src.kin_lib.robot import RobotArm
from src.kin_lib.robot_configs import KUKA_KR6_PARAMS

# KUKA KR6 Joint Limits (Degrees)
KUKA_LIMITS = [(-185, 185), (-140, 45), (-120, 155), (-350, 350), (-130, 130), (-350, 350)]

def main():
    arm = RobotArm(KUKA_KR6_PARAMS)

    # 1. Define Precise Circle Parameters
    start_angles = [0, -30, 60, 0, 0, 0]
    # Center point is offset 20cm in X from the starting tip position
    start_pose = arm.forward_kinematics(start_angles)
    center_pos = start_pose[:3, 3] + np.array([0.2, 0.0, 0.0])
    
    radius = 0.15 
    num_points = 100 # Higher density = higher accuracy
    
    # 2. Generate Perfect Circular Waypoints (XY Plane)
    waypoints = []
    for i in range(num_points):
        angle = 2 * np.pi * i / num_points
        x = center_pos[0] + radius * np.cos(angle)
        y = center_pos[1] + radius * np.sin(angle)
        z = center_pos[2] 
        waypoints.append(np.array([x, y, z]))

    # 3. Solve IK for the trajectory
    trajectory_q = []
    current_q = start_angles
    for pt in waypoints:
        # We use a very tight tolerance (1e-6) for high accuracy
        sol = arm.inverse_kinematics(pt, initial_guess=current_q, limits=KUKA_LIMITS, tol=1e-6)
        trajectory_q.append(sol)
        current_q = sol

    # 4. Animation Setup
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')
    line, = ax.plot([], [], [], 'o-', lw=5, color='#34495e', markersize=6, label="KUKA Arm")
    path_line, = ax.plot([], [], [], '-', color='red', alpha=0.6, lw=2, label="Circle Path")
    
    ee_x, ee_y, ee_z = [], [], []

    def init():
        ax.set_xlim(-0.8, 0.8)
        ax.set_ylim(-0.8, 0.8)
        ax.set_zlim(0, 1.0)
        ax.set_box_aspect([1, 1, 1]) # Forces equal scaling for a true circle
        ax.legend()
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

    # --- HTML EXPORT ---
    # This creates a file you can open in any browser to see the animation
    try:
        print("Saving animation to HTML...")
        ani.save("kuka_circular_motion.html", writer='html')
        print("Success! Open 'kuka_circular_motion.html' in your browser.")
    except Exception as e:
        print(f"Failed to save HTML: {e}")

    plt.show()

if __name__ == "__main__":
    main()