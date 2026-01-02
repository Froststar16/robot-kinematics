import numpy as np

class RobotArm:
    def __init__(self, dh_params):
        self.dh_params = dh_params

    @staticmethod
    def get_transform(alpha_deg, a, d, theta_deg):
        """Standard DH Transformation Matrix calculation."""
        alpha = np.radians(alpha_deg)
        theta = np.radians(theta_deg)
        return np.array([
            [np.cos(theta), -np.sin(theta)*np.cos(alpha),  np.sin(theta)*np.sin(alpha), a*np.cos(theta)],
            [np.sin(theta),  np.cos(theta)*np.cos(alpha), -np.cos(theta)*np.sin(alpha), a*np.sin(theta)],
            [0,              np.sin(alpha),                np.cos(alpha),               d],
            [0,              0,                            0,                           1]
        ])

    def forward_kinematics(self, joint_angles_deg):
        """Calculates end-effector pose."""
        t_final = np.eye(4)
        for i, angle in enumerate(joint_angles_deg):
            p = self.dh_params[i]
            matrix = self.get_transform(p['alpha'], p['a'], p['d'], p['theta_offset'] + angle)
            t_final = np.dot(t_final, matrix)
        return t_final

    def get_all_joint_positions(self, joint_angles_deg):
        """Used for animation to track all joint segments."""
        points = [np.array([0, 0, 0])]
        t_current = np.eye(4)
        for i, angle in enumerate(joint_angles_deg):
            p = self.dh_params[i]
            matrix = self.get_transform(p['alpha'], p['a'], p['d'], p['theta_offset'] + angle)
            t_current = np.dot(t_current, matrix)
            points.append(t_current[:3, 3])
        return np.array(points)

    def get_numerical_jacobian(self, joint_angles, delta=1e-6):
        """Computes the 6xN Jacobian matrix."""
        n = len(joint_angles)
        jacobian = np.zeros((6, n))
        T_current = self.forward_kinematics(joint_angles)
        pos_current = T_current[:3, 3]
        R_current = T_current[:3, :3]

        for i in range(n):
            q_perturbed = np.array(joint_angles, dtype=float)
            q_perturbed[i] += np.degrees(delta) 
            T_perturbed = self.forward_kinematics(q_perturbed)
            pos_perturbed = T_perturbed[:3, 3]
            R_perturbed = T_perturbed[:3, :3]
            jacobian[:3, i] = (pos_perturbed - pos_current) / delta
            R_diff = np.dot(R_perturbed, R_current.T)
            angular_vel = np.array([
                R_diff[2, 1] - R_diff[1, 2],
                R_diff[0, 2] - R_diff[2, 0],
                R_diff[1, 0] - R_diff[0, 1]
            ]) / (2 * delta)
            jacobian[3:, i] = angular_vel    
        return jacobian 
    
    def inverse_kinematics(self, target_xyz, initial_guess, limits=None, max_steps=100, tol=1e-6):
        """
        Damped Least Squares IK solver. 
        Fixed indentation: all logic is now inside the for loop.
        """
        q = np.array(initial_guess, dtype=float)
        lambda_sq = 0.01 
        
        for step in range(max_steps):
            T_current = self.forward_kinematics(q)
            current_pos = T_current[:3, 3]
            error = target_xyz - current_pos
            
            # Check if we reached the target
            if np.linalg.norm(error) < tol:
                return q
            
            # Compute Jacobian and update joints
            J = self.get_numerical_jacobian(q)
            J_linear = J[:3, :] 
            JJT = np.dot(J_linear, J_linear.T)
            damping = lambda_sq * np.eye(3)
            
            # Solve for delta_q
            delta_q = np.dot(J_linear.T, np.linalg.solve(JJT + damping, error))
            q += np.degrees(delta_q)

            # Apply joint limits (clamping)
            if limits is not None:
                for i in range(len(q)):
                    q[i] = np.clip(q[i], limits[i][0], limits[i][1])
        
        return q