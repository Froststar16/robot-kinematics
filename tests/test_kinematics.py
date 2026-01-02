import numpy as np
from src.kin_lib.robot import RobotArm

def test_home_position_z():
    ur5_params = [{'alpha': 90, 'a': 0, 'd': 0.1, 'theta_offset': 0}] # Simple 1-link
    arm = RobotArm(ur5_params)
    pose = arm.forward_kinematics([0])
    assert np.isclose(pose[2, 3], 0.1) # Check if Z is 0.1