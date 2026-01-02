# robot_configs.py

# Universal Robots UR5
UR5_PARAMS = [
    {'alpha': 90,  'a': 0,        'd': 0.089159, 'theta_offset': 0},
    {'alpha': 0,   'a': -0.425,   'd': 0,        'theta_offset': 0},
    {'alpha': 0,   'a': -0.39225, 'd': 0,        'theta_offset': 0},
    {'alpha': 90,  'a': 0,        'd': 0.10915,  'theta_offset': 0},
    {'alpha': -90, 'a': 0,        'd': 0.09465,  'theta_offset': 0},
    {'alpha': 0,   'a': 0,        'd': 0.0823,   'theta_offset': 0}
]

# KUKA KR6 R700 (Sixx) 
# Standard industrial 6-DOF parameters
KUKA_KR6_PARAMS = [
    {'alpha': -90, 'a': 0.025,    'd': 0.400,    'theta_offset': 0},
    {'alpha': 0,   'a': 0.315,    'd': 0,        'theta_offset': 0},
    {'alpha': 90,  'a': 0.035,    'd': 0,        'theta_offset': 0},
    {'alpha': -90, 'a': 0,        'd': 0.365,    'theta_offset': 0},
    {'alpha': 90,  'a': 0,        'd': 0,        'theta_offset': 0},
    {'alpha': 0,   'a': 0,        'd': 0.080,    'theta_offset': 0}
]

# ABB IRB 120 DH Parameters
ABB_IRB120_PARAMS = [
    {'alpha': -90, 'a': 0,      'd': 0.290, 'theta_offset': 0},
    {'alpha': 0,   'a': 0.270,  'd': 0,     'theta_offset': -90},
    {'alpha': -90, 'a': 0.070,  'd': 0,     'theta_offset': 0},
    {'alpha': 90,  'a': 0,      'd': 0.302, 'theta_offset': 0},
    {'alpha': -90, 'a': 0,      'd': 0,     'theta_offset': 0},
    {'alpha': 0,   'a': 0,      'd': 0.072, 'theta_offset': 0}
]