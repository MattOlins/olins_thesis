import sys
if sys.prefix == '/home/user/miniforge3/envs/olins_ros':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/user/vfh_adaptive/install/my_robot_bringup'
