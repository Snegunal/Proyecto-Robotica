import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/emmanuelbm/ros2_lyrical/phantom_ws/src/install/pincher_description'
