import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/extra7_2004/ros2_lyrical/phantom_ws/install/pincher_description'
