import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/jimmy/Nift_ws/src/nift_gnss/ros2_ws/install/nift_gnss_beacon'
