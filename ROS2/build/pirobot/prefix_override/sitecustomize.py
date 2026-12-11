import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/swagat/GIT/Raspi_codes/ROS2/install/pirobot'
