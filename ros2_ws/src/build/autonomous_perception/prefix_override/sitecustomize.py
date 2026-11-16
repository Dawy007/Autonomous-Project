import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/ibrahim-el-dawy/Study/Projects/Autonomous/ros2_ws/src/install/autonomous_perception'
