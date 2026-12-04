import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/luiscar/ExosqueletonPrototype/ros2_ws/install/mano_mediapipe'
