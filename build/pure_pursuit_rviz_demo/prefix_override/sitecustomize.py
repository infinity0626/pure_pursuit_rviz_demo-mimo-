import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/infinity/pure_pursuit_rviz_demo/install/pure_pursuit_rviz_demo'
