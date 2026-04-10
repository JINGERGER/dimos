from dimos.core.blueprints import autoconnect
from dimos.robot.unitree.go2.realsense_ros2_bridge import go2_realsense_ros2_raw_bridge


if __name__ == "__main__":
    autoconnect(go2_realsense_ros2_raw_bridge()).build().loop()
