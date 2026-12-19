import threading
import rclpy
import sys

from experiment_package.gazebo_control import GazeboControl
from experiment_package.navigation_control import NavigationControl
from experiment_package.experiment import Experiment
from rcl_interfaces.msg import ParameterType

def main(argv=sys.argv):

    rclpy.init()
    node = rclpy.create_node('experiment')

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    executor_thread = threading.Thread(target=executor.spin, daemon=True)
    executor_thread.start()

    nav_control = NavigationControl(node)
    gz_control = GazeboControl()

    control_factors = {
        "robot_start_gz_pose": [1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        "amcl_start_robot_pose": [1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        "amcl_target_robot_pose": [7.0, 7.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        "obstacle_pose": [4.0, 4.0, 0.5, 0.0, 0.0, 0.3824995, 0.9239557],
        "robot_name": "bmx"
    }

    # columns_names = ["index", "vtheta_samples", "vy_samples", "vx_samples", "nav_status", "nav_time"]

    columns_names = [
        "index", "vx_samples", "vtheta_samples",
        "nav_status", "nav_time",
        "cpu_first", "cpu_second", "cpu_third",
        "ram_mb_first", "ram_mb_second", "ram_mb_third",
    ]


    experiment = Experiment("/home/maxwell/experiment_ws/src/experiment_package/my_input_2.npy",
                        gz_control, nav_control, control_factors,
                        "/home/maxwell/experiment_ws/output_6.csv", columns_names)
    experiment.do_experiments()

    # rclpy.init()
    # node = rclpy.create_node('experiment')

    # executor = rclpy.executors.MultiThreadedExecutor()
    # executor.add_node(node)
    # executor_thread = threading.Thread(target=executor.spin, daemon=True)
    # executor_thread.start()

    # nav_control = NavigationControl(node)

    # node.get_logger().info("Experiment started.")
    # nav_control.change_nav2_parameter("FollowPath.sim_time", ParameterType.PARAMETER_DOUBLE, 3.0)

    rclpy.spin(node)
    executor_thread.join()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main(argv=sys.argv)