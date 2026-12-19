from rcl_interfaces.msg import Parameter
from rcl_interfaces.srv import SetParameters 
import rclpy
# from experiment_package.navigation_control import NavigationControl
from rcl_interfaces.msg import ParameterType 
from nav2_msgs.srv import ManageLifecycleNodes
from geometry_msgs.msg import PoseWithCovarianceStamped
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

import os
import threading
import time
import numpy as np
import psutil

class NavigationControl:

    def __init__(self, node):
        self.node = node
        self.controller_server_cli = node.create_client(SetParameters, "/bmx/controller_server/set_parameters")
        while not self.controller_server_cli.wait_for_service(timeout_sec=1.0):
            print('Service "/bmx/controller_server/set_parameters" not available, waiting again...')

        self.lifecycle_manager_nav_cli = node.create_client(ManageLifecycleNodes, "/bmx/lifecycle_manager_navigation/manage_nodes")
        while not self.lifecycle_manager_nav_cli.wait_for_service(timeout_sec=1.0):
            print('Service "/bmx/lifecycle_manager_navigation/manage_nodes" not available, waiting again...')

        self.lifecycle_manager_loc_cli = node.create_client(ManageLifecycleNodes, "/bmx/lifecycle_manager_localization/manage_nodes")
        while not self.lifecycle_manager_loc_cli.wait_for_service(timeout_sec=1.0):
            print('Service "/bmx/lifecycle_manager_localization/manage_nodes" not available, waiting again...')

        self.init_pose_publisher = node.create_publisher(
            PoseWithCovarianceStamped,
            "/bmx/initialpose",
            10)
        
        self.nav_action_client = ActionClient(node, NavigateToPose, '/bmx/navigate_to_pose')
        self.feedback = None
        self.robot_navigate = False
        self.status = None

        self.cpu, self.ram_mb = [], []
        self._mon_stop = threading.Event()
        self._mon_thread = None
    

    def change_nav2_parameter(self, param_name, param_type, param_value):
        param = Parameter()
        param.name = param_name
        param.value.type = param_type

        if param_type == ParameterType.PARAMETER_INTEGER:
            param.value.integer_value = int(param_value)
        elif param_type == ParameterType.PARAMETER_DOUBLE:
            param.value.double_value = float(param_value)
        elif param_type == ParameterType.PARAMETER_BOOL:
            param.value.bool_value = bool(param_value)
        elif param_type == ParameterType.PARAMETER_STRING:
            param.value.string_value = str(param_value)
        else:
            raise ValueError(f"Unsupported parameter type: {param_type}")

        request = SetParameters.Request()
        request.parameters = [param]

        self.future = self.controller_server_cli.call_async(request)
        rclpy.spin_until_future_complete(self.node, self.future)

        result = self.future.result()
        if result is not None:
            r = result.results[0]
            print(f'Parameter {param_name} = {param_value}: successful={r.successful}, reason="{r.reason}"')
            return r.successful
        print(f'Service call failed for {param_name}')
        return False


    def reset_navigation_stack(self):
        lifecycle_manager_request = ManageLifecycleNodes.Request()
        lifecycle_manager_request.command = 3

        self.future = self.lifecycle_manager_nav_cli.call_async(lifecycle_manager_request)
        rclpy.spin_until_future_complete(self.node, self.future)
        if self.future.result() is not None:
            print(f'Lifecycle of navigation was shutdown successfully, status: {self.future.result().success}')
        else:
            print(f'Service lifecycle_manager_nav call failed')

        self.future = self.lifecycle_manager_loc_cli.call_async(lifecycle_manager_request)
        rclpy.spin_until_future_complete(self.node, self.future)
        if self.future.result() is not None:
            print(f'Lifecycle of localization was shutdown successfully, status: {self.future.result().success}')
        else:
            print(f'Service lifecycle_manager_loc call failed')


    def startup_navigation_stack(self):
        lifecycle_manager_request = ManageLifecycleNodes.Request()
        lifecycle_manager_request.command = 0

        self.future = self.lifecycle_manager_loc_cli.call_async(lifecycle_manager_request)
        rclpy.spin_until_future_complete(self.node, self.future)
        if self.future.result() is not None:
            print(f'Lifecycle of localization started successfully, status: {self.future.result().success}')
        else:
            print(f'Service lifecycle_manager_loc call failed')

        self.future = self.lifecycle_manager_nav_cli.call_async(lifecycle_manager_request)
        rclpy.spin_until_future_complete(self.node, self.future)
        if self.future.result() is not None:
            print(f'Lifecycle of navigation started successfully, status: {self.future.result().success}')
        else:
            print(f'Service lifecycle_manager_nav call failed')


    def update_robot_pose(self, pose):
        pose = [float(i) for i in pose]

        amcl_pose = PoseWithCovarianceStamped()
        amcl_pose.header.frame_id = 'map'
        amcl_pose.pose.pose.position.x = pose[0]
        amcl_pose.pose.pose.position.y = pose[1]
        amcl_pose.pose.pose.position.z = pose[2]

        amcl_pose.pose.pose.orientation.x = pose[3]
        amcl_pose.pose.pose.orientation.y = pose[4]
        amcl_pose.pose.pose.orientation.z = pose[5]
        amcl_pose.pose.pose.orientation.w = pose[6]

        self.init_pose_publisher.publish(amcl_pose)
        print("Robot pose is updated.")

    def feedback_callback(self, feedback_msg):
        self.feedback = feedback_msg.feedback

    def start_robot_navigation(self, pose):
        pose = [float(i) for i in pose]
        self.nav_action_client.wait_for_server()

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = pose[0]
        goal.pose.pose.position.y = pose[1]
        goal.pose.pose.position.z = pose[2]
        goal.pose.pose.orientation.x = pose[3]
        goal.pose.pose.orientation.y = pose[4]
        goal.pose.pose.orientation.z = pose[5]
        goal.pose.pose.orientation.w = pose[6]

        # сброс состояния прошлого испытания
        self.feedback = None
        self.goal_handle = None
        self.robot_navigate = True
        self.status = "ACTIVE"

        nav_timeout = 60
        canceled_task = False
        navigation_time = 0.0

        #self.monitor = ProcessMonitor("controller_server", period=0.5)
        #self.monitor.start()

        self._start_monitor() 

        try:
            self.future = self.nav_action_client.send_goal_async(goal, feedback_callback=self.feedback_callback)
            self.future.add_done_callback(self.goal_response_callback)

            while self.robot_navigate:
                if self.feedback:
                    t = self.feedback.navigation_time
                    navigation_time = t.sec + t.nanosec / 1e9
                    if navigation_time > nav_timeout and not canceled_task:
                        canceled_task = True
                        self.cancel_navigation()
                rclpy.spin_once(self.node, timeout_sec=0.1)
        finally:
            self._stop_monitor() 

        if canceled_task:
            self.status = "CANCELED"

        return self.status, navigation_time, self._thirds_summary()

    def goal_response_callback(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            print('Goal rejected.')
            self.status = "REJECTED"
            self.robot_navigate = False
            return

        print('Goal accepted.')

        self._get_result_future = self.goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)


    def get_result_callback(self, future):
        result = future.result().result
        print(f'Result: {result}')
        self.status = "SUCCEEDED" if result.error_code == 0 else "ABORTED"
        self.robot_navigate = False


    def cancel_navigation(self):
        if self.goal_handle:
            print('Canceling current navigation goal...')
            cancel_future = self.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, cancel_future)
            print('Navigation goal cancellation requested.')
            self.goal_handle = None # Clear the handle after cancellation
        else:
            print('No active navigation goal to cancel.')


    def _start_monitor(self, exe_name="controller_server", period=0.5):
        self.cpu, self.ram_mb = [], []
        self._mon_stop.clear()
        proc = find_process(exe_name)
        if proc is None:
            return
        proc.cpu_percent(None)  # прогрев счётчика
        self._mon_thread = threading.Thread(target=self._monitor_loop, args=(proc, period), daemon=True)
        self._mon_thread.start()

    def _monitor_loop(self, proc, period):
        ncpu = psutil.cpu_count()
        while not self._mon_stop.wait(period):
            try:
                cpu = proc.cpu_percent(None) / ncpu
                ram = proc.memory_info().rss / 1024 ** 2
            except psutil.Error:
                break
            self.cpu.append(cpu)
            self.ram_mb.append(ram)

    def _stop_monitor(self):
        self._mon_stop.set()
        if self._mon_thread:
            self._mon_thread.join()

    def _thirds_summary(self):
        result = {}
        for metric, values in (("cpu", self.cpu), ("ram_mb", self.ram_mb)):
            parts = np.array_split(values, 3)
            for name, part in zip(("first", "second", "third"), parts):
                result[f"{metric}_{name}"] = float(part.mean()) if part.size else None
        return result


    
def find_process(exe_name="controller_server"):
    for p in psutil.process_iter(['cmdline']):
        cmd = p.info['cmdline']
        if cmd and os.path.basename(cmd[0]) == exe_name:
            return p
    return None

