from experiment_package.gazebo_control import GazeboControl
from experiment_package.navigation_control import NavigationControl
import time
import csv
import rclpy.logging
from experiment_package.utils import init_csv, save_to_csv
import numpy as np
from rcl_interfaces.msg import ParameterType


class Experiment:

    

    def __init__(self, path_to_exp_plan, gz_control, nav_control, control_factors, output_path, columns_names):
        self.exp_plan = np.load(path_to_exp_plan, allow_pickle=True)
        self.gz_control: GazeboControl = gz_control
        self.nav_control: NavigationControl = nav_control
        self.control_factors = control_factors
        self.output_path = output_path
        self.columns_names = columns_names
        self.current_trial = None
        self.logger = rclpy.logging.get_logger('experiment')


    # def reset_environment(self, input_factors):
    #     self.nav_control.reset_navigation_stack()
        
    #     self.gz_control.move_robot(self.control_factors["robot_name"], self.control_factors["robot_start_gz_pose"])
        
    #     old_obstacle_name, new_obstacle_name, new_obstable_url = input_factors["obstacle_type"]
        
    #     self.gz_control.remove_obstacle(old_obstacle_name)
    #     self.gz_control.spawn_obstacle_by_url(new_obstacle_name, new_obstable_url, self.control_factors["obstacle_pose"])

    #     self.nav_control.change_nav2_parameter("FollowPath.sim_time", ParameterType.PARAMETER_DOUBLE, input_factors["planning_horizon"])
        
    #     self.nav_control.startup_navigation_stack()
    #     time.sleep(2.0)
    #     self.nav_control.update_robot_pose(self.control_factors["amcl_start_robot_pose"])
    #     time.sleep(2.0)

    def reset_environment(self, input_factors):
        self.nav_control.reset_navigation_stack()
        
        self.gz_control.move_robot(self.control_factors["robot_name"], self.control_factors["robot_start_gz_pose"])
        
        # old_obstacle_name, new_obstacle_name, new_obstable_url = input_factors["obstacle_type"]
        
        self.gz_control.remove_obstacle("wall_50")
        self.gz_control.spawn_obstacle_by_url("wall_50", "/home/maxwell/experiment_ws/src/experiment_package/worlds/wall50.sdf", self.control_factors["obstacle_pose"])

        self.nav_control.change_nav2_parameter("FollowPath.vx_samples", ParameterType.PARAMETER_INTEGER, int(input_factors["vx_samples"]))
        #self.nav_control.change_nav2_parameter("FollowPath.vy_samples", ParameterType.PARAMETER_INTEGER, int(input_factors["vy_samples"]))
        self.nav_control.change_nav2_parameter("FollowPath.vtheta_samples", ParameterType.PARAMETER_INTEGER, int(input_factors["vtheta_samples"]))
        
        self.nav_control.startup_navigation_stack()
        time.sleep(2.0)
        self.nav_control.update_robot_pose(self.control_factors["amcl_start_robot_pose"])
        time.sleep(2.0)

    # def do_trial(self, trial):

    #     obstacle_path = trial[0]
    #     planning_horizon = trial[1]
    #     current_obstacle_type = f"wall_{int(trial[2])}"
    #     index = trial[3]

    #     prev_obstacle_type = "" if self.current_trial is None else f"wall_{int(self.current_trial[2])}"

    #     input_factors = {
    #         "obstacle_type": (prev_obstacle_type, current_obstacle_type, obstacle_path),
    #         "planning_horizon": planning_horizon
    #     }

    #     self.current_trial = trial

    #     self.logger.info(f"Experiment #{index}: In progress..")

    #     self.logger.info(f"Experiment #{index}: Reset environment..")
    #     self.reset_environment(input_factors)

    #     self.logger.info(f"Experiment #{index}: Start navigation..")
    #     nav_status, nav_time = self.nav_control.start_robot_navigation(self.control_factors["amcl_target_robot_pose"])

    #     self.logger.info(f"Experiment #{index}: Navigation finished with status: {nav_status}, navigation time: {nav_time}")

    #     response = {
    #         "nav_status": nav_status,
    #         "nav_time": nav_time
    #     }

    #     return response

    def do_trial(self, trial):
        vx_samples = trial[0]
        vtheta_samples = trial[1]
        index = trial[2]

        input_factors = {
            "vx_samples": vx_samples,
            "vtheta_samples": vtheta_samples
        }

        self.current_trial = trial

        self.logger.info(f"Experiment #{index}: In progress..")
        self.logger.info(f"Number of vx_samples: {vx_samples}")
        #self.logger.info(f"Number of vy_samples: {vy_samples}")
        self.logger.info(f"Number of vtheta_samples: {vtheta_samples}")
        self.logger.info(f"Experiment #{index}: Reset environment..")
        self.reset_environment(input_factors)

        self.logger.info(f"Experiment #{index}: Start navigation..")
        nav_status, nav_time, load = self.nav_control.start_robot_navigation(
            self.control_factors["amcl_target_robot_pose"]
        )

        cpu_first = load["cpu_first"]
        cpu_second = load["cpu_second"]
        cpu_third = load["cpu_third"]
        ram_mb_first = load["ram_mb_first"]
        ram_mb_second = load["ram_mb_second"]
        ram_mb_third = load["ram_mb_third"]

        self.logger.info(
            f"Experiment #{index}: Navigation status: {nav_status}, "
            f"navigation time: {nav_time}, "
            f"cpu: {cpu_first}, {cpu_second}, {cpu_third}, "
            f"ram_mb: {ram_mb_first}, {ram_mb_second}, {ram_mb_third}"
        )

        response = {
            "nav_status": nav_status,
            "nav_time": nav_time,
            "cpu_first": cpu_first,
            "cpu_second": cpu_second,
            "cpu_third": cpu_third,
            "ram_mb_first": ram_mb_first,
            "ram_mb_second": ram_mb_second,
            "ram_mb_third": ram_mb_third,
        }

        return response


    def save_results(self, data, columns, output_path):
        save_to_csv(data, columns, output_path)


    def do_experiments(self):
        
        init_csv(self.columns_names, self.output_path)

        for trial in self.exp_plan:
            
            index = trial[2]
            response = self.do_trial(trial)

            # data = { 
            #     "index": index,
            #     "planning_horizon": trial[1],
            #     "obstacle_type": trial[2]
            # }

            data = { 
                "index": index,
                "vx_samples": trial[0],
                #"vy_samples": trial[1],
                "vtheta_samples": trial[1]
            }
            data.update(response)

            self.logger.info(f"Experiment #{index}: Save results..")
            self.save_results([data], self.columns_names, self.output_path)
            self.logger.info(f"Experiment #{index}: Results saved.")
