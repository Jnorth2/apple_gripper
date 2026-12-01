#!/usr/bin/env python3

import numpy as np
#import pandas as pd
import scipy
from scipy.ndimage import median_filter
import os
import math
import time
import json
from collections import deque

# ROS2 imports
import rclpy
import rclpy.duration
import rclpy.logging
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionServer, ActionClient, CancelResponse

import tf2_geometry_msgs

# ROS2 transforms
from tf_transformations import euler_from_quaternion, quaternion_about_axis, quaternion_from_euler
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf2_geometry_msgs

# Interfaces
from std_srvs.srv import Trigger, Empty, SetBool
from geometry_msgs.msg import Vector3, WrenchStamped, Twist, TwistStamped, TransformStamped
from geometry_msgs.msg import Point
from std_msgs.msg import Float64, Bool, String, Float32MultiArray, Int16MultiArray
from visualization_msgs.msg import Marker, MarkerArray
from gripper_msgs.srv import GripperVacuum, GripperFingers, GripperMultiplexer, SetArmGoal, GetArmPosition
from gripper_msgs.action import GraspControl
from sensor_msgs.msg import JointState

# Self developed 
from air_functions import * 
try:
    from avf_scene import AVFScene
except ImportError:
    from gripper.avf_scene import AVFScene

# manipulability
import csv
from pathlib import Path
from scipy.spatial.transform import Rotation

class GraspController(Node):
    def __init__(self):
        super().__init__('grasp_controller')

        # Specify reentrant callback group 
        r_callback_group = ReentrantCallbackGroup()
        #-------------------------------- Node Parameters -------------------------------------#
        self.declare_parameter("gripper_type", "old")
        self.declare_parameter("grasp_strategy", "pressure") 
        self.declare_parameter("is_sim", False)
        #The gripper type: old->alejo and finray. 
        self.is_sim = self.get_parameter("is_sim").get_parameter_value().bool_value
        self.gripper_type = self.get_parameter("gripper_type").get_parameter_value().string_value
        #The grasp strategy: pressure->pressure servoing, time-> after set amount of time. 
        self.grasp_strategy = self.get_parameter("grasp_strategy").get_parameter_value().string_value

        if self.gripper_type == "finray":
            self.finger_service_type = SetBool
            self.valve_service_type = SetBool
            self.finger_service = "/microROS/actuate_odrive"
            self.suction_valve_service = "/microROS/toggle_valve"
            self.sensor_topic = "microROS/sensor_data"
            #Parameter
            self.GRIPPER_HEIGHT = 0.195 # [m] Distance form 'tool0' to the center of the gripper with same height as engaged suctino cups
        else:
            self.finger_service_type = GripperFingers
            self.valve_service_type = GripperVacuum
            self.finger_service = "set_fingers_status"
            self.suction_valve_service = "set_vacuum_status"
            self.tof_topic = "/gripper/distance"
            self.press_topic = "/gripper/pressure"
            #Parameters
            self.GRIPPER_HEIGHT = 0.19 # [m] Distance form 'tool0' to the center of the gripper with same height as engaged suctino cups
        self.get_logger().info(f"gripper type: {self.gripper_type}")
        self.get_logger().info(f"Grasp strategy: {self.grasp_strategy}")

        if self.grasp_strategy == "pressure":
            self.get_logger().info("In pressure")

        #----------------------------------- ROS TOPICS ---------------------------------------#
        # Publishers
        self.grasp_servo_publisher = self.create_publisher(TwistStamped, '/servo_node/delta_twist_cmds', 10)        
        self.marker_text_publisher = self.create_publisher(Marker, 'caption', 10)

        # Subscribers
        if self.gripper_type == "finray":
            self.sensor_subscriber = self.create_subscription(Int16MultiArray, self.sensor_topic, self.sensor_process, 10)
        else:
            self.tof_subscriber = self.create_subscription(String, self.tof_topic, self.tof_process, 10)     
            self.air_press_subscriber = self.create_subscription(Float32MultiArray, self.press_topic, self.air_press_process, 10)
        
        # self.pose_subscription = self.create_subscription(TransformStamped,'/tool_pose', self.read_eef_pose, 10)
        

        #------------------------------------ ROS SERVICES -------------------------------------#
        # Services
        # self.text_in_rviz_srv = self.create_service(TextInRviz, 'place_text_in_rviz', self.toy_problem_callback)
        self.grasp_apple_srv = self.create_service(Trigger, 'grasp_apple', self.grasp_apple_callback, callback_group=r_callback_group)
        self.release_apple_srv = self.create_service(Trigger, 'release_apple', self.release_apple_callback, callback_group=r_callback_group)
                                  
        # Service clients
        # Theses services are providede by the node 'suction_gripper.py'
        self.vacuum_service_client = self.create_client(self.valve_service_type, self.suction_valve_service)
        while not self.vacuum_service_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for gripper vaccuum server")        

        self.fingers_service_client = self.create_client(self.finger_service_type, self.finger_service)
        while not self.fingers_service_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for gripper finger server")

        if self.is_sim:
            self.start_sim_sensors = self.create_client(Trigger, 'fake_pressure/start')
        
        self.get_logger().info("All services Available!")


        #----------------------------------- ROS ACTIONS ----------------------------------#
        self.grasp_action_server = ActionServer(self, GraspControl, 'grasp_apple', self.execute_grasp_callback, callback_group=r_callback_group, cancel_callback=self.cancel_grasp_callback)
        
        #----------------------------------- NODE PROPERTIES ----------------------------------#
        # Recurring method
        self.timer = self.create_timer(0.01, self.timer_callback)

        # Parameters    
        self.MAX_JOINT_SPEED = 0.3               # Parameter to max out the joint speeds
        self.VACUUM_TRIGGER_DISTANCE = 100          # Distance to trigger vacuum during the approach
        self.ENGAGEMENT_THRESHOLD = 600             # Air pressure threshold to tell when a cup engaged
        #self.GRIPPER_HEIGHT = 0.19                  # [m] Distance form 'tool0' to the center of the gripper with same height as engaged suctino cups
        self.KP = self.MAX_JOINT_SPEED/800          # Proportional constant: converts max pressure error (1000-200 = 800)hPa to max joint speed rad/sec
        self.TIME_OUT = rclpy.duration.Duration(seconds=3.5)   # Time out for time based grasping strategy.

        ### Tf2
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        ### Artificial vector field (trellis collision weights for the wedge of axes)
        # Only provides weights via avf_collision_weights(); it does not change the twist.
        # Choosing the move from the pressure / collision / manipulability weights is
        # up to the control policy.
        self.declare_parameter("use_avf", True)
        self.declare_parameter("avf_planning_frame", "base_link")
        self.declare_parameter("avf_step_deg", 5.0)             # look-ahead rotation
        self.declare_parameter("avf_d_safe", 0.02)              # [m] closest allowed gap
        self.declare_parameter("avf_length_scale", 0.03)        # [m] how fast weight recovers
        self.declare_parameter("avf_ignore_object_ids", [""])
        self.declare_parameter("servo_controller", "wedge") #Servo control ["wedge", "legacy"]
        self.servo_controller = self.get_parameter("servo_controller").value
        if self.servo_controller not in ("wedge", "legacy"):
            raise ValueError(f"servo_controller must be 'wedge' or 'legacy', got '{self.servo_controller}'")
        self.get_logger().info(f"Servo controller: {self.servo_controller}")
        # Wedge servo controller parameters (only used when servo_controller == "wedge")
        self.declare_parameter("servo_d_theta", 5.0)            # [deg] spacing of the wedge
        self.declare_parameter("servo_wedge_angle", 60.0)       # [deg] half-width (1 cup); half that for 2
        self.declare_parameter("servo_weight_type", "gaussian") # pressure weight: linear, gaussian, laplace
        self.declare_parameter("servo_gain_pressure", 1.0)      # exponents in prod(w_i ** gain_i)
        self.declare_parameter("servo_gain_collision", 1.0)
        self.declare_parameter("servo_gain_manipulability", 0.5)
        self.declare_parameter("servo_min_score", 0.05)         # below this: stop and close the gripper
        self.declare_parameter("servo_jacobian_frame", "base")  # UR DH base frame (NOT base_link)
        # Manipulability log: one CSV per grasp (end-effector position + Jacobian each servo step)
        # Default data_dir is the 'data' folder of the gripper source package (resolved through the
        # symlink-install link of this script); override with -p data_dir:=/some/path
        self.declare_parameter("log_manipulability_csv", True)
        self.declare_parameter("log_weight_csv", True)          # wedge weights + score per servo step
        self.declare_parameter("data_dir", str(Path(__file__).resolve().parents[1] / "data"))
        self.weight_csv_path = None                             # set per grasp by _start_weight_log()
        self._weight_log_index = 0
        self.manip_csv_path = None                              # set per grasp by _start_manipulability_log()
        self._manip_log_index = 0                               # next call_index for the manipulability CSV
        self.APPROACH_SPEED = 0.05                               # [m/s] along gripper +z

        self.use_avf = self.get_parameter("use_avf").value
        self.avf_scene = None
        if self.use_avf:
            self.avf_scene = AVFScene(
                self, self.tf_buffer,
                planning_frame=self.get_parameter("avf_planning_frame").value,
                ignore_object_ids=[s for s in self.get_parameter("avf_ignore_object_ids").value if s],
                callback_group=r_callback_group)
            self.get_logger().info("AVF enabled: collision weights available for the wedge of axes")

        # Variables                          
        self.rate = self.create_rate(10)
        self.fingers_previous_action = "close"        
        # Instantiate classes        
        self.airABC_moving_avg_list = []
        for i in range(3):
            self.airABC_moving_avg_list.append(MovingAverage(10))           
        self.tof_moving_avg = MovingAverage(10)

        self.tof_distance = 200                     # units in mm             
        self.air_averages = [1000, 1000, 1000]      # units in hPa      
        self.angular_speed_x = 0.0                  # units in rad/sec
        self.angular_speed_y = 0.0                  # units in rad/sec
        self.cr_x = 0.0                             # units in m
        self.cr_y = 0.0                             # units in m
        
        # Rotation matrix 
        theta = math.radians(150)                   # angle between "gripper_scups_link" and "tool0"
        self.ROT_MATRIX = np.array([[np.cos(theta), -np.sin(theta), 0],
                                    [np.sin(theta),  np.cos(theta), 0],
                                    [0            ,  0            , 1]])
        
        # Flags
        self.running        = False
        self.move_flag      = False
        self.vacuum_flag    = False
        self.start_time     = self.get_clock().now()
        self.state          = "approach"
        self.start_timer    = False

        # manipulability
        self._q = np.zeros(6)
        self._q_received = False

        self._joint_names = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ]
        self.create_subscription(JointState, "/joint_states", self._joint_state_callback, 10)

    def _joint_state_callback(self, msg: JointState) -> None:
        name_to_idx = {n: i for i, n in enumerate(msg.name)}
        try:
            self._q = np.array([msg.position[name_to_idx[n]] for n in self._joint_names], dtype=np.float64)
            self._q_received = True
        except KeyError:
            pass    

     ## --- ROS SERVICES CALLBACKS (SERVER) ---
    def grasp_apple_callback(self, request, response):

        self.get_logger().info("Activating grasping node")
        self._start_manipulability_log()
        self._start_weight_log()
        self._start_weight_log()
        self.move_flag = True
        self.running = True     
        self.vacuum_flag = False
        self.start_timer = False

        try:
            while rclpy.ok() and self.move_flag:
                # Remain in this while loop until 'self.move_flag' is set off
                self.get_logger().info(f"Grasping apple. State: \033[33m{self.state}\033[0m")   
                self.rate.sleep()                                          
                
        except Exception as e:
            self.get_logger().error(f"Error during grasping: {str(e)}")
        finally:                      

            self.move_flag = False
            self.running = False

            self.state = "deploying fingers"
            self.get_logger().info(f"Grasping apple. State: \033[33m{self.state}\033[0m")   
            self.send_fingers_request(True)

            if self.grasp_strategy == "time":
                self.start_timer = False
                time.sleep(2)    
                # self.get_logger().info(f"Starting Vacuum")
                # self.send_vacuum_request(True)

            # TODO: this is for debugging, delete when done
            time.sleep(4)
        
        return response
    
    def execute_grasp_callback(self, goal_handle):
        """
        Action server callback to execute the grasping action.
        """
        self.get_logger().info("Executing grasp action")
        self._start_manipulability_log()
        self._start_weight_log()
        self._start_weight_log()
        self.move_flag = True
        self.running = True     
        self.vacuum_flag = False
        self.start_timer = False
        result = GraspControl.Result()
        feedback_msg = GraspControl.Feedback()

        if self.is_sim:
            self.start_sim_sensors.call_async(Trigger.Request())

        try:
            while rclpy.ok() and self.move_flag:
                if goal_handle.is_cancel_requested:
                    self.move_flag = False
                    self.running = False
                    self.vacuum_flag = False
                    self.start_timer = False
                    self._publish_stop_twist()
                    self.state = "approach"
                    goal_handle.canceled()
                    result.success = False
                    result.message = "Grasp canceled"
                    return result

                # Remain in this while loop until 'self.move_flag' is set off
                self.get_logger().info(f"Grasping apple. State: \033[33m{self.state}\033[0m")
                feedback_msg.state = self.state
                goal_handle.publish_feedback(feedback_msg)
                self.rate.sleep()

        except Exception as e:
            self.get_logger().error(f"Error during grasping: {str(e)}")
            self.move_flag = False
            self.running = False
            goal_handle.abort()
            result.message = "Failed during grasp"
            result.success = False
            return result

        finally:
            self.move_flag = False
            self.running = False

        self.state = "deploying fingers"
        self.get_logger().info(f"Grasping apple. State: \033[33m{self.state}\033[0m")
        self.send_fingers_request(True)
        time.sleep(2) #wait for fingers to actuate
        if self.grasp_strategy == "time":
            self.start_timer = False
            time.sleep(2)
            # self.get_logger().info(f"Starting Vacuum")
            # self.send_vacuum_request(True)

        goal_handle.succeed()
        result.success = True
        result.message = "Closed Grasp"
        return result

    def _publish_stop_twist(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "gripper_scups_link"
        self.grasp_servo_publisher.publish(msg)

    def cancel_grasp_callback(self, goal_handle):
        self.get_logger().info("Grasp action cancel requested")
        return CancelResponse.ACCEPT

    def release_apple_callback(self, request, response):
        """
        Simple service to release the apple at the end of the pick
        """

        # Open Fingers
        self.send_fingers_request(False)

        time.sleep(2)

        # Turn Vacuum Off
        self.send_vacuum_request(False)

        self.state = "approach"
        self.vacuum_flag = False

        return response



    ## --- ROS SERVICE CLIENT CALLS (REQUESTS FROM THIS NODE) ---
    def send_vacuum_request(self, vacuum_status):
        """Function to call gripper vacuum service.
            Inputs - vacuum_status (bool): True turns the vacuum on, False turns it off
        """
        # build the request
        
        
        if self.gripper_type == "finray":
            request = SetBool.Request()
            request.data = vacuum_status
        else:
            request = GripperVacuum.Request()
            request.set_vacuum = vacuum_status
        # make the service call (asynchronously)
        self.vacuum_response = self.vacuum_service_client.call_async(request)


    def send_fingers_request(self, fingers_status):
        """Function to call gripper fingers service.
            Inputs - fingers_status (bool): True engages the fingers, False disengages
        """
        # build the request
        if self.gripper_type == "finray":
            request = SetBool.Request()
            request.data = fingers_status
        else:
            request = GripperFingers.Request()
            request.set_fingers = fingers_status
        # make the service call (asynchronously)
        self.fingers_response = self.fingers_service_client.call_async(request)
    
    
    ## --- RUNNING FUNCTION TO CONTROL THE FLOW OF THE SERVICES 
    def timer_callback(self):
        
        # Create a Twist message for moving the arm
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "gripper_scups_link"
        # msg.header.frame_id = "tool0"

        if self.running:
            #self.get_logger().info("Running")

            thr = self.ENGAGEMENT_THRESHOLD
            scA = self.air_averages[0]
            scB = self.air_averages[1]
            scC = self.air_averages[2]
            
            if self.state == "approach":
                msg.twist.linear.x = 0.0
                msg.twist.linear.y = 0.0
                msg.twist.linear.z = self.APPROACH_SPEED
                msg.twist.angular.x = 0.0
                msg.twist.angular.y = 0.0
                msg.twist.angular.z = 0.0

                #Need Some notion of distance moved and pose offset from apple 
                if self.tof_distance < self.VACUUM_TRIGGER_DISTANCE and not self.start_timer and self.grasp_strategy == "time":
                    self.start_time = self.get_clock().now()
                    self.send_vacuum_request(True)
                    self.start_timer = True
                if self.start_timer:
                    self.get_logger().info(f"Time Diff: {self.get_clock().now() - self.start_time}")
                if self.start_timer and self.get_clock().now()- self.start_time > self.TIME_OUT: #and self.grasp_strategy == "time":
                    msg.twist.linear.x = 0.0
                    msg.twist.linear.y = 0.0
                    msg.twist.linear.z = 0.0
                    msg.twist.angular.x = 0.0
                    msg.twist.angular.y = 0.0
                    msg.twist.angular.z = 0.0
                    self.get_logger().info("Stopped approach due to timeout")
                    self.move_flag = False
                if self.start_timer and (scA < thr or scB < thr or scC < thr) and self.grasp_strategy == "time":
                    msg.twist.linear.x = 0.0
                    msg.twist.linear.y = 0.0
                    msg.twist.linear.z = 0.0
                    msg.twist.angular.x = 0.0
                    msg.twist.angular.y = 0.0
                    msg.twist.angular.z = 0.0
                    self.get_logger().info("Stopped approach due to engagement")
                    self.move_flag = False

                if (self.tof_distance < self.VACUUM_TRIGGER_DISTANCE and not self.vacuum_flag) and self.grasp_strategy == "pressure":
                    self.get_logger().info("Turned on Vacuum")
                    self.send_vacuum_request(True)
                    self.start_time = self.get_clock().now()
                    self.start_timer = True
                    self.vacuum_flag = True

                if (scA < thr or scB < thr or scC < thr) and self.grasp_strategy == "pressure":
                    self.state = "servoing"
                    msg.twist.linear.x = 0.0
                    msg.twist.linear.y = 0.0
                    msg.twist.linear.z = 0.0
                    msg.twist.angular.x = 0.0
                    msg.twist.angular.y = 0.0
                    msg.twist.angular.z = 0.0
            
            if self.state == "servoing" and self.grasp_strategy == "pressure":              

                #TODO: timeout on servo?

                if self.servo_controller == "legacy":
                    # Original servoing: rotate about the single best axis from the pressures,
                    # pivoting about the center of rotation (frame_id = 'gripper_scups_link').
                    angular_velocities = np.array([self.angular_speed_x, self.angular_speed_y, 0.0])
                    position_vector = np.array([-self.cr_x, -self.cr_y, -self.GRIPPER_HEIGHT])
                    linear_velocities = np.cross(angular_velocities, position_vector)

                    msg.twist.linear.x = linear_velocities[0]
                    msg.twist.linear.y = linear_velocities[1]
                    msg.twist.linear.z = linear_velocities[2]
                    msg.twist.angular.x = angular_velocities[0]
                    msg.twist.angular.y = angular_velocities[1]
                    msg.twist.angular.z = angular_velocities[2]
                    twist, reason = None, "legacy"
                else:
                    # Twist chosen from the wedge of axes weighted by pressure, collision and
                    # manipulability. Each wedge row already contains the linear velocity that keeps
                    # the center of rotation fixed, so it is published as is.
                    twist, reason = self.wedge_servo_twist()

                if twist is not None:
                    msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = (float(x) for x in twist[:3])
                    msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z = (float(x) for x in twist[3:])
                # elif reason == "no_cups": #this might be a bad idea
                #     # Restarts approach if no suction cups engaged. 
                #     msg.twist.linear.z = 0.0
                #     self.move_flag=False
                #     self.get_logger().info("Servoing: no cup firmly engaged, pressing forward",
                #                            throttle_duration_sec=1.0)
                elif reason == "low_score":
                    # Every axis is blocked / too poor: stop and close the gripper with what is engaged
                    self.get_logger().warn("Servoing: no acceptable axis in the wedge "
                                           "(collision / manipulability), closing the gripper",
                                           throttle_duration_sec=1.0)
                    self.move_flag = False
                # reason == "all_cups": zero twist, the all-engaged check below ends the grasp

            
            # Number of suction cups engaged before grasp
            if ((scA < thr and scB < thr and scC < thr) or (scA < thr   and scB < thr and scC < thr)) and self.grasp_strategy == "pressure": #or (scB < thr  and scC < thr)) and self.grasp_strategy == "pressure":                
                msg.twist.linear.x = 0.0
                msg.twist.linear.y = 0.0
                msg.twist.linear.z = 0.0
                msg.twist.angular.x = 0.0
                msg.twist.angular.y = 0.0
                msg.twist.angular.z = 0.0

                self.get_logger().info("All suction cups engaged")
                self.move_flag = False
            
        # else:                              
        #         msg.twist.linear.x = 0.0
        #         msg.twist.linear.y = 0.0
        #         msg.twist.linear.z = 0.0
        #         msg.twist.angular.x = 0.0
        #         msg.twist.angular.y = 0.0
        #         msg.twist.angular.z = 0.0

        #         self.move_flag = False       
            #self.get_logger().info("Sending Stuff")
        # Publish Twist message
            self.grasp_servo_publisher.publish(msg)


    def avf_collision_weights(self, wedge):
        """AVF collision weight for each axis in the wedge.

        wedge: (N, 6) unit twists from wedge_of_axes() ('gripper_scups_link' axes, about tool0).
        Returns (N,) weights in [0, 1], same row order as the wedge: 1 = clear of the trellis,
        0 = this axis would bring the gripper / arm within avf_d_safe. All ones when the AVF
        is off, no trellis is near, or TF is not ready yet (nothing to avoid / can't tell).
        Does not choose or change the twist.
        """
        n = len(wedge)
        ones = np.ones(n)
        if n == 0 or self.avf_scene is None or not self.avf_scene.has_obstacles():
            return ones
        ctx = self.avf_scene.context()
        if ctx is None:
            self.get_logger().warn("AVF: TF not ready, collision weights not applied",
                                   throttle_duration_sec=5.0)
            return ones
        if not ctx.obstacles:
            return ones
        g = self.get_parameter
        score = weight_wedge_collision(
            wedge, ctx.R_wedge, ctx.points, ctx.maps, ctx.obstacles, ctx.radii,
            d_safe=g("avf_d_safe").value, step=math.radians(g("avf_step_deg").value),
            length_scale=g("avf_length_scale").value)
        if not score.feasible.all():
            k = int(np.argmin(score.min_gap))
            where = ctx.names[score.closest_point[k]] if score.closest_point[k] >= 0 else "?"
            self.get_logger().info(
                f"AVF: {int((~score.feasible).sum())}/{n} axes blocked by the trellis "
                f"(closest {score.min_gap[k]*100:.1f} cm at {where})", throttle_duration_sec=1.0)
        return score.weights


    def manipulability_weights(self, wedge):
        """Manipulability weight for each axis in the wedge.

        Looks up the rotation from 'gripper_scups_link' to the Jacobian frame (servo_jacobian_frame,
        the UR DH base 'base', which is base_link rotated 180 deg about z) and scores each twist at
        the current joint angles. Returns (N,) weights in [0, 1]; all ones when no joint state has
        arrived yet or TF is not ready (can't tell, so no penalty).
        """
        n = len(wedge)
        ones = np.ones(n)
        if n == 0:
            return ones
        if not self._q_received:
            self.get_logger().warn("Manipulability: no /joint_states yet, weights not applied",
                                   throttle_duration_sec=5.0)
            return ones
        frame = self.get_parameter("servo_jacobian_frame").value
        try:
            tf = self.tf_buffer.lookup_transform(frame, "gripper_scups_link", rclpy.time.Time())
        except TransformException as exc:
            self.get_logger().warn(f"Manipulability: TF {frame} -> gripper_scups_link not ready ({exc}), "
                                   "weights not applied", throttle_duration_sec=5.0)
            return ones
        r = tf.transform.rotation
        R = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
        weights = score_wedge_by_manipulability(wedge, self._q, R, csv_path=self.manip_csv_path,
                                                call_index=self._manip_log_index)
        if self.manip_csv_path is not None:
            self._manip_log_index += 1                          # one CSV row written per call
        return weights


    def _start_manipulability_log(self):
        """Start a new manipulability CSV for this grasp in data_dir (one file per grasp).

        Leaves manip_csv_path as None (no logging) when log_manipulability_csv is off or the folder
        can't be created.
        """
        self.manip_csv_path = None
        self._manip_log_index = 0
        if not self.get_parameter("log_manipulability_csv").value:
            return
        data_dir = Path(self.get_parameter("data_dir").value).expanduser()
        try:
            data_dir.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            self.get_logger().warn(f"Manipulability log: can't create {data_dir} ({exc}), not logging")
            return
        self.manip_csv_path = data_dir / time.strftime("manipulability_%Y%m%d_%H%M%S.csv")
        self.get_logger().info(f"Manipulability log: {self.manip_csv_path}")

    def _start_weight_log(self):
        """Start a new weight CSV for this grasp in data_dir (one file per grasp).

        Leaves weight_csv_path as None (no logging) when log_weight_csv is off or the folder
        can't be created.
        """
        self.weight_csv_path = None
        self._weight_log_index = 0
        if not self.get_parameter("log_weight_csv").value:
            return
        data_dir = Path(self.get_parameter("data_dir").value).expanduser()
        try:
            data_dir.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            self.get_logger().warn(f"Weight log: can't create {data_dir} ({exc}), not logging")
            return
        self.weight_csv_path = data_dir / time.strftime("weight_%Y%m%d_%H%M%S.csv")
        self.get_logger().info(f"Weight log: {self.weight_csv_path}")

    def _log_weights(self, wedge, weights, score):
        """Append this servo step's weights and combined score to the weight CSV (4 rows per step:
        pressure, collision, manipulability, score; one column per wedge axis)."""
        if self.weight_csv_path is None:
            return
        write_header = not self.weight_csv_path.exists() or self.weight_csv_path.stat().st_size == 0
        rows_to_write = {
            "pressure":       weights["pressure"],
            "collision":      weights["collision"],
            "manipulability": weights["manipulability"],
            "score":          score,
        }
        with open(self.weight_csv_path, "a", newline="") as f:
            writer = csv.writer(f)
            if write_header:
                writer.writerow(["call_index", "weight_type"] + [f"w_{i}" for i in range(len(wedge))])
            for weight_type, values in rows_to_write.items():
                writer.writerow([self._weight_log_index, weight_type] + list(values))
        self._weight_log_index += 1

    def wedge_servo_twist(self):
        """Pressure-servo control step: build the wedge of axes from the current pressures, weight
        it by pressure, collision and manipulability, and choose the twist to command.

        Returns (twist, reason):
            twist  (6,) [v; w] in 'gripper_scups_link' axes about tool0, or None
            reason 'ok', 'no_cups' (no cup below ENGAGEMENT_THRESHOLD), 'all_cups' (all three
                   engaged) or 'low_score' (best axis below servo_min_score -> stop and close)
        """
        g = self.get_parameter
        pressures = self.air_averages
        wedge = wedge_of_axes(pressures, d_theta=g("servo_d_theta").value,
                              wedge_angle=g("servo_wedge_angle").value,
                              gripper_height=self.GRIPPER_HEIGHT,
                              engage_threshold=self.ENGAGEMENT_THRESHOLD)
        if len(wedge) == 0:
            n_engaged = sum(p < self.ENGAGEMENT_THRESHOLD for p in pressures)
            return None, ("all_cups" if n_engaged == 3 else "no_cups")

        weights = {
            "pressure": weight_wedge_pressure(pressures, wedge, g("servo_weight_type").value),
            "collision": self.avf_collision_weights(wedge),
            "manipulability": self.manipulability_weights(wedge),
        }
        gains = {
            "pressure": g("servo_gain_pressure").value,
            "collision": g("servo_gain_collision").value,
            "manipulability": g("servo_gain_manipulability").value,
        }
        speed = self.KP * np.linalg.norm(net_air_pressure(pressures))
        twist, idx, score = choose_wedge_twist(wedge, weights, gains, speed,
                                               g("servo_min_score").value)
        if twist is None:
            self.get_logger().warn(f"Servo wedge: best score {score.max():.3f} below "
                                   f"servo_min_score {g('servo_min_score').value}",
                                   throttle_duration_sec=1.0)
            return None, "low_score"
        self.get_logger().info(f"Servo wedge: axis {idx}/{len(wedge) - 1} (middle {len(wedge) // 2}), "
                               f"score {score[idx]:.2f}, speed {speed:.3f} rad/s",
                               throttle_duration_sec=1.0)

        self._log_weights(wedge, weights, score)
        return twist, "ok"


    ## --- FUNCTIONS TRIGGERED BY TOPIC SUBSCRIBERS
    def tof_process(self, msg):
        """ This is a SUBSCRIBER to a topic
            The Time of Flight message is sent as a string.
            The publisher of this topic is 'suction_gripper.py'
            Input: @msg  type: String  (e.g. '[Ch3] Period: 57 ms, Distance: 172 mm')
        """
        
        # self.get_logger().info("TOF process callback triggered.")
        
        try:
            tof_string = msg.data
            distance_part = tof_string.split('Distance: ')[1]
            distance = int(distance_part.split(' mm')[0])
        
            # Update the distance variable          
            self.tof_moving_avg.add_value(distance)
            self.tof_distance = self.tof_moving_avg.get_average()
            # self.get_logger().info(f"Updated TOF distance: {self.tof_distance} mm")
            
        except (IndexError, ValueError) as e:
            self.get_logger().error(f"Error processing TOF message: {msg.data} | Exception: {str(e)}")


    def air_press_process(self, msg):
        """
        This method read the topic with the air-pressures and implements a moving average
        """

        try:
            self.air_pressure = msg.data
            air_averages = []
            for i, reading in  enumerate (self.air_pressure):                
                self.airABC_moving_avg_list[i]. add_value(reading)
                air_averages.append(self.airABC_moving_avg_list[i].get_average())            
            self.air_averages = air_averages

            self.get_logger().info("")
            self.get_logger().info(f"Updated Air Pressure: {self.air_averages} hPa")

            # Rotation axis and angle
            axis, mag = axis_angle_rotation(self.air_averages, engage_threshold=self.ENGAGEMENT_THRESHOLD)      # Response units in [radians]
            self.get_logger().info(f"Rotation axis [deg]: {int(math.degrees(axis))}, Rotation angle [deg]: {int(math.degrees(mag))}")

            # Center of rotation
            cr_x, cr_y = center_of_rotation(self.air_averages, engage_threshold=self.ENGAGEMENT_THRESHOLD)      # Response units in [m]
            self.get_logger().info(f"Center of Rotation [m]: {cr_x}, {cr_y}")    

            self.cr_x = cr_x
            self.cr_y = cr_y
            
            angle = mag * self.KP

            x_speed = angle * math.cos(axis)
            y_speed = angle * math.sin(axis)
            self.get_logger().info(f"Speeds: {round(x_speed,2)}, {round(y_speed,2)}")  

            self.angular_speed_x = x_speed
            self.angular_speed_y = y_speed

            

        except (IndexError, ValueError) as e:
            self.get_logger().error(f"Error processing Air Pressure message: {msg.data} | Exception: {str(e)}")

    def sensor_process(self, msg):
        """Read Sensor data and implement moving averages

        This function does the same logic as the air_press_process and tof_process functions but 
        for sensor data combined in one topic. This is for esp32 grippers running microros and 
        publishing Int16MultiArray sensor data in the format [p1, p2, p3, tof]. 
        """
        try: 
            data = msg.data
            air_pressure = data[0:3]
            distance = data[-1]
            # Update the distance variable          
            self.tof_moving_avg.add_value(distance)
            self.tof_distance = self.tof_moving_avg.get_average()
            # self.get_logger().info(f"Updated TOF distance: {self.tof_distance} mm")

            #update pressure variables
            air_averages = []
            for i, reading in  enumerate (air_pressure):                
                self.airABC_moving_avg_list[i]. add_value(reading)
                air_averages.append(self.airABC_moving_avg_list[i].get_average())            
            self.air_averages = air_averages

            #self.get_logger().info("")
            #self.get_logger().info(f"Updated Air Pressure: {self.air_averages} hPa")

            # Rotation axis and angle
            axis, mag = axis_angle_rotation(self.air_averages, engage_threshold=self.ENGAGEMENT_THRESHOLD)      # Response units in [radians]
            #self.get_logger().info(f"Rotation axis [deg]: {int(math.degrees(axis))}, Rotation angle [deg]: {int(math.degrees(mag))}")

            # Center of rotation
            cr_x, cr_y = center_of_rotation(self.air_averages, engage_threshold=self.ENGAGEMENT_THRESHOLD)      # Response units in [m]
            #self.get_logger().info(f"Center of Rotation [m]: {cr_x}, {cr_y}")    

            self.cr_x = cr_x
            self.cr_y = cr_y
            
            angle = mag * self.KP

            x_speed = angle * math.cos(axis)
            y_speed = angle * math.sin(axis)
            #self.get_logger().info(f"Speeds: {round(x_speed,2)}, {round(y_speed,2)}")  

            self.angular_speed_x = x_speed
            self.angular_speed_y = y_speed

            

        except (IndexError, ValueError) as e:
            self.get_logger().error(f"Error processing Sensor Data: {msg.data} | Exception: {str(e)}")



    def read_eef_pose(self, pose_msg):
        """
        Reads pose of 'tool0' 
        """

        quat_msg = pose_msg.transform.rotation
        quat_vec = [quat_msg.x, quat_msg.y, quat_msg.z, quat_msg.w]
        
        position_msg = pose_msg.transform.translation
        position_vec = [position_msg.x, position_msg.y, position_msg.z]

        position_vec[2] += self.GRIPPER_HEIGHT

        self.eef_point = position_vec
        self.eef_orientation = quat_vec


    def _get_R_gripper_to_base(self) -> np.ndarray | None:
        try:
            tf = self._tf_buffer.lookup_transform(
                "base_link",          # target frame  (Jacobian frame)
                "gripper_scups_link", # source frame
                rclpy.time.Time(),    # latest available
            )
        except Exception as e:
            self.get_logger().warn(f"TF lookup failed: {e}", throttle_duration_sec=2.0)
            return None

        q = tf.transform.rotation
        R = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()  # (3, 3)
        return R

    ## --- HANDY FUNCTIONS AND METHODS
   
    def toy_problem_callback(self, request, response):
        """
        """
        
        # Toy problem to display a text in rviz
        caption = Marker()
        caption.header.frame_id = 'base_link'
        caption.header.stamp = self.get_clock().now().to_msg()
        caption.id = 1        
        caption.type = caption.TEXT_VIEW_FACING       
        #caption.action = Marker.ADD 

        # Set pose
        caption.pose.position.x = 0.0
        caption.pose.position.y = 0.0
        caption.pose.position.z = 1.25

        # Set color
        caption.color.r = 1.0
        caption.color.g = 1.0
        caption.color.b = 1.0
        caption.color.a = 1.0   # Fully opaque

        # Set scale
        caption.scale.z = 0.10   # Text height

        caption.text = request.message                

        self.marker_text_publisher.publish(caption)

        response.success = True

        return response     

   
    def initial_hw_check(self):
        # Initial check of topics
        for i in range(10):
            self.get_logger().info(f"Updated TOF distance: {self.tof_distance} mm")
            self.get_logger().info(f"Updated Air Pressure: {self.air_averages} hPa")


    def quat_from_axis_angle(self, axis, angle):
        """
        Angle provided in radians
        """

        angle_rad = angle / 2
        s = math.sin(angle_rad)
        c = math.cos(angle_rad)
        q = [s * math.cos(math.radians(axis)), s * math.sin(math.radians(axis)), 0, c]

        return q
   


class MovingAverage:
    def __init__(self, size=10):
        self.size = size
        self.values = deque(maxlen=10)
        self.total = 0.0

    def add_value(self, value):
        if len(self.values) == self.size:
            # Remove the oldest value from the total
            self.total -= self.values[0]
        self.values.append(value)
        self.total += value

    def get_average(self):
        if not self.values:  # Avoid division by zero
            return 0.0
        return self.total / len(self.values)
    



def main(args=None):

    rclpy.init(args=args)
    local_planner = GraspController()
    executor = MultiThreadedExecutor()
    rclpy.spin(local_planner, executor=executor)
    rclpy.shutdown()

if __name__ == '__main__':
    main()