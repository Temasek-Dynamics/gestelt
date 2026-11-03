#!/usr/bin/env python3
import sys
print("Running with Python:", sys.executable)
import time
import numpy as np
import rospy
import pkg_resources
import yaml
import os
import rospkg
import yaml
from std_msgs.msg import Int8
from gestelt_msgs.msg import CommanderState, ExecTrajectory
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from enum import Enum
import roslib.packages
from std_msgs.msg import Bool
import tf2_ros
import threading
from std_msgs.msg import Int8
from mavros_msgs.msg import AttitudeTarget
from scipy.spatial.transform import Rotation as R
import copy
# import tf2_geometry_msgs
# from geometry_msgs.msg import Vector3Stamped
# from geometry_msgs import Posestamped
from plotting_scripts import *
from modules.policy_simple_nwu_global_gate_traversal import *
import pickle
from dataclasses import asdict, is_dataclass

from signal import signal, SIGINT
import random

def handler(signal_received, frame):
    # Handle any cleanup here
    print('SIGINT or CTRL-C detected. Exiting gracefully')

    exit(0)

class DRONESTATE(Enum):
    INIT = 0
    IDLE = 1
    TAKEOFF = 2
    LAND = 3
    HOVER = 4
    MISSION = 5
    E_STOP = 6

class ServerEvent(Enum):
    TAKEOFF_E = 0   
    LAND_E = 1           
    MISSION_E = 2        
    HOVER_E = 3          
    E_STOP_E = 4       
    EMPTY_E = 5      


def quat_to_rotmat_flat(q_xyzw, eps=1e-8):
    q = q_xyzw / q_xyzw.norm(dim=-1, keepdim=True).clamp_min(eps)
    x, y, z, w = q.unbind(-1)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    R = torch.stack([
        1 - 2 * (yy + zz), 2 * (xy - wz),     2 * (xz + wy),
        2 * (xy + wz),     1 - 2 * (xx + zz), 2 * (yz - wx),
        2 * (xz - wy),     2 * (yz + wx),     1 - 2 * (xx + yy),
    ], dim=-1)
    return R


def quat_rel_xyzw(q_a, q_b, eps=1e-8):
    """SO(3) difference: q_a^{-1} ⊗ q_b, both (N,4) in (x,y,z,w) format.

    Returns the rotation that takes q_a's frame to q_b's frame.
    Identity quaternion (0,0,0,1) when q_a == q_b (perfectly aligned).
    Used to give the policy a frame-invariant alignment-error signal rather
    than absolute gate orientation.
    """
    q_a = q_a / q_a.norm(dim=-1, keepdim=True).clamp_min(eps)
    q_b = q_b / q_b.norm(dim=-1, keepdim=True).clamp_min(eps)
    ax, ay, az, aw = q_a.unbind(-1)
    bx, by, bz, bw = q_b.unbind(-1)
    # conjugate of q_a is (-ax, -ay, -az, aw); multiply by q_b
    rx = aw * bx - bw * ax - ay * bz + az * by
    ry = aw * by - bw * ay - az * bx + ax * bz
    rz = aw * bz - bw * az - ax * by + ay * bx
    rw = aw * bw + ax * bx + ay * by + az * bz
    return torch.stack([rx, ry, rz, rw], dim=-1)


class TEST_RENDER(object):

    def __init__(self, policy_path, circle_center, use_gru=False, include_actions=False, use_rotmat_obs=False):
        self.use_gru = use_gru
        self.include_actions = include_actions
        self.use_rotmat_obs = use_rotmat_obs
        self.h = None
        self.start_msg = False

        gru_action_extra = 4 if (use_gru and include_actions) else 0
        ## Initializing task parameters
        self.init_a = np.zeros((1,4))
        self.init_a[0,0] = 0.30
        self.previous_action = torch.tensor(self.init_a, dtype=torch.float32)

        ## Loading Policy
        ## Observation: [pos - circle_center (3), att (4 quat / 9 rotmat), qd = [ang_vel (3), lin_vel (3)]]
        att_dim = 9 if use_rotmat_obs else 4
        input_dims = 3 + att_dim + 6
        print(f"Policy input_dims: {input_dims} (use_rotmat_obs={use_rotmat_obs}, +{gru_action_extra} prev action)")
        if use_gru:
            self.policy = TrackVelGRU(input_dim=input_dims + gru_action_extra)
        else:
            self.policy = TrackVelGate(input_dim=input_dims)

        print(self.policy)
        self.policy.load_state_dict(torch.load(policy_path, map_location='cpu'))
        self.policy.eval()

        ## Circle center the policy observes its position relative to
        self.t_center = torch.tensor(np.asarray(circle_center, dtype=float).reshape(1, 3), dtype=torch.float32)


    def reset_h(self, reset_msg):
        if reset_msg == True:
            self.h = None
            self.init_a = np.zeros((1,4))
            self.init_a[0,0] = 0.30
            target_vel = np.zeros((1, 3))
            self.previous_action = torch.tensor(self.init_a, dtype=torch.float32)

    def start_policy(self):
        """Clear the GRU hidden state (and previous action) *before* enabling the policy,
        so every flight starts from a zero state however the previous one ended."""
        h_before = self.h
        if h_before is None:
            print("[GRU] hidden state before start: None (already clear)")
        else:
            print(f"[GRU] hidden state before start was NOT clear: shape={tuple(h_before.shape)} "
                  f"|h|={h_before.norm().item():.4f} max|h|={h_before.abs().max().item():.4f}  -> clearing")
        self.reset_h(True)
        print(f"[GRU] hidden state after reset: {self.h} | previous_action = {self.previous_action.numpy().round(3)}")
        self.start_msg = True

    def evaluate_(self, pos, att, qd):
        ## Concatenating observations (matches training: x = cat(pos - t_center, att_in, qd))
        att_in = quat_to_rotmat_flat(att) if self.use_rotmat_obs else att
        x = torch.cat((pos - self.t_center, att_in, qd), dim=1)
        if self.include_actions:
            x = torch.cat([x, self.previous_action], dim=1)

        ## Evaluating policy
        if self.use_gru == False:
            a = self.policy(x)
        else:
            if self.start_msg == True:
                # print("true")
                a, self.h = self.policy(x, self.h)
                self.prev_action = a
            else:
                # print("false")
                a, _ = self.policy(x, self.h)
        
        self.previous_action = a
        return a


def circle_tracking_metrics(position_array, velocity_array, center, radius, speed):
    """Radial / height / speed errors of a flown trajectory w.r.t. a horizontal circle.
    position_array: (T,3), velocity_array: (T,3) world-frame linear velocity."""
    rel = position_array - center[None, :]
    radial_err = np.linalg.norm(rel[:, :2], axis=1) - radius
    height_err = rel[:, 2]
    speed_xy = np.linalg.norm(velocity_array[:, :2], axis=1)
    metrics = {
        "radial_rmse": float(np.sqrt(np.mean(radial_err ** 2))),
        "radial_max": float(np.max(np.abs(radial_err))),
        "height_rmse": float(np.sqrt(np.mean(height_err ** 2))),
        "speed_mean": float(np.mean(speed_xy)),
        "speed_err_mean": float(np.mean(speed_xy - speed)),
        "laps": float(np.abs(np.sum(np.diff(np.unwrap(np.arctan2(rel[:, 1], rel[:, 0]))))) / (2 * np.pi)),
    }
    return metrics, radial_err, height_err, speed_xy


def plot_circle_tracking(position_array, center, radius, speed, radial_err, height_err, speed_xy, dt):
    th = np.linspace(0, 2 * np.pi, 361)
    t = np.arange(len(position_array)) * dt

    fig = plt.figure(figsize=(14, 6))
    ax = fig.add_subplot(1, 2, 1)
    ax.plot(center[0] + radius * np.cos(th), center[1] + radius * np.sin(th), 'k--', label='reference')
    ax.plot(position_array[:, 0], position_array[:, 1], label='flown')
    ax.plot(position_array[0, 0], position_array[0, 1], 'go', label='start')
    ax.set_xlabel('X [m]'); ax.set_ylabel('Y [m]'); ax.set_title('Circle tracking (X vs Y)')
    ax.axis('equal'); ax.grid(True); ax.legend()

    axs = [fig.add_subplot(3, 2, k) for k in (2, 4, 6)]
    axs[0].plot(t, radial_err); axs[0].set_ylabel('radial err [m]')
    axs[1].plot(t, height_err); axs[1].set_ylabel('height err [m]')
    axs[2].plot(t, speed_xy); axs[2].axhline(speed, color='k', linestyle='--'); axs[2].set_ylabel('xy speed [m/s]')
    axs[2].set_xlabel('time [s]')
    for a in axs:
        a.grid(True)
    fig.tight_layout()
    fig.savefig("circle_tracking.png", dpi=200)
    plt.close(fig)


class NN_POLICY_PLANNER(object):

    def __init__(self, mission_command_mode, policy, inference_timestep, max_angular_rates, warp_jax,
                 to_transform_odom, to_transform_policy, recovery_mode,
                 circle_center, circle_radius, circle_speed, flight_duration,
                 config_param=None, use_return_path=True, random_start_phase=False,
                 abort_radial_err=1.0, abort_height_err=0.75):

        self.recovery_mode = recovery_mode
        self.use_return_path = use_return_path
        self.individual_recording = False
        #Creating subscribers and Publishers
        self.bullet_sim_mutex = threading.Lock()
        self.tfBuffer =  tf2_ros.Buffer(rospy.Duration(10))
        self.listener = tf2_ros.TransformListener(self.tfBuffer)
        self.warp_pose_msg = PoseStamped()
        #Create a policy field
        self.policy = policy
        rospy.sleep(1)

        ## Circle reference (must match what the policy was trained on: obs has no radius/speed/direction)
        self.circle_center = np.asarray(circle_center, dtype=float).reshape(3)
        self.circle_radius = float(circle_radius)
        self.circle_speed = float(circle_speed)
        self.flight_duration = float(flight_duration)   # s of NN flight before handing back to recovery
        self.random_start_phase = random_start_phase
        self.abort_radial_err = abort_radial_err        # m, safety abort if |r - R| exceeds this
        self.abort_height_err = abort_height_err        # m, safety abort if |z - z_c| exceeds this
        self.nn_start_time = None
        print(f"Circle: center={self.circle_center}, R={self.circle_radius} m, v={self.circle_speed} m/s, "
              f"flight_duration={self.flight_duration} s")

        ## Saving list for plotting
        self.position_list = []
        self.velocity_list = []
        self.attitude_list = []

        ## Define initial starting location of the drone: a point on the circle, level, yaw 0 (as in training)
        self.start_phase = 0.0
        init_pos = self.point_on_circle(self.start_phase)
        self.init_pos_numpy = init_pos
        ## Where the drone holds after the NN flight: the circle center
        self.end_pos_numpy = self.circle_center.reshape(1, 3).copy()
        self.init_quat = np.array([[0.0, 0.0, 0.0, 1.0]])
        self.curr_init_pose = PoseStamped()
        self.curr_init_pose.pose.position.x = copy.deepcopy(init_pos[:,0])
        self.curr_init_pose.pose.position.y = copy.deepcopy(init_pos[:,1])
        self.curr_init_pose.pose.position.z = copy.deepcopy(init_pos[:,2])
        self.curr_init_pose.pose.orientation.x = copy.deepcopy(self.init_quat[:,0])
        self.curr_init_pose.pose.orientation.y = copy.deepcopy(self.init_quat[:,1])
        self.curr_init_pose.pose.orientation.z = copy.deepcopy(self.init_quat[:,2])
        self.curr_init_pose.pose.orientation.w = copy.deepcopy(self.init_quat[:,3])

        self.max_angular_rates = max_angular_rates
        self.last_pos_time = None
        self.last_odom_time = None

        self.warp_jax = warp_jax
        self.to_transform_odom = to_transform_odom
        self.to_transform_policy = to_transform_policy
        

        # Optionally use /drone0/mavros/vision_pose/pose (e.g. mocap) for circle metrics, if it's actually publishing
        try:
            rospy.wait_for_message("/drone0/mavros/vision_pose/pose", PoseStamped, timeout=2.0)
            self.has_vision_pose = True
            print("Detected active /drone0/mavros/vision_pose/pose - using it for circle metrics")
        except rospy.ROSException:
            self.has_vision_pose = False
            print("/drone0/mavros/vision_pose/pose has no incoming messages - using local_position/pose for circle metrics")

        self.vision_pos = np.zeros(3)
        self.vision_quat = np.array([0.0, 0.0, 0.0, 1.0])
        self.vision_position_list = []
        self.vision_attitude_list = []
        if self.has_vision_pose:
            self.vision_pose_sub_ = rospy.Subscriber("/drone0/mavros/vision_pose/pose", PoseStamped, self.visionPoseCb, queue_size=10)

        # Optionally use the Vicon (vrpn) twist for circle-metric / recorded velocities, if it's actually publishing
        vicon_twist_topic = "/vrpn_client_node/warping6/twist"
        try:
            rospy.wait_for_message(vicon_twist_topic, TwistStamped, timeout=2.0)
            self.has_vicon_twist = True
            print(f"Detected active {vicon_twist_topic} - using it for circle-metric velocities")
        except rospy.ROSException:
            self.has_vicon_twist = False
            print(f"{vicon_twist_topic} has no incoming messages - using odom velocity for circle metrics")

        self.vicon_vel = np.zeros(3)
        self.vicon_velocity_list = []
        if self.has_vicon_twist:
            self.vicon_twist_sub_ = rospy.Subscriber(vicon_twist_topic, TwistStamped, self.viconTwistCb, queue_size=10)

        self.swarm_mode_pub_ = rospy.Publisher('/traj_server/swarm_command', Int8, queue_size=5)
        self.commander_state_sub_ = rospy.Subscriber("/drone0/traj_server/state",CommanderState, self.commStateCb, queue_size = 10)
        self.drone_pose_sub_ = rospy.Subscriber("/drone0/mavros/local_position/pose",PoseStamped, self.poseCb, queue_size = 10)
        self.drone_pose_sub_ = rospy.Subscriber("/drone0/mavros/local_position/odom",Odometry, self.odomCb, queue_size = 10)
        self.drone_pose_sub_ = rospy.Subscriber("/mode_change", Bool, self.modeChgCb, queue_size = 10)
        self.mission_mode_sub_ = rospy.Subscriber("/traj_server/warp_mission_command", Int8, self.missionModeCb, queue_size = 5)
        self.warp_drone_pose_pub_ = rospy.Subscriber('/drone0/warp/local_position/pose', PoseStamped, self.warpPoseCB, queue_size=5)
        self.reset_drone_init_sub_ = rospy.Subscriber('/drone0/warp/local_position/init_pose', PoseStamped, self.initPoseCB, queue_size=5)
        self.fixed_reset_init_sub_ = rospy.Subscriber('/drone0/warp/local_position/reset_pose', Bool, self.resetPoseCB, queue_size=5)
        self.warp_drone_odom_sub_ = rospy.Subscriber('/drone0/warp/local_position/odom', Odometry, self.warpOdomCB, queue_size=5)
        self.geom_controller_sub_ = rospy.Subscriber('/drone0/setpoint_raw/attitude', AttitudeTarget, self.geomCB, queue_size=5)
        self.geom_controller_pub_ = rospy.Publisher("/drone0/geom_ctrl", AttitudeTarget, queue_size = 5)
        self.recorder_sub_ = rospy.Subscriber('/traj_server/warp_mission_recorder', Bool, self.recorderCB, queue_size=10)

        self.nwu_odom = np.zeros(6)

        #PVA controller trajectory Publisher
        self.pva_traj_pub_ = rospy.Publisher("/drone0/planner_adaptor/exec_trajectory", ExecTrajectory, queue_size = 5)
        self.pos_update_pub_ = rospy.Publisher("/drone0/planner_adaptor/pos_update", ExecTrajectory, queue_size = 5)
        self.mission_mode_pub_ = rospy.Publisher("/traj_server/mission_command", Int8, queue_size = 5, latch=False)


        self.rate = rospy.Rate(0.02)
        self.event_manager = rospy.Timer(rospy.Duration(inference_timestep), self.eventCB)

        #DRONE STATE MACHINE
        self.drone_state = 0
        self.servent_event = 0

        # DRONE STATES
        self.drone_pos = np.zeros((3,1))
        self.drone_qd = np.zeros((3,1))
        self.drone_quat = np.zeros((4,1))

        self.warp_pos = np.zeros((3,1))
        self.warp_quat = np.zeros((4,1))
        self.warp_qd = np.zeros((3,1))

        # Data recording state
        self.data_store = {
            0: {
                "time_stamp": [],
                "position": [],
                "velocity": [],
                "rotation": [],
                "omega": [],
                "action": [],
                "vision_position": [],
                "vision_rotation": [],
                "vision_velocity": [],
            }
        }
        self.record_counter = 0
        self.record_now = False
        self.pending_save = False
        self.awaiting_restart = False
        self.lock = threading.Lock()
        self.inference_timestep = inference_timestep
        self.config_param = config_param

        self.save_directory = os.path.join(rospack.get_path('nn_policy'), "warp_data")
        os.makedirs(self.save_directory, exist_ok=True)
        folders = [f for f in os.listdir(self.save_directory)
                   if os.path.isdir(os.path.join(self.save_directory, f))]
        self.total_files = len(folders)
        full_save_path = os.path.join(self.save_directory, str(self.total_files))
        os.makedirs(full_save_path, exist_ok=True)
        self.full_save_path = os.path.join(full_save_path, "data.pkl")
        self.full_save_config_path = os.path.join(full_save_path, "training_config.yaml")

        self.mission_command_mode = 1
        self.warp_mission_command_mode = mission_command_mode
        self.attitude_mode_toggle = 0
        self.action = np.zeros((1,4))
        self.recovery_vel_start_time = None

        ## Return path to the init position: the setpoint is a "carrot" kept lookahead
        ## metres ahead of the drone along the straight line, so it never stops-and-goes.
        self.return_lookahead = 0.5  # m; larger = faster return, smaller = slower
        self.return_start = None
        self.return_goal = None
        self.return_progress = 0.0   # furthest distance reached along the path (never decreases)
        time.sleep(1)
        self.policy_evaluation_timer = rospy.Timer(rospy.Duration(0.02), self.nn_evaluation)
        
    def initPoseCB(self,msg):
        self.init_pos_numpy[:,0] = msg.pose.position.x 
        self.init_pos_numpy[:,1] = msg.pose.position.y
        self.init_pos_numpy[:,2] = msg.pose.position.z
        # self.init_quat = self.update_init_orientation_drone(self.init_pos_numpy, self.window_position)
        self.init_quat = np.array([[0.0, 0.0, 0.0, 1.0]])

    def resetPoseCB(self,msg):
        print(msg)
        if msg.data == True:
            print(self.curr_init_pose)
            self.initPoseCB(self.curr_init_pose)

    def commStateCb(self,msg):
        self.drone_state = DRONESTATE[msg.traj_server_state].value

    def point_on_circle(self, phase):
        return (self.circle_center + self.circle_radius * np.array([np.cos(phase), np.sin(phase), 0.0])).reshape(1, 3)

    def circle_errors(self, pos):
        rel = np.asarray(pos, dtype=float).reshape(3) - self.circle_center
        return np.linalg.norm(rel[:2]) - self.circle_radius, rel[2]

    def missionModeCb(self,msg):
        self.warp_mission_command_mode = msg.data
        print(f"Mission Mode changed to {self.warp_mission_command_mode}")
        if msg.data == 2:
            self.policy.start_policy()
            if self.record_now:
                self.individual_recording = True

    def publish_mission(self, mission_num):
        mission_idx = Int8()
        mission_idx.data = int(mission_num)
        self.swarm_mode_pub_.publish(mission_idx)

    def poseCb(self, msg):
        self.drone_pos = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        self.drone_quat = np.array([msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w])
        if self.to_transform_odom == 0.0:
            self.warp_q = np.array([msg.pose.position.x, msg.pose.position.y,msg.pose.position.z, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w])
        # Checking timing 
        if self.last_pos_time is not None:
           time_diff = (msg.header.stamp- self.last_pos_time).to_sec() 
           if time_diff > 0.03:
               print(f"TIME DIFFERENCE EXCEEDED!!! {time_diff} at {msg.header.stamp}")
        self.last_pos_time = msg.header.stamp

        # self._pose_odom_pub_callback()

    def visionPoseCb(self, msg):
        self.vision_pos = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        self.vision_quat = np.array([msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w])

    def viconTwistCb(self, msg):
        # vrpn twist is a world-frame linear velocity, kept in the same frame as vision_pose
        self.vicon_vel = np.array([msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z])

    def odomCb(self, msg):
        self.drone_qd = np.array([msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z])
        if self.to_transform_odom == 0.0:
            self.warp_qd = np.array([msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z, msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z ])
        if self.last_odom_time is not None:
           time_diff = (msg.header.stamp- self.last_odom_time).to_sec() 
           if time_diff > 0.03:
               print(f"TIME DIFFERENCE ODOM EXCEEDED!!! {time_diff} at {msg.header.stamp}")
        self.last_odom_time = msg.header.stamp
        self.nwu_odom = np.array([msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z,
                                   msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z])

    def warpOdomCB(self,msg):
        if self.to_transform_odom == 1.0:
            self.warp_qd = np.array([msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z, msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z ])
            #print(msg.header.stamp)
            # if self.last_odom_time is not None:
            #    time_diff = (msg.header.stamp- self.last_odom_time).to_sec() 
            #    if time_diff > 0.03:
            #        print(f"TIME DIFFERENCE ODOM EXCEEDED!!! {time_diff} at {msg.header.stamp}")
            # self.last_odom_time = msg.header.stamp

    def geomCB(self, msg):
        self.geom_body_rate = np.array([msg.body_rate.x, msg.body_rate.y, msg.body_rate.z])
        self.geom_thrust = msg.thrust

    def warpPoseCB(self,msg):
        if self.to_transform_odom == 1.0:
            self.warp_q = np.array([msg.pose.position.x, msg.pose.position.y,msg.pose.position.z, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w])
            
            # if self.last_pos_time is not None:
            #    time_diff = (msg.header.stamp- self.last_pos_time).to_sec() 
            #    if time_diff > 0.03:
            #        print(f"TIME DIFFERENCE EXCEEDED!!! {time_diff} at {msg.header.stamp}")
            # self.last_pos_time = msg.header.stamp

    def eventCB(self, event):
        if self.drone_state == DRONESTATE["IDLE"].value:
            self.publish_mission(ServerEvent["TAKEOFF_E"].value)
        elif self.drone_state == DRONESTATE["HOVER"].value:
            self.publish_mission(ServerEvent["MISSION_E"].value)
        elif self.drone_state == DRONESTATE["MISSION"].value:
            self.executeMission()

    def current_waypoint(self):
        """Carrot setpoint: lookahead metres ahead of the drone's projection onto the return path."""
        # Drop a stale path if init_pos_numpy was changed elsewhere (e.g. to end_pos)
        if self.return_goal is not None and not np.allclose(self.return_goal, self.init_pos_numpy[0]):
            self.return_goal = None
        if self.return_goal is None:
            return self.init_pos_numpy[0]
        path = self.return_goal - self.return_start
        length = np.linalg.norm(path)
        if length < 1e-6:
            return self.return_goal
        direction = path / length
        s = float(np.dot(np.asarray(self.drone_pos, dtype=float).reshape(3) - self.return_start, direction))
        self.return_progress = max(self.return_progress, s)
        carrot = min(self.return_progress + self.return_lookahead, length)
        if carrot >= length:
            self.return_goal = None  # carrot reached the goal; hold init_pos_numpy from here
        return self.return_start + direction * carrot

    def publishPVA(self):
        wp = self.current_waypoint()
        pva_traj_msg = ExecTrajectory()
        pva_traj_msg.transform.translation.x = wp[0]
        pva_traj_msg.transform.translation.y = wp[1]
        pva_traj_msg.transform.translation.z = wp[2]
        pva_traj_msg.transform.rotation.x = self.init_quat[:,0]
        pva_traj_msg.transform.rotation.y = self.init_quat[:,1]
        pva_traj_msg.transform.rotation.z = self.init_quat[:,2]
        pva_traj_msg.transform.rotation.w = self.init_quat[:,3]
        pva_traj_msg.type_mask = 2048
        # print(self.init_pos_numpy)


        #This part is non essential. Merely for debugging purposes
        pva_traj_msg.type_mask = self.attitude_mode_toggle
        pva_traj_msg.throttle = self.action[0,0]
        pva_traj_msg.angular_rates.angular.x = self.action[0,1]   #body rate x
        pva_traj_msg.angular_rates.angular.y = self.action[0,2]     #body rate y
        pva_traj_msg.angular_rates.angular.z = self.action[0,3]     #body rate z

        #Publish the PVA
        self.pva_traj_pub_.publish(pva_traj_msg)

    def publishVEL(self):
        # print("velocity")
        pva_traj_msg = ExecTrajectory()
        pva_traj_msg.transform.translation.x = 0.0
        pva_traj_msg.transform.translation.y = 0.0
        pva_traj_msg.transform.translation.z = 1.0
        pva_traj_msg.transform.rotation.x = 0.0
        pva_traj_msg.transform.rotation.y = 0.0
        pva_traj_msg.transform.rotation.z = 0.0 #0.707
        pva_traj_msg.transform.rotation.w = 1.0 #0.707
        pva_traj_msg.velocity.linear.x = 0.0
        pva_traj_msg.velocity.linear.y = 0.0
        pva_traj_msg.velocity.linear.z = 0.0
        pva_traj_msg.type_mask = 2048
        # print("here")

        #Publish the PVA
        self.pva_traj_pub_.publish(pva_traj_msg)

    def publishGeomCtrl(self):
        pva_traj_msg = AttitudeTarget()
        pva_traj_msg.body_rate.x = self.geom_body_rate[0]
        pva_traj_msg.body_rate.y = self.geom_body_rate[1]
        pva_traj_msg.body_rate.z = self.geom_body_rate[2]
        pva_traj_msg.thrust = self.geom_thrust

        #Publish the PVA
        self.geom_controller_pub_.publish(pva_traj_msg)


    def publishATT(self, type_mask, nn_action):
        pva_traj_msg = ExecTrajectory()

        pva_traj_msg.type_mask = type_mask
        # print(self.action)
        if type_mask == 0:
            pva_traj_msg.throttle = 0.31 #nn_action[0,0]  #0.321
            print("in here")
        else:
            pva_traj_msg.throttle = nn_action[0,0]

        ### This part will only be taken in by trajectory server if type_mask == 0
        pva_traj_msg.transform.rotation.x = 0.0
        pva_traj_msg.transform.rotation.y = 0.0
        pva_traj_msg.transform.rotation.z = 0.0 
        pva_traj_msg.transform.rotation.w = 1.0

        ### This part will only be taken in by trajectory server if type_mask == 1
        pva_traj_msg.angular_rates.angular.x = nn_action[0,1] * self.max_angular_rates     #body rate x
        pva_traj_msg.angular_rates.angular.y = nn_action[0,2] * self.max_angular_rates    #body rate y
        pva_traj_msg.angular_rates.angular.z = nn_action[0,3] * self.max_angular_rates

        self.pva_traj_pub_.publish(pva_traj_msg)

        if self.individual_recording:
            warp_q = self.warp_q[3:]
            warp_pos = torch.Tensor(self.warp_q[:3]).unsqueeze(0)
            warp_q_t = torch.Tensor(warp_q).unsqueeze(0)
            now_time = rospy.Time.now().to_sec()
            with self.lock:
                self.data_store[0]["time_stamp"].append(now_time)
                self.data_store[0]["position"].append(warp_pos.squeeze(0).detach().cpu().numpy())
                self.data_store[0]["velocity"].append(self.nwu_odom[3:])
                self.data_store[0]["rotation"].append(warp_q_t.squeeze(0).detach().cpu().numpy())
                self.data_store[0]["omega"].append(self.nwu_odom[:3])
                self.data_store[0]["action"].append(nn_action.squeeze(0).detach().cpu().numpy())
                self.data_store[0]["vision_position"].append(self.vision_pos.copy() if self.has_vision_pose else np.full(3, np.nan))
                self.data_store[0]["vision_rotation"].append(self.vision_quat.copy() if self.has_vision_pose else np.full(4, np.nan))
                self.data_store[0]["vision_velocity"].append(self.vicon_vel.copy() if self.has_vicon_twist else np.full(3, np.nan))
                self.record_counter += self.inference_timestep


    def checkNNReadiness(self):
        return not (self.action == 0).all()
    
    def publishMissionCmdMode(self, mode):
        mission_pub_msg = Int8()
        mission_pub_msg.data = mode
        self.mission_mode_pub_.publish(mission_pub_msg)
        if mode == 2:
            print("switched to mission mode 2: ATTITUDE CONTROL")
        elif mode == 4:
            print("switched to mission mode 2: Geom CONTROL")
        else:
            print("switched to mission mode 1: PVA CONTROL")

    def executeMission(self):
        if self.drone_state == DRONESTATE["MISSION"].value:
            if self.mission_command_mode == 1:
                self.publishPVA()
                if self.awaiting_restart and self.record_now:
                    dist = np.linalg.norm(self.drone_pos - self.init_pos_numpy[0])
                    if dist < 0.1:
                        self.awaiting_restart = False
                        print("Arrived at init. Settling for 3 s before starting NN.")
                        rospy.Timer(rospy.Duration(5.0), self._settle_and_start_nn_cb, oneshot=True)
                if self.warp_mission_command_mode == 2:
                    #Check if ready to switch
                    if self.checkNNReadiness():
                        self.publishMissionCmdMode(2)
                        self.mission_command_mode = 2
                        self.nn_start_time = rospy.Time.now()
                if self.warp_mission_command_mode == 3:
                    self.publishMissionCmdMode(3)
                    self.mission_command_mode = 3
                if self.warp_mission_command_mode == 4:
                    self.publishMissionCmdMode(4)
                    self.mission_command_mode = 4

                        
            elif self.mission_command_mode == 2:  #This controls the orientation. Attitude and thrust
                if self.checkNNReadiness():
                    self.publishATT(self.attitude_mode_toggle, self.action)

                if self.warp_mission_command_mode == 1:
                    #Check if ready to switch
                    self.publishMissionCmdMode(1)
                    self.mission_command_mode = 1

                ## Stop the NN after flight_duration, or early if it drifts too far off the circle
                stop_reason = None
                if self.nn_start_time is not None:
                    radial_err, height_err = self.circle_errors(self.drone_pos)
                    elapsed = (rospy.Time.now() - self.nn_start_time).to_sec()
                    if elapsed > self.flight_duration:
                        stop_reason = f"flight duration {self.flight_duration:.1f} s reached"
                    elif abs(radial_err) > self.abort_radial_err or abs(height_err) > self.abort_height_err:
                        stop_reason = f"ABORT: radial err {radial_err:.2f} m, height err {height_err:.2f} m at t={elapsed:.2f} s"

                if stop_reason is not None:
                    print(f"Stopping circle tracking: {stop_reason}")
                    self.nn_start_time = None
                    self.individual_recording = False
                    self.init_pos_numpy = self.end_pos_numpy.copy()
                    self.init_quat = np.array([[0.0, 0.0, 0.0, 1.0]])

                    if self.recovery_mode == 1:
                        print("SWITCHING BACK TO POSITION!!")
                        self.publishPVA()  # push end_pos_numpy to traj server before mode flip
                        self.mission_command_mode = 1
                        self.publishMissionCmdMode(1)
                        self.warp_mission_command_mode = 1
                    elif self.recovery_mode == 2:
                        print("SWITCHING BACK TO VELOCITY!!")
                        self.mission_command_mode = 3
                        self.publishMissionCmdMode(3)
                        self.warp_mission_command_mode = 3
                        self.recovery_vel_start_time = rospy.Time.now()
                    elif self.recovery_mode == 3:
                        print("SWITCHING BACK TO ATTITUDE!!")
                        self.attitude_mode_toggle = 0
                        # self.mission_command_mode = 2
                        self.publishMissionCmdMode(2)
                        # self.warp_mission_command_mode = 2

                    self.policy.start_msg = False
                    self.policy.reset_h(True)                    
                    
                if self.attitude_mode_toggle == 1 and self.mission_command_mode == 2:
                    self.position_list.append(self.drone_pos)
                    self.velocity_list.append(self.warp_qd)
                    self.attitude_list.append(self.drone_quat)
                    if self.has_vision_pose:
                        self.vision_position_list.append(self.vision_pos)
                        self.vision_attitude_list.append(self.vision_quat)
                    if self.has_vicon_twist:
                        self.vicon_velocity_list.append(self.vicon_vel)

            elif self.mission_command_mode == 3:
                self.publishVEL()
                vel_threshold = 0.5  # m/s
                min_dwell_secs = 1.0
                if (self.recovery_vel_start_time is not None and
                        (rospy.Time.now() - self.recovery_vel_start_time).to_sec() > min_dwell_secs):
                    speed = np.linalg.norm(self.warp_qd[3:6])
                    if speed < vel_threshold:
                        for i in range(10):
                            print(f"RECOVERED (speed={speed:.2f} m/s): Switching back to POSITION CONTROL")
                            pva_traj_msg_update = ExecTrajectory()
                            print(self.init_pos_numpy)
                            pva_traj_msg_update.transform.translation.x = self.init_pos_numpy[:,0]
                            pva_traj_msg_update.transform.translation.y = self.init_pos_numpy[:,1]
                            pva_traj_msg_update.transform.translation.z = self.init_pos_numpy[:,2]
                            pva_traj_msg_update.transform.rotation.x = self.init_quat[:,0]
                            pva_traj_msg_update.transform.rotation.y = self.init_quat[:,1]
                            pva_traj_msg_update.transform.rotation.z = self.init_quat[:,2]
                            pva_traj_msg_update.transform.rotation.w = self.init_quat[:,3]
                            self.pos_update_pub_.publish(pva_traj_msg_update)
                         # push end_pos_numpy to traj server before mode flip
                        self.mission_command_mode = 1
                        self.publishMissionCmdMode(1)
                        self.warp_mission_command_mode = 1
                        self.recovery_vel_start_time = None
                        if self.has_vision_pose:
                            self.position_array = np.array(self.vision_position_list)
                            self.attitude_array = np.array(self.vision_attitude_list)
                        else:
                            self.position_array = np.array(self.position_list)
                            self.attitude_array = np.array(self.attitude_list)
                        if self.has_vicon_twist:
                            # world-frame Vicon linear velocity
                            lin_vel = np.array(self.vicon_velocity_list)
                        else:
                            lin_vel = np.array(self.velocity_list)[:, 3:6]
                        if len(self.position_array) > 1:
                            metrics, radial_err, height_err, speed_xy = circle_tracking_metrics(
                                self.position_array, lin_vel, self.circle_center, self.circle_radius, self.circle_speed)
                            print("Circle tracking metrics: " + ", ".join(f"{k}={v:.3f}" for k, v in metrics.items()))
                            plot_spatial_plots(self.position_array[:,None,:])
                            plot_circle_tracking(self.position_array, self.circle_center, self.circle_radius,
                                                 self.circle_speed, radial_err, height_err, speed_xy,
                                                 self.inference_timestep)
                        else:
                            print("No NN-flight samples recorded; skipping circle metrics.")
                        if self.record_now:
                            rospy.Timer(rospy.Duration(0.5), self._append_separator_and_restart_cb, oneshot=True)
                        elif self.pending_save:
                            rospy.Timer(rospy.Duration(0.1), self._flush_and_save_cb, oneshot=True)
                        self.position_list = []
                        self.velocity_list = []
                        self.attitude_list = []
                        if self.has_vision_pose:
                            self.vision_position_list = []
                            self.vision_attitude_list = []
                        self.vicon_velocity_list = []

            elif self.mission_command_mode == 4:
                self.publishGeomCtrl()
                

    def recorderCB(self, msg):
        if self.record_now and not msg.data:
            self.awaiting_restart = False
            self.record_now = False
            self.record_counter = 0
            if self.individual_recording:
                print("Stop signal received. Waiting for current episode to finish before saving.")
                self.pending_save = True
            else:
                print("Recording stopped. Saving to file NOW.")
                self.saving_to_file()
            return

        if not self.record_now and msg.data:
            print("Starting data recording cycle")
            self.data_store = {
                0: {
                    "time_stamp": [],
                    "position": [],
                    "velocity": [],
                    "rotation": [],
                    "omega": [],
                    "action": [],
                    "vision_position": [],
                    "vision_rotation": [],
                    "vision_velocity": [],
                }
            }
            self.record_now = True
            self.record_counter = 0
            self.randomize_init_pos()
            self.mission_command_mode = 1
            self.warp_mission_command_mode = 1
            self.policy.start_msg = False
            self.policy.reset_h(True)
            self.individual_recording = False
            self.awaiting_restart = True

    def saving_to_file(self):
        with self.lock:
            with open(self.full_save_path, "wb") as f:
                pickle.dump(self.data_store, f)
            config = self.config_param
            if is_dataclass(config):
                config = asdict(config)
            with open(self.full_save_config_path, "w", encoding="utf-8") as f:
                yaml.safe_dump(config, f, sort_keys=False, default_flow_style=False, allow_unicode=True)

    def randomize_init_pos(self):
        ## Start on the circle (training used circle_random_phase); phase 0 = +x side of the center
        self.start_phase = random.uniform(0.0, 2 * np.pi) if self.random_start_phase else 0.0
        new_pos = self.point_on_circle(self.start_phase)
        x, y, z = new_pos[0]
        self.init_pos_numpy = new_pos
        if self.use_return_path:
            self.return_start = np.asarray(self.drone_pos, dtype=float).reshape(3).copy()
            self.return_goal = new_pos[0].astype(float).copy()
            self.return_progress = 0.0
            print(f"Return path from {np.round(self.return_start, 2)} to {self.return_goal} (lookahead {self.return_lookahead} m)")
        self.init_quat = np.array([[0.0, 0.0, 0.0, 1.0]])
        self.curr_init_pose.pose.position.x = float(new_pos[0, 0])
        self.curr_init_pose.pose.position.y = float(new_pos[0, 1])
        self.curr_init_pose.pose.position.z = float(new_pos[0, 2])
        self.curr_init_pose.pose.orientation.x = float(self.init_quat[0, 0])
        self.curr_init_pose.pose.orientation.y = float(self.init_quat[0, 1])
        self.curr_init_pose.pose.orientation.z = float(self.init_quat[0, 2])
        self.curr_init_pose.pose.orientation.w = float(self.init_quat[0, 3])
        print(f"New init position on circle: x={x:.2f}, y={y:.2f}, z={z:.2f}  |  phase={np.degrees(self.start_phase):.1f} deg")

    def _settle_and_start_nn_cb(self, event):
        if not self.record_now:
            return
        print("Settle complete. Starting NN recording.")
        self.individual_recording = True
        self.policy.start_policy()
        self.warp_mission_command_mode = 2

    def _append_separator_and_restart_cb(self, event):
        with self.lock:
            for key in self.data_store[0]:
                self.data_store[0][key].append(None)
        print("Episode separator written. Stabilizing before next episode...")
        rospy.Timer(rospy.Duration(2.0), self._go_to_next_init_cb, oneshot=True)

    def _go_to_next_init_cb(self, event):
        if not self.record_now:
            return
        self.randomize_init_pos()
        self.awaiting_restart = True
        print("Flying to next random init position.")

    def _flush_and_save_cb(self, event):
        print("Final episode finished. Saving to file NOW.")
        self.pending_save = False
        self.saving_to_file()

    def modeChgCb(self, msg):
        if msg.data == True:
            self.attitude_mode_toggle = 1
        elif msg.data == False:
            self.attitude_mode_toggle = 0

    def _pose_odom_pub_callback(self):
        with self.bullet_sim_mutex:
            timestamp = rospy.Time.now()
            
            try:
                trans = self.tfBuffer.lookup_transform("warp", "body", rospy.Time(0))  #"global" + str(i + 1
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                print("error")
            
            # pose
            self.warp_pose_msg.header.stamp = timestamp
            self.warp_pose_msg.header.frame_id = "warp" #TODO: to change to world add static tf
            self.warp_pose_msg.pose.position.x = trans.transform.translation.x
            self.warp_pose_msg.pose.position.y = trans.transform.translation.y
            self.warp_pose_msg.pose.position.z = trans.transform.translation.z
            self.warp_pos = np.array([trans.transform.translation.x, trans.transform.translation.y, trans.transform.translation.z])
            self.warp_pose_msg.pose.orientation.x = trans.transform.rotation.x
            self.warp_pose_msg.pose.orientation.y = trans.transform.rotation.y
            self.warp_pose_msg.pose.orientation.z = trans.transform.rotation.z
            self.warp_pose_msg.pose.orientation.w = trans.transform.rotation.w
            self.warp_quat = np.array([trans.transform.rotation.x, trans.transform.rotation.y, trans.transform.rotation.z, trans.transform.rotation.w])
            # self.warp_drone_pose_pub_.publish(self.warp_pose_msg)
            # print(trans.transform.translation)


    def nn_evaluation(self, event):
        warp_q = self.warp_q[3:]
        warp_pos = torch.Tensor(self.warp_q[:3]).unsqueeze(0)
        warp_q = torch.Tensor(warp_q).unsqueeze(0)
        warp_qd = torch.Tensor(self.warp_qd).unsqueeze(0)
        self.action = self.policy.evaluate_(warp_pos, warp_q, warp_qd)
        # print(self.action)




if __name__=="__main__":
    signal(SIGINT, handler)
    print("STARTING NODE")
    policy_file = "20261020-145446" # circle tracking (logs/circle_tracking)
    # gate traversal history: "20261020-102552" #"20261014-185746" #"20261008-120022" #"20260921-181025"#"20260909-175059" #"20260715-150205" #Potential 20260728-135438 #20260723-180713#'20260705-155924' #"20260702-145013" To test fly real drone #"20260629-091116" This is another good 60 degrees demo #"20260626-204830" #"20260618-005845" very bad#"20260618-005738"also pretty good #"20260618-005702" a bit vibratory #"20260618-005626" bad #"20260617-201947" bad #"20260617-201914 best tracking reasonable in flight" #"20260617-201703 worse tracking" #"20260617-172533"# This likely to work #"20260616-174028" to test in real flight #"20260616-150838" #"20260608-230203" bad 60 degrees. To compare with 20260608-170520 #"20260608-233141" good 30 degrees for gazebo trained with thrust DR also #"20260608-170520 good demo for 60 degrees gazebo. max body rates of 4.0 "#"20260604-222931" #"20260604-201453 good 30 degrees demo" #"20260604-095607" #"20260603-121142" #"20260603-121213" another 60 degrees gazebo demo. To test in real #"20260529-113935 60 degrees gazebo demo" #"20260521-090040" #"20260518-213037 30 degrees demo" #"20260519-121802" #"20260513-185143" #"20260513-185035" #"20260402-204842 This is high fidelity forward model." #"20260306-154450 - with gru. more reasonable" #"20260304-161010" #"20260304-160736 - this reasonable"#"20260225-165700" #0.02 good enough for real drone 20250527-122703   0.05-to test 20250624-181715
    print(f"POLICY PATH IS {policy_file}") 
    recovery_mode = 2 #1 for position, 2 for velocity, 3 for attitude
    use_return_path = True #True: smooth carrot path back to init, False: jump setpoint straight to init

    rospack = rospkg.RosPack()
    path = rospack.get_path('nn_policy')
    full_path = os.path.join(path, "logs/circle_tracking")
    print(f"The full path is {full_path}")
    actual_full_path = os.path.join(full_path, policy_file)
    config_path = os.path.join(actual_full_path,"training_config.yaml")
    full_policy_path = os.path.join(actual_full_path, "policy.pth")

    rospy.init_node("nn_policy_planner2")
    ros_lib = roslib.packages.get_pkg_dir("gestelt_bringup")
    full_config_path = os.path.join(ros_lib, "config/traj_server_default.yaml")
    with open(full_config_path, 'r') as file:
        loaded_params = yaml.safe_load(file)

    with open(config_path, 'r') as file:
        config_params = yaml.safe_load(file)

    mission_command_mode = loaded_params["mission_command_mode"]
    to_transform_odom = loaded_params["to_transform_odom"]
    to_transform_policy = loaded_params["to_transform_policy"]
    warp_jax = loaded_params["warp_jax"]

    delta_time = 0.02 #float(config_params["delta_time"])
    max_angular_rate = float(config_params["max_angular_rates"])

    if "use_gru" in config_params:
        use_gru = config_params["use_gru"]
    else:
        use_gru = False

    if "gru_include_prev_action" in config_params:
        gru_include_prev_action = config_params["gru_include_prev_action"]
    else:
        gru_include_prev_action = False
    print(gru_include_prev_action)

    #This code is primarily for warp policies. So warp_jax has to be 0.0
    if warp_jax != 0.0:
        raise ValueError("warp_jax should be 0.0")

    if "warp_frame" in config_params:
        warp_frame = config_params["warp_frame"]
        if warp_frame == 0.0: #if warp_frame = 0.0 this means that this is the y-up frame. Then this means that everything needs to be transformed
            if to_transform_odom != 1.0:
                raise ValueError("to_transform_odom should be 1.0")
            if to_transform_policy != 1.0:
                raise ValueError("to_transform_policy should be 1.0")
        if warp_frame == 1.0: #if warp_frame = 1.0, this means that this is the z-up frame. Then no need to transform anything
            if "policy_global" in config_params:
                policy_global = config_params["policy_global"]
                if policy_global == 1.0:
                    if to_transform_odom != 1.0:
                        raise ValueError("to_transform_odom should be 0.0.")
                    if to_transform_policy != 1.0:
                        raise ValueError("to_transform_policy should be 0.0")
                else:
                    if to_transform_odom != 0.0:
                        raise ValueError("to_transform_odom should be 0.0.")
                    if to_transform_policy != 0.0:
                        raise ValueError("to_transform_policy should be 0.0")
            else:
                if to_transform_odom != 0.0:
                    raise ValueError("to_transform_odom should be 0.0.")
                if to_transform_policy != 0.0:
                    raise ValueError("to_transform_policy should be 0.0")
    else:
        #This is assumed to be pre warp_frame period. so should transform
        if to_transform_odom != 1.0:
            raise ValueError("to_transform_odom should be 1.0")
        if to_transform_policy != 1.0:
            raise ValueError("to_transform_policy should be 1.0")

    
    if config_params.get("circle_task", "path") != "path":
        raise ValueError(f"Expected circle_task 'path', got {config_params.get('circle_task')}")

    ## The policy observes only pos - center (no radius/speed/direction), so fly the nominal circle it was evaluated on
    circle_center = config_params.get("circle_center", [0.0, 0.0, 1.5])
    circle_radius = float(config_params.get("circle_radius", 1.5))
    circle_speed = float(config_params.get("circle_speed", 2.0))
    ## Training episodes were sim_steps * delta_time long; flying longer than that is out of distribution for the GRU
    flight_duration = float(config_params.get("sim_steps", 300)) * float(config_params.get("delta_time", 0.02))
    random_start_phase = False   # True: random start point on the circle each recorded episode (as in training)

    use_rotmat_obs = config_params.get("use_rotation_matrix_obs", False)

    nn_policy = TEST_RENDER(full_policy_path, circle_center, use_gru=use_gru, include_actions=gru_include_prev_action, use_rotmat_obs=use_rotmat_obs)

    nn_policy_planner = NN_POLICY_PLANNER(mission_command_mode=int(mission_command_mode), policy=nn_policy,
                                          inference_timestep=delta_time, max_angular_rates = max_angular_rate,
                                          warp_jax=warp_jax, to_transform_odom=to_transform_odom, to_transform_policy=to_transform_policy, recovery_mode=recovery_mode,
                                          circle_center=circle_center, circle_radius=circle_radius, circle_speed=circle_speed,
                                          flight_duration=flight_duration, config_param=config_params,
                                          use_return_path=use_return_path, random_start_phase=random_start_phase)

    rospy.spin()

    print("done")

