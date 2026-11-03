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


# ---------------------------------------------------------------------------
# Vicon room <-> policy frame
# ---------------------------------------------------------------------------
# The policy was trained with the gate along +x. In the physical Vicon room
#   policy x = -vicon y,   policy y = +vicon x,   policy z = vicon z
# i.e. a +90 deg rotation about z:  p_policy = R_PV @ p_vicon.
# Everything the policy sees / the gate logic uses is in the policy frame; only the
# poses/velocities arriving from the drone and the waypoints sent to the traj server
# are in the Vicon frame. Body rates and body-frame actions are unaffected.
R_PV = np.array([[0.0, -1.0, 0.0],
                 [1.0,  0.0, 0.0],
                 [0.0,  0.0, 1.0]])

_ROT_PV = R.from_matrix(R_PV)


def pos_vicon_to_policy(p):
    return np.asarray(p, dtype=float) @ R_PV.T      # works for (3,) and (N,3)


def pos_policy_to_vicon(p):
    return np.asarray(p, dtype=float) @ R_PV


def quat_vicon_to_policy(q):
    """(x,y,z,w) body->vicon  ->  body->policy.  World rotation acts on the left."""
    return (_ROT_PV * R.from_quat(np.asarray(q, dtype=float))).as_quat()


def quat_policy_to_vicon(q):
    return (_ROT_PV.inv() * R.from_quat(np.asarray(q, dtype=float))).as_quat()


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

    def __init__(self, policy_path, pc, warp_frame, use_gru=False, include_actions=False, include_gate_ori=False, use_rotmat_obs=False, use_so3_diff_obs=False):
        self.pc = pc
        self.use_gru = use_gru
        self.include_actions = include_actions
        self.include_gate_ori = include_gate_ori
        self.use_rotmat_obs = use_rotmat_obs
        self.use_so3_diff_obs = use_so3_diff_obs
        self.warp_frame = warp_frame
        self.height_offset = 1.0
        self.h = None
        self.start_msg = False

        gru_action_extra = 4 if (use_gru and include_actions) else 0
        ## Initializing task parameters
        self.init_a = np.zeros((1,4))
        self.init_a[0,0] = 0.30
        target_vel = np.zeros((1, 3))
        self.previous_action = torch.tensor(self.init_a, dtype=torch.float32)
        print(gru_action_extra)

        ## Loading Policy
        att_dim = 9 if use_rotmat_obs else 4
        input_dims = 12 + att_dim + (4 if include_gate_ori else 0)
        print(f"Policy input_dims: {input_dims} (use_rotmat_obs={use_rotmat_obs}, include_gate_ori={include_gate_ori})")
        if self.pc == True:
            if use_gru == False:
                self.policy = TrackVelGate(input_dim=input_dims)
            else:
                print(f"LOADING POLICY WITH GRU and {gru_action_extra} extra actions")
                self.policy = TrackVelGRU(input_dim=input_dims + gru_action_extra) if use_gru else TrackVelGate(input_dim=input_dims)
        else:
            self.policy = TrackVelGate(input_dim = 10)

        print(self.policy)
        self.policy.load_state_dict(torch.load(policy_path, map_location='cpu'))
        self.policy.eval()

        

        


        if self.warp_frame == 0.0:
            target_pos = np.array([0, 1,0.0]).reshape(1,3)
        elif self.warp_frame == 1.0:
            target_pos = np.array([0, 0,1.0]).reshape(1,3)

        ## Converting numpy to tensor
        self.t_vel = torch.tensor(target_vel, dtype=torch.float32)
        self.t_pos = torch.tensor(target_pos, dtype=torch.float32)
        self.init_pos = torch.tensor(target_pos, dtype=torch.float32)
        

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

    def update_window_info(self, window_pose, window_velocity, window_orientation):
        self.window_position = torch.tensor(window_pose, dtype=torch.float32)
        self.window_velocity = torch.tensor(window_velocity, dtype=torch.float32)
        self.window_quaternion = torch.tensor(window_orientation, dtype=torch.float32)
    
    def update_init_pos_drone(self, init_pos):
        init_pos = np.zeros((1,3))
        init_pos[:,0] = -2
        init_pos[:,1] = 0
        init_pos[:,2] = 2.0
        self.init_pos_numpy = init_pos
        self.init_pos_t = torch.tensor(self.init_pos_numpy, dtype=torch.float32)
    

    def evaluate_(self, pos, att, qd):
        start_time = time.time()
        ## Concatenating observations
        if self.pc == True:
            # diff_pos = self.t_pos - pos
            # x = torch.cat((self.init_pos_t, pos, att, qd, self.window_velocity, self.window_quaternion), dim=1)
            diff_pos = self.window_position - pos
            pos_offset = pos
            # pos[:,2] = pos[:,2] - self.height_offset
            att_in = quat_to_rotmat_flat(att) if self.use_rotmat_obs else att
            base_obs = (diff_pos, pos, att_in, qd)
            # Gate orientation term: either the SO(3) difference q_drone^{-1} ⊗ q_gate
            # (frame-invariant alignment error), the absolute gate quaternion, or nothing.
            _gate_obs = (quat_rel_xyzw(att, self.window_quaternion),) \
                        if (self.include_gate_ori and self.use_so3_diff_obs) \
                        else ((self.window_quaternion,) if self.include_gate_ori else ())
            x = torch.cat(base_obs + _gate_obs, dim=1)
            if self.include_actions:
                x = torch.cat([x, self.previous_action], dim=1)

        else:
            vel = qd[:,3:]
            angvel = qd[:,:3]
            diff_vel = self.t_vel - vel
            x = torch.cat((att, angvel, diff_vel), dim=1)
        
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
        # print(a)
        end_time = time.time()
        # print(f"Time taken: {end_time - start_time:.4f} seconds")
        return a
    
    def vector_to_line(self,P, A, d):
        d_unit = d / torch.norm(d, dim=-1, keepdim=True)  # Normalize direction
        AP = P - A
        proj_len = torch.sum(AP * d_unit, dim=-1, keepdim=True)  # scalar projection
        proj = proj_len * d_unit  # vector projection
        Q = A + proj  # Closest point on the line
        return Q - P  # Vector from P to closest point
    
    def update_target_pos(self,P):
        target_pos = P
        self.t_pos = torch.tensor(target_pos, dtype=torch.float32)

    def quaternion_loss(self,y_true, y_pred):
        """
        Computes the angular difference between two quaternions in radians.
        Args:
            y_true: Tensor of shape (batch_size, 4), ground truth quaternions.
            y_pred: Tensor of shape (batch_size, 4), predicted quaternions.
        Returns:
            Scalar tensor: Mean angular difference across the batch.
        """
        # Normalize quaternions to ensure they are unit quaternions
        y_true = F.normalize(y_true, dim=-1)
        y_pred = F.normalize(y_pred, dim=-1)

        # y_pred = y_pred[:,3:]

        # Compute the dot product
        dot_product = torch.sum(y_true * y_pred, dim=-1)  # Shape: (batch_size,)

        # Clamp the dot product to avoid invalid values due to numerical errors
        dot_product_clamped = torch.clamp(dot_product, -1.0 + 1e-6, 1.0 - 1e-6)

        # Compute angular difference (in radians)
        angular_diff = 2 * torch.acos(torch.abs(dot_product_clamped))

        # Return the mean angular difference
        return angular_diff.mean(), angular_diff
    

class NN_POLICY_PLANNER(object):

    def __init__(self, mission_command_mode, policy, inference_timestep, max_angular_rates, warp_jax,
                 to_transform_odom, to_transform_policy, recovery_mode,
                 window_position, window_velocity, window_degrees,
                 config_param=None):

        self.recovery_mode = recovery_mode
        self.individual_recording = False
        #Creating subscribers and Publishers
        self.bullet_sim_mutex = threading.Lock()
        self.tfBuffer =  tf2_ros.Buffer(rospy.Duration(10))
        self.listener = tf2_ros.TransformListener(self.tfBuffer)
        self.warp_pose_msg = PoseStamped()
        #Create a policy field
        self.policy = policy
        rospy.sleep(1)

        ##Define initial window location
        self.window_position = np.asarray(window_position, dtype=float).reshape(1, 3)
        self.window_velocity = np.asarray(window_velocity, dtype=float).reshape(1, 3)
        self.window_degrees_nominal = np.asarray(window_degrees, dtype=float).reshape(1)
        self.window_orientation_range = float(config_param.get("window_orientation_range", 0.0)) if config_param else 0.0
        self.window_degrees = self.window_degrees_nominal.copy()
        self.window_quaternion = self.convert_window_degrees_to_quaternion_vector(self.window_degrees)
        if self.window_orientation_range > 0:
            print(f"Window orientation will be randomized ±{self.window_orientation_range} deg around {self.window_degrees_nominal[0]} deg per episode")
        #Update policy with the window information
        self.policy.update_window_info(self.window_position, self.window_velocity, self.window_quaternion)

        ## Saving list for plotting
        self.position_list = []
        self.velocity_list = []
        self.attitude_list = []


        ## End pose: where the drone flies to after passing the gate
        self.end_pos_numpy = np.array([[3.0, 0.0, 2.0]])

        ## Define initial starting location of the drone
        init_pos = np.zeros((1,3))
        init_pos[:,0] = -2
        init_pos[:,1] = 0
        init_pos[:,2] = 2.0
        self.init_pos_numpy = init_pos
        # self.init_quat = self.update_init_orientation_drone(self.init_pos_numpy, self.window_position)
        self.init_quat = np.array([[0.0, 0.0, 0.0, 1.0]])
        self.curr_init_pose = PoseStamped()
        self.curr_init_pose.pose.position.x = copy.deepcopy(init_pos[:,0])
        self.curr_init_pose.pose.position.y = copy.deepcopy(init_pos[:,1])
        self.curr_init_pose.pose.position.z = copy.deepcopy(init_pos[:,2])
        self.curr_init_pose.pose.orientation.x = copy.deepcopy(self.init_quat[:,0])
        self.curr_init_pose.pose.orientation.y = copy.deepcopy(self.init_quat[:,1])
        self.curr_init_pose.pose.orientation.z = copy.deepcopy(self.init_quat[:,2])
        self.curr_init_pose.pose.orientation.w = copy.deepcopy(self.init_quat[:,3])
        #Update policy with initial starting location of the drone
        self.policy.update_init_pos_drone(self.init_pos_numpy)

        self.max_angular_rates = max_angular_rates
        self.last_pos_time = None
        self.last_odom_time = None

        self.warp_jax = warp_jax
        self.to_transform_odom = to_transform_odom
        self.to_transform_policy = to_transform_policy
        

        # Optionally use /drone0/mavros/vision_pose/pose (e.g. mocap) for gate metrics, if it's actually publishing
        try:
            rospy.wait_for_message("/drone0/mavros/vision_pose/pose", PoseStamped, timeout=2.0)
            self.has_vision_pose = True
            print("Detected active /drone0/mavros/vision_pose/pose - using it for gate metrics")
        except rospy.ROSException:
            self.has_vision_pose = False
            print("/drone0/mavros/vision_pose/pose has no incoming messages - using local_position/pose for gate metrics")

        # Source of the position + attitude fed to the policy (warp_q):
        #   "vicon": /drone0/mavros/vision_pose/pose (raw mocap), rotated into the policy frame
        #   "odom":  previous behaviour (warp pose from the traj server, or mavros local pose)
        # Velocity and body rates (warp_qd) are unchanged either way.
        self.pose_source = str(rospy.get_param("~pose_source", "vicon")).lower()
        if self.pose_source not in ("vicon", "odom"):
            raise ValueError(f"~pose_source must be 'vicon' or 'odom', got {self.pose_source!r}")
        if self.pose_source == "vicon" and not self.has_vision_pose:
            raise RuntimeError("~pose_source is 'vicon' but /drone0/mavros/vision_pose/pose is not publishing")
        print(f"Policy position/attitude source: {self.pose_source}")

        self.vision_pos = np.zeros(3)
        self.vision_quat = np.array([0.0, 0.0, 0.0, 1.0])
        self.vision_position_list = []
        self.vision_attitude_list = []
        if self.has_vision_pose:
            self.vision_pose_sub_ = rospy.Subscriber("/drone0/mavros/vision_pose/pose", PoseStamped, self.visionPoseCb, queue_size=10)

        # Optionally use the Vicon (vrpn) twist for gate-metric / recorded velocities, if it's actually publishing
        vicon_twist_topic = "/vrpn_client_node/warping2/twist"
        try:
            rospy.wait_for_message(vicon_twist_topic, TwistStamped, timeout=2.0)
            self.has_vicon_twist = True
            print(f"Detected active {vicon_twist_topic} - using it for gate-metric velocities")
        except rospy.ROSException:
            self.has_vicon_twist = False
            print(f"{vicon_twist_topic} has no incoming messages - using odom velocity for gate metrics")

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
        self.target_position_sub_ = rospy.Subscriber("/drone0/warp/local_position/target_position", PoseStamped, self.targetPosCb, queue_size = 5)
        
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

    def update_init_orientation_drone(self, init_pos, window_center_array):
        quat_init = self.quaternion_facing_goal(init_pos, window_center_array)
        return quat_init

    def convert_window_degrees_to_quaternion_vector(self,degrees):
        degrees = np.asarray(degrees).reshape(-1)
        angles = degrees * np.pi / 180.0

        N = angles.shape[0]
        window_R = np.zeros((N, 3, 3))

        window_R[:, 0, 0] = 1
        window_R[:, 1, 1] = np.cos(angles)
        window_R[:, 1, 2] = -np.sin(angles)
        window_R[:, 2, 1] = np.sin(angles)
        window_R[:, 2, 2] = np.cos(angles)

        rot = R.from_matrix(window_R)
        window_q = rot.as_quat()   # (N, 4)

        return window_q

    def quaternion_facing_goal(self, pos, goal):
        dx = goal[:,0] - pos[:,0]
        dy = goal[:,1] - pos[:,1]

        yaw = np.arctan2(dy, dx)

        qw = np.cos(yaw / 2.0)
        qx = np.zeros((qw.shape[0]))
        qy = np.zeros((qw.shape[0]))
        qz = np.sin(yaw / 2.0)

        quat_init = np.zeros((dx.shape[0],4))
        quat_init[:,0] = qx
        quat_init[:,1] = qy
        quat_init[:,2] = qz
        quat_init[:,3] = qw

        return quat_init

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
        self.drone_pos = pos_vicon_to_policy([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        self.drone_quat = quat_vicon_to_policy([msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w])
        if self.to_transform_odom == 0.0 and self.pose_source == "odom":
            self.warp_q = np.concatenate([self.drone_pos, self.drone_quat])
        # Checking timing 
        if self.last_pos_time is not None:
           time_diff = (msg.header.stamp- self.last_pos_time).to_sec() 
           if time_diff > 0.03:
               print(f"TIME DIFFERENCE EXCEEDED!!! {time_diff} at {msg.header.stamp}")
        self.last_pos_time = msg.header.stamp

        # self._pose_odom_pub_callback()

    def visionPoseCb(self, msg):
        self.vision_pos = pos_vicon_to_policy([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        self.vision_quat = quat_vicon_to_policy([msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w])
        if self.pose_source == "vicon":
            self.warp_q = np.concatenate([self.vision_pos, self.vision_quat])

    def viconTwistCb(self, msg):
        # vrpn twist is a world (Vicon-frame) linear velocity -> rotate into the policy frame
        self.vicon_vel = pos_vicon_to_policy([msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z])

    def odomCb(self, msg):
        self.drone_qd = np.array([msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z])
        # mavros odom twist is in the body frame (verified on warp_data 1485/1516), so a world
        # rotation of the room leaves it unchanged - no Vicon->policy transform here.
        lin_vel = np.array([msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z])
        if self.to_transform_odom == 0.0:
            self.warp_qd = np.concatenate([self.drone_qd, lin_vel])
        if self.last_odom_time is not None:
           time_diff = (msg.header.stamp- self.last_odom_time).to_sec() 
           if time_diff > 0.03:
               print(f"TIME DIFFERENCE ODOM EXCEEDED!!! {time_diff} at {msg.header.stamp}")
        self.last_odom_time = msg.header.stamp
        self.nwu_odom = np.concatenate([self.drone_qd, lin_vel])

    def warpOdomCB(self,msg):
        if self.to_transform_odom == 1.0:
            # Warp-frame twist is a world-frame spatial velocity: rotate both angular and linear parts
            self.warp_qd = np.concatenate([
                pos_vicon_to_policy([msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z]),
                pos_vicon_to_policy([msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z])])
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
        if self.to_transform_odom == 1.0 and self.pose_source == "odom":
            self.warp_q = np.concatenate([
                pos_vicon_to_policy([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]),
                quat_vicon_to_policy([msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w])])
            
            # if self.last_pos_time is not None:
            #    time_diff = (msg.header.stamp- self.last_pos_time).to_sec() 
            #    if time_diff > 0.03:
            #        print(f"TIME DIFFERENCE EXCEEDED!!! {time_diff} at {msg.header.stamp}")
            # self.last_pos_time = msg.header.stamp

    def targetPosCb(self,msg):
        self.warp_target_pos = np.array([msg.pose.position.x, msg.pose.position.y,msg.pose.position.z])
        self.policy.update_target_pos(self.warp_target_pos)

    def eventCB(self, event):
        if self.drone_state == DRONESTATE["IDLE"].value:
            self.publish_mission(ServerEvent["TAKEOFF_E"].value)
        elif self.drone_state == DRONESTATE["HOVER"].value:
            self.publish_mission(ServerEvent["MISSION_E"].value)
        elif self.drone_state == DRONESTATE["MISSION"].value:
            self.executeMission()

    def publishPVA(self):
        pva_traj_msg = ExecTrajectory()
        init_pos_v = pos_policy_to_vicon(self.init_pos_numpy)    # traj server works in the Vicon frame
        init_quat_v = quat_policy_to_vicon(self.init_quat)
        pva_traj_msg.transform.translation.x = init_pos_v[:,0]
        pva_traj_msg.transform.translation.y = init_pos_v[:,1]
        pva_traj_msg.transform.translation.z = init_pos_v[:,2]
        pva_traj_msg.transform.rotation.x = init_quat_v[:,0]
        pva_traj_msg.transform.rotation.y = init_quat_v[:,1]
        pva_traj_msg.transform.rotation.z = init_quat_v[:,2]
        pva_traj_msg.transform.rotation.w = init_quat_v[:,3]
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
        # Policy rates are in the policy frame -> rotate into the Vicon frame (R_PV.T @ w) for the
        # message only. nn_action (and so the recorded action) stays in the policy frame.
        rates_vicon = pos_policy_to_vicon([float(nn_action[0,1]), float(nn_action[0,2]), float(nn_action[0,3])])
        pva_traj_msg.angular_rates.angular.x = rates_vicon[0] * self.max_angular_rates     #rate x
        pva_traj_msg.angular_rates.angular.y = rates_vicon[1] * self.max_angular_rates     #rate y
        pva_traj_msg.angular_rates.angular.z = rates_vicon[2] * self.max_angular_rates

        self.pva_traj_pub_.publish(pva_traj_msg)

        if self.individual_recording:
            warp_q = self.warp_q[3:]
            warp_pos = torch.Tensor(self.warp_q[:3]).unsqueeze(0)
            warp_q_t = torch.Tensor(warp_q).unsqueeze(0)
            now_time = rospy.Time.now().to_sec()
            with self.lock:
                if warp_pos[0, 0] < self.window_position[0, 0] - 0.05:
                # if warp_pos[0, 2] < 5.0:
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
                        print("me here")
                        self.publishMissionCmdMode(2)
                        self.mission_command_mode = 2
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
                    ## Check if it has passed through the gate
                
                if (self.drone_pos[0] - self.window_position[:,0]) > 0.1:
                # if self.drone_pos[2] > 5.0:
                    #Means drone has passed gate. Switch back to position control.
                    print("in here for switching back")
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
                            init_pos_v = pos_policy_to_vicon(self.init_pos_numpy)
                            init_quat_v = quat_policy_to_vicon(self.init_quat)
                            pva_traj_msg_update.transform.translation.x = init_pos_v[:,0]
                            pva_traj_msg_update.transform.translation.y = init_pos_v[:,1]
                            pva_traj_msg_update.transform.translation.z = init_pos_v[:,2]
                            pva_traj_msg_update.transform.rotation.x = init_quat_v[:,0]
                            pva_traj_msg_update.transform.rotation.y = init_quat_v[:,1]
                            pva_traj_msg_update.transform.rotation.z = init_quat_v[:,2]
                            pva_traj_msg_update.transform.rotation.w = init_quat_v[:,3]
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
                            # (T,6) [ang, lin] with world-frame Vicon linear velocity; angular unused by the metrics
                            vicon_lin = np.array(self.vicon_velocity_list)
                            self.velocity_array = np.concatenate([np.zeros_like(vicon_lin), vicon_lin], axis=1)
                        else:
                            self.velocity_array = np.array(self.velocity_list)
                        gate_center = self.window_position[0]       # (3,) [x, y, z]
                        window_quat = self.window_quaternion[0]     # (4,) [x, y, z, w]
                        target_vel  = self.window_velocity[0]       # (3,) desired velocity at crossing
                        t_star, pos_at_gate, pos_err, vel_at_gate, vel_err, euler_at_gate, x_dot, z_dot = \
                            compute_gate_metrics(self.position_array, self.velocity_array,
                                                 self.attitude_array, window_quat,
                                                 gate_center=gate_center, target_vel=target_vel)
                        plot_spatial_plots(self.position_array[:,None,:])
                        gate_world = gate_geometry(self.window_degrees[0], gate_center=gate_center)
                        plot_gate_travesal(self.position_array[:,None,:], self.attitude_array[:,None,:],
                                           gate_world, t_star, pos_at_gate, pos_err,
                                           vel_at_gate, vel_err, euler_at_gate, x_dot, z_dot)
                        plot_metrics_timeseries(self.position_array, self.velocity_array, self.attitude_array,
                                                window_quat, t_star, pos_at_gate, pos_err,
                                                vel_at_gate, vel_err, euler_at_gate, x_dot, z_dot)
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
        wx, wy, wz = float(self.window_position[0, 0]), float(self.window_position[0, 1]), float(self.window_position[0, 2])
        x = random.uniform(wx - 4.0, wx - 3.5)
        y = random.uniform(wy - 0.5, wy + 0.5)
        z = random.uniform(wz - 0.5, wz + 0.5)

        # x = -2.0
        # y = 0.0
        # z = 1.5
        new_pos = np.array([[x, y, z]])
        self.init_pos_numpy = new_pos
        # self.init_quat = self.update_init_orientation_drone(new_pos, self.window_position)
        self.init_quat = np.array([[0.0, 0.0, 0.0, 1.0]])
        self.policy.update_init_pos_drone(new_pos)
        self.curr_init_pose.pose.position.x = float(new_pos[0, 0])
        self.curr_init_pose.pose.position.y = float(new_pos[0, 1])
        self.curr_init_pose.pose.position.z = float(new_pos[0, 2])
        self.curr_init_pose.pose.orientation.x = float(self.init_quat[0, 0])
        self.curr_init_pose.pose.orientation.y = float(self.init_quat[0, 1])
        self.curr_init_pose.pose.orientation.z = float(self.init_quat[0, 2])
        self.curr_init_pose.pose.orientation.w = float(self.init_quat[0, 3])

        # Randomize window orientation per episode if trained with a range
        if self.window_orientation_range > 0:
            angle_deg = np.round((self.window_degrees_nominal[0] + random.uniform(-self.window_orientation_range, self.window_orientation_range)) / 10) * 10
            print(f"windows_nominal: {self.window_degrees_nominal}")
            print(angle_deg)
            self.window_degrees = np.array([angle_deg])
            self.window_degrees = np.array([60])
            self.window_quaternion = self.convert_window_degrees_to_quaternion_vector(self.window_degrees)
            self.policy.update_window_info(self.window_position, self.window_velocity, self.window_quaternion)
            print(f"New init position: x={x:.2f}, y={y:.2f}, z={z:.2f}  |  window_orientation={angle_deg:.1f} deg")
        else:
            print(f"New init position: x={x:.2f}, y={y:.2f}, z={z:.2f}")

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
    policy_file = "20261019-122953" #"20261008-120022" #"20260921-181025"#"20260909-175059" #"20260715-150205" #Potential 20260728-135438 #20260723-180713#'20260705-155924' #"20260702-145013" To test fly real drone #"20260629-091116" This is another good 60 degrees demo #"20260626-204830" #"20260618-005845" very bad#"20260618-005738"also pretty good #"20260618-005702" a bit vibratory #"20260618-005626" bad #"20260617-201947" bad #"20260617-201914 best tracking reasonable in flight" #"20260617-201703 worse tracking" #"20260617-172533"# This likely to work #"20260616-174028" to test in real flight #"20260616-150838" #"20260608-230203" bad 60 degrees. To compare with 20260608-170520 #"20260608-233141" good 30 degrees for gazebo trained with thrust DR also #"20260608-170520 good demo for 60 degrees gazebo. max body rates of 4.0 "#"20260604-222931" #"20260604-201453 good 30 degrees demo" #"20260604-095607" #"20260603-121142" #"20260603-121213" another 60 degrees gazebo demo. To test in real #"20260529-113935 60 degrees gazebo demo" #"20260521-090040" #"20260518-213037 30 degrees demo" #"20260519-121802" #"20260513-185143" #"20260513-185035" #"20260402-204842 This is high fidelity forward model." #"20260306-154450 - with gru. more reasonable" #"20260304-161010" #"20260304-160736 - this reasonable"#"20260225-165700" #0.02 good enough for real drone 20250527-122703   0.05-to test 20250624-181715
    print(f"POLICY PATH IS {policy_file}") 
    recovery_mode = 2 #1 for position, 2 for velocity, 3 for attitude

    rospack = rospkg.RosPack()
    path = rospack.get_path('nn_policy')
    full_path = os.path.join(path, "logs/gate_traversal")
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

    position_control = True #config_params["position_control"]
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

    
    window_position = config_params["window_location"]                              # [x, y, z]
    window_speed = config_params.get("target_traversal_speed", 2.0)
    window_velocity = np.array([window_speed, 0.0, 0.0])   # desired velocity at crossing, in the frame of the window
    window_degrees  = config_params["window_orientation"]                           # rotation about X in degrees

    #vel 20250424-161234 #position 20250424-131220, 20250424-161345

    include_gate_ori = config_params.get("include_gate_orientation_in_obs", False)
    use_rotmat_obs = config_params.get("use_rotation_matrix_obs", False)
    use_so3_diff_obs = config_params.get("use_so3_diff_obs", False)
    window_degrees = 40.0 #for now hardcoding this. can be changed later to config param

    nn_policy = TEST_RENDER(full_policy_path, position_control, warp_frame, use_gru=use_gru, include_actions=gru_include_prev_action, include_gate_ori=include_gate_ori, use_rotmat_obs=use_rotmat_obs, use_so3_diff_obs=use_so3_diff_obs)

    nn_policy_planner = NN_POLICY_PLANNER(mission_command_mode=int(mission_command_mode), policy=nn_policy,
                                          inference_timestep=delta_time, max_angular_rates = max_angular_rate,
                                          warp_jax=warp_jax, to_transform_odom=to_transform_odom, to_transform_policy=to_transform_policy, recovery_mode=recovery_mode,
                                          window_position=window_position, window_velocity=window_velocity, window_degrees=window_degrees,
                                          config_param=config_params)

    rospy.spin()

    print("done")

