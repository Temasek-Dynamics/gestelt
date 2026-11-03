#!/usr/bin/env python3
import sys
print("Running with Python:", sys.executable)
import time
import numpy as np
import rospy
import yaml
import os
import rospkg
import yaml
from std_msgs.msg import Int8
from gestelt_msgs.msg import CommanderState, ExecTrajectory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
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
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from plotting_scripts import *
from modules.policy_simple_nwu_global_gate_traversal_vision import *
import torch
import torch.nn.functional as F
from types import SimpleNamespace
import datetime
import pickle
from dataclasses import asdict, is_dataclass

from signal import signal, SIGINT
import random


def plot_policy_action_steps(
    actions,
    max_angular_rates,
    output_dir,
    gate_step=None,
    combined=False,
):
    """Save policy-command plots, optionally combined in one four-panel image.

    Thrust is the raw throttle command. Roll, pitch and yaw are the body-rate
    commands actually published to the controller, in rad/s.
    """
    actions = np.asarray(actions, dtype=float)
    if actions.ndim != 2 or actions.shape[1] != 4:
        raise ValueError(f"Expected policy actions with shape [N, 4], got {actions.shape}")

    steps = np.arange(actions.shape[0])
    rate_scale = float(max_angular_rates)
    series = (
        ("thrust", actions[:, 0], "Throttle command"),
        ("roll", actions[:, 1] * rate_scale, "Roll-rate command (rad/s)"),
        ("pitch", actions[:, 2] * rate_scale, "Pitch-rate command (rad/s)"),
        ("yaw", actions[:, 3] * rate_scale, "Yaw-rate command (rad/s)"),
    )

    if combined:
        colors = ("tab:blue", "tab:orange", "tab:green", "tab:red")
        fig, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
        for axis_idx, ((name, values, ylabel), color) in enumerate(
            zip(series, colors)
        ):
            ax = axes[axis_idx]
            ax.plot(steps, values, linewidth=1.5, color=color)
            if gate_step is not None and 0 <= int(gate_step) < len(steps):
                ax.axvline(
                    int(gate_step),
                    color="black",
                    linestyle="--",
                    linewidth=1.2,
                    label="Nearest gate-plane step" if axis_idx == 0 else None,
                )
            ax.set_ylabel(ylabel)
            ax.set_title(name.capitalize())
            ax.grid(True, alpha=0.3)
        if gate_step is not None and 0 <= int(gate_step) < len(steps):
            axes[0].legend(loc="best")
        axes[-1].set_xlabel("Step")
        fig.suptitle("Policy Thrust and Body-rate Commands")
        fig.tight_layout()
        filename = "thrust_body_rates_step.png"
        fig.savefig(
            os.path.join(output_dir, filename),
            dpi=200,
            bbox_inches="tight",
        )
        plt.close(fig)
        return [filename]

    output_files = []
    for name, values, ylabel in series:
        fig, ax = plt.subplots(figsize=(10, 4))
        ax.plot(steps, values, linewidth=1.5, color="tab:blue")
        if gate_step is not None and 0 <= int(gate_step) < len(steps):
            ax.axvline(
                int(gate_step),
                color="tab:red",
                linestyle="--",
                linewidth=1.2,
                label="Nearest gate-plane step",
            )
            ax.legend(loc="best")
        ax.set_xlabel("Step")
        ax.set_ylabel(ylabel)
        ax.set_title(f"{name.capitalize()} vs Step")
        ax.grid(True, alpha=0.3)
        fig.tight_layout()
        filename = f"{name}_step.png"
        fig.savefig(os.path.join(output_dir, filename), dpi=200, bbox_inches="tight")
        plt.close(fig)
        output_files.append(filename)
    return output_files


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

    def __init__(self, args, policy_path, pc, warp_frame, use_gru=False, include_actions=False, include_gate_ori=False, use_rotmat_obs=False, use_so3_diff_obs=False):
        self.args = args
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
        self.mar = float(getattr(self.args, "max_angular_rates", 4.5))
        self.device = "cuda:0" if torch.cuda.is_available() else "cpu"

        # Supported observation layouts:
        #   state_depth:    position(3), attitude(4), omega(3), velocity(3)
        #   depth_velocity: omega(3), velocity(3), without position/attitude
        #   depth_only:     no proprioceptive state (legacy ablation)
        # Keep the historical 13-D state path as the default for old configs.
        self.observation_mode = str(
            getattr(self.args, "observation_mode", "state_depth")
        ).lower()
        supported_observation_modes = {"state_depth", "depth_velocity", "depth_only"}
        if self.observation_mode not in supported_observation_modes:
            raise ValueError(
                f"Unsupported observation_mode={self.observation_mode!r}; expected one of "
                f"{sorted(supported_observation_modes)}"
            )
        self.depth_only = self.observation_mode == "depth_only"
        self.depth_velocity = self.observation_mode == "depth_velocity"
        self.pose_free_observation = self.depth_only or self.depth_velocity
        expected_observation_mode = os.environ.get(
            "GESTELT_NN_POLICY_EXPECTED_OBSERVATION_MODE"
        )
        if (
            expected_observation_mode
            and self.observation_mode != expected_observation_mode.lower()
        ):
            raise ValueError(
                "The selected test entry point expects observation_mode="
                f"{expected_observation_mode!r}, but the checkpoint config uses "
                f"{self.observation_mode!r}"
            )

        gru_action_extra = 4 if (use_gru and include_actions) else 0
        ## Initializing task parameters
        self.init_a = np.zeros((1,4))
        self.init_a[0,0] = 0.30
        target_vel = np.zeros((1, 3))
        self.previous_action = torch.tensor(self.init_a, dtype=torch.float32)
        # print(gru_action_extra)

        ## Loading Policy
        # Image size the CNN expects; the incoming depth is resized to this.
        self.img_h = int(self.args.height)
        self.img_w = int(self.args.width)
        # Full-state checkpoints use base 13 (pos, att, qd) plus an optional
        # privileged gate-orientation slot. Pose-free modes below instead select
        # the exact 0-D or 6-D state width recorded by observation_mode.
        # StateVisionGRUSpatialAttentionPolicy (CBAM) has no auxiliary orientation
        # head -- the training script explicitly rejects aux_orientation_weight > 0
        # for this policy class -- so no aux_orientation_dim kwarg here.
        self.priv_ori_dim = 4 if bool(getattr(self.args, "privileged_gate_orientation", False)) else 0
        if self.pose_free_observation and self.priv_ori_dim:
            raise ValueError(
                f"A {self.observation_mode} checkpoint cannot use "
                "privileged_gate_orientation"
            )
        if self.depth_only:
            self.state_dim = 0
        elif self.depth_velocity:
            self.state_dim = 6
        else:
            self.state_dim = 13 + self.priv_ori_dim
        self.policy = StateVisionGRUSpatialAttentionPolicy(
            state_dim=self.state_dim,
            output_dim=4,
            img_size=(self.img_h, self.img_w),
            img_channels=1,
            img_latent_dims=int(getattr(self.args, "image_latent_dims", 64)),
            use_state_norm=False,
            recurrent_detach=bool(getattr(self.args, "gru_recurrent_detach", True)),
        ).to(self.device)

        print(self.policy)
        # checkpoint_latest.pth is a training checkpoint dict; weights are under
        # 'policy_state_dict'. Support a bare state_dict too, just in case.
        ckpt = torch.load(policy_path, map_location='cpu')
        state_dict = ckpt["policy_state_dict"] if isinstance(ckpt, dict) and "policy_state_dict" in ckpt else ckpt
        self.policy.load_state_dict(state_dict)
        self.policy.eval()
        rospy.loginfo(
            "[vision] observation_mode=%s | policy state_dim=%d",
            self.observation_mode,
            self.state_dim,
        )
        self.policy_path = os.path.abspath(policy_path)
        # Next numbered run in nn_policy/warp_data, like the other gate-traversal
        # scripts, so combine_warp_data.py / plot_warp_data.py pick it up.
        warp_data_dir = os.path.join(rospkg.RosPack().get_path('nn_policy'), "warp_data")
        os.makedirs(warp_data_dir, exist_ok=True)
        runs = [int(d) for d in os.listdir(warp_data_dir)
                if d.isdigit() and os.path.isdir(os.path.join(warp_data_dir, d))]
        self.test_output_dir = os.path.join(warp_data_dir, str(max(runs, default=-1) + 1))
        os.makedirs(self.test_output_dir)   # never reuse an existing run folder
        rospy.loginfo("[test] Results will be saved to %s (checkpoint %s)",
                      self.test_output_dir, self.policy_path)

        if self.warp_frame == 0.0:
            target_pos = np.array([0, 1,0.0]).reshape(1,3)
        elif self.warp_frame == 1.0:
            target_pos = np.array([0, 0,1.0]).reshape(1,3)

        ## Converting numpy to tensor
        self.t_vel = torch.tensor(target_vel, dtype=torch.float32)
        self.t_pos = torch.tensor(target_pos, dtype=torch.float32)
        self.init_pos = torch.tensor(target_pos, dtype=torch.float32)

        # ---- Debug: dump the exact HxW depth that is fed to the policy ----
        # Saved AFTER resize + normalize + invert, i.e. byte-for-byte what the CNN sees.
        self.save_depth = bool(getattr(self.args, "save_policy_depth", True))
        self.depth_save_every = int(getattr(self.args, "save_policy_depth_every", 10))
        self._depth_save_count = 0
        # Before takeover the planner permits only one readiness evaluation, and
        # discards its GRU state by resetting at takeover. Do not write that
        # readiness frame to disk. Recording starts after the first reset-based
        # ATT command is published.
        self.depth_recording_active = False
        self.depth_save_dir = None
        if self.save_depth:
            self.depth_save_dir = os.path.join(self.test_output_dir, "depth")
            os.makedirs(self.depth_save_dir, exist_ok=True)
            print(f"[depth-debug] waiting for policy takeover; then saving every "
                  f"{self.depth_save_every}th {self.img_h}x{self.img_w} policy "
                  f"depth -> {self.depth_save_dir}")

        # ---- Live topic: the exact HxW depth fed to the policy (post crop/resize/
        # normalize/invert), published every evaluation for viewing in rqt/RViz.
        self.publish_policy_depth = bool(getattr(self.args, "publish_policy_depth", True))
        if self.publish_policy_depth:
            self._depth_cv_bridge = CvBridge()
            self.policy_depth_pub = rospy.Publisher("~policy_depth_view", Image, queue_size=1)

        # ---- Debug: override the proprioceptive state with a fixed vector ----
        # Full state layout is [pos(3), att_xyzw(4), omega(3), velocity(3),
        # privileged(0 or 4)]. depth_velocity uses six zeros in the same
        # [omega, velocity] order as training. Real depth still flows through.
        # Built to self.state_dim, so it stays valid whether
        # or not this checkpoint has the privileged gate-orientation slot.
        # A runtime debug toggle, not a training-config value -- read directly from the
        # ROS private param (rosrun ... _debug_override_state:=true), not self.args
        # (which is populated only from the checkpoint's training_config.yaml).
        self.debug_override_state = bool(rospy.get_param("~debug_override_state", False))
        if self.depth_only:
            _debug_vec = []
        elif self.depth_velocity:
            _debug_vec = [0.] * 6
        else:
            _debug_vec = [
                -0.33333334, -0., 0.4,
                0., 0., 0., 1., 0., 0.,
                0., 0., 0., 0.,
            ] + [0.] * self.priv_ori_dim
        assert len(_debug_vec) == self.state_dim, \
            f"debug vector len {len(_debug_vec)} != state_dim {self.state_dim}"
        self.debug_state_vector = torch.tensor(
            [_debug_vec], dtype=torch.float32, device=self.device)
        if self.debug_override_state:
            if self.depth_only:
                rospy.logwarn(
                    "[DEBUG] debug_override_state has no effect in depth_only mode"
                )
            else:
                print(f"[DEBUG] state override ACTIVE -- feeding fixed state every step:\n"
                      f"        {self.debug_state_vector.cpu().numpy()}")


    def reset_h(self, reset_msg):
        if reset_msg == True:
            self.h = None
            self.init_a = np.zeros((1,4))
            self.init_a[0,0] = 0.30
            target_vel = np.zeros((1, 3))
            self.previous_action = torch.tensor(
                self.init_a, dtype=torch.float32, device=self.device)
            self.policy.reset_hidden(
                batch_size=1, device=self.device, dtype=self.previous_action.dtype)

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
    
    def depth_to_policy_input(self,depth, max_range, invert=True):
        if isinstance(depth, np.ndarray):
            depth = torch.from_numpy(depth).to(self.device)
        if depth.dim() == 4:
            if depth.shape[1] == 1:
                depth = depth[:, 0]
            elif depth.shape[0] == 1:
                depth = depth[0]
            else:
                raise RuntimeError(f"Unsupported depth shape: {tuple(depth.shape)}")
        if depth.dim() != 3:
            raise RuntimeError(f"Expected [B,H,W] depth, got {tuple(depth.shape)}")
        depth = torch.nan_to_num(depth.float(), nan=max_range, posinf=max_range, neginf=0.0)
        depth = torch.clamp(depth, 0.0, float(max_range)) / float(max_range)
        return 1.0 - depth if invert else depth
    
    def normalized_state(self,q, qd, cfg, mar):
        """Match the training script's 13-dim state without gate position."""
        pos = q[:, :3]
        att = self.normalize_quat_xyzw(q[:, 3:])
        room = float(getattr(cfg, "room_size", 5.0))
        pos_scale = torch.tensor(
            getattr(cfg, "state_pos_scale", [room, room, room]),
            device=q.device,
            dtype=q.dtype,
        ).reshape(1, 3)
        vel_scale = float(getattr(cfg, "state_vel_scale", 4.5))
        omega_scale = float(getattr(cfg, "state_angvel_scale", mar))
        if vel_scale <= 0.0 or omega_scale <= 0.0 or torch.any(pos_scale <= 0.0):
            raise ValueError("State normalization scales must be positive")
        qd_n = torch.cat([qd[:, :3] / omega_scale, qd[:, 3:] / vel_scale], dim=1)
        # print(f"pos_scale: {pos_scale}, vel_scale: {vel_scale}, omega_scale: {omega_scale}")
        state = torch.cat([pos / pos_scale, att, qd_n], dim=1)
        clip = float(getattr(cfg, "state_input_clip", 3.0))
        return torch.clamp(state, -clip, clip) if clip > 0.0 else state

    def normalized_velocity_state(self, qd, cfg, mar):
        """Match training's normalized [omega(3), linear velocity(3)] input."""
        vel_scale = float(getattr(cfg, "state_vel_scale", 4.5))
        omega_scale = float(getattr(cfg, "state_angvel_scale", mar))
        if vel_scale <= 0.0 or omega_scale <= 0.0:
            raise ValueError("Velocity normalization scales must be positive")

        state = qd.clone()
        state[:, :3] = state[:, :3] / omega_scale
        state[:, 3:] = state[:, 3:] / vel_scale
        clip = float(getattr(cfg, "state_input_clip", 3.0))
        return torch.clamp(state, -clip, clip) if clip > 0.0 else state
    
    def normalize_quat_xyzw(self,q, eps=1e-8):
        # Training uses the equivalent unit quaternion with nonnegative w.
        q_unit = q / q.norm(dim=1, keepdim=True).clamp_min(eps)
        sign = torch.where(q_unit[:, 3:4] < 0.0, -1.0, 1.0)
        return q_unit * sign

    def _publish_policy_depth(self, depth):
        """Publish the exact (1, H, W) depth tensor handed to the policy as a
        mono8 Image (0-255, near=bright since this is post-invert) for live
        viewing in rqt_image_view / RViz. Cheap: no disk I/O, one image per eval."""
        img = (torch.clamp(depth.detach().squeeze(0), 0.0, 1.0) * 255).to(torch.uint8).cpu().numpy()
        msg = self._depth_cv_bridge.cv2_to_imgmsg(img, encoding="mono8")
        msg.header.stamp = rospy.Time.now()
        self.policy_depth_pub.publish(msg)

    def _save_depth_frame(self, depth, raw=None):
        """Save the exact (1, H, W) depth tensor handed to the policy (post
        normalize/invert/resize), and optionally the raw full-resolution depth
        (metres, before any processing). .npy keeps true values; .png is viewable.
        Note: processed png has near=bright (inverted); raw png has near=dark."""
        idx = self._depth_save_count
        try:
            from PIL import Image as PILImage
        except Exception as e:
            PILImage = None
            rospy.logwarn_throttle(10.0, f"[depth-debug] png save skipped: {e}")

        # processed policy input (H, W) float ~[0, 1]
        img = depth.detach().squeeze(0).cpu().numpy()
        np.save(os.path.join(self.depth_save_dir, f"depth_{idx:06d}.npy"), img)
        if PILImage is not None:
            PILImage.fromarray((np.clip(img, 0.0, 1.0) * 255).astype(np.uint8)).save(
                os.path.join(self.depth_save_dir, f"depth_{idx:06d}.png"))

        # raw full-resolution depth in metres, before invert/resize
        if raw is not None:
            raw_np = raw if isinstance(raw, np.ndarray) else raw.detach().cpu().numpy()
            raw_np = np.asarray(raw_np).squeeze()          # (H, W) metres
            np.save(os.path.join(self.depth_save_dir, f"depth_{idx:06d}_raw.npy"), raw_np)
            if PILImage is not None:
                mr = float(getattr(self.args, "max_range", 20.0))
                render = np.clip(raw_np / mr, 0.0, 1.0) * 255   # far=bright, near=dark (like the topic)
                PILImage.fromarray(render.astype(np.uint8)).save(
                    os.path.join(self.depth_save_dir, f"depth_{idx:06d}_raw.png"))

    def start_depth_recording(self):
        """Start a fresh depth sequence when network control actually takes over."""
        if not self.save_depth or self.depth_recording_active:
            return
        self._depth_save_count = 0
        self.depth_recording_active = True
        rospy.loginfo("[depth-debug] Policy takeover: depth recording started at %s",
                      self.depth_save_dir)

    def stop_depth_recording(self):
        """Stop writing depth frames when network control is relinquished."""
        if not self.depth_recording_active:
            return
        self.depth_recording_active = False
        rospy.loginfo("[depth-debug] Policy control ended: depth recording stopped")

    def set_depth_save_dir(self, path):
        """Redirect depth frames, e.g. to a per-episode folder."""
        if not self.save_depth:
            return
        self.depth_save_dir = path
        os.makedirs(self.depth_save_dir, exist_ok=True)

    def evaluate_(self, pos, att, qd, depth_img):
        start_time = time.time()
        ## Concatenating observations
        # print("Depth image shape:", depth_img)
        depth = self.depth_to_policy_input(
            depth_img,
            max_range=float(self.args.max_range),
            invert=bool(getattr(self.args.cfg, "invert_depth", True)),
        )
        # Resize to the CNN's expected size (camera resolution != policy img_size).
        # Training rendered SQUARE images (isotropic pixel scale); the real camera is
        # 640x360 (16:9). A direct resize squashes width ~10x vs height ~5.6x, which
        # distorts silhouette shape cues (e.g. a tilted gate's apparent roll) -- so
        # center-crop to square (matching the vertical FOV) BEFORE resizing, instead
        # of an anisotropic squash straight to img_h x img_w.
        if depth.shape[-2:] != (self.img_h, self.img_w):
            h, w = depth.shape[-2:]
            side = min(h, w)
            top = (h - side) // 2
            left = (w - side) // 2
            depth = depth[:, top:top + side, left:left + side]
            depth = F.interpolate(depth.unsqueeze(1), size=(self.img_h, self.img_w),
                                  mode="bilinear", align_corners=False).squeeze(1)

        # Dump exactly what the policy sees (post resize/normalize/invert), plus the
        # raw full-resolution depth (depth_img) that came in before any processing.
        if self.save_depth and self.depth_recording_active:
            self._depth_save_count += 1
            if self._depth_save_count % self.depth_save_every == 0:
                self._save_depth_frame(depth, depth_img)

        # Publish the exact CNN input live (every evaluation) for rqt/RViz viewing.
        if self.publish_policy_depth:
            self._publish_policy_depth(depth)

        if self.depth_only:
            # Match depth_only_state() in the training entry point exactly. Do
            # not let position, attitude, linear velocity, or angular velocity
            # enter the policy, even though the planner still needs odometry for
            # control handover, safety checks, metrics, and plotting.
            state = depth.new_empty((depth.shape[0], 0))
        elif self.depth_velocity:
            # Match depth_velocity_state() in the training entry point exactly:
            # [omega_x, omega_y, omega_z, vel_x, vel_y, vel_z], normalized by
            # state_angvel_scale and state_vel_scale respectively. Position and
            # attitude remain available to the planner but never enter policy().
            state = self.normalized_velocity_state(
                qd, self.args, self.mar
            ).to(self.device)
        else:
            # Build the drone state in training order; gate position is not an input.
            q = torch.cat([pos, att], dim=1)
            state13 = self.normalized_state(q, qd, self.args, self.mar)
            # Privileged gate-orientation slot: fed zeros at test time. Correct, not just
            # a safe fallback -- privileged_beta_schedule() in the training script fades
            # this input's scale to 0 well before training ends (fade_end_epoch well
            # short of the final epoch), so a fully-trained checkpoint has already been
            # weaned onto exactly this all-zero input for the privileged block.
            if self.priv_ori_dim > 0:
                priv_ori = torch.zeros(state13.shape[0], self.priv_ori_dim, dtype=state13.dtype, device=state13.device)
                state = torch.cat([state13, priv_ori], dim=1).to(self.device)
            else:
                state = state13.to(self.device)
        # print(state)
        if self.debug_override_state:
            state = self.debug_state_vector
            print("[DEBUG] state FED TO POLICY (overridden):", state)
        # print(state)
        action = self.policy(state, depth, update_norm=False)
        # print(a)
        end_time = time.time()
        # print(f"Time taken: {end_time - start_time:.4f} seconds")
        return action
    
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
        self.test_started = False
        self.gate_passed = False
        self.test_finished = False
        self.test_finishing = False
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
        init_pos[:,0] = -2.0
        init_pos[:,1] = 0
        init_pos[:,2] = 2.0
        self.init_pos_numpy = init_pos
        # Where every recorded episode starts; init_pos_numpy is overwritten with
        # end_pos_numpy after each gate pass.
        self.start_pos_numpy = init_pos.copy()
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

        self.vision_pos = np.zeros(3)
        self.vision_quat = np.array([0.0, 0.0, 0.0, 1.0])
        self.vision_position_list = []
        self.vision_attitude_list = []
        if self.has_vision_pose:
            self.vision_pose_sub_ = rospy.Subscriber("/drone0/mavros/vision_pose/pose", PoseStamped, self.visionPoseCb, queue_size=10)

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

        # Depth camera for the vision policy. Latest frame (H, W) in metres, or None
        # until the first image arrives.
        self.latest_depth = None
        self.depth_lock = threading.Lock()
        self._cv_bridge = CvBridge()
        self.depth_topic = rospy.get_param("~depth_topic", "/agent001/stereo_left_depth")
        # mono8 -> metres, matching training's depth_norm: depth = (pixel/255) * far.
        self.depth_cam_far = float(rospy.get_param("~depth_cam_far", 20.0))
        self.depth_sub_ = rospy.Subscriber(self.depth_topic, Image, self.depthCb, queue_size=1)
        rospy.loginfo("[vision] depth topic: %s | mono8 linear decode far=%.2f m",
                      self.depth_topic, self.depth_cam_far)

        self.nwu_odom = np.zeros(6)

        #PVA controller trajectory Publisher
        self.pva_traj_pub_ = rospy.Publisher("/drone0/planner_adaptor/exec_trajectory", ExecTrajectory, queue_size = 5)
        self.pos_update_pub_ = rospy.Publisher("/drone0/planner_adaptor/pos_update", ExecTrajectory, queue_size = 5)
        self.mission_mode_pub_ = rospy.Publisher("/traj_server/mission_command", Int8, queue_size = 5, latch=False)


        self.rate = rospy.Rate(0.02)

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

        # Data recording state. data_store holds the current episode only.
        self.data_store = self._new_episode_store()
        self.record_counter = 0

        # Repeated-flight recording, toggled by /traj_server/warp_mission_recorder
        # (same protocol as policy_vel_combined_gate_traversal.py): True flies to the
        # start, settles, hands over to the policy, recovers after the gate and loops;
        # False stops after the current episode. Without it, one test runs and the
        # node exits as before.
        self.record_now = False
        self.pending_save = False
        self.awaiting_restart = False
        self.ready_to_launch = False
        self.episode_index = 0
        self.episode_dir = None
        self.session_store = self._new_episode_store()   # all episodes, None-separated
        # Per-episode random start, sampled uniformly in an absolute box (metres,
        # same frame as drone_pos). With randomize_start false every episode uses
        # start_pos_numpy.
        self.randomize_start = bool(rospy.get_param("~randomize_start", True))
        self.start_ranges = [
            [float(v) for v in rospy.get_param("~start_x_range", [-2.5, -1.5])],
            [float(v) for v in rospy.get_param("~start_y_range", [-0.5, 0.5])],
            [float(v) for v in rospy.get_param("~start_z_range", [1.5, 2.5])],
        ]
        self.settle_secs = float(rospy.get_param("~settle_secs", 5.0))
        self.arrive_tol = float(rospy.get_param("~arrive_tol", 0.1))

        # Carrot return path back to the start, so position control does not jump
        # straight to a setpoint several metres away.
        self.use_return_path = bool(rospy.get_param("~use_return_path", True))
        self.return_lookahead = float(rospy.get_param("~return_lookahead", 0.5))  # m
        self.return_start = None
        self.return_goal = None
        self.return_progress = 0.0   # furthest distance reached along the path (never decreases)
        self.lock = threading.Lock()
        self.inference_timestep = inference_timestep
        self.config_param = config_param

        self.save_directory = self.policy.test_output_dir
        self.full_save_path = os.path.join(self.save_directory, "data.pkl")
        self.full_save_config_path = os.path.join(self.save_directory, "training_config.yaml")

        self.mission_command_mode = 1
        self.warp_mission_command_mode = mission_command_mode
        self.attitude_mode_toggle = 0
        self.action = np.zeros((1,4))
        self.recovery_vel_start_time = None
        # Serialize timer inference with the reset + fresh inference performed
        # on the first network-control command.
        self.policy_inference_lock = threading.Lock()
        self._pre_takeover_eval_done = False
        self._pre_takeover_eval_count = 0

        # The policy is a GRU trained at the sim step (config delta_time, 20 Hz for the
        # vision runs) but this timer fires at 100 Hz. Stepping the GRU 5x too fast
        # distorts its recurrent dynamics, so only evaluate every _eval_stride ticks and
        # hold the last action in between.
        POLICY_EVAL_DT = 0.01
        train_dt = float(config_param.get("delta_time", POLICY_EVAL_DT)) if config_param else POLICY_EVAL_DT
        self._eval_stride = max(1, int(round(train_dt / POLICY_EVAL_DT)))
        self._eval_count = 0
        print(f"[vision] policy eval stride = {self._eval_stride} "
              f"(train dt={train_dt}s -> {1.0/train_dt:.0f}Hz, timer {1/POLICY_EVAL_DT:.0f}Hz)")

        time.sleep(1)
        self.policy_evaluation_timer = rospy.Timer(rospy.Duration(0.01), self.nn_evaluation)
        # Start callbacks only after all planner state has been initialized.
        self.event_manager = rospy.Timer(rospy.Duration(inference_timestep), self.eventCB)
        
    def initPoseCB(self,msg):
        self.init_pos_numpy[:,0] = msg.pose.position.x 
        self.init_pos_numpy[:,1] = msg.pose.position.y
        self.init_pos_numpy[:,2] = msg.pose.position.z
        self.start_pos_numpy = self.init_pos_numpy.copy()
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
            self.policy.start_msg = True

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
        starting_network_control = (type_mask == 1 and not self.test_started and
                                    not self.gate_passed)
        if starting_network_control:
            # The readiness action was produced before takeover and must not carry
            # its GRU history into flight. Reset and immediately recompute from the
            # latest observation so the very first published ATT command is fresh.
            if not self._evaluate_policy_once(reset_gru=True):
                rospy.logwarn_throttle(
                    1.0, "[vision] Takeover requested, but policy inputs are not ready")
                return
            nn_action = self.action
            self.test_started = True
            self.individual_recording = True
            rospy.loginfo(
                "[test] GRU reset at network takeover; recording to %s",
                self.episode_dir or self.save_directory,
            )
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

        # Start disk recording only after the first network-control command has
        # actually been handed to the trajectory server. Pre-takeover policy
        # warm-up frames are intentionally excluded.
        if starting_network_control:
            self.policy.start_depth_recording()

        if self.individual_recording and type_mask == 1:
            # Store a copy of each sample, including the sample beyond the gate plane.
            # Position, quaternion, angular velocity and linear velocity use the
            # same frame as the policy input. Actions remain normalized.
            sample = {
                "time_stamp": rospy.Time.now().to_sec(),
                "position": np.asarray(self.warp_q[:3]).copy(),
                "velocity": np.asarray(self.warp_qd[3:6]).copy(),
                "rotation": np.asarray(self.warp_q[3:]).copy(),
                "omega": np.asarray(self.warp_qd[:3]).copy(),
                "action": nn_action[0].detach().cpu().numpy().copy(),
                "vision_position": self.vision_pos.copy() if self.has_vision_pose else np.full(3, np.nan),
                "vision_rotation": self.vision_quat.copy() if self.has_vision_pose else np.full(4, np.nan),
            }
            with self.lock:
                for key, value in sample.items():
                    self.data_store[0][key].append(value)
                self.record_counter += self.inference_timestep


    def checkNNReadiness(self):
        # Exactly one successful pre-takeover evaluation is enough to prove that
        # depth, pose and odometry are available. The resulting GRU state/action
        # are discarded and recomputed from a reset state at actual takeover.
        return self._pre_takeover_eval_done
    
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
        if self.drone_state != DRONESTATE["MISSION"].value or self.test_finishing:
            return
        if self.mission_command_mode == 1:
            self.publishPVA()
            if self.awaiting_restart and self.record_now:
                dist = np.linalg.norm(np.asarray(self.drone_pos, dtype=float).reshape(3) - self.start_pos_numpy[0])
                if dist < self.arrive_tol:
                    self.awaiting_restart = False
                    rospy.loginfo("[record] Episode %d: arrived at start; settling %.1f s before takeover",
                                  self.episode_index, self.settle_secs)
                    rospy.Timer(rospy.Duration(self.settle_secs), self._settle_cb, oneshot=True)
            if self.ready_to_launch and self.record_now:
                # Only hand over once /mode_change has enabled body-rate commands;
                # otherwise publishATT would send a fixed-throttle attitude command.
                if self.attitude_mode_toggle == 1:
                    self.ready_to_launch = False
                    self.policy.start_msg = True
                    self.warp_mission_command_mode = 2
                    rospy.loginfo("[record] Episode %d: handing over to the policy", self.episode_index)
                else:
                    rospy.logwarn_throttle(2.0, "[record] Settled, waiting for /mode_change True before takeover")
            if self.warp_mission_command_mode == 2 and self.checkNNReadiness():
                self.publishMissionCmdMode(2)
                self.mission_command_mode = 2
            elif self.warp_mission_command_mode == 3:
                self.publishMissionCmdMode(3)
                self.mission_command_mode = 3
            elif self.warp_mission_command_mode == 4:
                self.publishMissionCmdMode(4)
                self.mission_command_mode = 4

        elif self.mission_command_mode == 2:
            if self.checkNNReadiness():
                self.publishATT(self.attitude_mode_toggle, self.action)
            if self.warp_mission_command_mode == 1:
                self.publishMissionCmdMode(1)
                self.mission_command_mode = 1
                if self.record_now or self.pending_save:
                    # Manual abort mid-episode: keep what was flown, end the session,
                    # and leave the drone under the operator's position control.
                    rospy.logwarn("[record] Manual abort during episode %d; stopping the recording session",
                                  self.episode_index)
                    self._finish_episode(aborted=True)
                    self._end_session()
                return

            # Preserve the existing gate-plane completion threshold. This does not
            # certify aperture clearance or absence of collisions.
            if (self.test_started and not self.gate_passed and
                    float(self.drone_pos[0]) > float(self.window_position[0, 0]) + 0.1):
                self.gate_passed = True
                self.individual_recording = False
                self.policy.stop_depth_recording()
                self.init_pos_numpy = self.end_pos_numpy.copy()
                self.init_quat = np.array([[0.0, 0.0, 0.0, 1.0]])
                # Decelerate before saving and exiting; the trajectory server
                # continues to hold the position target after this node exits.
                self.mission_command_mode = 3
                self.warp_mission_command_mode = 3
                self.publishMissionCmdMode(3)
                self.recovery_vel_start_time = rospy.Time.now()
                self.policy.start_msg = False
                with self.policy_inference_lock:
                    self.policy.reset_h(True)
                rospy.loginfo("[test] Gate plane passed; recovering before saving and exit")

        elif self.mission_command_mode == 3:
            self.publishVEL()
            if self.gate_passed and self.recovery_vel_start_time is not None:
                elapsed = (rospy.Time.now() - self.recovery_vel_start_time).to_sec()
                speed = float(np.linalg.norm(self.warp_qd[3:6]))
                if elapsed > 1.0 and speed < 0.5:
                    target = ExecTrajectory()
                    target.transform.translation.x = float(self.init_pos_numpy[0, 0])
                    target.transform.translation.y = float(self.init_pos_numpy[0, 1])
                    target.transform.translation.z = float(self.init_pos_numpy[0, 2])
                    target.transform.rotation.w = 1.0
                    self.pos_update_pub_.publish(target)
                    self.mission_command_mode = 1
                    self.warp_mission_command_mode = 1
                    self.publishMissionCmdMode(1)
                    self.publishPVA()
                    self.recovery_vel_start_time = None
                    if self.record_now or self.pending_save:
                        self._finish_episode()
                        if self.record_now:
                            rospy.Timer(rospy.Duration(2.0), self._go_to_next_start_cb, oneshot=True)
                        else:
                            self._end_session()
                    else:
                        self.finish_test()

        elif self.mission_command_mode == 4:
            self.publishGeomCtrl()
                

    @staticmethod
    def _new_episode_store():
        return {
            0: {
                "time_stamp": [],
                "position": [],
                "velocity": [],
                "rotation": [],
                "omega": [],
                "action": [],
                "vision_position": [],
                "vision_rotation": [],
            }
        }

    def recorderCB(self, msg):
        if msg.data and not self.record_now:
            if self.mission_command_mode != 1 or self.test_finishing:
                rospy.logwarn("[record] Start ignored: only possible in position control (mode 1)")
                return
            rospy.loginfo("[record] Starting repeated-flight recording -> %s", self.save_directory)
            self.session_store = self._new_episode_store()
            self.record_now = True
            self.pending_save = False
            self._prepare_next_episode()
        elif not msg.data and self.record_now:
            self.record_now = False
            self.awaiting_restart = False
            self.ready_to_launch = False
            if self.mission_command_mode in (2, 3):
                rospy.loginfo("[record] Stop received; saving after the current episode finishes")
                self.pending_save = True
            else:
                # Not flying an episode yet: cancel any pending takeover and stop here.
                self.warp_mission_command_mode = 1
                self.policy.start_msg = False
                self._end_session()

    def _prepare_next_episode(self):
        """Reset per-episode state and fly back to the start position."""
        self.episode_index += 1
        self.episode_dir = os.path.join(self.save_directory, f"episode_{self.episode_index:02d}")
        os.makedirs(self.episode_dir, exist_ok=True)
        self.policy.set_depth_save_dir(os.path.join(self.episode_dir, "depth"))

        with self.lock:
            self.data_store = self._new_episode_store()
        self.record_counter = 0
        self.test_started = False
        self.gate_passed = False
        self.individual_recording = False
        self.ready_to_launch = False
        self._pre_takeover_eval_done = False
        self.policy.start_msg = False
        with self.policy_inference_lock:
            self.policy.reset_h(True)
            self._eval_count = 0

        if self.randomize_start:
            self.start_pos_numpy = np.array([[random.uniform(lo, hi) for lo, hi in self.start_ranges]])
        self.init_pos_numpy = self.start_pos_numpy.copy()
        self.init_quat = np.array([[0.0, 0.0, 0.0, 1.0]])
        self.policy.update_init_pos_drone(self.init_pos_numpy)
        if self.use_return_path:
            self.return_start = np.asarray(self.drone_pos, dtype=float).reshape(3).copy()
            self.return_goal = self.init_pos_numpy[0].astype(float).copy()
            self.return_progress = 0.0
        self.warp_mission_command_mode = 1
        self.awaiting_restart = True
        rospy.loginfo("[record] Episode %d: flying to start %s", self.episode_index,
                      np.round(self.init_pos_numpy[0], 2).tolist())

    def _settle_cb(self, event):
        if self.record_now and not self.awaiting_restart:
            self.ready_to_launch = True

    def _go_to_next_start_cb(self, event):
        if self.record_now and self.mission_command_mode == 1:
            self._prepare_next_episode()

    def _finish_episode(self, aborted=False):
        """Stop the episode, save it to its own folder and append it to the session file."""
        self.individual_recording = False
        self.gate_passed = True   # keeps nn_evaluation idle until the next episode resets it
        self.policy.stop_depth_recording()
        self.policy.start_msg = False
        with self.policy_inference_lock:
            self.policy.reset_h(True)
        with self.lock:
            episode = copy.deepcopy(self.data_store)
        if not episode[0]["time_stamp"]:
            rospy.logwarn("[record] Episode %d has no network-control samples; nothing saved",
                          self.episode_index)
            return
        try:
            self.saving_to_file(episode, self.episode_dir, aborted=aborted)
        except Exception as exc:
            rospy.logerr("[record] Saving episode %d failed: %s", self.episode_index, exc)
        # Session file in the format of policy_vel_combined_gate_traversal.py:
        # episodes concatenated, separated by a None in every field. Rewritten after
        # each episode so a crash loses at most the episode in flight.
        for key, values in episode[0].items():
            self.session_store[0][key].extend(values)
            self.session_store[0][key].append(None)
        with open(self.full_save_path, "wb") as f:
            pickle.dump(self.session_store, f)
        self._save_training_config()
        rospy.loginfo("[record] Episode %d saved (%d samples%s) -> %s", self.episode_index,
                      len(episode[0]["time_stamp"]), ", aborted" if aborted else "", self.episode_dir)

    def _end_session(self):
        self.record_now = False
        self.pending_save = False
        self.awaiting_restart = False
        self.ready_to_launch = False
        rospy.loginfo("[record] Recording stopped after %d episode(s); all episodes in %s",
                      self.episode_index, self.full_save_path)

    def _save_training_config(self):
        config = asdict(self.config_param) if is_dataclass(self.config_param) else self.config_param
        with open(self.full_save_config_path, "w", encoding="utf-8") as f:
            yaml.safe_dump(config, f, sort_keys=False, allow_unicode=True)

    def saving_to_file(self, data, out_dir, aborted=False):
        arrays = {key: np.asarray(values) for key, values in data[0].items()}
        if len(arrays["time_stamp"]) == 0:
            raise RuntimeError("No network-control samples were recorded")
        with open(os.path.join(out_dir, "data.pkl"), "wb") as f:
            pickle.dump(data, f)
        np.savez_compressed(os.path.join(out_dir, "trajectory.npz"), **arrays)
        self._save_training_config()
        config = asdict(self.config_param) if is_dataclass(self.config_param) else self.config_param
        metadata = {
            "episode": int(self.episode_index) if self.record_now or self.pending_save else None,
            "aborted": bool(aborted),
            "start_position": self.start_pos_numpy[0].tolist(),
            "checkpoint": self.policy.policy_path,
            "gate_position": self.window_position[0].tolist(),
            "gate_roll_deg": float(self.window_degrees[0]),
            "gate_hole_size": list(config.get("gate_hole_size", [0.7, 0.4])),
            "gate_plane_passed": bool(self.gate_passed),
            "completion_criterion": "mavros local x > gate x + 0.1 m; then speed < 0.5 m/s after 1 s recovery",
            "sample_count": int(len(arrays["time_stamp"])),
            "inference_timestep": float(self.inference_timestep),
            "max_angular_rates": float(self.max_angular_rates),
            "depth_topic": self.depth_topic,
            "depth_cam_far": float(self.depth_cam_far),
            "state_frame": "warp" if self.to_transform_odom == 1.0 else "mavros_local",
            "quaternion_order": "xyzw",
            "action_order": ["throttle", "normalized_rate_x", "normalized_rate_y", "normalized_rate_z"],
            "gru_reset_on_takeover": True,
            "pre_takeover_policy_evaluations": int(self._pre_takeover_eval_count),
            "start_ros_time": float(arrays["time_stamp"][0]),
            "end_ros_time": float(arrays["time_stamp"][-1]),
        }
        position = arrays["position"]
        attitude = arrays["rotation"]
        velocity = np.concatenate([arrays["omega"], arrays["velocity"]], axis=1)
        plot_layout = os.environ.get("GESTELT_NN_POLICY_ACTION_PLOT_LAYOUT", "separate")
        metadata["action_plot_layout"] = plot_layout
        # Metrics and plots are best-effort: the recorded data above is already on
        # disk, and a plotting error must not stop the next episode.
        metrics = None
        try:
            metrics = compute_gate_metrics(position, velocity, attitude, self.window_quaternion[0],
                                           gate_center=self.window_position[0], target_vel=self.window_velocity[0])
            t_star, pos_at_gate, pos_err, vel_at_gate, vel_err, euler_at_gate, x_dot, z_dot = metrics
            metadata["gate_metrics"] = {
                "nearest_plane_sample": int(t_star),
                "position": pos_at_gate.tolist(), "position_error_m": float(pos_err),
                "velocity": vel_at_gate.tolist(), "velocity_error_m_s": float(vel_err),
                "euler_xyz_deg": euler_at_gate.tolist(),
                "body_x_gate_x_dot": float(x_dot), "body_z_gate_z_dot": float(z_dot),
            }
            metadata["action_step_plots"] = plot_policy_action_steps(
                arrays["action"], self.max_angular_rates, out_dir, gate_step=t_star,
                combined=plot_layout.strip().lower() == "combined")
        except Exception as exc:
            rospy.logwarn("[test] Gate metrics / action plots failed: %s", exc)
        with open(os.path.join(out_dir, "metadata.yaml"), "w", encoding="utf-8") as f:
            yaml.safe_dump(metadata, f, sort_keys=False, allow_unicode=True)
        if metrics is None:
            return
        t_star = metrics[0]
        try:
            gate_world = gate_geometry(np.deg2rad(self.window_degrees[0]),
                                       gate_center=self.window_position[0],
                                       hole_size=metadata["gate_hole_size"])
            plot_spatial_plots(position[:, None, :], output_dir=out_dir)
            plot_gate_travesal(position[:, None, :], attitude[:, None, :], gate_world,
                               *metrics, output_dir=out_dir)
            plot_gate_relative_pose(position, attitude, self.window_position[0],
                                    np.deg2rad(self.window_degrees[0]),
                                    metadata["gate_hole_size"], t_star=t_star,
                                    time_stamp=arrays["time_stamp"],
                                    output_dir=out_dir)
            plot_gate_plane_pose(position, attitude, self.window_position[0],
                                 np.deg2rad(self.window_degrees[0]),
                                 metadata["gate_hole_size"], t_star=t_star,
                                 output_dir=out_dir)
            plot_metrics_timeseries(position, velocity, attitude, self.window_quaternion[0],
                                    *metrics, output_dir=out_dir)
        except Exception as exc:
            rospy.logwarn("[test] Gate plots failed (data and metadata were saved): %s", exc)

    def finish_test(self):
        if self.test_finished or self.test_finishing:
            return
        self.test_finishing = True
        self.individual_recording = False
        self.event_manager.shutdown()
        self.policy_evaluation_timer.shutdown()
        # Hand off to the trajectory server's hover state before this publisher exits.
        self.publish_mission(ServerEvent["HOVER_E"].value)
        try:
            self.saving_to_file(self.data_store, self.save_directory)
        except Exception as exc:
            rospy.logerr("[test] Saving failed: %s. Node remains alive in position-control mode; "
                         "recorded samples are retained in memory. Output: %s", exc, self.save_directory)
            return
        self.test_finished = True
        rospy.loginfo("[test] Saved %s; single test complete, exiting policy node", self.save_directory)
        rospy.signal_shutdown("Gate traversal test saved")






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


    def depth_norm(self, depth):
        """Verbatim training decode: depth = ((pixel - 0) / (255 - 0)) * far."""
        return ((depth - 0) / (255 - 0)) * self.depth_cam_far

    def depthCb(self, msg):
        # passthrough: no cv_bridge re-encoding, native dtype (uint8 for mono8/8UC1).
        depth_unnorm = self._cv_bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        if msg.encoding in ('mono8', '8UC1'):
            depth = self.depth_norm(depth_unnorm.astype(np.float32))
        else:
            # already metric (e.g. 32FC1 metres, 16UC1 mm -> metres)
            depth = depth_unnorm.astype(np.float32)
            if msg.encoding in ('16UC1', 'mono16'):
                depth = depth * 0.001
        with self.depth_lock:
            self.latest_depth = depth

    def _evaluate_policy_once(self, reset_gru=False):
        """Evaluate one GRU step from the latest complete observation."""
        with self.depth_lock:
            depth = self.latest_depth
        if depth is None:
            return False

        if not hasattr(self, "warp_q"):
            return False
        warp_state = np.asarray(self.warp_q, dtype=np.float32).reshape(-1)
        warp_derivative = np.asarray(self.warp_qd, dtype=np.float32).reshape(-1)
        if warp_state.size < 7 or warp_derivative.size < 6:
            return False
        if not np.all(np.isfinite(warp_state[:7])) or not np.all(
                np.isfinite(warp_derivative[:6])):
            return False
        if np.linalg.norm(warp_state[3:7]) < 1e-6:
            return False

        warp_pos = torch.from_numpy(warp_state[:3]).unsqueeze(0)
        warp_q = torch.from_numpy(warp_state[3:7]).unsqueeze(0)
        warp_qd = torch.from_numpy(warp_derivative[:6]).unsqueeze(0)
        depth_batched = depth[None]  # (1, H, W) expected by depth_to_policy_input

        with self.policy_inference_lock:
            if reset_gru:
                self.policy.reset_h(True)
                self._eval_count = 0
            # eval() does not disable autograd. Without no_grad(), a checkpoint
            # trained with recurrent_detach=false can retain an ever-growing graph.
            with torch.no_grad():
                self.action = self.policy.evaluate_(
                    warp_pos, warp_q, warp_qd, depth_batched)
        return True

    def nn_evaluation(self, event):
        if self.test_finishing or self.gate_passed:
            return

        # Before takeover, run at most one successful readiness evaluation.
        # It proves all inputs are available, but its hidden state is discarded
        # by reset_gru=True in publishATT().
        if not self.test_started:
            if not self._pre_takeover_eval_done:
                if self._evaluate_policy_once():
                    self._pre_takeover_eval_done = True
                    self._pre_takeover_eval_count += 1
                    rospy.loginfo(
                        "[vision] Readiness evaluation complete; GRU paused until takeover")
            return

        # Once active, step the GRU only at the training rate and hold the most
        # recent action between evaluations.
        self._eval_count += 1
        if self._eval_count % self._eval_stride != 0:
            return
        self._evaluate_policy_once()




if __name__=="__main__":
    signal(SIGINT, handler)
    print("STARTING NODE")
    rospy.init_node("nn_policy_planner2")
    policy_file = rospy.get_param(
        "~policy_file",
        os.environ.get("GESTELT_NN_POLICY_DEFAULT_FILE", "20260909-172014"),
    )
    print(f"POLICY PATH IS {policy_file}") 
    recovery_mode = 2 #1 for position, 2 for velocity, 3 for attitude

    rospack = rospkg.RosPack()
    path = rospack.get_path('nn_policy')
    log_subdir = rospy.get_param(
        "~log_subdir",
        os.environ.get(
            "GESTELT_NN_POLICY_LOG_SUBDIR",
            "vel_tracking_depth_cbam_gru_multi_env_full",
        ),
    )
    full_path = os.path.join(path, "logs", log_subdir)
    print(f"The full path is {full_path}")
    policy_dir = rospy.get_param("~policy_dir", "")
    if not policy_dir and not policy_file:
        raise ValueError(
            "Select a checkpoint run with either ~policy_dir (absolute run "
            "directory) or ~policy_file (run directory under the configured log root)"
        )
    actual_full_path = (
        os.path.abspath(os.path.expanduser(policy_dir))
        if policy_dir
        else os.path.join(full_path, policy_file)
    )
    config_path = os.path.join(actual_full_path,"training_config.yaml")
    checkpoint = rospy.get_param("~checkpoint", "checkpoint_latest.pth")
    full_policy_path = os.path.join(actual_full_path, checkpoint)
    rospy.loginfo("[vision] config: %s | checkpoint: %s", config_path, full_policy_path)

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
    delta_time = float(config_params["delta_time"])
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

    config_params.setdefault("warp_frame", 1.0)  # vision configs may omit it; z-up warp default
    config_params["policy_global"] = 1.0          # treat as a global policy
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

    
    # Prefer window_location_center_range (the actual per-axis [min,max] sampling range
    # used to place the gate during training's domain randomization) over window_location,
    # which can be stale/unused for some checkpoints. Take the midpoint per axis; when
    # min==max (a fixed-gate run) this is just that fixed value.
    if "window_location_center_range" in config_params:
        _range = config_params["window_location_center_range"]                      # [[xmin,xmax],[ymin,ymax],[zmin,zmax]]
        window_position = [(_lo + _hi) / 2.0 for _lo, _hi in _range]
        print(f"window_position from window_location_center_range midpoint: {window_position}")
    else:
        window_position = config_params["window_location"]                          # [x, y, z]
    window_speed = config_params.get("target_traversal_speed", 2.0)
    window_velocity = np.array([window_speed, 0.0, 0.0])   # desired velocity at crossing, in the frame of the window
    window_degrees  = config_params["window_orientation"]                           # rotation about X in degrees

    #vel 20250424-161234 #position 20250424-131220, 20250424-161345

    include_gate_ori = config_params.get("include_gate_orientation_in_obs", False)
    use_rotmat_obs = config_params.get("use_rotation_matrix_obs", False)
    use_so3_diff_obs = config_params.get("use_so3_diff_obs", False)
    # Match the virtual camera's default test gate; override both nodes together.
    window_position = rospy.get_param("~gate_pos", window_position)
    window_degrees = float(rospy.get_param("~gate_roll_deg", 60.0))

    # Build the args object the vision policy needs (height/width/max_range/state scales/
    # invert_depth). All training-config keys become attributes; args.cfg self-references
    # so args.cfg.invert_depth resolves too.
    args = SimpleNamespace(**config_params)
    args.cfg = args

    nn_policy = TEST_RENDER(args, full_policy_path, position_control, warp_frame, use_gru=use_gru, include_actions=gru_include_prev_action, include_gate_ori=include_gate_ori, use_rotmat_obs=use_rotmat_obs, use_so3_diff_obs=use_so3_diff_obs)

    nn_policy_planner = NN_POLICY_PLANNER(mission_command_mode=int(mission_command_mode), policy=nn_policy,
                                          inference_timestep=delta_time, max_angular_rates = max_angular_rate,
                                          warp_jax=warp_jax, to_transform_odom=to_transform_odom, to_transform_policy=to_transform_policy, recovery_mode=recovery_mode,
                                          window_position=window_position, window_velocity=window_velocity, window_degrees=window_degrees,
                                          config_param=config_params)

    rospy.spin()

    print("done")
