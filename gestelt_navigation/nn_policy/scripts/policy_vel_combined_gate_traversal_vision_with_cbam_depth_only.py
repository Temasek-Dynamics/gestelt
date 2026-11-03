#!/usr/bin/env python3
"""Run the real-flight/simulation node for a depth-and-velocity CBAM-GRU policy.

The implementation is shared with the state+depth test node so that camera
preprocessing, controller handover, safety logic, and result logging cannot
drift between the two experiments. The checkpoint's training_config.yaml
must contain ``observation_mode: depth_velocity``. The policy receives depth
plus normalized angular and linear velocity, but no position or attitude.
"""

import os
import runpy


if __name__ == "__main__":
    os.environ.setdefault(
        "GESTELT_NN_POLICY_LOG_SUBDIR",
        "vel_tracking_depth_cbam_gru_multi_env_full",
    )
    os.environ.setdefault(
        "GESTELT_NN_POLICY_EXPECTED_OBSERVATION_MODE",
        "depth_velocity",
    )
    os.environ.setdefault(
        "GESTELT_NN_POLICY_ACTION_PLOT_LAYOUT",
        "combined",
    )
    # This run contains the 6-D depth_velocity checkpoint copied into the ROS
    # workspace. ROS private params (~policy_dir / ~policy_file) still override
    # this default when testing another run.
    os.environ.setdefault("GESTELT_NN_POLICY_DEFAULT_FILE", "20261017-170245")
    runpy.run_path(
        os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            "policy_vel_combined_gate_traversal_vision_with_cbam_bh.py",
        ),
        run_name="__main__",
    )
