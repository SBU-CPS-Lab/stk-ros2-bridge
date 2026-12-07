"""Launch a standalone bridge smoke profile against the mock backend.

No STK, MATLAB twin, or lockstep client is needed. The mock keeps its
analytic two-body orbit and default attitude for this launch profile;
free-run advances the bridge without waiting for a twin. This exercises
ROS telemetry and bridge health, not the ACAV experiment or STK physics.
Nothing produced by the mock backend is reportable as a paper result.

    ros2 launch stk_bridge stk_bridge_mock.launch.py
    ros2 topic echo /stk/status
    ros2 topic echo /stk/sss_1/state
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    base_config_path = os.path.join(
        get_package_share_directory("stk_bridge"),
        "config", "bridge_params.yaml",
    )
    with open(base_config_path) as handle:
        config = yaml.safe_load(handle)

    # Use a standalone smoke profile: retain the mock's analytic orbit,
    # and do not wait for a real-time twin to inject samples or ack steps.
    config["backend"] = {"type": "mock",
                         "mock": {"satellite_name": "SSS-1"}}
    config["scenario"]["scenario_path"] = ""
    config["scenario"]["realtime_objects"] = []
    config["time"]["mode"] = "free_run"
    config["time"]["barrier_participants"] = []

    # Write the merged config to a temp file: launch_ros Node parameters
    # take a file path, not an in-memory dict, for the yaml-file form.
    fd, merged_path = tempfile.mkstemp(prefix="stk_bridge_mock_", suffix=".yaml")
    with os.fdopen(fd, "w") as handle:
        yaml.safe_dump(config, handle)

    bridge_node = Node(
        package="stk_bridge",
        executable="bridge_node",
        name="stk_bridge",
        output="screen",
        emulate_tty=True,
        parameters=[{"config_file": merged_path, "use_sim_time": True}],
    )

    return LaunchDescription([bridge_node])
