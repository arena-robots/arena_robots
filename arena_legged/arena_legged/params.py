"""Declared ROS 2 parameters for arena_legged nodes."""

from __future__ import annotations

from arena_rclpy_mixins.params import Param, ParamGroup
from rclpy import Parameter


class PolicyRunnerParams(ParamGroup):
    """Parameters declared by policy_runner."""

    CONTRACT_PATH = Param[str]("contract_path", "", "Filesystem path to the policy contract YAML.")
    URDF_PATH = Param[str]("urdf_path", "", "Optional served URDF path to validate joint coverage.")
    WEIGHTS_PATH = Param[str]("weights_path", "", "Optional explicit policy weights path override.")
    IMU_TOPIC = Param[str]("imu_topic", "imu/data", "Relative IMU topic providing base angular velocity and orientation.")
    RESET_START_TOPIC = Param[str]("reset_start_topic", "", "Optional reset_start topic override.")
    RESET_END_TOPIC = Param[str]("reset_end_topic", "", "Optional reset_end topic override.")
    JOINT_STATES_TOPIC = Param[str]("joint_states_topic", "joint_states", "Relative joint state topic.")
    JOINT_COMMANDS_TOPIC = Param[str]("joint_commands_topic", "policy_controller/commands", "Relative command topic of the ros2_control controller of the contract's joints.")
    SIM_TICK_S = Param[float]("sim_tick_s", 0.0, "Simulator exchange step in seconds, required. The contract control_dt_s must be a whole multiple of it.")
    CMD_VEL_TIMEOUT_S = Param[float]("cmd_vel_timeout_s", 0.5, "Sim seconds after the last velocity command at which the policy is commanded to stand.")
    CMD_VEL_LIMITS = Param[list[float]](
        "cmd_vel_limits",
        [],
        "Command range the velocity command is clipped to: linear min and max, lateral min and max, angular min and max. Unclipped when empty.",
        type_=Parameter.Type.DOUBLE_ARRAY,
    )
    CMD_VEL_ACCELERATIONS = Param[list[float]](
        "cmd_vel_accelerations",
        [],
        "Linear, lateral and angular acceleration limits the applied velocity command moves at towards the wanted one. Unlimited when empty.",
        type_=Parameter.Type.DOUBLE_ARRAY,
    )
    FALL_TILT = Param[list[float]](
        "fall_tilt",
        [],
        "Roll and pitch in rad beyond which the base has fallen and a reset holds the standing pose instead of stepping. Never when empty.",
        type_=Parameter.Type.DOUBLE_ARRAY,
    )


class ScanProjectorParams(ParamGroup):
    """Parameters declared by scan_projector."""

    BASE_FRAME = Param[str]("base_frame", "pelvis", "Base link TF frame for gravity leveling.")
    ODOM_FRAME = Param[str]("odom_frame", "odom", "Odometry TF frame used to look up base height.")
    DEFAULT_BASE_HEIGHT = Param[float]("default_base_height", 0.784, "Fallback base height (m) when odom TF is unavailable.")
    IMU_TOPIC = Param[str]("imu_topic", "imu/data", "Relative IMU topic paired with point clouds.")
    CLOUD_TOPIC = Param[str]("cloud_topic", "mid360/points", "Relative 3D PointCloud2 input topic.")
    SCAN_TOPIC = Param[str]("scan_topic", "scan", "Relative 2D LaserScan output topic.")
    FILTERED_CLOUD_TOPIC = Param[str]("filtered_cloud_topic", "mid360/points_filtered", "Relative PointCloud2 output topic: the input cloud without the returns off the robot's own body.")
    SELF_FOOTPRINT = Param[list[float]](
        "self_footprint",
        [],
        "Padded footprint polygon in the base frame as x0, y0, x1, y1, ...: returns over it within self_extent hit the robot's own body and are dropped. Nothing is dropped when empty.",
        type_=Parameter.Type.DOUBLE_ARRAY,
    )
    SELF_EXTENT = Param[list[float]](
        "self_extent",
        [],
        "Lowest and highest z of the robot's body in the base frame: returns over self_footprint between them are dropped. Nothing is dropped when empty.",
        type_=Parameter.Type.DOUBLE_ARRAY,
    )
