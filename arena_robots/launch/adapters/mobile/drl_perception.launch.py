"""drl adapter with robot.mobile.peds:=perceived: the DR-SPAAM detector and the perception node, which publish perceived_peds."""

from arena_rclpy_mixins.launch_argument import LaunchArgument
from launch import LaunchContext, LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    ld_items: list = []
    LaunchArgument.auto_append(ld_items)

    namespace = LaunchArgument("namespace", description="ROS namespace of the robot.")
    use_sim_time = LaunchArgument("use_sim_time", description="Whether nodes follow the simulator clock.")
    detector_python = LaunchArgument("detector_python", description="Python of the detector package's venv.")
    detector_script = LaunchArgument("detector_script", description="The detector's node script.")
    scan_topic = LaunchArgument("scan_topic", description="LaserScan topic of the robot's lidar.")

    def _setup(context: LaunchContext, *args: object, **kwargs: object) -> list[Node]:
        ns = namespace.substitution.perform(context)
        sim_time = use_sim_time.substitution.perform(context).lower() in ("true", "1", "yes")

        detector_node = Node(
            executable=detector_python.substitution.perform(context),
            arguments=[detector_script.substitution.perform(context)],
            name="dr_spaam",
            namespace=ns,
            output="log",
            parameters=[{"use_sim_time": sim_time}, {"scan_topic": scan_topic.substitution.perform(context)}],
        )
        perception_node = Node(
            package="arena_planners",
            executable="perception_node",
            name="perception",
            namespace=ns,
            output="log",
            parameters=[{"use_sim_time": sim_time}],
        )
        return [detector_node, perception_node]

    return LaunchDescription([*ld_items, OpaqueFunction(function=_setup)])
