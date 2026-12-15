"""drl adapter with robot.mobile.peds:=perceived: the person detector and the perception node, which publish perceived_peds."""

import json

from arena_rclpy_mixins.launch_argument import LaunchArgument
from launch import LaunchContext, LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    ld_items: list = []
    LaunchArgument.auto_append(ld_items)

    namespace = LaunchArgument("namespace", description="ROS namespace of the robot.")
    use_sim_time = LaunchArgument("use_sim_time", description="Whether nodes follow the simulator clock.")
    detector = LaunchArgument("detector", description="Name of the detector, robot.mobile.detector.")
    detector_python = LaunchArgument("detector_python", description="Python of the detector package's venv.")
    detector_script = LaunchArgument("detector_script", description="The detector's node script.")
    detector_inputs_json = LaunchArgument("detector_inputs_json", description="JSON object of the detector's input topic parameters, e.g. input_topic.")

    def _setup(context: LaunchContext, *args: object, **kwargs: object) -> list[Node]:
        ns = namespace.substitution.perform(context)
        sim_time = use_sim_time.substitution.perform(context).lower() in ("true", "1", "yes")
        inputs = json.loads(detector_inputs_json.substitution.perform(context))

        # Every detector reads its input topics and publishes people_detections, which the perception node reads.
        detector_node = Node(
            executable=detector_python.substitution.perform(context),
            arguments=[detector_script.substitution.perform(context)],
            name=detector.substitution.perform(context),
            namespace=ns,
            output="log",
            parameters=[{"use_sim_time": sim_time}, inputs],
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
