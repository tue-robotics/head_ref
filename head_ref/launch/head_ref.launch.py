from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Start the head reference server with the look around and cmd_vel clients."""
    parameters = PathJoinSubstitution([FindPackageShare("head_ref"), "parameters"])

    # HEAD REF SERVER
    head_ref = ComposableNodeContainer(
        name="head_ref_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[
            ComposableNode(
                package="head_ref",
                plugin="head_ref::HeadReference",
                name="head_ref",
            ),
        ],
        output="screen",
    )

    head_ref_client_look_around = Node(
        package="head_ref",
        executable="look_around_client",
        name="head_ref_client_look_around",
        output="screen",
        parameters=[PathJoinSubstitution([parameters, "look_around.yaml"])],
    )

    head_ref_client_cmd_vel = Node(
        package="head_ref",
        executable="cmd_vel_client",
        name="head_ref_client_cmd_vel",
        output="screen",
        parameters=[PathJoinSubstitution([parameters, "cmd_vel.yaml"])],
        remappings=[("/cmd_vel", "/amigo/base/references")],
    )

    return LaunchDescription([head_ref, head_ref_client_look_around, head_ref_client_cmd_vel])
