from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """
    Terrain slope around the robot → /elevation_prior. Included by go2_nav's
    navigation.launch.py with use_elevation_prior:=true, which also takes these arguments.
    """
    args = {
        'free_slope': ('10.0', 'No cost up to this slope (deg)'),
        'steep_slope': ('30.0', 'Highest non-lethal cost from this slope (deg)'),
        'lethal_slope': ('35.0', 'Never planned through from this slope (deg); 0 = never lethal'),
        'position_margin': ('1.0', 'Widen steep ground by this position uncertainty (m)'),
        'offset_east': ('0.0', 'Move the terrain east (m)'),
        'offset_north': ('0.0', 'Move the terrain north (m)'),
    }
    return LaunchDescription([
        DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in args.items()
    ] + [
        Node(
            package='go2_elevation',
            executable='elevation_prior_node.py',
            name='elevation_prior',
            output='screen',
            parameters=[{k: ParameterValue(LaunchConfiguration(k), value_type=float) for k in args}],
        ),
    ])
