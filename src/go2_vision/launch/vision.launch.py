"""Object and ArUco detection on the robot's camera (vision_node.py)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = {
        'model': ('~/yolo/best.engine', 'YOLO model: .engine (TensorRT, built on this Jetson), .onnx or .pt'),
        'marker_size': ('0.20', 'ArUco marker side in metres (the black square); check the rules'),
        'aruco_dictionary': ('DICT_4X4_50', 'ArUco dictionary'),
        'image_topic': ('/camera/d435/color/image_raw', 'Color image'),
        'camera_info_topic': ('/camera/d435/color/camera_info', 'Its camera info'),
        'depth_topic': ('/camera/d435/aligned_depth_to_color/image_raw',
                        "Depth aligned to the color image; '' for none"),
    }
    floats = {'marker_size'}
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in args.items()],
        Node(
            package='go2_vision',
            executable='vision_node.py',
            name='vision',
            output='screen',
            parameters=[{k: ParameterValue(LaunchConfiguration(k), value_type=float if k in floats else str)
                         for k in args}],
        ),
    ])
