from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="ros2_piper_tts",
                executable="piper_node",
                name="ros2_piper_tts",
                output="screen",
                parameters=[
                    {
                        "model_path": "",
                        "config_path": "",
                        "config_json": "",
                        "espeak_data_path": "",
                        "auto_load": True,
                        "default_output_format": 0,
                    }
                ],
            )
        ]
    )
