from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='gamepad_handler_node',
            namespace='gamepad_handler_node',
            executable='gamepad_handler_node',
            name='gameHandlerNode',
            remappings=[
                ('/gamepad_handler_node/motion_target', '/hardware_controller_linux_driver/motion_target'),
                ('/gamepad_handler_node/motion_device_state', '/hardware_controller_linux_driver/set_device_state')
            ]
        ),
        Node(
            package='hardware_controller_linux_driver',
            namespace='hardware_controller_linux_driver',
            executable='hardware_controller_linux_driver',
            name='hardwareController'
        ),
        Node(
            package='joy',
            executable='game_controller_node',
            name='gameControllerNode',
            remappings=[
                ('/joy', '/gamepad_handler_node/joy')
            ]
        )
    ])

