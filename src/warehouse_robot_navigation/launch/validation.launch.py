from launch import LaunchDescription

from warehouse_robot_navigation.simulation import simulation_actions


def generate_launch_description():
    return LaunchDescription(simulation_actions())
