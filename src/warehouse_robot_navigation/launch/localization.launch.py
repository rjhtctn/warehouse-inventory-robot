"""Run localization with a saved map. Initialize separately in RViz or by command."""
from launch import LaunchDescription
from launch.actions import OpaqueFunction

from warehouse_robot_navigation.localization import localization_arguments, start_localization
from warehouse_robot_navigation.simulation import simulation_arguments, start_simulation


def launch_localization(context):
    localization = start_localization(context)
    return [*start_simulation(context, 'localization.rviz'), *localization]


def generate_launch_description():
    return LaunchDescription([
        *simulation_arguments(),
        *localization_arguments(),
        OpaqueFunction(function=launch_localization),
    ])
