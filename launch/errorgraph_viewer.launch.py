#!/usr/bin/env python3

import launch
import os

from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, EnvironmentVariable

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    ld = launch.LaunchDescription()

    pkg_name = "mrs_errorgraph_viewer"
    this_pkg_path = get_package_share_directory(pkg_name)

    # #{ uav_name

    uav_name = LaunchConfiguration('uav_name')

    ld.add_action(DeclareLaunchArgument(
        'uav_name',
        default_value=os.getenv('UAV_NAME', 'uav1'),
        description='The uav name used for namespacing.',
    ))

    # #} end of uav_name

    # #{ use_sim_time

    use_sim_time = LaunchConfiguration('use_sim_time')

    ld.add_action(DeclareLaunchArgument(
        'use_sim_time',
        default_value=os.getenv('USE_SIM_TIME', "false"),
        description="Should the node subscribe to sim time?",
    ))

    # #} end of use_sim_time

    ld.add_action(Node(
        package=pkg_name,
        executable='errorgraph_viewer',
        namespace=uav_name,
        name='errorgraph_viewer',
        output='screen',

        parameters=[
            {'config': this_pkg_path + '/config/errorgraph_viewer.yaml'},
            {'use_sim_time': use_sim_time},
        ],

        remappings=[
            ('~/in/errorgraph', 'diagnostics_manager/errorgraph'),
        ],
    ))

    return ld
