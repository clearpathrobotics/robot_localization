#!/usr/bin/env python3
# Copyright 2026 Clearpath Robotics
# SPDX-License-Identifier: BSD-3-Clause

"""Exercise TF and state validation through real filter processes."""

import sys

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from launch_testing.legacy import LaunchTestService


def generate_launch_description():
    cases = {
        'default': {},
        'explicit_false': {'invert_tf': False},
        'inverse': {'invert_tf': True},
        'no_tf': {'invert_tf': True, 'publish_tf': False},
        'map_default': {'world_is_map': True},
        'map_inverse': {'world_is_map': True, 'invert_tf': True},
        'guard_default': {'guard_case': True},
        'guard_limited': {'guard_case': True, 'max_state_delta': [0.5] + [1.0e300] * 14},
        # A zero limit on an always-zero acceleration tests >= rather than >.
        'guard_equal': {'guard_case': True, 'max_state_delta': [1.0e300] * 14 + [0.0]},
        'guard_bad_length': {'guard_case': True, 'max_state_delta': [0.001]},
        'guard_nonfinite': {'guard_case': True},
        'guard_infinity': {'guard_case': True},
        'guard_cycle': {'guard_case': True, 'max_state_delta': [0.5] + [1.0e300] * 14},
        'guard_cycle_control': {'guard_case': True},
        'guard_covariance': {
            'guard_case': True, 'sensor_timeout': 0.5, 'publish_acceleration': True,
            'process_noise_covariance': [0.01] * 14 + [float('nan')],
        },
    }
    nodes = []
    for name, options in cases.items():
        options = dict(options)
        world_is_map = options.pop('world_is_map', False)
        guard_case = options.pop('guard_case', False)
        frame = name + ('_map' if world_is_map else '_odom')
        config = ([True] + [False] * 14 if guard_case else
                  [True, True, True, False, False, True] + [False] * 9)
        params = {
            'frequency': 40.0,
            'sensor_timeout': 120.0,
            'permit_corrected_publication': True,
            'print_diagnostics': False,
            'odom0': '/' + name + '/input',
            'odom0_config': config,
            'map_frame': name + '_map',
            'odom_frame': name + '_odom',
            'base_link_frame': name + '_base',
            'world_frame': frame,
        }
        if guard_case:
            params['publish_tf'] = False
        params.update(options)
        nodes.append(Node(
            package='robot_localization', executable='ekf_node',
            namespace=name, name='filter', output='screen', parameters=[params]))
    return LaunchDescription(nodes)


def main(argv=sys.argv[1:]):
    launch_description = generate_launch_description()
    executable = ExecuteProcess(
        cmd=[get_package_prefix('robot_localization') +
             '/lib/robot_localization/test_filter_tf_state_parity'], output='screen')
    launch_test = LaunchTestService()
    launch_test.add_test_action(launch_description, executable)
    launch_service = LaunchService(argv=argv)
    launch_service.include_launch_description(launch_description)
    return launch_test.run(launch_service)


if __name__ == '__main__':
    sys.exit(main())