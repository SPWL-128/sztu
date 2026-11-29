#!/usr/bin/env python3
"""Exercise ROS launch argument scopes without starting robot processes.

Run after sourcing /opt/ros/humble/setup.bash.
"""
import importlib.util
from pathlib import Path

from launch import LaunchDescription, LaunchDescriptionSource, LaunchService
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration


def check(rviz, localization):
    path = Path(__file__).resolve().parents[1] / 'src/quadruped_navigation/launch/navigation.launch.py'
    spec = importlib.util.spec_from_file_location('navigation_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    observed = []

    def record(context, label):
        observed.append((label, context.launch_configurations.get('rviz')))
        return []

    def child_source(location):
        actions = []
        if 'fast_lio_localization' in location:
            actions = [
                DeclareLaunchArgument('rviz', default_value='true'),
                OpaqueFunction(function=lambda context: record(context, 'localization')),
            ]
        return LaunchDescriptionSource(LaunchDescription(actions))

    def fake_node(**kwargs):
        return OpaqueFunction(
            function=lambda context: record(context, kwargs['package']),
            condition=kwargs.get('condition'),
        )

    module.get_package_share_directory = lambda package: '/test/' + package
    module.PythonLaunchDescriptionSource = child_source
    module.Node = fake_node
    description = LaunchDescription([
        SetLaunchConfiguration('map_path', '/test/map.pcd'),
        SetLaunchConfiguration('rviz', rviz),
        SetLaunchConfiguration('localization', localization),
        *module.generate_launch_description().entities,
        OpaqueFunction(function=lambda context: record(context, 'parent')),
    ])
    service = LaunchService()
    service.include_launch_description(description)
    assert service.run() == 0
    assert ('parent', rviz) in observed, observed
    assert any(label == 'rviz2' for label, _ in observed) == (rviz == 'true'), observed
    assert ('localization', 'false') in observed if localization == 'true' else all(
        label != 'localization' for label, _ in observed
    ), observed
    print(f'PASS: rviz={rviz}, localization={localization}')


if __name__ == '__main__':
    for rviz in ('true', 'false'):
        for localization in ('true', 'false'):
            check(rviz, localization)
