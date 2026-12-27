"""Write the MoveIt parameters of the LWA 4P to a ROS parameter file for the backend tests."""

import sys

from moveit_configs_utils import MoveItConfigsBuilder
import yaml


def main():
    """Write the MoveIt parameters skill_server.launch.py gives the server to the file argv[1]."""
    moveit_config = MoveItConfigsBuilder(
        'lwa4p', package_name='lwa4p_moveit_config').to_moveit_configs()
    parameters = {}
    # On mock hardware move_group has the same robot description, which the server copies.
    for group in (
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.robot_description_kinematics,
        moveit_config.joint_limits,
        moveit_config.planning_pipelines,
    ):
        parameters.update(group)
    with open(sys.argv[1], 'w') as output:
        yaml.safe_dump({'/**': {'ros__parameters': parameters}}, output)


if __name__ == '__main__':
    main()
