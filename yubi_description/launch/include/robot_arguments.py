"""The floating rig with YUBI grippers (yubi_floating) for sobits_sim_worlds.sim_launch (sim_minimal): the grippers and
a head camera posed by the simulator's pose drive, no robot body. The arguments every robot shares (robot_name,
world, spawn pose, asset_root, ...) come from sim_launch.common_arguments; robot.launch.py is this package's."""
import os

from launch.actions import DeclareLaunchArgument

ROBOT_NAME = 'yubi_floating'
BRINGUP_PACKAGE = 'yubi_description'
ENABLE_TF_PREFIX = 'false'
ROBOT_COORDS_Z = '0.0'
ISAAC_SPAWNS_ITSELF = True  # robot.launch.py spawns the grippers and the head camera (sim_launch)
HAND = 'yubi'


def module_arguments(sim):
    args = [
        DeclareLaunchArgument('hand_left_type', default_value=HAND, choices=[HAND, 'none'],
                              description='Left gripper: yubi | none'),
        DeclareLaunchArgument('hand_right_type', default_value=HAND, choices=[HAND, 'none'],
                              description='Right gripper: yubi | none'),
        DeclareLaunchArgument('yubi_model', default_value='lab', choices=['lab', 'official'],
                              description='YUBI build: lab | official'),
    ]
    if sim != 'real':
        args += [
            DeclareLaunchArgument('head_camera', default_value='true', choices=['true', 'false'],
                                  description='Head camera following the headset'),
            DeclareLaunchArgument('drive_frequency', default_value='10.0',
                                  description='Pose drive: natural frequency [Hz] (critically damped)'),
            DeclareLaunchArgument('drive_max_force', default_value='50.0',
                                  description='Pose drive: force limit [N] (gravity compensated on top)'),
            DeclareLaunchArgument('drive_max_torque', default_value='5.0',
                                  description='Pose drive: torque limit [N m]'),
        ]
    return args


def _gripper_file(context, root, fmt, ext):
    c = context.launch_configurations
    side = 'left' if c.get('hand_left_type', HAND) != 'none' else 'right'
    model = c.get('yubi_model', 'lab')
    return os.path.join(root, fmt, 'end_effectors', f'{HAND}_{side}' if model == 'lab' else f'{HAND}_{model}_{side}',
                        f'{HAND}.{ext}')


def mujoco_robot_mjcf(context, root):
    """The exported gripper of the first side present; robot.launch.py takes the other side's next to it."""
    return _gripper_file(context, root, 'mjcf', 'xml')


def isaac_robot_usd(context, root):
    """The exported gripper USD of the first side present; robot.launch.py spawns both sides and the head camera."""
    return _gripper_file(context, root, 'usd', 'usd')
