"""The floating rig with YUBI grippers (robot floating_ee): included by sim_minimal.launch.py (sobits_sim_worlds
sim_launch) with simulator:=<sim>, or alone (simulator:=mock: mock hardware, grippers fixed to world; the real
servos are not wired yet). Teleoperation is sobits_teleop's (robot_name:=floating_ee): it publishes the pose targets
<ns>/hand_<side>/pose_target and <ns>/head_camera/pose_target (geometry_msgs/PoseStamped, base_footprint) and the
finger trajectories. Description, finger controllers and cameras follow config/yubi_floating.robot.yaml.

- mujoco: each gripper (the exported end effector of yubi_model, mujoco_robot and its other side) and the head
  camera are entities <ns>_hand_<side> / <ns>_head_camera of the running mujoco_sim_server with a pose drive (its
  clamped PD wrench every physics step; the head camera, a mocap body, is set to its target). The server publishes
  world -> root on TF; the controller_manager runs here with one MujocoRemoteSystem per gripper.
base_footprint is the Quest data frame, at robot_coords_* in the world.
"""
import math
import os
import tempfile
try:
    from defusedxml.ElementTree import parse as parse_xml
except ImportError:  # our own exported files only
    from xml.etree.ElementTree import parse as parse_xml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from sobits_robot_descriptor import load_file
import yaml

# ---- the hand: everything below this block is the same in every hand package's rig launch
PACKAGE = 'yubi_description'
HAND = 'yubi'
HAND_ARGS = [('yubi_model', 'lab', 'YUBI build: lab | official')]
HARDWARE = {'mujoco': 'mujoco', 'mock': 'mock'}  # simulator -> the rig xacro's hardware
SIMULATOR = ('mock', 'mujoco | mock (grippers fixed to world, no head camera)')


def hand_xacro_args(a):
    return f' variant:={a["yubi_model"]}'


def hand_descriptor_args(a):
    return {'variant': a['yubi_model']}


def hand_export(a, side):
    """Directory of the exported gripper of one side under <asset_root>/mjcf/end_effectors."""
    return f'{HAND}_{side}' if a['yubi_model'] == 'lab' else f'{HAND}_{a["yubi_model"]}_{side}'
# ----


SIDES = ('left', 'right')
# Hand roots at spawn, in base_footprint: in front of the operator at chest height (they hold there until a target)
SPAWN = {'left': (0.35, 0.2, 1.0), 'right': (0.35, -0.2, 1.0), 'head': (0.0, 0.0, 1.5)}
HEAD_CAMERA = '''<mujoco model="head_camera"><worldbody><body name="head_camera_link" mocap="true">
  <camera name="head_camera" quat="-0.5 -0.5 0.5 0.5" fovy="77.4022" resolution="1280 720"/>
</body></worldbody></mujoco>'''
ARGS = [
    ('robot_name', 'floating_ee', 'Namespace (the Quest app profile "End effector only")'),
    ('simulator', *SIMULATOR),
    ('robot_coords_x', '0.0', 'base_footprint (Quest data frame) in the world, x [m]'),
    ('robot_coords_y', '0.0', 'y [m]'),
    ('robot_coords_z', '0.0', 'z [m]'),
    ('robot_coords_Y', '0.0', 'yaw [rad]'),
    ('hand_left_type', HAND, f'{HAND} | none'),
    ('hand_right_type', HAND, f'{HAND} | none'),
    ('head_camera', 'true', 'simulators: head camera following the headset'),
    ('drive_frequency', '10.0', 'pose drive natural frequency [Hz]'),
    ('drive_max_force', '50.0', 'pose drive force limit [N]'),
    ('drive_max_torque', '5.0', 'pose drive torque limit [N m]'),
    ('mujoco_robot', '', 'mujoco: exported hand MJCF of one side (sim_minimal: robot_arguments.mujoco_robot_mjcf)'),
] + HAND_ARGS


def controllers_yaml(desc, use_sim_time):
    """Finger controllers of the descriptor's groups and the joint_state_broadcaster."""
    cm = {'update_rate': 100, 'use_sim_time': use_sim_time,
          'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'}}
    out = {}
    for g in desc.groups:
        cm[g.controller] = {'type': 'joint_trajectory_controller/JointTrajectoryController'}
        out[f'/**/{g.controller}'] = {'ros__parameters': {
            'joints': list(g.joints), 'command_interfaces': ['position'],
            'state_interfaces': ['position', 'velocity'], 'allow_partial_joints_goal': True}}
    out['/**/controller_manager'] = {'ros__parameters': cm}
    f = tempfile.NamedTemporaryFile('w', prefix='floating_ee_', suffix='.yaml', delete=False)
    yaml.safe_dump(out, f)
    f.close()
    return f.name, ['joint_state_broadcaster'] + [g.controller for g in desc.groups]


def root_offset(mjcf):
    """Position of the first body in its MJCF (the exported hand sits above its file origin)."""
    body = parse_xml(mjcf).getroot().find('worldbody/body')
    return [float(v) for v in (body.get('pos') or '0 0 0').split()]


def spawn(ns, name, uri, xyz, params):
    return Node(package='sobits_sim_worlds', executable='sim_entity.py', name=f'sim_entity_{name}', output='screen',
                arguments=['--sim', 'mujoco', '--name', name, '--uri', uri, '--pose', *[str(v) for v in xyz], '0.0',
                           '--namespace', f'/{ns}', '--timeout', '60']
                + [x for k, v in params.items() for x in ('--param', f'{k}:={v}')])


def launch_setup(context):
    a = dict(context.launch_configurations)
    ns, simulator = a['robot_name'], a['simulator']
    if simulator not in HARDWARE:
        raise RuntimeError(f"floating_ee ({HAND}): simulator:={simulator} is not supported (yet): "
                           f"{' | '.join(HARDWARE)}")
    sim = simulator == 'mujoco'
    hands = {s: a[f'hand_{s}_type'] for s in SIDES}
    sides = [s for s in SIDES if hands[s] != 'none']
    head = sim and a['head_camera'] == 'true'
    share = get_package_share_directory(PACKAGE)
    desc = load_file(os.path.join(share, 'config', f'{HAND}_floating.robot.yaml'),
                     args={**{f'hand_{s}_type': hands[s] for s in SIDES}, 'head_camera': str(head).lower(),
                           **hand_descriptor_args(a)})
    x, y, z, yaw = (float(a[k]) for k in ('robot_coords_x', 'robot_coords_y', 'robot_coords_z', 'robot_coords_Y'))
    xargs = (f' hardware:={HARDWARE[simulator]} namespace:={ns} hand_left_type:={hands["left"]}'
             f' hand_right_type:={hands["right"]} head_camera:={str(head).lower()}'
             f' world_xyz:="{x} {y} {z}" world_yaw:={yaw}' + hand_xacro_args(a))
    description = ParameterValue(Command(['xacro ', os.path.join(share, 'urdf', f'{HAND}_floating.urdf.xacro'), xargs]),
                                 value_type=str)
    yaml_path, controllers = controllers_yaml(desc, sim)

    actions = [Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns, output='log',
                    parameters=[{'robot_description': description, 'use_sim_time': sim}])]
    if sim:
        # base_footprint in the world: the frame of the pose targets
        c, s = math.cos(yaw / 2), math.sin(yaw / 2)
        frame = f'{x} {y} {z} {c} 0 0 {s}'

        def world(p):
            return (x + math.cos(yaw) * p[0] - math.sin(yaw) * p[1], y + math.sin(yaw) * p[0] + math.cos(yaw) * p[1],
                    z + p[2])

        def drive(name, topic):
            p = f'mujoco_plugins.pose_drives.{name}.'
            return {p + 'topic': topic, p + 'frame_pose': frame, p + 'frequency': a['drive_frequency'],
                    p + 'max_force': a['drive_max_force'], p + 'max_torque': a['drive_max_torque']}

        first = a['mujoco_robot']
        if not os.path.isfile(first):
            raise RuntimeError(f"MuJoCo hand not found: '{first}'")
        for side in sides:
            # the other side's export sits next to the given one: <root>/mjcf/end_effectors/<hand>_<side>/<hand>.xml
            mjcf = os.path.join(os.path.dirname(os.path.dirname(first)), hand_export(a, side), os.path.basename(first))
            offset = root_offset(mjcf)
            at = world(SPAWN[side])
            depth = {f'mujoco_plugins.cameras.{ns}_hand_{side}/hand_{side}_camera.depth_topic': ''}  # colour only
            actions.append(spawn(ns, f'{ns}_hand_{side}', mjcf, [at[i] - offset[i] for i in range(3)],
                                 {**drive(f'{ns}_hand_{side}', f'hand_{side}/pose_target'), **depth}))
        if head:
            f = tempfile.NamedTemporaryFile('w', prefix='floating_ee_head_', suffix='.xml', delete=False)
            f.write(HEAD_CAMERA)
            f.close()
            cam = f'mujoco_plugins.cameras.{ns}_head_camera/head_camera.'
            actions.append(spawn(ns, f'{ns}_head_camera', f.name, world(SPAWN['head']),
                                 {**drive(f'{ns}_head_camera', 'head_camera/pose_target'),
                                  cam + 'frame_name': 'head_camera_color_optical_frame', cam + 'depth_topic': ''}))
    # MuJoCo: MujocoRemoteSystem attaches to the spawned entities (it waits for them while configuring)
    actions.append(Node(package='controller_manager', executable='ros2_control_node', namespace=ns, output='log',
                        parameters=[yaml_path, {'use_sim_time': sim}],
                        remappings=[('controller_manager/robot_description', 'robot_description')]))
    if sim:
        actions += [
            Node(package='image_transport', executable='republish', name=f'{cam.name}_compressed', namespace=ns,
                 output='log',
                 remappings=[('in', f'/{ns}/{cam.color.compressed_topic.rsplit("/", 1)[0]}'),
                             ('out/compressed', f'/{ns}/{cam.color.compressed_topic}')],
                 parameters=[{'use_sim_time': True, 'in_transport': 'raw', 'out_transport': 'compressed'}])
            for cam in desc.cameras
        ]
    spawner = Node(package='controller_manager', executable='spawner', namespace=ns, output='screen',
                   arguments=controllers + ['-c', f'/{ns}/controller_manager', '--controller-manager-timeout', '120'],
                   parameters=[{'use_sim_time': sim}])
    if sim:
        from sobits_sim_worlds.sim_launch import wait_hardware_active
        wait = wait_hardware_active(ns)
        actions += [wait, RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=[spawner]))]
    else:
        actions.append(spawner)
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in ARGS]
                             + [OpaqueFunction(function=launch_setup)])
