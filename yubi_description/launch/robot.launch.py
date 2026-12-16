"""The floating rig with YUBI grippers (robot yubi_floating): included by sim_minimal.launch.py (sobits_sim_worlds
sim_launch) with simulator:=<sim>, or alone (simulator:=mock: mock hardware, grippers fixed to world; the real
servos are not wired yet). Teleoperation is sobits_teleop's (robot_name:=yubi_floating): it publishes the pose targets
<ns>/hand_<side>/pose_target and <ns>/head_camera/pose_target (geometry_msgs/PoseStamped, base_footprint) and the
finger trajectories. Description, finger controllers and cameras follow config/yubi_floating.robot.yaml.

- mujoco: each gripper (the exported end effector of yubi_model, mujoco_robot and its other side) and the head
  camera are entities <ns>_hand_<side> / <ns>_head_camera of the running mujoco_sim_server with a pose drive (its
  clamped PD wrench every physics step; the head camera, a mocap body, is set to its target). The server publishes
  base_footprint -> root on TF; the controller_manager runs here with one SimEntitySystem per gripper.
- isaac: the same entities in the Isaac runner (urdf2usd_ros scripts/isaac_sim.py, /isaac_sim): the grippers' USDs
  (isaac_robot and its other side) with their in-process ros2_control and H.264 graphs off, the head camera from
  <asset_root>/usd/sensors/head_camera; the runner serves the same pose drive, joint topics and TF.
- gz: the rig is one model (the URDF with the roots' floating joints dropped: sim_launch.gz_free_links) with
  gz_ros2_control and sobits_sim_worlds' pose drive system (the same drive, TF base_footprint -> root); cameras bridged.
base_footprint is the Quest data frame, at robot_coords_* in the world.
"""
import json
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
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from sobits_robot_descriptor import load_file
import xacro
import yaml

# ---- the hand: everything below this block is the same in every hand package's rig launch
PACKAGE = 'yubi_description'
HAND = 'yubi'
HAND_ARGS = [('yubi_model', 'lab', 'YUBI build: lab | official')]
# simulator -> the rig xacro's hardware
HARDWARE = {'mujoco': 'mujoco', 'isaac': 'isaac', 'gz': 'gz', 'mock': 'mock'}
SIMULATOR = ('mock', 'mujoco | isaac | gz | mock (grippers fixed to world, no head camera)')
ROOT = '{}_mount_link'  # the free root of a side


def hand_xacro_args(a):
    return {'variant': a['yubi_model']}


def hand_descriptor_args(a):
    return {'variant': a['yubi_model']}


def hand_export(a, side):
    """Directory of the exported gripper of one side under <asset_root>/<mjcf|usd>/end_effectors."""
    return f'{HAND}_{side}' if a['yubi_model'] == 'lab' else f'{HAND}_{a["yubi_model"]}_{side}'


# Isaac renders the fisheye in a circle of the image width; the real ELP frame is filled to its corners, so the USD
# renders this size on color_full with the principal point at its centre (urdf2usd_ros config/yubi.yaml)
CAM_RENDER = (816, 612)


def hand_isaac_nodes(a, ns, sides):
    """Isaac: crop the calibrated 640x480 frame back onto color (as sobit_home_bringup does)."""
    with open(os.path.join(get_package_share_directory(PACKAGE), 'config', 'elp_fisheye_640x480.yaml')) as f:
        info = yaml.safe_load(f)
    k, (w, h) = info['camera_matrix']['data'], CAM_RENDER
    crop = {'offset_x': math.floor(w / 2 - k[2] + 0.5), 'offset_y': math.floor(h / 2 - k[5] + 0.5),
            'width': info['image_width'], 'height': info['image_height']}
    cam = f'/{ns}/hand_{{}}_camera/'
    return [Node(package='image_proc', executable='crop_decimate_node', name=f'hand_{side}_camera_crop', namespace=ns,
                 output='log',
                 remappings=[('in/image_raw', cam.format(side) + 'color_full/image_raw'),
                             ('in/camera_info', cam.format(side) + 'color_full/camera_info'),
                             ('out/image_raw', cam.format(side) + 'color/image_raw'),
                             ('out/camera_info', cam.format(side) + 'color/camera_info')],
                 parameters=[{'use_sim_time': True, **crop, 'image_transport': 'raw'}])
            for side in sides]


def hand_gz_cameras(a, ns, sides):
    """Gazebo: the wide-angle cameras publish a pinhole camera_info and ignore gz_frame_id (gz-sensors 8.3.0): only
    their image is bridged, and camera_info_from_file republishes it with the ELP calibration and optical frame."""
    cams = [f'hand_{side}_camera' for side in sides]
    return cams, [
        Node(package='sobit_home_bringup', executable='camera_info_from_file.py', name=f'{c}_info', namespace=ns,
             output='log',
             remappings=[('image_in', f'/{ns}/{c}/color_gz/image_raw'), ('image', f'/{ns}/{c}/color/image_raw'),
                         ('camera_info', f'/{ns}/{c}/color/camera_info')],
             parameters=[{'use_sim_time': True, 'frame_id': f'{c}_optical_frame',
                          'camera_info_url': f'package://{PACKAGE}/config/elp_fisheye_640x480.yaml'}])
        for c in cams]
# ----


SIDES = ('left', 'right')
# Hand roots at spawn, in base_footprint: in front of the operator at chest height (they hold there until a target)
SPAWN = {'left': (0.35, 0.2, 1.0), 'right': (0.35, -0.2, 1.0), 'head': (0.0, 0.0, 1.5)}
HEAD_CAMERA = '''<mujoco model="head_camera"><worldbody><body name="head_camera_link" mocap="true">
  <camera name="head_camera" quat="-0.5 -0.5 0.5 0.5" fovy="77.4022" resolution="1280 720"/>
</body></worldbody></mujoco>'''
# Server parameters of the pose drive and the Isaac graphs off: the in-process controller_manager (SimEntitySystem
# replaces it) and Isaac's H.264 stream (the republishers below send JPEG on that topic)
DRIVE_PARAMS = {'mujoco': 'mujoco_plugins.pose_drives.', 'isaac': 'pose_drives.'}
SIMS = ('mujoco', 'isaac', 'gz')  # gz: the drive is in the model (floating_rig.gazebo.xacro)
ISAAC_GRAPHS_OFF = 'ROS2_Control,HelperCompressed'
ARGS = [
    ('robot_name', f'{HAND}_floating', 'Namespace (the Quest app profile "End effector only" of this hand)'),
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
    ('isaac_robot', '', 'isaac: exported hand USD of one side (sim_minimal: robot_arguments.isaac_robot_usd)'),
] + HAND_ARGS


def controllers_yaml(desc, use_sim_time):
    """Finger controllers of the descriptor's groups and the joint_state_broadcaster."""
    # enforce_command_limits: ros2_control clamps the finger commands to the URDF range and velocity, the same in every
    # simulator (MuJoCo has no joint velocity limit of its own)
    cm = {'update_rate': 100, 'use_sim_time': use_sim_time, 'enforce_command_limits': True,
          'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'}}
    out = {}
    for g in desc.groups:
        cm[g.controller] = {'type': 'joint_trajectory_controller/JointTrajectoryController'}
        out[f'/**/{g.controller}'] = {'ros__parameters': {
            'joints': list(g.joints), 'command_interfaces': ['position'],
            'state_interfaces': ['position', 'velocity'], 'allow_partial_joints_goal': True}}
    out['/**/controller_manager'] = {'ros__parameters': cm}
    f = tempfile.NamedTemporaryFile('w', prefix='floating_rig_', suffix='.yaml', delete=False)
    yaml.safe_dump(out, f)
    f.close()
    return f.name, ['joint_state_broadcaster'] + [g.controller for g in desc.groups]


def root_offset(path):
    """Position of the hand root in its exported file (it sits above the file origin): MJCF first body / USD
    manifest articulation_root_in_file (row-major, translation in the last row)."""
    if path.endswith('.xml'):
        body = parse_xml(path).getroot().find('worldbody/body')
        return [float(v) for v in (body.get('pos') or '0 0 0').split()]
    with open(os.path.splitext(path)[0] + '.manifest.json') as f:
        return [float(v) for v in json.load(f)['articulation_root_in_file'][3][:3]]


def tcp_yaw(urdf, root, tcp):
    """Yaw of the TCP's approach axis (x) in the hand root, from the URDF joint origins between them."""
    from xml.etree.ElementTree import fromstring
    joints = {j.find('child').get('link'): j for j in fromstring(urdf).findall('joint')}
    R, link = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]], tcp
    while link != root:
        j = joints[link]
        o = j.find('origin')
        r, p, y = (float(v) for v in ((o.get('rpy') if o is not None else None) or '0 0 0').split())
        cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
        J = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
             [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]]
        R = [[sum(J[i][k] * R[k][c] for k in range(3)) for c in range(3)] for i in range(3)]
        link = j.find('parent').get('link')
    return math.atan2(R[1][0], R[0][0])


def spawn(sim, ns, name, uri, xyz, yaw, params):
    # Isaac: no delete on exit (a delete reloads the world there); sim_minimal reloads it before the next spawn
    return Node(package='sobits_sim_worlds', executable='sim_entity.py', name=f'sim_entity_{name}', output='screen',
                arguments=['--sim', sim, '--name', name, '--uri', uri, '--pose', *[str(v) for v in xyz], str(yaw),
                           '--namespace', f'/{ns}', '--timeout', '60', *(['--no-delete'] if sim == 'isaac' else [])]
                + [x for k, v in params.items() for x in ('--param', f'{k}:={v}')])


def launch_setup(context):
    a = dict(context.launch_configurations)
    ns, simulator = a['robot_name'], a['simulator']
    if simulator not in HARDWARE:
        raise RuntimeError(f"{HAND}_floating: simulator:={simulator} is not supported (yet): "
                           f"{' | '.join(HARDWARE)}")
    sim = simulator in SIMS
    hands = {s: a[f'hand_{s}_type'] for s in SIDES}
    sides = [s for s in SIDES if hands[s] != 'none']
    head = sim and a['head_camera'] == 'true'
    share = get_package_share_directory(PACKAGE)
    desc = load_file(os.path.join(share, 'config', f'{HAND}_floating.robot.yaml'),
                     args={**{f'hand_{s}_type': hands[s] for s in SIDES}, 'head_camera': str(head).lower(),
                           **hand_descriptor_args(a)})
    x, y, z, yaw = (float(a[k]) for k in ('robot_coords_x', 'robot_coords_y', 'robot_coords_z', 'robot_coords_Y'))
    yaml_path, controllers = controllers_yaml(desc, sim)
    xargs = {'hardware': HARDWARE[simulator], 'namespace': ns, 'hand_left_type': hands['left'],
             'hand_right_type': hands['right'], 'head_camera': str(head).lower(), 'world_xyz': f'{x} {y} {z}',
             'world_yaw': str(yaw), **hand_xacro_args(a)}
    if simulator == 'gz':
        drive_args = ('drive_frequency', 'drive_max_force', 'drive_max_torque')
        xargs.update(controllers_yaml=yaml_path, **{k: a[k] for k in drive_args})
    description = xacro.process_file(os.path.join(share, 'urdf', f'{HAND}_floating.urdf.xacro'),
                                     mappings=xargs).toxml()

    actions = [Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns, output='log',
                    parameters=[{'robot_description': ParameterValue(description, value_type=str),
                                 'use_sim_time': sim}])]
    if sim:
        # base_footprint in the world: the frame of the pose targets
        c, s = math.cos(yaw / 2), math.sin(yaw / 2)
        frame = f'{x} {y} {z} {c} 0 0 {s}'

        # each hand turned so its TCP starts facing base_footprint's x (the operator's forward), whatever the
        # hand's own frame (EN02-OP: TCP at +-90 deg in its root)
        tcps = {e.name: e.ee_link for e in desc.ee}
        hand_yaw = {side: yaw - tcp_yaw(description, ROOT.format(side), tcps[side]) for side in sides}

        def world(p):
            return (x + math.cos(yaw) * p[0] - math.sin(yaw) * p[1], y + math.sin(yaw) * p[0] + math.cos(yaw) * p[1],
                    z + p[2])

        def drive(name, topic):
            p = f'{DRIVE_PARAMS[simulator]}{name}.'
            return {p + 'topic': topic, p + 'frame_pose': frame, p + 'tf_frame': 'base_footprint',
                    p + 'frequency': a['drive_frequency'], p + 'max_force': a['drive_max_force'],
                    p + 'max_torque': a['drive_max_torque']}

    if simulator == 'gz':
        from sobits_sim_worlds.sim_launch import gz_free_links
        poses = {ROOT.format(side): (*world(SPAWN[side]), hand_yaw[side]) for side in sides}
        if head:
            poses['head_camera_link'] = (*world(SPAWN['head']), yaw)
        image_only, nodes = hand_gz_cameras(a, ns, sides)
        bridged = [c.name for c in desc.cameras if c.name not in image_only]
        actions += [
            Node(package='ros_gz_sim', executable='create', output='log',
                 arguments=['-file', gz_free_links(description, poses), '-name', ns]),
            # deletes the model on exit
            Node(package='sobits_sim_worlds', executable='sim_entity.py', name=f'sim_entity_{ns}', output='screen',
                 arguments=['--sim', 'gz', '--name', ns]),
            Node(package='ros_gz_bridge', executable='parameter_bridge', namespace=ns, output='log',
                 arguments=[f'/{ns}/{c}/{t}' for c in bridged
                            for t in ('color@sensor_msgs/msg/Image[gz.msgs.Image',
                                      'camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo')]
                 + [f'/{ns}/{c}/color@sensor_msgs/msg/Image[gz.msgs.Image' for c in image_only],
                 remappings=[r for c in bridged for r in ((f'/{ns}/{c}/color', f'/{ns}/{c}/color/image_raw'),
                                                          (f'/{ns}/{c}/camera_info', f'/{ns}/{c}/color/camera_info'))]
                 + [(f'/{ns}/{c}/color', f'/{ns}/{c}/color_gz/image_raw') for c in image_only],
                 parameters=[{'use_sim_time': True}]),
            *nodes,
        ]
    elif sim:
        mujoco = simulator == 'mujoco'
        first = a['mujoco_robot' if mujoco else 'isaac_robot']
        if not os.path.isfile(first):
            raise RuntimeError(f"{simulator} hand not found: '{first}'")
        # the exports of both sides sit next to each other: <root>/<fmt>/end_effectors/<hand>_<side>/<hand>.<ext>
        exports = os.path.dirname(os.path.dirname(first))
        extra = {} if mujoco else {'graphs_off': ISAAC_GRAPHS_OFF}
        for side in sides:
            path = os.path.join(exports, hand_export(a, side), os.path.basename(first))
            offset = root_offset(path)
            at = world(SPAWN[side])
            name = f'{ns}_hand_{side}'
            if mujoco:  # colour only
                extra = {f'mujoco_plugins.cameras.{name}/hand_{side}_camera.depth_topic': ''}
            h = hand_yaw[side]  # the root offset in the file turns with the hand
            off = (math.cos(h) * offset[0] - math.sin(h) * offset[1], math.sin(h) * offset[0] + math.cos(h) * offset[1],
                   offset[2])
            actions.append(spawn(simulator, ns, name, path, [at[i] - off[i] for i in range(3)], h,
                                 {**drive(name, f'hand_{side}/pose_target'), **extra}))
        if head:
            name = f'{ns}_head_camera'
            if mujoco:
                f = tempfile.NamedTemporaryFile('w', prefix='floating_rig_head_', suffix='.xml', delete=False)
                f.write(HEAD_CAMERA)
                f.close()
                uri, cam = f.name, f'mujoco_plugins.cameras.{name}/head_camera.'
                extra = {cam + 'frame_name': 'head_camera_color_optical_frame', cam + 'depth_topic': ''}
            else:  # exported once by urdf2usd_ros scripts/export_camera.py
                uri = os.path.join(os.path.dirname(exports), 'sensors', 'head_camera', 'head_camera.usda')
            actions.append(spawn(simulator, ns, name, uri, world(SPAWN['head']), yaw,
                                 {**drive(name, 'head_camera/pose_target'), **extra}))
    # MuJoCo, Isaac: SimEntitySystem attaches to the spawned entities (it waits for them while configuring);
    # Gazebo runs the controller_manager in the model (gz_ros2_control)
    if simulator != 'gz':
        actions.append(Node(package='controller_manager', executable='ros2_control_node', namespace=ns, output='log',
                            parameters=[yaml_path, {'use_sim_time': sim}],
                            remappings=[('controller_manager/robot_description', 'robot_description')]))
    if sim:
        # Isaac's wrist cameras: the crop node's image_transport already sends their JPEG (a republisher doubled it)
        cropped = {f'hand_{side}_camera' for side in sides} if simulator == 'isaac' else set()
        actions += [
            Node(package='image_transport', executable='republish', name=f'{cam.name}_compressed', namespace=ns,
                 output='log',
                 remappings=[('in', f'/{ns}/{cam.color.compressed_topic.rsplit("/", 1)[0]}'),
                             ('out/compressed', f'/{ns}/{cam.color.compressed_topic}')],
                 parameters=[{'use_sim_time': True, 'in_transport': 'raw', 'out_transport': 'compressed'}])
            for cam in desc.cameras if cam.name not in cropped
        ]
        if simulator == 'isaac':
            actions += hand_isaac_nodes(a, ns, sides)
    # A cold Isaac stalls /clock while it first renders the cameras, and the loading waits for the control loop
    spawner = Node(package='controller_manager', executable='spawner', namespace=ns, output='screen',
                   arguments=controllers + ['-c', f'/{ns}/controller_manager', '--controller-manager-timeout', '120',
                                            '--service-call-timeout', '60', '--switch-timeout', '60'],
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
