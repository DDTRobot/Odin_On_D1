"""Robot-specific paths and interfaces; no ROS imports or hardware side effects."""

import os
import re
from dataclasses import dataclass
from pathlib import Path

import yaml


def d1_namespace():
    """Match user_command.launch.py's serial-derived namespace and PC fallback."""
    try:
        suffix = Path('/proc/device-tree/serial-number').read_text().strip().replace('\x00', '')[6:]
        return 'd1' + suffix
    except (OSError, UnicodeError):
        return 'd1'


@dataclass(frozen=True)
class RobotRuntime:
    repo_root: str
    robot: str = 'sw01'
    namespace: str = ''
    domain: str = '98'
    map_frame: str = 'map'
    base_frame: str = 'base_link'
    odom_topic: str = '/odin1/odometry'
    cmd_vel_topic: str = '/cmd_vel'
    image_topic: str = '/odin1/image/compressed'
    planners: tuple = ('neupan', 'sru')
    sensor_frame: str = 'odin1_base_link'
    cloud_topic: str = '/odin1/cloud_slam'
    min_height: float = -0.4
    max_height: float = 0.3
    # Live mapping can use a different reference than the navigation stack.
    # D1 Odin clouds are already expressed in `odom`, while height slicing must
    # use the real sensor frame `imu`; `odin1_base_link`/`map` only exist when
    # the full navigation stack and localization are running.
    mapping_height_frame: str = 'odin1_base_link'
    mapping_map_frame: str = 'map'

    @classmethod
    def resolve(cls, repo_root, robot=None, namespace=None):
        robot = robot or os.environ.get('ONS2_ROBOT', 'sw01')
        if robot not in ('d1', 'sw01'):
            raise ValueError('Unsupported web-console robot: ' + robot)
        # The two variants share the D1 bridge, actions and tmux session.
        variant = os.environ.get('D1_VARIANT', 'd1') if robot == 'd1' else robot
        if robot == 'd1' and variant not in ('d1', 'd1h'):
            raise ValueError('D1_VARIANT must be d1 or d1h')
        profile_file = Path(repo_root) / 'robots' / variant / 'robot.yaml'
        if variant == 'd1h' and not profile_file.is_file():
            raise FileNotFoundError(profile_file)
        profile = yaml.safe_load(profile_file.read_text()) if profile_file.is_file() else {}
        profile = profile or {}
        frames, topics = profile.get('frames', {}), profile.get('topics', {})
        native = profile.get('bridge', {}).get('native', {})
        if robot == 'd1':
            namespace = (namespace if namespace is not None else
                         os.environ.get('D1_CHASSIS_NAMESPACE') or native.get('namespace') or d1_namespace())
            namespace = namespace.strip('/')
            if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*', namespace):
                raise ValueError('Invalid D1 chassis namespace: ' + namespace)
        else:
            namespace = ''
        domain = os.environ.get('ROS_DOMAIN_ID', '0' if robot == 'd1' else '98')
        if not domain.isdigit() or not 0 <= int(domain) <= 232:
            raise ValueError('ROS_DOMAIN_ID must be an integer in [0, 232]')
        backends = profile.get('local_planner', {}).get('backends', {})
        # D1 currently has only a verified NeuPAN integration. Never offer SW01 SRU weights.
        planners = ('neupan',) if robot == 'd1' else (
            tuple(p for p in ('neupan', 'sru') if p in backends) if backends else ('neupan', 'sru'))
        navigation = profile.get('navigation', {})
        map_frame = frames.get('map', 'map')
        sensor_frame = frames.get('sensor', 'odin1_base_link')
        mapping = profile.get('mapping', {})
        mapping_height_frame = mapping.get(
            'height_frame', 'imu' if robot == 'd1' else sensor_frame)
        mapping_map_frame = mapping.get(
            'map_frame', frames.get('odom', 'odom') if robot == 'd1' else map_frame)
        return cls(
            repo_root=str(Path(repo_root).resolve()),
            robot=robot,
            namespace=namespace,
            domain=domain,
            map_frame=map_frame,
            base_frame=frames.get('base', 'base_link'),
            odom_topic=topics.get('odom', '/odin1/odometry'),
            cmd_vel_topic=topics.get('cmd_vel', '/cmd_vel'),
            image_topic='/odin1/image/compressed',
            planners=planners,
            sensor_frame=sensor_frame,
            cloud_topic=topics.get('cloud', '/odin1/cloud_slam'),
            min_height=float(navigation.get('min_height', -0.4)),
            max_height=float(navigation.get('max_height', 0.3)),
            mapping_height_frame=mapping_height_frame,
            mapping_map_frame=mapping_map_frame,
        )

    @property
    def workspace(self):
        return 'ddt_ws' if self.robot == 'd1' else 'ros2_ws'

    @property
    def distro(self):
        return 'humble' if self.robot == 'd1' else 'jazzy'

    @property
    def setup_file(self):
        parts = ('ddt_ws', 'setup.bash') if self.robot == 'd1' else ('ros2_ws', 'install', 'setup.bash')
        return os.path.join(self.repo_root, *parts)

    @property
    def session(self):
        return 'ons2_' + self.robot

    @property
    def bag_session(self):
        return 'ons2_d1_bag' if self.robot == 'd1' else 'ons2_bag'

    @property
    def maps_dir(self):
        return os.path.join(self.repo_root, self.workspace, 'src', 'map_planner', 'maps')

    @property
    def bag_root(self):
        return os.environ.get('ONS2_BAG_ROOT', os.path.expanduser('~/' + self.robot + '_bag_recordings'))

    @property
    def chassis_enable_service(self):
        return '/' + self.namespace + '/user_command_node/enable' if self.robot == 'd1' else ''

    @property
    def chassis_state_topic(self):
        return '/' + self.namespace + '/user_command_node/motion_enabled' if self.robot == 'd1' else ''

    def snapshot(self):
        return {'robot': self.robot, 'workspace': self.workspace, 'ros_distro': self.distro,
                'namespace': self.namespace, 'ros_domain_id': self.domain,
                'session': self.session, 'bag_root': self.bag_root,
                'chassis_enable_service': self.chassis_enable_service,
                'mapping': {'cloud_topic': self.cloud_topic,
                            'height_frame': self.mapping_height_frame,
                            'map_frame': self.mapping_map_frame,
                            'min_height': self.min_height,
                            'max_height': self.max_height}}
