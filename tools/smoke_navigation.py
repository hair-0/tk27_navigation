"""Isolated Nav2 integration with synthetic sensors and optional real SLAM Toolbox.

Run in an explicitly isolated ROS_DOMAIN_ID with ROS_LOCALHOST_ONLY=1.
Launch is a child process, always terminated and reaped.
"""
import argparse
from contextlib import ExitStack, contextmanager
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped, Twist, PoseStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose, NavigateThroughPoses
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from ament_index_python.packages import get_package_share_directory
import yaml


MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class Fixture(Node):
    def __init__(self, mode, odometry, *, toolbox=False):
        super().__init__('fixture', namespace='' if toolbox else 'clean_test')
        self.mode, self.x, self.y, self.yaw = mode, 0., 0., 0.
        self.odometry = odometry
        self.room_half_width = 4.0 if toolbox else 9.95
        self.v, self.w = 0., 0.
        self.last_cmd = 0.
        self.scan = self.create_publisher(LaserScan,'scan',10)
        odom_topic = ('odometry' if toolbox else
                      'tracer/odom' if odometry == 'ekf' else 'odometry/filtered')
        self.odom = self.create_publisher(Odometry, odom_topic, 10)
        self.initial = self.create_publisher(PoseWithCovarianceStamped,'initialpose',10)
        self.create_subscription(Twist,'cmd_vel',self.command,10)
        self.tf = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        self.map_pub = (self.create_publisher(OccupancyGrid, 'map', MAP_QOS)
                        if mode == 'slam' and not toolbox else None)
        tf = TransformStamped()
        tf.header.frame_id='base_link'; tf.child_frame_id='laser'
        tf.transform.rotation.w=1.
        transforms=[tf]
        if self.map_pub:
            tf=TransformStamped(); tf.header.frame_id='map'; tf.child_frame_id='odom'
            tf.transform.rotation.w=1.; transforms.append(tf)
        self.static.sendTransform(transforms)
        self.create_timer(0.05,self.tick)
        self.create_timer(1.,self.initialize)
    def command(self,msg):
        self.v,self.w=msg.linear.x,msg.angular.z
        self.last_cmd=time.monotonic()
    def initialize(self):
        if self.mode == 'mapped':
            msg=PoseWithCovarianceStamped()
            msg.header.frame_id='map'; msg.header.stamp=self.get_clock().now().to_msg()
            msg.pose.pose.orientation.w=1.
            msg.pose.covariance[0]=0.01; msg.pose.covariance[7]=0.01; msg.pose.covariance[35]=0.01
            # Publish only before movement begins.
            if abs(self.x)+abs(self.y)<0.001: self.initial.publish(msg)
        if self.map_pub:
            msg=OccupancyGrid(); msg.header.frame_id='map'
            msg.header.stamp=self.get_clock().now().to_msg()
            msg.info.resolution=0.05; msg.info.width=400; msg.info.height=400
            msg.info.origin.position.x=-10.; msg.info.origin.position.y=-10.
            msg.info.origin.orientation.w=1.; msg.data=[0]*160000
            self.map_pub.publish(msg)
    def tick(self):
        if time.monotonic()-self.last_cmd > 0.5: self.v=self.w=0.
        self.yaw += self.w*0.05
        self.x += self.v*math.cos(self.yaw)*0.05
        self.y += self.v*math.sin(self.yaw)*0.05
        stamp=self.get_clock().now().to_msg()
        tf=TransformStamped(); tf.header.stamp=stamp; tf.header.frame_id='odom'
        tf.child_frame_id='base_link'; tf.transform.translation.x=self.x; tf.transform.translation.y=self.y
        tf.transform.rotation.z=math.sin(self.yaw/2); tf.transform.rotation.w=math.cos(self.yaw/2)
        if self.odometry == 'external': self.tf.sendTransform(tf)
        odom=Odometry(); odom.header=tf.header; odom.child_frame_id='base_link'
        odom.pose.pose.position.x=self.x; odom.pose.pose.position.y=self.y
        odom.pose.pose.orientation=tf.transform.rotation
        odom.twist.twist.linear.x=self.v; odom.twist.twist.angular.z=self.w
        self.odom.publish(odom)
        scan=LaserScan(); scan.header.stamp=stamp; scan.header.frame_id='laser'
        scan.angle_min=-math.pi; scan.angle_max=math.pi; scan.angle_increment=math.pi/180
        scan.range_min=0.05; scan.range_max=8.; scan.scan_time=0.05
        # The Toolbox room fits within sensor range at the initial pose.
        wall = self.room_half_width
        values=[]
        for i in range(361):
            a=self.yaw+scan.angle_min+i*scan.angle_increment
            dx,dy=math.cos(a),math.sin(a)
            candidates=[]
            if abs(dx)>1e-9: candidates.append(((wall if dx>0 else -wall)-self.x)/dx)
            if abs(dy)>1e-9: candidates.append(((wall if dy>0 else -wall)-self.y)/dy)
            distance=min(candidates)
            values.append(distance if distance<8 else float('inf'))
        scan.ranges=values; self.scan.publish(scan)

def wait(node, predicate, timeout=60., *, running=()):
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=0.05)
        for process in running:
            if process.poll() is not None:
                raise RuntimeError(f'{process.args} exited early (code {process.returncode})')
        if predicate(): return
    raise TimeoutError('integration wait timed out')

def result(node, client, goal, *, running=()):
    wait(node,client.server_is_ready,running=running)
    future=client.send_goal_async(goal)
    wait(node,future.done,running=running)
    handle=future.result()
    assert handle.accepted, 'goal rejected'
    future=handle.get_result_async()
    wait(node,future.done,90.,running=running)
    response=future.result()
    assert response.status == 4, f'action failed: {response.status}: {response.result}'
    return response.result

@contextmanager
def launch_process(command, log):
    with log.open('w') as stream:
        process = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            yield process
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    status = process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                    raise RuntimeError(f'Failed clean shutdown: {log}') from None
                if status != 0:
                    raise RuntimeError(f'Shutdown returned {status}: {log}')
            print('process log:', log, flush=True)


def navigation_command(args, log):
    if args.slam_source == 'toolbox':
        from navigation_bringup.config import read_yaml
        from navigation_bringup.profile import launch_arguments

        profile = log.with_name(log.stem + '_robot.yaml')
        input_timeout = 4.0 if args.missing_map else 30.0
        profile.write_text(yaml.safe_dump({
            'common': {'use_sim_time': False, 'namespace': ''},
            'nav2': {'mode': 'slam', 'controller': args.controller, 'input_timeout': input_timeout},
        }))
        if not args.inputs_only:
            return ['ros2', 'launch', 'navigation_bringup', 'robot_nav.launch.py',
                    f'config_file:={profile}']
        nav = launch_arguments(profile, 'nav2')
        robot = read_yaml(nav['robot_file'])
        params = {
            'use_sim_time': nav['use_sim_time'], 'scan_topic': robot['scan_topic'],
            'odom_topic': robot['odom_topic'], 'base_frame': robot['base_frame'],
            'odom_frame': robot['odom_frame'], 'global_frame': robot['map_frame'],
            'require_map': 'true', 'timeout': nav['input_timeout'],
        }
        command = ['ros2', 'run', 'navigation_bringup', 'wait_for_inputs', '--ros-args']
        for key, value in params.items():
            command.extend(['-p', f'{key}:={value}'])
        return command

    command = ['ros2', 'launch', 'navigation_bringup', 'navigation.launch.py',
               f'mode:={args.mode}', f'controller:={args.controller}', 'namespace:=clean_test',
               f'odometry:={args.odometry}', 'input_timeout:=30']
    if args.mode == 'mapped':
        room = log.with_name(log.stem + '_room.yaml')
        pgm = room.with_suffix('.pgm')
        pgm.write_bytes(b'P5\n400 400\n255\n' + bytes(
            0 if x in (0, 399) or y in (0, 399) else 254
            for y in range(400) for x in range(400)))
        room.write_text(yaml.safe_dump({
            'image': pgm.name, 'resolution': 0.05, 'origin': [-10.0, -10.0, 0.0],
            'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25,
        }))
        command.append(f'map:={room}')
    return command


def check_toolbox_map(node, running):
    maps = []
    # Subscribe after the input gate has already received the first map.
    sub = node.create_subscription(OccupancyGrid, 'map', maps.append, MAP_QOS)
    try:
        wait(node, lambda: bool(maps), 8., running=running)
        grid = maps[0]
        assert grid.header.frame_id == 'map' and grid.info.width and grid.info.height
        assert grid.header.stamp.sec or grid.header.stamp.nanosec, 'unstamped SLAM map'
        assert 100 in grid.data and 0 in grid.data, 'simulated walls or free space not mapped'
        for topic in ('/scan', '/odometry', '/map'):
            assert node.count_publishers(topic) == 1, f'expected a single {topic} publisher'
        publisher, = node.get_publishers_info_by_topic('/map')
        assert publisher.node_name == 'slam_toolbox', publisher.node_name
        names = {name for name, _ in node.get_node_names_and_namespaces()}
        assert not names.intersection({'amcl', 'map_server', 'ekf_filter_node'}), names
        print(f'PASS SLAM Toolbox interface: {grid.info.width}x{grid.info.height} map, '
              'late subscriber, scan, odometry and connected TF', flush=True)
    finally:
        node.destroy_subscription(sub)


def exercise_navigation(node, args, log, running):
    for name in ['controller_server', 'planner_server', 'bt_navigator', 'velocity_smoother',
                 'smoother_server', 'behavior_server', 'waypoint_follower']:
        client = node.create_client(GetState, name + '/get_state')
        wait(node, client.service_is_ready, running=running)

        def active():
            future = client.call_async(GetState.Request())
            try:
                wait(node, future.done, 2., running=running)
            except TimeoutError:
                client.remove_pending_request(future)
                return False
            return future.result().current_state.id == 3

        wait(node, active, running=running)
    wait(node, lambda: 'All navigation lifecycle nodes are active.' in log.read_text(),
         65., running=running)
    frame = 'odom' if args.mode == 'mapless' else 'map'

    def pose(x, y=0.):
        p = PoseStamped()
        p.header.frame_id = frame
        p.pose.position.x = x
        p.pose.position.y = y
        p.pose.orientation.w = 1.
        return p

    planner = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
    goal = ComputePathToPose.Goal(goal=pose(1.), planner_id='GridBased')
    path = result(node, planner, goal, running=running).path
    assert len(path.poses) > 2
    navigator = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    result(node, navigator, NavigateToPose.Goal(pose=pose(1.)), running=running)
    assert node.x > 0.7, f'no commanded movement: x={node.x}'
    multi = ActionClient(node, NavigateThroughPoses, 'navigate_through_poses')
    goal = NavigateThroughPoses.Goal(poses=[pose(1.3), pose(1.6)])
    result(node, multi, goal, running=running)
    if args.tracking_bts:
        tree_dir = Path(get_package_share_directory('navigation_bringup')) / 'behavior_trees'
        for tree in sorted(tree_dir.glob('tracking*.xml')):
            target = pose(node.x + 0.8, node.y)
            if 'through' in tree.name:
                client = multi
                follow_goal = NavigateThroughPoses.Goal(poses=[target], behavior_tree=str(tree))
            else:
                client = navigator
                follow_goal = NavigateToPose.Goal(pose=target, behavior_tree=str(tree))
            if 'final' in tree.name:
                result(node, client, follow_goal, running=running)
            else:
                future = client.send_goal_async(follow_goal)
                wait(node, future.done, running=running)
                handle = future.result()
                assert handle.accepted, tree.name
                completed = handle.get_result_async()
                started = time.monotonic()
                wait(node, lambda: time.monotonic() - started > 1.5, running=running)
                assert not completed.done(), (tree.name, 'continuous BT terminated')
                cancelled = handle.cancel_goal_async()
                wait(node, cancelled.done, running=running)
                wait(node, completed.done, running=running)
                assert completed.result().status == 5, (tree.name, completed.result())
            print('PASS behavior tree', tree.name, flush=True)
    print(f'PASS {args.mode}/{args.controller}: 7 active nodes, {len(path.poses)}-pose path, '
          f'single and multi goals; x={node.x:.3f}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['mapless', 'mapped', 'slam'], default='mapless')
    parser.add_argument('--controller', choices=['dwb', 'mppi'], default='dwb')
    parser.add_argument('--odometry', choices=['external', 'ekf'], default='external')
    parser.add_argument('--tracking-bts', action='store_true')
    parser.add_argument('--slam-source', choices=['fixture', 'toolbox'], default='fixture',
                        help='Run real SLAM Toolbox in the single-robot profile with synthetic sensors.')
    parser.add_argument('--inputs-only', action='store_true',
                        help='Test the real-SLAM input gate without launching the rest of Nav2.')
    parser.add_argument('--missing-map', action='store_true',
                        help='Keep scan and odometry running, but omit SLAM and require timeout.')
    parser.add_argument('--output-dir', type=Path)
    args = parser.parse_args()
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not domain.isdecimal() or int(domain) < 100:
        parser.error('use an isolated ROS_DOMAIN_ID >= 100 and ROS_LOCALHOST_ONLY=1')
    toolbox = args.slam_source == 'toolbox'
    if toolbox and (args.mode != 'slam' or args.odometry != 'external'):
        parser.error('real SLAM requires --mode slam and external odometry')
    if (args.inputs_only or args.missing_map) and not toolbox:
        parser.error('--inputs-only and --missing-map require --slam-source toolbox')
    root = Path(__file__).resolve().parents[1]
    out = (args.output_dir or root / 'log' / 'smoke').resolve()
    out.mkdir(parents=True, exist_ok=True)
    suffix = '_toolbox' if toolbox else ''
    if args.inputs_only:
        suffix += '_inputs'
    if args.missing_map:
        suffix += '_missing_map'
    log = out / f'{args.mode}_{args.controller}_{args.odometry}{suffix}.log'
    command = navigation_command(args, log)
    rclpy.init(args=[] if toolbox else [
        '--ros-args', '-r', '/tf:=/clean_test/tf', '-r', '/tf_static:=/clean_test/tf_static'])
    node = Fixture(args.mode, args.odometry, toolbox=toolbox)
    try:
        with ExitStack() as stack:
            running = []
            if toolbox and not args.missing_map:
                slam_log = log.with_name(log.stem + '_slam.log')
                running.append(stack.enter_context(launch_process(
                    ['ros2', 'launch', 'slam_bringup', 'mapping.launch.py'], slam_log)))
            nav = stack.enter_context(launch_process(command, log))
            if args.missing_map:
                wait(node, lambda: nav.poll() is not None, 20.)
                contents = log.read_text()
                assert nav.returncode != 0 and 'Input timeout: map, TF map -> base_link.' in contents, contents
                assert '[controller_server-' not in contents and node.count_publishers('/cmd_vel') == 0
                print('PASS missing map and map TF: input timeout without motion output', flush=True)
                return
            if args.inputs_only:
                wait(node, lambda: nav.poll() is not None, 40., running=running)
                assert nav.returncode == 0 and 'Inputs ready; starting Nav2.' in log.read_text()
            else:
                running.append(nav)
                if toolbox:
                    wait(node, lambda: 'Inputs ready; starting Nav2.' in log.read_text(),
                         40., running=running)
            if toolbox:
                check_toolbox_map(node, running)
            if not args.inputs_only:
                exercise_navigation(node, args, log, running)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__': main()

