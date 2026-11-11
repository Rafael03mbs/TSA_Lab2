#!/usr/bin/env python3
"""Lab 2 route-action client.

The ROS 2 executable is scripts/route_client; this Python module defines the
node it starts. Sends a sequence of map-frame waypoints to Nav2's
NavigateToPose action, stops on the first failure, and can cancel the active
goal and verify that the robot physically stops.
"""
import argparse
import json
import math
import os
import signal
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import yaml

STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
    GoalStatus.STATUS_EXECUTING: 'EXECUTING',
    GoalStatus.STATUS_CANCELING: 'CANCELING',
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}
CANCEL_CODES = {
    CancelGoal.Response.ERROR_NONE: 'ERROR_NONE',
    CancelGoal.Response.ERROR_REJECTED: 'ERROR_REJECTED',
    CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID: 'ERROR_UNKNOWN_GOAL_ID',
    CancelGoal.Response.ERROR_GOAL_TERMINATED: 'ERROR_GOAL_TERMINATED',
}

SERVER_WAIT_S = 10.0       # wait for /navigate_to_pose
ACCEPT_WAIT_S = 10.0       # wait for goal acceptance
CANCEL_WAIT_S = 5.0        # wait for cancel response / terminal result
STOP_WAIT_S = 5.0          # wait for the robot to be verified stationary
STOP_LIN_EPS = 0.01        # m/s
STOP_ANG_EPS = 0.01        # rad/s
STOP_STABLE_SAMPLES = 5    # consecutive odom samples below the thresholds


class StudentRoute(Node):
    def __init__(self):
        super().__init__('lab2_route_client', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.pending = None
        self.active = None
        self.result_future = None
        self.cancel_requested = False
        self.records = []
        self.safety = {}
        # Last-stage direct-bridge command, used only after cancelling Nav2.
        self.zero_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # Evidence of robot motion: /odom (actual) and /cmd_vel (commanded).
        self.odom_count = 0
        self.odom_twist = None
        self.cmd_twist = None
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)

    # ------------------------------------------------------------------ helpers
    def _on_odom(self, msg):
        self.odom_count += 1
        t = msg.twist.twist
        self.odom_twist = (t.linear.x, t.linear.y, t.angular.z)

    def _on_cmd(self, msg):
        self.cmd_twist = (msg.linear.x, msg.linear.y, msg.angular.z)

    def _sim_now(self):
        end = time.monotonic() + 2.0
        while rclpy.ok() and self.get_clock().now().nanoseconds == 0 and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.get_clock().now().nanoseconds * 1e-9

    def _spin_until(self, future, timeout):
        """Spin until the future is done or `timeout` wall seconds elapse."""
        end = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.done()

    def _spin_for(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    # --------------------------------------------------------------------- goal
    def make_goal(self, waypoint):
        """Construct a NavigateToPose goal stamped in map and sim time.
        Convert the waypoint's yaw (radians) to a valid quaternion.
        """
        yaw = float(waypoint['yaw'])
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(waypoint['x'])
        goal.pose.pose.position.y = float(waypoint['y'])
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.x = 0.0
        goal.pose.pose.orientation.y = 0.0
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def navigate(self, waypoint, timeout, cancel_after=None):
        """Wait for action server; send, monitor, and await one goal.

        Differentiates acceptance from success; handles cancellation, timeout,
        action result status and delayed goal acceptance. Stores result/timing
        in self.records; returns True ONLY for verified success.

        `timeout` is the wall-clock limit (s) for reaching the goal after
        acceptance. `cancel_after` (s after acceptance) triggers a deliberate
        cancellation (experiment E4a).
        """
        record = {
            'waypoint': {k: float(waypoint[k]) for k in ('x', 'y', 'yaw')},
            'start_sim_s': self._sim_now(),
            'start_wall_s': time.time(),
            'accepted': False,
            'status_code': None,
            'status': None,
            'outcome': None,
            'success': False,
        }
        self.records.append(record)

        def finish(outcome, success=False):
            if record['status'] is None and self.safety.get('terminal_status'):
                record['status_code'] = self.safety.get('terminal_status_code')
                record['status'] = self.safety['terminal_status']
            record['outcome'] = outcome
            record['success'] = success
            record['end_sim_s'] = self._sim_now()
            record['end_wall_s'] = time.time()
            record['duration_sim_s'] = record['end_sim_s'] - record['start_sim_s']
            record['duration_wall_s'] = record['end_wall_s'] - record['start_wall_s']
            return success

        if self.cancel_requested:
            return finish('cancelled_before_send')
        if not self.action.wait_for_server(timeout_sec=SERVER_WAIT_S):
            return finish('server_unavailable')

        # Ensure /clock has been received so start_sim_s is accurate on WP1.
        record['start_sim_s'] = self._sim_now()
        record['start_wall_s'] = time.time()

        # Send the goal and wait for acceptance (possibly delayed).
        self.pending = self.action.send_goal_async(self.make_goal(waypoint))
        end = time.monotonic() + ACCEPT_WAIT_S
        while rclpy.ok() and not self.pending.done() and not self.cancel_requested \
                and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.cancel_requested:
            self.cancel_and_stop()
            return finish('cancelled_while_pending')
        if not self.pending.done():
            self.cancel_and_stop()
            return finish('acceptance_timeout')
        goal_handle = self.pending.result()
        if goal_handle is None or not goal_handle.accepted:
            self.pending = None
            return finish('rejected')

        record['accepted'] = True
        record['accepted_sim_s'] = self._sim_now()
        self.active = goal_handle
        self.pending = None
        self.result_future = goal_handle.get_result_async()
        t_accept = time.monotonic()

        # Monitor until result, timeout, deliberate cancel or external cancel.
        while rclpy.ok() and not self.result_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            elapsed = time.monotonic() - t_accept
            if self.cancel_requested:
                self.cancel_and_stop()
                return finish('cancelled')
            if cancel_after is not None and elapsed >= cancel_after:
                self.get_logger().warn(f'Deliberate cancel after {elapsed:.1f}s')
                self.cancel_and_stop()
                return finish('cancelled_by_request')
            if elapsed >= timeout:
                self.get_logger().error(f'Goal timed out after {elapsed:.1f}s; cancelling')
                self.cancel_and_stop()
                return finish('timeout')
        if not self.result_future.done():
            return finish('interrupted')

        result = self.result_future.result()
        record['status_code'] = int(result.status)
        record['status'] = STATUS_NAMES.get(result.status, str(result.status))
        record['error_code'] = int(getattr(result.result, 'error_code', 0))
        record['error_msg'] = str(getattr(result.result, 'error_msg', ''))
        self.active = None
        self.result_future = None
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            return finish('succeeded', True)
        return finish(record['status'].lower())

    def execute_route(self, waypoints, timeout, cancel_after=None):
        """Execute waypoints in order; stop on the first failed goal.
        No later goal is sent after rejection, abort, cancellation or timeout.
        """
        for index, waypoint in enumerate(waypoints, start=1):
            self.get_logger().info(
                f'Waypoint {index}/{len(waypoints)}: '
                f'x={waypoint["x"]:.2f} y={waypoint["y"]:.2f} yaw={waypoint["yaw"]:.2f}')
            ok = self.navigate(waypoint, timeout, cancel_after)
            self.records[-1]['index'] = index
            if not ok:
                self.get_logger().error(
                    f'Waypoint {index} failed ({self.records[-1]["outcome"]}); '
                    'stopping route.')
                return False
        return True

    def cancel_and_stop(self):
        """Request Nav2 action cancellation (including pending acceptance),
        verify acknowledgement and terminal result, then publish a zero Twist
        on /cmd_vel and verify via /odom that the robot has stopped.
        Evidence is stored in self.safety.
        """
        self.cancel_requested = True
        safety = self.safety
        safety['cancel_request_sim_s'] = self._sim_now()
        safety['cancel_request_wall_s'] = time.time()
        safety['odom_velocity_before'] = self.odom_twist
        safety['cmd_vel_before'] = self.cmd_twist

        # Delayed acceptance: wait briefly for the goal handle so it can be cancelled.
        if self.active is None and self.pending is not None:
            self._spin_until(self.pending, ACCEPT_WAIT_S / 2)
            if self.pending.done():
                handle = self.pending.result()
                if handle is not None and handle.accepted:
                    self.active = handle
                    self.result_future = handle.get_result_async()
                    safety['cancelled_pending_goal'] = True
            self.pending = None

        if self.active is not None:
            cancel_future = self.active.cancel_goal_async()
            if self._spin_until(cancel_future, CANCEL_WAIT_S):
                code = cancel_future.result().return_code
                safety['cancel_return_code'] = int(code)
                safety['cancel_response'] = CANCEL_CODES.get(code, str(code))
            else:
                safety['cancel_response'] = 'no_response'
            if self.result_future is None:
                self.result_future = self.active.get_result_async()
            if self._spin_until(self.result_future, CANCEL_WAIT_S):
                status = self.result_future.result().status
                safety['terminal_status_code'] = int(status)
                safety['terminal_status'] = STATUS_NAMES.get(status, str(status))
            else:
                safety['terminal_status'] = 'no_result'
            self.active = None
            self.result_future = None
        else:
            safety['cancel_response'] = 'no_active_goal'

        # Direct zero command, then verify the robot is actually stationary.
        zero = Twist()
        start_count = self.odom_count
        stable = 0
        last_count = start_count
        stopped = False
        end = time.monotonic() + STOP_WAIT_S
        while rclpy.ok() and time.monotonic() < end:
            self.zero_pub.publish(zero)
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.odom_count > last_count and self.odom_twist is not None:
                last_count = self.odom_count
                lin = math.hypot(self.odom_twist[0], self.odom_twist[1])
                ang = abs(self.odom_twist[2])
                stable = stable + 1 if (lin < STOP_LIN_EPS and ang < STOP_ANG_EPS) else 0
                if stable >= STOP_STABLE_SAMPLES:
                    stopped = True
                    break
        # A few extra zeros so the last command seen on /cmd_vel is zero.
        for _ in range(3):
            self.zero_pub.publish(zero)
            self._spin_for(0.05)
        safety['stop_verified'] = stopped
        safety['odom_velocity_after'] = self.odom_twist
        safety['cmd_vel_after'] = self.cmd_twist
        safety['stop_sim_s'] = self._sim_now()
        safety['stop_wall_s'] = time.time()
        return stopped


def read_route(filename):
    """Provided file/CLI validation; navigation algorithms remain student work."""
    data = yaml.safe_load(filename.read_text(encoding='utf-8'))
    if not isinstance(data, dict) or data.get('frame_id') != 'map':
        raise ValueError('Route must declare frame_id: map.')
    waypoints = data.get('waypoints')
    if not isinstance(waypoints, list) or len(waypoints) < 4:
        raise ValueError('Provide at least four map-frame waypoints.')
    for i, waypoint in enumerate(waypoints, start=1):
        if not isinstance(waypoint, dict) or not all(
            key in waypoint and isinstance(waypoint[key], (int, float))
            and not isinstance(waypoint[key], bool)
            and math.isfinite(waypoint[key]) for key in ('x', 'y', 'yaw')
        ):
            raise ValueError(f'Waypoint {i} must have finite numeric x, y and yaw.')
    return waypoints


def _default_route():
    root = os.environ.get('TRSA_ROOT')
    return Path(root) / 'data' / 'route.yaml' if root else Path('data') / 'route.yaml'


def main(argv=None):
    parser = argparse.ArgumentParser(description='Execute a Nav2 waypoint route.')
    parser.add_argument('--route', type=Path, default=_default_route(),
                        help='route YAML (default: $TRSA_ROOT/data/route.yaml)')
    parser.add_argument('--timeout', type=float, default=180.0,
                        help='wall-clock limit per waypoint, seconds (default 180)')
    parser.add_argument('--cancel-after', type=float, default=None,
                        help='deliberately cancel the active goal this many seconds '
                             'after acceptance (experiment E4a)')
    parser.add_argument('--output', type=Path, default=None,
                        help='write records + safety evidence to this JSON file')
    args = parser.parse_args(argv)

    waypoints = read_route(args.route)
    # SIGINT/SIGTERM -> KeyboardInterrupt -> cancel_and_stop(). Installed explicitly
    # because background shells can leave SIGINT ignored in child processes.
    def _raise_interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, _raise_interrupt)
    signal.signal(signal.SIGTERM, _raise_interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = StudentRoute()
    success = False
    try:
        success = node.execute_route(waypoints, args.timeout, args.cancel_after)
    except KeyboardInterrupt:
        node.get_logger().warn('Interrupted; cancelling goal and stopping robot.')
        try:
            node.cancel_and_stop()
        except KeyboardInterrupt:
            pass
    finally:
        output = {
            'route': str(args.route),
            'timeout_s': args.timeout,
            'cancel_after_s': args.cancel_after,
            'success': bool(success),
            'completed_waypoints': sum(1 for r in node.records if r['success']),
            'total_waypoints': len(waypoints),
            'records': node.records,
            'safety': node.safety,
        }
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(output, indent=2), encoding='utf-8')
        node.get_logger().info(
            f'Route {"SUCCEEDED" if success else "FAILED"} '
            f'({output["completed_waypoints"]}/{len(waypoints)} waypoints)')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
