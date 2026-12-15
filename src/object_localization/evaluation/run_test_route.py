#!/usr/bin/env python3

#To run:
'''
#cd ~/TerraScout-RealRobot
make shell TARGET=sim-localization-evaluation SERVICE=unit-terrascout1
cd /workspace/src/object_localization/evaluation
python3 run_test_route.py --cmd-topic /terrascout1/cmd_vel_teleop --odom-topic /terrascout1/odom_gt --laps 1
'''

import argparse
import math
import time

# Edit these waypoints to change the route (metres, simulation world frame).
WAYPOINTS = [(0.0, 2.0), (0.0, 0.0), (4.5, 0.0), (4.5, 2.0), (4.5, 0.0), (8.5, 0.0), (8.5, 2.0), (8.5, 0.0)]
LINEAR_SPEED = 0.35
ANGULAR_SPEED = 0.35
POSITION_TOLERANCE = 0.08
ANGLE_TOLERANCE = 0.15
PUBLISH_RATE = 20.0
INITIAL_WAIT = 1
CORNER_WAIT = 2.0
FINAL_WAIT = 5.0


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, limit):
    return max(-limit, min(limit, value))


def command(pose, goal):
    """Return (linear velocity, angular velocity, arrived)."""
    x, y, yaw = pose
    dx, dy = goal[0] - x, goal[1] - y
    distance = math.hypot(dx, dy)
    if distance <= POSITION_TOLERANCE:
        return 0.0, 0.0, True
    error = wrap(math.atan2(dy, dx) - yaw)
    omega = clamp(1.5 * error, ANGULAR_SPEED)
    speed = min(LINEAR_SPEED, 0.8 * distance) if abs(error) <= ANGLE_TOLERANCE else 0.0
    return speed, omega, False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cmd-topic', default='/cmd_vel')
    parser.add_argument('--odom-topic', default='/odom')
    parser.add_argument('--laps', type=int, default=2)
    parser.add_argument('--self-test', action='store_true')
    args = parser.parse_args()
    if args.self_test:
        assert command((0, 0, 0), (0, 0)) == (0, 0, True)
        assert command((0, 0, 0), (1, 0))[0] > 0
        assert command((0, 0, 0), (0, 1))[0] == 0
        assert command((0, 0, 0), (0, 1))[1] > 0
        print('Route logic: 4 checks passed.')
        return
    if args.laps < 1:
        parser.error('--laps must be positive')
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry

    class Route(Node):
        def __init__(self):
            super().__init__('civilian_test_route', parameter_overrides=[Parameter('use_sim_time', value=True)])
            self.publisher = self.create_publisher(Twist, args.cmd_topic, 10)
            self.subscription = self.create_subscription(Odometry, args.odom_topic, self.receive, qos_profile_sensor_data)
            self.pose = None
            self.last_odom = None
            self.last_odom_wall = None

        def receive(self, msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
            if not all(math.isfinite(v) for v in (p.x, p.y, yaw)):
                return
            self.pose = (p.x, p.y, yaw)
            self.last_odom = self.get_clock().now().nanoseconds / 1e9
            self.last_odom_wall = time.monotonic()

        def send(self, speed=0.0, omega=0.0):
            msg = Twist()
            msg.linear.x, msg.angular.z = float(speed), float(omega)
            self.publisher.publish(msg)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Route()
    try:
        start_wall = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = node.get_clock().now().nanoseconds / 1e9
            if now > 0 and node.pose is not None and node.publisher.get_subscription_count() > 0:
                break
            if time.monotonic() - start_wall > 30:
                raise RuntimeError('No simulated clock, odometry or command subscriber.')
        if not rclpy.ok():
            return
        if math.hypot(*node.pose[:2]) > 0.25:
            raise RuntimeError('Robot must start within 0.25 m of world origin.')
        goals = WAYPOINTS * args.laps
        phase, index = 'initial', 0
        phase_start = last_clock = now
        clock_progress_wall = time.monotonic()
        next_command = now
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.03)
            now = node.get_clock().now().nanoseconds / 1e9
            wall = time.monotonic()
            if now < last_clock:
                raise RuntimeError('Simulation clock reset; restart experiment.')
            if now > last_clock:
                last_clock, clock_progress_wall = now, wall
            if wall - clock_progress_wall > 10 or wall - node.last_odom_wall > 10:
                raise RuntimeError('Simulation clock or odometry stalled.')
            if now - node.last_odom > 0.5:
                node.send()
                raise RuntimeError('Odometry is stale.')
            if now < next_command:
                continue
            next_command = now + 1/PUBLISH_RATE
            elapsed = now - phase_start
            if phase in ('initial', 'corner', 'final'):
                node.send()
                duration = {'initial': INITIAL_WAIT, 'corner': CORNER_WAIT, 'final': FINAL_WAIT}[phase]
                if elapsed >= duration:
                    if phase == 'final':
                        node.get_logger().info('Route complete.')
                        return
                    phase, phase_start = 'drive', now
                    node.get_logger().info(f'Waypoint {index+1}/{len(goals)}: {goals[index]}')
            else:
                if elapsed > 120:
                    raise RuntimeError(f'Waypoint {index+1} timeout.')
                speed, omega, arrived = command(node.pose, goals[index])
                node.send(speed, omega)
                if arrived:
                    index += 1
                    phase, phase_start = ('final' if index == len(goals) else 'corner'), now
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            for _ in range(5):
                node.send()
                rclpy.spin_once(node, timeout_sec=0.02)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
