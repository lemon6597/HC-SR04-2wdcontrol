import time
import math
import random

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range


class ObstacleAvoidance(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance')

        # --------------------
        # Distance thresholds (m)
        # --------------------
        self.front_threshold = 0.50
        self.front_emergency = 0.20

        self.side_threshold = 0.25
        self.side_emergency = 0.12

        self.back_threshold = 0.20

        # Hysteresis
        self.front_clear = 0.60

        # --------------------
        # Velocity settings
        # --------------------
        self.forward_speed = 0.25
        self.slow_speed = 0.15

        self.turn_speed = 1.5
        self.steer_speed = 0.8

        # --------------------
        # Timing settings
        # --------------------
        self.sensor_timeout = 0.6

        self.turn_min_time = 0.6
        self.turn_max_time = 3.0

        self.stop_time = 0.4

        # --------------------
        # Sensor data
        # --------------------
        self.sensor_names = [
            'front',
            'back',
            'left',
            'right'
        ]

        self.distances = {
            name: None
            for name in self.sensor_names
        }

        self.last_update = {
            name: 0.0
            for name in self.sensor_names
        }

        # --------------------
        # FSM state
        # --------------------
        self.state = 'STOP'
        self.state_start = time.monotonic()

        self.turn_direction = 0
        self.pending_turn = 0

        # Random wandering
        self.wander_angular = 0.0
        self.next_wander_time = 0.0

        # --------------------
        # Subscribers
        # --------------------
        self.sensor_subscriptions = []

        for name in self.sensor_names:

            sub = self.create_subscription(
                Range,
                f'/ultrasonic/{name}',
                lambda msg, n=name:
                    self.sensor_callback(msg, n),
                10
            )

            self.sensor_subscriptions.append(sub)

        # --------------------
        # Publisher
        # --------------------
        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # 20 Hz control loop
        self.timer = self.create_timer(
            0.05,
            self.control_loop
        )

        self.get_logger().info(
            'Random wandering and obstacle avoidance started'
        )

    # --------------------
    # Sensor callback
    # --------------------
    def sensor_callback(self, msg, name):

        if (
            math.isfinite(msg.range)
            and msg.min_range <= msg.range <= msg.max_range
        ):
            self.distances[name] = msg.range
        else:
            self.distances[name] = None

        self.last_update[name] = time.monotonic()

    # --------------------
    # Sensor validation
    # --------------------
    def sensors_ready(self):

        now = time.monotonic()

        for name in self.sensor_names:

            if self.distances[name] is None:
                return False

            if (
                now - self.last_update[name]
                > self.sensor_timeout
            ):
                return False

        return True

    # --------------------
    # State transition
    # --------------------
    def set_state(self, new_state):

        if self.state != new_state:

            self.get_logger().info(
                f'{self.state} -> {new_state}'
            )

            self.state = new_state
            self.state_start = time.monotonic()

    # --------------------
    # Publish velocity
    # --------------------
    def publish_velocity(self, linear, angular):

        cmd = Twist()

        # Never allow backward movement
        cmd.linear.x = max(0.0, float(linear))
        cmd.angular.z = float(angular)

        self.cmd_pub.publish(cmd)

    def stop(self):

        self.pending_turn = 0
        self.turn_direction = 0

        self.set_state('STOP')
        self.publish_velocity(0.0, 0.0)

    # --------------------
    # Random wandering
    # --------------------
    def update_wandering(self):

        now = time.monotonic()

        if now >= self.next_wander_time:

            self.wander_angular = random.choice([
                -0.6,
                -0.3,
                 0.0,
                 0.0,
                 0.3,
                 0.6
            ])

            self.next_wander_time = (
                now + random.uniform(2.0, 5.0)
            )

    # --------------------
    # Check turning clearance
    # --------------------
    def can_turn(self, direction):

        if direction not in (-1, 1):
            return False

        front = self.distances['front']
        back = self.distances['back']
        left = self.distances['left']
        right = self.distances['right']

        if front <= self.front_emergency:
            return False

        if back <= self.back_threshold:
            return False

        if min(left, right) <= self.side_emergency:
            return False

        if direction == 1:
            return left > self.side_threshold

        return right > self.side_threshold

    # --------------------
    # Select turn direction
    # --------------------
    def choose_turn(self):

        left = self.distances['left']
        right = self.distances['right']

        if abs(left - right) < 0.05:

            preferred = random.choice([-1, 1])

        elif left > right:

            preferred = 1

        else:

            preferred = -1

        if self.can_turn(preferred):
            return preferred

        if self.can_turn(-preferred):
            return -preferred

        return 0

    # --------------------
    # Main control loop
    # --------------------
    def control_loop(self):

        now = time.monotonic()

        # 1. Invalid or outdated sensor data
        if not self.sensors_ready():

            self.stop()
            return

        front = self.distances['front']
        back = self.distances['back']
        left = self.distances['left']
        right = self.distances['right']

        # 2. Emergency stop
        if (
            front <= self.front_emergency
            or left <= self.side_emergency
            or right <= self.side_emergency
        ):

            self.stop()
            return

        # 3. Continue current turn
        if self.state in ['TURN_LEFT', 'TURN_RIGHT']:

            elapsed = now - self.state_start

            if not self.can_turn(self.turn_direction):

                self.stop()
                return

            if (
                elapsed >= self.turn_min_time
                and front >= self.front_clear
            ):

                self.turn_direction = 0
                self.wander_angular = 0.0
                self.next_wander_time = now + 2.0

                self.set_state('FORWARD')

            elif elapsed >= self.turn_max_time:

                self.stop()
                return

            else:

                self.publish_velocity(
                    0.0,
                    self.turn_direction * self.turn_speed
                )

                return

        # 4. Stop before rotating
        if self.state == 'STOP':

            self.publish_velocity(0.0, 0.0)

            if now - self.state_start < self.stop_time:
                return

            if front <= self.front_threshold:

                direction = self.pending_turn

                if not self.can_turn(direction):
                    direction = self.choose_turn()

                if direction == 0:
                    return

                self.pending_turn = 0
                self.turn_direction = direction

                if direction == 1:
                    self.set_state('TURN_LEFT')
                else:
                    self.set_state('TURN_RIGHT')

                self.publish_velocity(
                    0.0,
                    direction * self.turn_speed
                )

                return

            self.pending_turn = 0
            self.set_state('FORWARD')

        # 5. Front obstacle
        if front <= self.front_threshold:

            direction = self.choose_turn()

            if direction == 0:

                self.stop()
                return

            self.pending_turn = direction

            self.set_state('STOP')
            self.publish_velocity(0.0, 0.0)

            return

        # 6. Both sides too close
        if (
            left <= self.side_threshold
            and right <= self.side_threshold
        ):

            self.stop()
            return

        # 7. Obstacle on left
        if left <= self.side_threshold:

            if back <= self.back_threshold:

                self.stop()
                return

            self.set_state('WANDER')

            self.publish_velocity(
                self.slow_speed,
                -self.steer_speed
            )

            return

        # 8. Obstacle on right
        if right <= self.side_threshold:

            if back <= self.back_threshold:

                self.stop()
                return

            self.set_state('WANDER')

            self.publish_velocity(
                self.slow_speed,
                self.steer_speed
            )

            return

        # 9. Random wandering
        self.update_wandering()

        angular = self.wander_angular

        # Only wander toward a clear side
        if angular > 0.0 and left <= 0.40:
            angular = 0.0

        if angular < 0.0 and right <= 0.40:
            angular = 0.0

        if back <= self.back_threshold:
            angular = 0.0

        if angular == 0.0:

            self.set_state('FORWARD')

            self.publish_velocity(
                self.forward_speed,
                0.0
            )

        else:

            self.set_state('WANDER')

            self.publish_velocity(
                self.slow_speed,
                angular
            )


def main(args=None):

    rclpy.init(args=args)

    node = ObstacleAvoidance()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if rclpy.ok():
            node.publish_velocity(0.0, 0.0)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
