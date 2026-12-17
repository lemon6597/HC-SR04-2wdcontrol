import math
import serial

from sensor_msgs.msg import Range


class Ultrasonic:

    def __init__(self, node, serial_port):

        self.node = node
        self.serial = serial_port

        self.rx_buffer = bytearray()

        self.sensor_names = [
            'front',
            # 'back',
            'left',
            'right'
        ]

        self.publishers = {}

        for name in self.sensor_names:

            self.publishers[name] = (
                self.node.create_publisher(
                    Range,
                    f'/ultrasonic/{name}',
                    10
                )
            )

        self.timer = self.node.create_timer(
            0.01,
            self.read_serial
        )

        self.node.get_logger().info(
            'Ultrasonic module started'
        )

    def read_serial(self):

        try:

            waiting = self.serial.in_waiting

            if waiting == 0:
                return

            data = self.serial.read(
                min(waiting, 512)
            )

            self.rx_buffer.extend(data)

            while b'\n' in self.rx_buffer:

                line, _, remaining = (
                    self.rx_buffer.partition(b'\n')
                )

                self.rx_buffer = bytearray(remaining)

                line = line.decode(
                    'ascii',
                    errors='replace'
                ).strip()

                self.parse_data(line)

            if len(self.rx_buffer) > 256:
                self.rx_buffer.clear()

        except serial.SerialException as e:

            self.node.get_logger().error(
                f'Ultrasonic Serial error: {e}'
            )

    def parse_data(self, line):

        # Expected:
        # US,front,back,left,right

        if not line.startswith('US,'):
            return

        parts = line.split(',')

        if len(parts) != 4:
            return

        try:

            distances = [
                float(value)
                for value in parts[1:]
            ]

        except ValueError:
            return

        for name, distance in zip(
            self.sensor_names,
            distances
        ):

            self.publish_range(name, distance)

    def publish_range(self, name, distance):

        msg = Range()

        msg.header.stamp = (
            self.node.get_clock().now().to_msg()
        )

        msg.header.frame_id = f'ultrasonic_{name}'

        msg.radiation_type = Range.ULTRASOUND

        msg.field_of_view = math.radians(15)

        msg.min_range = 0.02
        msg.max_range = 4.0

        # Convert cm to m
        if 2.0 <= distance <= 400.0:

            msg.range = distance / 100.0

        else:

            msg.range = float('nan')

        self.publishers[name].publish(msg)
