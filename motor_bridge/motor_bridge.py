import time
import serial

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from motor_bridge.ultrasonic import Ultrasonic


class MotorBridge(Node):

    def __init__(self):
        super().__init__('motor_bridge')

        # Parameters
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('wheel_base', 0.30)
        self.declare_parameter('max_linear_speed', 0.50)
        self.declare_parameter('pwm_max', 180)
        self.declare_parameter('cmd_timeout', 0.5)

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value

        self.wheel_base = self.get_parameter('wheel_base').value
        self.max_speed = self.get_parameter('max_linear_speed').value
        self.pwm_max = self.get_parameter('pwm_max').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value

   
        self.serial = serial.Serial(
            port,
            baud,
            timeout=0,
            write_timeout=0.1
        )

        time.sleep(2.0)

        self.left_pwm = 0
        self.right_pwm = 0
        self.last_cmd_time = 0.0

        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )


        self.timer = self.create_timer(0.05, self.send_motor_command)
        self.ultrasonic = Ultrasonic(self,self.serial)

        self.get_logger().info(
            f'Motor Bridge started: {port}, baud={baud}'
        )

    def cmd_vel_callback(self, msg):

        vx = msg.linear.x
        wz = msg.angular.z

        # Differential drive kinematics
        left_speed = vx - wz * self.wheel_base / 2.0
        right_speed = vx + wz * self.wheel_base / 2.0

        max_wheel_speed = max(
            abs(left_speed),
            abs(right_speed)
        )

        if max_wheel_speed > self.max_speed:
            scale = self.max_speed / max_wheel_speed
            left_speed *= scale
            right_speed *= scale

        self.left_pwm = int(
            left_speed / self.max_speed * self.pwm_max
        )

        self.right_pwm = int(
            right_speed / self.max_speed * self.pwm_max
        )

        self.last_cmd_time = time.monotonic()

    def send_motor_command(self):


        if time.monotonic() - self.last_cmd_time > self.cmd_timeout:
            left = 0
            right = 0
        else:
            left = self.left_pwm
            right = self.right_pwm

        command = f'{left},{right}\n'

        try:
            self.serial.write(command.encode('ascii'))
        except serial.SerialException as e:
            self.get_logger().error(f'Serial error: {e}')

    def destroy_node(self):
        try:
            self.serial.write(b'0,0\n')
            self.serial.close()
        except Exception:
            pass

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = MotorBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except serial.SerialException as e:
        print(f'Cannot open Arduino Serial: {e}')
    finally:
        if node is not None:
            node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':
    main()