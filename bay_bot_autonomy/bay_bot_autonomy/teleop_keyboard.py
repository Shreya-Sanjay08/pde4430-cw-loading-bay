"""
Drive the robot from the keyboard.

Keys: w forward, s back, a turn left, d turn right, q forward-left, e forward-right,
space stop, x quit. Hold a key to keep moving. The robot stops shortly after you let go.
"""

import select
import sys
import termios
import time
import tty

from bay_bot_autonomy.keys import key_to_command
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node

HOLD_TIME = 0.3   # seconds a key press keeps the robot moving
LOOP_TIME = 0.1   # seconds between messages


class TeleopKeyboard(Node):
    """Publishes the current driving command on /cmd_vel."""

    def __init__(self):
        super().__init__('teleop_keyboard')
        self.publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)

    def send(self, linear, angular):
        """Publish one command. The stamp stays zero, the controller fills in the time."""
        msg = TwistStamped()
        msg.twist.linear.x = linear
        msg.twist.angular.z = angular
        self.publisher.publish(msg)


def read_key(timeout):
    """Return a pressed key, or '' if nothing was pressed within the timeout."""
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if ready else ''


def main():
    """Read keys and send driving commands until x is pressed."""
    rclpy.init()
    node = TeleopKeyboard()
    settings = termios.tcgetattr(sys.stdin)
    print(__doc__)
    linear, angular = 0.0, 0.0
    last_key_time = 0.0
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            key = read_key(LOOP_TIME)
            if key == 'x':
                break
            command = key_to_command(key)
            if command is not None:
                linear, angular = command
                last_key_time = time.time()
            # No recent key: stop the robot
            if time.time() - last_key_time > HOLD_TIME:
                linear, angular = 0.0, 0.0
            node.send(linear, angular)
    finally:
        node.send(0.0, 0.0)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
