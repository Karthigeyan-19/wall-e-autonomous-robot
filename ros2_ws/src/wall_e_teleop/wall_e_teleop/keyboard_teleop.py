#!/usr/bin/env python3

import sys
import select
import termios
import tty

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TwistStamped


class WallETeleop(Node):

    def __init__(self):

        super().__init__('wall_e_keyboard_teleop')

        # IMPORTANT:
        # We no longer publish directly to the motor controller.
        #
        # Commands first go to our safety node.
        self.publisher = self.create_publisher(
            TwistStamped,
            '/cmd_vel_raw',
            10
        )

        self.linear_speed = 0.15
        self.angular_speed = 0.6

        self.get_logger().info(
            'Wall-E keyboard controller started'
        )


    def publish_velocity(self, linear_x, angular_z):

        msg = TwistStamped()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.twist.linear.x = linear_x
        msg.twist.linear.y = 0.0
        msg.twist.linear.z = 0.0

        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = angular_z

        self.publisher.publish(msg)


    def stop_robot(self):

        self.publish_velocity(
            0.0,
            0.0
        )


def get_key(settings):

    tty.setraw(sys.stdin.fileno())

    select.select(
        [sys.stdin],
        [],
        [],
        None
    )

    key = sys.stdin.read(1)

    termios.tcsetattr(
        sys.stdin,
        termios.TCSADRAIN,
        settings
    )

    return key


def main(args=None):

    settings = termios.tcgetattr(
        sys.stdin
    )

    rclpy.init(args=args)

    node = WallETeleop()

    print()
    print('==============================')
    print('      WALL-E TELEOP')
    print('==============================')
    print()
    print('W : Move forward')
    print('S : Move backward')
    print('A : Rotate left')
    print('D : Rotate right')
    print('SPACE : Stop')
    print('Q : Quit')
    print()
    print('Linear speed  : 0.15 m/s')
    print('Angular speed : 0.60 rad/s')
    print()
    print('Commands pass through')
    print('the LiDAR safety system.')
    print('==============================')
    print()

    try:

        while rclpy.ok():

            key = get_key(settings)

            if key.lower() == 'w':

                node.publish_velocity(
                    node.linear_speed,
                    0.0
                )

                print('Forward')


            elif key.lower() == 's':

                node.publish_velocity(
                    -node.linear_speed,
                    0.0
                )

                print('Backward')


            elif key.lower() == 'a':

                node.publish_velocity(
                    0.0,
                    node.angular_speed
                )

                print('Left')


            elif key.lower() == 'd':

                node.publish_velocity(
                    0.0,
                    -node.angular_speed
                )

                print('Right')


            elif key == ' ':

                node.stop_robot()

                print('STOP')


            elif key.lower() == 'q':

                node.stop_robot()

                print('Stopping Wall-E...')

                break


            rclpy.spin_once(
                node,
                timeout_sec=0.01
            )


    except KeyboardInterrupt:

        node.stop_robot()


    finally:

        node.stop_robot()

        termios.tcsetattr(
            sys.stdin,
            termios.TCSADRAIN,
            settings
        )

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':
    main()
