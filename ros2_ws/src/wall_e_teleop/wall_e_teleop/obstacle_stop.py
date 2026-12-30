#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan


class ObstacleStop(Node):

    def __init__(self):

        super().__init__('wall_e_obstacle_stop')

        # ---------------------------------------------
        # Safety settings
        # ---------------------------------------------

        self.stop_distance = 0.60

        # Check 25 degrees on either side of straight ahead.
        self.front_angle = math.radians(25.0)

        self.obstacle_detected = False

        self.last_command = None


        # ---------------------------------------------
        # Receive keyboard commands
        # ---------------------------------------------

        self.cmd_subscription = self.create_subscription(
            TwistStamped,
            '/cmd_vel_raw',
            self.command_callback,
            10
        )


        # ---------------------------------------------
        # Receive LiDAR
        # ---------------------------------------------

        self.scan_subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )


        # ---------------------------------------------
        # Send safe commands to controller
        # ---------------------------------------------

        self.safe_publisher = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10
        )


        self.get_logger().info(
            'Wall-E obstacle safety system started'
        )

        self.get_logger().info(
            'Emergency stop distance: 0.60 m'
        )


    # =================================================
    # LiDAR processing
    # =================================================

    def scan_callback(self, scan):

        minimum_front_distance = float('inf')

        for i, distance in enumerate(scan.ranges):

            angle = (
                scan.angle_min
                + i * scan.angle_increment
            )

            # Only inspect the front sector.
            if abs(angle) > self.front_angle:
                continue

            # Ignore invalid readings.
            if not math.isfinite(distance):
                continue

            if distance < scan.range_min:
                continue

            if distance > scan.range_max:
                continue

            minimum_front_distance = min(
                minimum_front_distance,
                distance
            )


        previous_state = self.obstacle_detected

        self.obstacle_detected = (
            minimum_front_distance
            < self.stop_distance
        )


        # Print only when the state changes.
        if (
            self.obstacle_detected
            and not previous_state
        ):

            self.get_logger().warn(
                'OBSTACLE AHEAD - FORWARD MOTION BLOCKED'
            )


        elif (
            not self.obstacle_detected
            and previous_state
        ):

            self.get_logger().info(
                'Path clear'
            )


        # ---------------------------------------------
        # Emergency stop
        #
        # Even if Wall-E received a forward command
        # a moment ago, stop him immediately when a
        # new LiDAR scan detects danger.
        # ---------------------------------------------

        if (
            self.obstacle_detected
            and self.last_command is not None
            and self.last_command.twist.linear.x > 0.0
        ):

            self.publish_stop()


    # =================================================
    # Keyboard command processing
    # =================================================

    def command_callback(self, msg):

        self.last_command = msg

        # User is requesting forward motion.
        if (
            msg.twist.linear.x > 0.0
            and self.obstacle_detected
        ):

            self.get_logger().warn(
                'Forward command rejected: obstacle too close'
            )

            self.publish_stop()

            return


        # Reverse and turning are allowed so Wall-E
        # can escape from an obstacle.
        self.safe_publisher.publish(msg)


    # =================================================
    # STOP command
    # =================================================

    def publish_stop(self):

        stop_msg = TwistStamped()

        stop_msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        stop_msg.twist.linear.x = 0.0
        stop_msg.twist.linear.y = 0.0
        stop_msg.twist.linear.z = 0.0

        stop_msg.twist.angular.x = 0.0
        stop_msg.twist.angular.y = 0.0
        stop_msg.twist.angular.z = 0.0

        self.safe_publisher.publish(
            stop_msg
        )


def main(args=None):

    rclpy.init(args=args)

    node = ObstacleStop()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.publish_stop()

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':
    main()
