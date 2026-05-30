import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class MissionController(Node):

    def __init__(self):

        super().__init__('mission_controller')

        # --------------------------
        # Mission States
        # --------------------------

        self.state = "IDLE"

        # --------------------------
        # Robot Position
        # --------------------------

        self.x = 0.0
        self.y = 0.0

        # --------------------------
        # Obstacle Detection
        # --------------------------

        self.obstacle_detected = False

        # --------------------------
        # Counter
        # --------------------------

        self.counter = 0

        # --------------------------
        # Velocity Publisher
        # --------------------------

        self.cmd_pub = self.create_publisher(
            Twist,
            '/originbot_1/cmd_vel',
            10
        )

        # --------------------------
        # Odometry Subscriber
        # --------------------------

        self.odom_sub = self.create_subscription(
            Odometry,
            '/originbot_1/odom',
            self.odom_callback,
            10
        )

        # --------------------------
        # LIDAR Subscriber
        # --------------------------

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # --------------------------
        # Main Timer
        # --------------------------

        self.timer = self.create_timer(
            1.0,
            self.control_loop
        )

        self.get_logger().info(
            "State: IDLE"
        )

    # ==================================
    # ODOMETRY CALLBACK
    # ==================================

    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

    # ==================================
    # LIDAR CALLBACK
    # ==================================

    def scan_callback(self, msg):

        valid_ranges = [
            r for r in msg.ranges
            if r > 0.0
        ]

        if len(valid_ranges) > 0:

            nearest_obstacle = min(valid_ranges)

            if nearest_obstacle < 0.5:

                self.obstacle_detected = True

            else:

                self.obstacle_detected = False

    # ==================================
    # STATE MACHINE
    # ==================================

    def control_loop(self):

        cmd = Twist()

        # --------------------------
        # STATE 1 : IDLE
        # --------------------------

        if self.state == "IDLE":

            self.get_logger().info(
                "Mission started -> NAVIGATE"
            )

            self.state = "NAVIGATE"

        # --------------------------
        # STATE 2 : NAVIGATE
        # --------------------------

        elif self.state == "NAVIGATE":

            cmd.linear.x = 0.5

            self.cmd_pub.publish(cmd)

            self.counter += 1

            self.get_logger().info(
                f"Navigating | Position X={self.x:.2f} Y={self.y:.2f}"
            )

            if self.obstacle_detected:

                self.state = "AVOID_OBSTACLE"

                self.get_logger().info(
                    "Obstacle detected -> AVOID_OBSTACLE"
                )

            elif self.counter >= 15:

                self.state = "MISSION_COMPLETE"

                self.get_logger().info(
                    "Goal reached -> MISSION_COMPLETE"
                )

        # --------------------------
        # STATE 3 : AVOID OBSTACLE
        # --------------------------

        elif self.state == "AVOID_OBSTACLE":

            cmd.angular.z = 0.8

            self.cmd_pub.publish(cmd)

            self.counter += 1

            self.get_logger().info(
                "Avoiding obstacle"
            )

            if self.counter >= 20:

                self.state = "REPLAN"

                self.get_logger().info(
                    "Path recalculation -> REPLAN"
                )

        # --------------------------
        # STATE 4 : REPLAN
        # --------------------------

        elif self.state == "REPLAN":

            cmd.linear.x = 0.4

            cmd.angular.z = -0.2

            self.cmd_pub.publish(cmd)

            self.counter += 1

            self.get_logger().info(
                "Following new route"
            )

            if self.counter >= 25:

                self.state = "MISSION_COMPLETE"

                self.get_logger().info(
                    "Mission complete"
                )

        # --------------------------
        # STATE 5 : MISSION COMPLETE
        # --------------------------

        elif self.state == "MISSION_COMPLETE":

            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

            self.cmd_pub.publish(cmd)

            self.get_logger().info(
                "Robot stopped"
            )

            self.timer.cancel()


def main(args=None):

    rclpy.init(args=args)

    node = MissionController()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()