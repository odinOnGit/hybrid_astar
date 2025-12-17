import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


# class GoalPublisher(Node):
#     def __init__(self):
#         super().__init__('goal_publisher')

#         self.pub = self.create_publisher(
#             PoseStamped,
#             '/goal_pose',
#             10
#         )

#         # publish every 2 seconds
#         #self.timer = self.create_timer(2.0, self.publish_goal)
#         self.publish_goal()

#         # example goal (change freely)
#         self.goal_x = 12.5
#         self.goal_y = 7.5
#         self.goal_yaw = -0.47

#         self.get_logger().info("Goal publisher started")

#     def publish_goal(self):
#         msg = PoseStamped()
#         msg.header.frame_id = "map"
#         msg.header.stamp = self.get_clock().now().to_msg()

#         msg.pose.position.x = self.goal_x
#         msg.pose.position.y = self.goal_y
#         msg.pose.position.z = 0.0

#         # yaw → quaternion
#         msg.pose.orientation.w = math.cos(self.goal_yaw / 2.0)
#         msg.pose.orientation.z = math.sin(self.goal_yaw / 2.0)

#         self.pub.publish(msg)
#         self.get_logger().info(
#             f"Published goal: x={self.goal_x}, y={self.goal_y}, yaw={self.goal_yaw}"
#         )
class GoalPublisher(Node):
    def __init__(self):
        super().__init__('goal_publisher')

        self.pub = self.create_publisher(PoseStamped, '/goal_pose', 10)

        self.goal_x = 12.5
        self.goal_y = 7.5
        self.goal_yaw = -0.47

        self.publish_goal()
        self.get_logger().info("One-shot goal published")

    def publish_goal(self):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()

        msg.pose.position.x = self.goal_x
        msg.pose.position.y = self.goal_y

        msg.pose.orientation.w = math.cos(self.goal_yaw / 2.0)
        msg.pose.orientation.z = math.sin(self.goal_yaw / 2.0)

        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(GoalPublisher())
    rclpy.shutdown()

