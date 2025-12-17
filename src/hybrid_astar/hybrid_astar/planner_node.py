import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from hybrid_astar.hybrid_astar_core import HybridAStar
from hybrid_astar.vehicle import VehicleModel
from hybrid_astar.map_utils import GridMap
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose 
import math
import numpy as np
from hybrid_astar.hybrid_astar_core import compute_2d_costmap

class HybridAStarNode(Node):
    def __init__(self):
        super().__init__('hybrid_astar_planner')

        self.pub = self.create_publisher(Path, '/planned_path', 10)
        self.vehicle = VehicleModel()

        self.goal = None
        self.goal_received = False

        #occupancygrid  
        self.map_pub = self.create_publisher(
            OccupancyGrid,
            '/map',
            1
        )
        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            10
        )
        # self.obstacle_sub = self.create_subscription(
        #     MarkerArray,
        #     '/obstacles',
        #     self.obstacle_callback,
        #     10
        # )


        self.map = GridMap(100, 100, 0.5, self.vehicle)
        #Narrow corridor
        # for x in range(10, 40):
        #     self.map.set_obstacle(x, 15)
        #     self.map.set_obstacle(x, 35)

        # # Openings
        # for x in range(22, 28):
        #     self.map.grid[x, 15] = 0
        #     self.map.grid[x, 35] = 0

        # U-shape obstacle
        # for y in range(10, 35):
        #     self.map.set_obstacle(20, y)
        #     self.map.set_obstacle(35, y)

        # for x in range(20, 36):
        #     self.map.set_obstacle(x, 10)

        # Parking slots
        # for y in range(5, 45, 5):
        #     for x in range(5, 45):
        #         if x % 8 != 0:
        #             self.map.set_obstacle(x, y)

        # Diagonal funnel
        # for i in range(20, 60):
        #     self.map.set_obstacle(i, 20)
        #     self.map.set_obstacle(i + 10, 40)

        # for j in range(20, 41):
        #     self.map.set_obstacle(20, j)
        #     self.map.set_obstacle(70, j)

        # for x in range(10, 90):
        #     y1 = 40 + int(8 * math.sin(x / 6))
        #     y2 = 60 + int(8 * math.sin(x / 6))
        #     self.map.set_obstacle(x, y1)
        #     self.map.set_obstacle(x, y2)

        # --- obstacles near start (2, 2) ---
        
        obstacles = []

        # left vertical wall
        for y in np.arange(4.0, 10.0, 0.5):
            obstacles.append((5.0, y))

        # right vertical wall
        for y in np.arange(4.0, 10.0, 0.5):
            obstacles.append((9.0, y))

        # bottom wall
        for x in np.arange(5.0, 9.5, 0.5):
            obstacles.append((x, 4.0))


        for ox, oy in obstacles:
            ix = int(ox / self.map.res)
            iy = int(oy / self.map.res)

            if 0 <= ix < self.map.grid.shape[0] and 0 <= iy < self.map.grid.shape[1]:
                self.map.set_obstacle(ix, iy)
            else:
                self.get_logger().warn(
                    f"Obstacle ({ox:.2f}, {oy:.2f}) out of map bounds"
                )


        self.obs_pub = self.create_publisher(
            MarkerArray,
            '/obstacles',
            1
        )

        self.planner = HybridAStar(
            self.map,
            resolution=0.5,
            #yaw_resolution=0.25, #old
            yaw_resolution = 0.174,  # ~0.087 rad
            vehicle=self.vehicle,
            step_size=0.5
        )

        # self.obs_pub = self.create_publisher(
        #     MarkerArray,
        #     '/obstacles',
        #     1
        # )

        self.timer = self.create_timer(1.0, lambda : self.run())

    # def obstacle_callback(self, msg: MarkerArray):
    #     # clear grid
    #     self.map.grid[:] = 0

    #     for m in msg.markers:
    #         ix = int(m.pose.position.x / self.map.res)
    #         iy = int(m.pose.position.y / self.map.res)
    #         self.map.set_obstacle(ix, iy)


    def goal_callback(self, msg):
        x = msg.pose.position.x
        y = msg.pose.position.y

        # quaternion → yaw
        q = msg.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        self.goal = (x, y, yaw)
        self.goal_received = True

        self.get_logger().info(
            f"Goal received: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}"
        )
        #new

        goal_ix = int(x / self.map.res)
        goal_iy = int(y / self.map.res)
        self.planner.hmap = compute_2d_costmap(
            self.map.grid, goal_ix, goal_iy
        )



    def run(self):
        self.publish_occupancy_grid()
        # if not self.goal_received:
        #     return
        start = (2.0, 2.0, 0.0)
        goal = self.goal

        path = self.planner.plan(start, self.goal)
        if not path:
            self.get_logger().warn("No path found")
            return

        msg = Path()
        msg.header.frame_id = "map"

        for x, y, yaw in path:
            pose = PoseStamped()    
            pose.pose.position.x = x
            pose.pose.position.y = y
            msg.poses.append(pose)

        #self.publish_obstacles()
        
        self.pub.publish(msg)
        self.get_logger().info("Path published")



    # def publish_obstacles(self):
    #     marker_array = MarkerArray()
    #     marker_id = 0

    #     for x in range(self.map.grid.shape[0]):
    #         for y in range(self.map.grid.shape[1]):
    #             if self.map.grid[x, y] == 1:
    #                 m = Marker()
    #                 m.header.frame_id = "map"
    #                 m.header.stamp = self.get_clock().now().to_msg()
    #                 m.ns = "obstacles"
    #                 m.id = marker_id
    #                 marker_id += 1

    #                 m.type = Marker.CUBE
    #                 m.action = Marker.ADD

    #                 m.pose.position.x = x * self.map.res
    #                 m.pose.position.y = y * self.map.res
    #                 m.pose.position.z = 0.0

    #                 m.scale.x = self.map.res
    #                 m.scale.y = self.map.res
    #                 m.scale.z = 0.1

    #                 m.color.r = 1.0
    #                 m.color.g = 0.0
    #                 m.color.b = 0.0
    #                 m.color.a = 1.0

    #                 marker_array.markers.append(m)

    #     self.obs_pub.publish(marker_array)

    def publish_occupancy_grid(self):
        grid_msg = OccupancyGrid()

        grid_msg.header.stamp = self.get_clock().now().to_msg()
        grid_msg.header.frame_id = "map"

        height, width = self.map.grid.shape

        grid_msg.info.resolution = self.map.res
        grid_msg.info.width = width
        grid_msg.info.height = height

        grid_msg.info.origin.position.x = 0.0
        grid_msg.info.origin.position.y = 0.0
        grid_msg.info.origin.position.z = 0.0
        grid_msg.info.origin.orientation.w = 1.0

        data = []
        for y in range(height):
            for x in range(width):
                data.append(100 if self.map.grid[x, y] == 1 else 0)

        grid_msg.data = data
        self.map_pub.publish(grid_msg)


        # def publish_obstacles(self):
        #     marker_array = MarkerArray()
        #     marker_id = 0

        # for x in range(self.map.grid.shape[0]):
        #     for y in range(self.map.grid.shape[1]):
        #         if self.map.grid[x, y] == 1:
        #             m = Marker()
        #             m.header.frame_id = "map"
        #             m.header.stamp = self.get_clock().now().to_msg()
        #             m.ns = "obstacles"
        #             m.id = marker_id
        #             marker_id += 1

        #             m.type = Marker.CUBE
        #             m.action = Marker.ADD

        #             m.pose.position.x = (x + 0.5) * self.map.res
        #             m.pose.position.y = (y + 0.5) * self.map.res
        #             m.pose.position.z = 0.1

        #             m.scale.x = self.map.res
        #             m.scale.y = self.map.res
        #             m.scale.z = 0.2

        #             m.color.r = 1.0
        #             m.color.g = 0.0
        #             m.color.b = 0.0
        #             m.color.a = 1.0

        #             marker_array.markers.append(m)

        # self.obs_pub.publish(marker_array)



def main():
    rclpy.init()
    node = HybridAStarNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()