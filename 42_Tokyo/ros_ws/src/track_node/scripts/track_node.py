import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, MapMetaData
import numpy as np

class CircularTrackPublisher(Node):
    def __init__(self):
        super().__init__('circular_track_publisher')
        self.publisher = self.create_publisher(OccupancyGrid, 'map', 10)
        self.timer = self.create_timer(1.0, self.publish_map)

    def publish_map(self):
        resolution = 0.05  # 5cm
        size = int(10.0 / resolution)  # 10m -> 200 cells
        data = np.ones((size, size), dtype=np.int8) * 100  # 障害物で初期化

        cx, cy = size // 2, size // 2
        outer_r = int(5.0 / resolution)
        inner_r = int(4.0 / resolution)

        for y in range(size):
            for x in range(size):
                dx, dy = x - cx, y - cy
                dist = np.sqrt(dx*dx + dy*dy)
                if inner_r <= dist <= outer_r:
                    data[y, x] = 0  # 走行可能

        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.info = MapMetaData()
        grid.info.resolution = resolution
        grid.info.width = size
        grid.info.height = size
        grid.info.origin.position.x = -size * resolution / 2.0
        grid.info.origin.position.y = -size * resolution / 2.0
        grid.info.origin.orientation.w = 1.0
        grid.data = data.flatten().tolist()

        self.publisher.publish(grid)
        self.get_logger().info("Circular track map published")

def main(args=None):
    rclpy.init(args=args)
    node = CircularTrackPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
