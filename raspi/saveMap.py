import rclpy
from rclpy.node import Node
from slam_toolbox.srv import SaveMap
from std_msgs.msg import String

class SaveMapClient(Node):
    def __init__(self):
        super().__init__('save_map_client')
        self.cli = self.create_client(SaveMap, '/slam_toolbox/save_map')
        while not self.cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().info('サービス待機中...')
        self.req = SaveMap.Request()
        self.req.name = String()
        self.req.name.data = 'map'
        self.future = self.cli.call_async(self.req)

rclpy.init()
node = SaveMapClient()
rclpy.spin_until_future_complete(node, node.future)
rclpy.shutdown()

