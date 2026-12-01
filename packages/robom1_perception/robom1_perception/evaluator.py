"""Truth is used ONLY by this evaluator, never fed back into perception/control."""
from collections import OrderedDict

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_msgs.msg import Float64


def key(msg):
    return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec


def point(msg):
    return np.array([msg.point.x, msg.point.y, msg.point.z])


class ShuttleEvaluator(Node):
    def __init__(self):
        super().__init__('shuttle_evaluator')
        self.truth, self.estimates = OrderedDict(), OrderedDict()
        self.squared_error, self.count = 0.0, 0
        self.error_pub = self.create_publisher(Float64, 'shuttle/evaluation/position_error', 10)
        self.rmse_pub = self.create_publisher(Float64, 'shuttle/evaluation/position_rmse', 10)
        self.create_subscription(PointStamped, 'shuttle/ground_truth', self.on_truth, 10)
        self.create_subscription(PointStamped, 'shuttle/estimate/position', self.on_estimate, 10)

    def on_truth(self, msg):
        self.truth[key(msg)] = msg
        self.compare()

    def on_estimate(self, msg):
        self.estimates[key(msg)] = msg
        self.compare()

    def compare(self):
        for stamp in list(self.estimates):
            if stamp not in self.truth:
                continue
            estimate, truth = self.estimates.pop(stamp), self.truth.pop(stamp)
            if estimate.header.frame_id != truth.header.frame_id:
                continue
            error = float(np.linalg.norm(point(estimate)-point(truth)))
            self.count += 1
            self.squared_error += error*error
            self.error_pub.publish(Float64(data=error))
            self.rmse_pub.publish(Float64(data=float(np.sqrt(self.squared_error/self.count))))
        for cache in (self.truth, self.estimates):
            while len(cache) > 300:
                cache.popitem(last=False)


def main(args=None):
    rclpy.init(args=args)
    node = ShuttleEvaluator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
