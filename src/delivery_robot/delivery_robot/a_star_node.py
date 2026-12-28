import json

import rclpy

from rclpy.node import Node

from rclpy.qos import (
    QoSProfile,
    DurabilityPolicy,
    ReliabilityPolicy
)

from std_msgs.msg import String
from geometry_msgs.msg import PoseArray, Pose

from .campus import route_points, dist


PATH_QOS = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE
)


class AStarNode(Node):

    def __init__(self):

        super().__init__("a_star_node")

        self.pub = self.create_publisher(
            String,
            "/mission/path",
            PATH_QOS
        )

        self.path_pub = self.create_publisher(
            PoseArray,
            "/global_path",
            PATH_QOS
        )

        self.status_pub = self.create_publisher(
            String,
            "/mission/status",
            10
        )

        self.create_subscription(
            String,
            "/mission/request",
            self.request,
            10
        )

        self.get_logger().info(
            "A* Node san sang"
        )

    def request(self, msg):

        req = {}

        try:

            req = json.loads(msg.data)

            names, points = route_points(
                req["start"],
                req["goal"]
            )

            length = sum(
                dist(a, b)
                for a, b in zip(points, points[1:])
            )

            self.pub.publish(
                String(data=json.dumps({
                    "id": req["id"],
                    "goal": req["goal"],
                    "points": points
                }))
            )

            # PUBLISH GLOBAL PATH
            path = PoseArray()

            path.header.frame_id = "map"

            path.header.stamp = (
                self.get_clock().now().to_msg()
            )

            for x, y in points:

                p = Pose()

                p.position.x = float(x)
                p.position.y = float(y)

                p.orientation.w = 1.0

                path.poses.append(p)

            self.path_pub.publish(path)

            self.get_logger().info(
                f"A*: {' -> '.join(names)} | "
                f"{len(points)} diem | "
                f"{length:.1f} m"
            )

        except (
            ValueError,
            KeyError,
            TypeError
        ) as exc:

            self.get_logger().error(
                f"A* error: {exc}"
            )

            self.status_pub.publish(
                String(data=json.dumps({
                    "id": req.get("id", -1),
                    "state": "ERROR",
                    "reason": str(exc)
                }))
            )


def main():

    rclpy.init()

    node = AStarNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == "__main__":

    main()