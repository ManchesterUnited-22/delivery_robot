import argparse
import copy
import math
import os
import subprocess
import tempfile

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, Pose


SAME_LANE_GOAL_X = 0.0


# =====================================================
# TIM TOA DO TREN GLOBAL PATH
# =====================================================

def crossing(points, x):

    for i, (a, b) in enumerate(zip(points, points[1:])):

        if a[0] <= x <= b[0] and b[0] > a[0]:

            t = (x - a[0]) / (b[0] - a[0])

            return i, (
                x,
                a[1] + t * (b[1] - a[1])
            )

    raise ValueError(f"A* path khong di qua x={x}")


def same_lane_goal(points, x):

    i, goal = crossing(points, x)

    prefix = points[:i + 1] + [goal]

    if not all(-2.0 <= y <= -0.25 for _, y in prefix):

        raise ValueError(
            "A* path khong nam trong lan phai"
        )

    return i, goal


# =====================================================
# TAO MODEL VAT CAN TINH
# =====================================================

def box_sdf(
    name,
    length,
    width,
    height,
    color,
    collision=True
):

    geometry = (
        f"<geometry><box>"
        f"<size>{length} {width} {height}</size>"
        f"</box></geometry>"
    )

    collision_xml = (
        f'<collision name="collision">{geometry}</collision>'
        if collision else ""
    )

    return f"""<?xml version="1.0"?>
<sdf version="1.10">

  <model name="{name}">

    <static>true</static>

    <link name="body">

      <pose>0 0 {height / 2:.3f} 0 0 0</pose>

      {collision_xml}

      <visual name="visual">

        {geometry}

        <material>
          <ambient>{color}</ambient>
          <diffuse>{color}</diffuse>
        </material>

      </visual>

    </link>

  </model>

</sdf>"""


# =====================================================
# SCENARIO NODE
# =====================================================

class ScenarioNode(Node):

    def __init__(self, scenario, world_name):

        super().__init__("scenario_node")

        self.scenario = scenario
        self.world_name = world_name

        self.path = None

        self.sent = False
        self.failed = False

        self.create_subscription(
            PoseArray,
            "/scenario/base_path",
            self.path_callback,
            10
        )

        self.path_pub = self.create_publisher(
            PoseArray,
            "/global_path",
            10
        )

        self.create_timer(
            0.2,
            self.publish_path
        )

        self.get_logger().info(
            f"Kich ban {scenario}: dang cho A*"
        )

    # =================================================
    # SPAWN MODEL
    # =================================================

    def spawn(self, name, sdf, x, y):

        with tempfile.TemporaryDirectory() as directory:

            filename = os.path.join(
                directory,
                name + ".sdf"
            )

            with open(filename, "w", encoding="utf-8") as f:

                f.write(sdf)

            try:

                result = subprocess.run(
                    [
                        "ros2",
                        "run",
                        "ros_gz_sim",
                        "create",

                        "-world",
                        self.world_name,

                        "-name",
                        name,

                        "-file",
                        filename,

                        "-x",
                        str(x),

                        "-y",
                        str(y),

                        "-z",
                        "0.0"
                    ],

                    capture_output=True,
                    text=True,
                    timeout=20
                )

            except (
                OSError,
                subprocess.TimeoutExpired
            ) as exc:

                self.get_logger().error(
                    f"Khong tao duoc {name}: {exc}"
                )

                return False

        output = result.stdout + result.stderr

        if (
            result.returncode != 0
            or "entity creation successful" not in output.lower()
        ):

            self.get_logger().error(
                f"Khong tao duoc {name}: {output}"
            )

            return False

        self.get_logger().info(
            f"Da tao {name} tai ({x:.2f}, {y:.2f})"
        )

        return True

    # =================================================
    # XU LY GLOBAL PATH
    # =================================================

    def path_callback(self, msg):

        if (
            self.path is not None
            or self.failed
            or len(msg.poses) < 2
        ):

            return

        points = [
            (p.position.x, p.position.y)
            for p in msg.poses
        ]

        try:

            path = copy.deepcopy(msg)

            # KICH BAN 2:
            # GIU NGUYEN DUONG A* RE TRAI

            if self.scenario == 2:

                goal = points[-1]

            # KICH BAN 1, 3, 4:
            # GIAO HANG CUNG LAN PHAI

            else:

                i, goal = same_lane_goal(
                    points,
                    SAME_LANE_GOAL_X
                )

                path.poses = list(
                    path.poses[:i + 1]
                )

                last = path.poses[-1].position

                if math.hypot(
                    last.x - goal[0],
                    last.y - goal[1]
                ) > 1e-6:

                    p = Pose()

                    p.position.x = goal[0]
                    p.position.y = goal[1]

                    p.orientation.w = 1.0

                    path.poses.append(p)

            # KICH BAN 3:
            # TAO THUNG HANG TREN LAN PHAI

            if self.scenario == 3:

                _, (x, y) = crossing(
                    points,
                    -8.8
                )

                if not self.spawn(
                    "scenario_obstacle",

                    box_sdf(
                        "scenario_obstacle",
                        1.2,
                        0.8,
                        1.2,
                        "0.95 0.35 0.04 1"
                    ),

                    x,
                    y
                ):

                    raise RuntimeError(
                        "Tao vat can that bai"
                    )

            # KICH BAN 4:
            # RAO CHAN TOAN BO MAT DUONG

            elif self.scenario == 4:

                if not self.spawn(
                    "scenario_barrier",

                    box_sdf(
                        "scenario_barrier",
                        0.65,
                        5.2,
                        1.2,
                        "0.85 0.08 0.08 1"
                    ),

                    -8.8,
                    0.0
                ):

                    raise RuntimeError(
                        "Tao rao chan that bai"
                    )

            # MOC DIEM GIAO HANG BEN PHAI

            if self.scenario != 2:

                if not self.spawn(
                    "scenario_delivery_point",

                    box_sdf(
                        "scenario_delivery_point",
                        0.45,
                        0.45,
                        0.5,
                        "0.05 0.8 0.12 1",
                        collision=False
                    ),

                    goal[0],
                    -2.95
                ):

                    self.get_logger().warning(
                        "Khong tao duoc moc giao hang"
                    )

        except (ValueError, RuntimeError) as exc:

            self.failed = True

            self.get_logger().error(str(exc))

            return

        self.path = path

        self.get_logger().info(
            f"Kich ban {self.scenario} - "
            f"goal=({goal[0]:.2f}, {goal[1]:.2f})"
        )

    # =================================================
    # GUI DUONG DI CHO DWA
    # =================================================

    def publish_path(self):

        if (
            self.path is None
            or self.sent
            or self.failed
        ):

            return

        if self.path_pub.get_subscription_count() == 0:
            return

        self.path_pub.publish(self.path)

        self.sent = True

        self.get_logger().info(
            "Da gui Global Path cho DWA"
        )


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--scenario",
        type=int,
        choices=(1, 2, 3, 4),
        default=1
    )

    parser.add_argument(
        "--world-name",
        default="delivery_world"
    )

    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)

    node = ScenarioNode(
        args.scenario,
        args.world_name
    )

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