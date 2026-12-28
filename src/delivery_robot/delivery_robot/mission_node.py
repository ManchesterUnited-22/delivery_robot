import json
import math
import queue
import re
import subprocess
import threading
import time

import rclpy

from rclpy.node import Node
from std_msgs.msg import String

from .campus import (
    WORLD,
    STATIONS,
    ROBOT_TOP_Z
)


# =====================================================
# BA CHANG CUA NHIEM VU
# =====================================================

LEGS = [
    ("DEPOT", "LIBRARY", "Thu vien"),
    ("LIBRARY", "LECTURE", "Giang duong"),
    ("LECTURE", "FINISH", "Duong chinh"),
]


# =====================================================
# QUATERNION
# =====================================================

def quat(yaw, pitch=0.0):

    c = math.cos(yaw/2)
    s = math.sin(yaw/2)

    cp = math.cos(pitch/2)
    sp = math.sin(pitch/2)

    return (
        -s*sp,
        c*sp,
        s*cp,
        c*cp
    )


# =====================================================
# TAO GAZEBO POSE MESSAGE
# =====================================================

def pose_text(
    name,
    x,
    y,
    z,
    yaw=0.0,
    pitch=0.0
):

    qx, qy, qz, qw = quat(
        yaw,
        pitch
    )

    return (
        f'pose {{ '
        f'name: "{name}" '
        f'position {{ '
        f'x: {x} y: {y} z: {z} '
        f'}} '
        f'orientation {{ '
        f'x: {qx} y: {qy} z: {qz} w: {qw} '
        f'}} '
        f'}}'
    )


# =====================================================
# CAP NHAT VI TRI MODEL ANIMATION
# =====================================================

def move_props(*poses):

    result = subprocess.run(
        [
            "gz",
            "service",
            "-s",
            f"/world/{WORLD}/set_pose_vector",

            "--reqtype",
            "gz.msgs.Pose_V",

            "--reptype",
            "gz.msgs.Boolean",

            "--timeout",
            "2000",

            "--req",
            " ".join(poses)
        ],

        capture_output=True,
        text=True,
        timeout=4
    )

    if (
        result.returncode != 0
        or not re.search(
            r"data:\s*true",
            result.stdout
        )
    ):

        raise RuntimeError(
            "Gazebo animation: "
            + (result.stdout+result.stderr).strip()
        )


# =====================================================
# MISSION NODE
# =====================================================

class MissionNode(Node):

    def __init__(self):

        super().__init__("mission_node")

        self.request_pub = self.create_publisher(
            String,
            "/mission/request",
            10
        )

        self.create_subscription(
            String,
            "/mission/status",
            self.status_cb,
            10
        )

        self.index = 0

        self.delivered = 0

        self.phase = "WAIT"

        self.result = queue.Queue()

        self.create_timer(
            .2,
            self.tick
        )

        self.get_logger().info(
            "Mission Node san sang"
        )

    def now(self):

        return (
            self.get_clock().now().nanoseconds
            / 1e9
        )

    def log(self, text):

        self.get_logger().info(text)

    # =================================================
    # KHOI DONG CHANG MOI
    # =================================================

    def start_leg(self):

        start, goal, label = LEGS[self.index]

        self.phase = "DRIVING"

        self.request_pub.publish(
            String(data=json.dumps({
                "id": self.index+1,
                "start": start,
                "goal": goal
            }))
        )

        self.log(
            f"CHANG {self.index+1}: "
            f"{start} -> {label}"
        )

    # =================================================
    # QUAN LY NHIEM VU
    # =================================================

    def tick(self):

        if (
            self.phase == "WAIT"
            and self.request_pub.get_subscription_count() > 0
        ):

            self.log("MISSION START")

            self.log(
                "Da nhan 2 kien hang tai kho (mo phong)"
            )

            self.start_leg()

        elif self.phase == "ANIMATING":

            try:

                ok, error = self.result.get_nowait()

            except queue.Empty:

                return

            if not ok:

                self.phase = "ERROR"

                self.get_logger().error(error)

                return

            self.delivered += 1

            self.log(
                f"GIAO HANG THANH CONG "
                f"{self.delivered}/2"
            )

            self.index += 1

            self.start_leg()

    # =================================================
    # NHAN TRANG THAI TU DWA VA A*
    # =================================================

    def status_cb(self, msg):

        try:

            data = json.loads(msg.data)

            if (
                self.phase != "DRIVING"
                or data["id"] != self.index+1
            ):

                return

            state = data["state"]

        except (
            ValueError,
            TypeError,
            KeyError
        ):

            return

        # LOI LAP DUONG DI
        if state == "ERROR":

            self.phase = "ERROR"

            self.get_logger().error(
                data.get("reason", "A* error")
            )

        # DA TOI TRAM GIAO HANG
        elif state == "ARRIVED" and self.index < 2:

            self.phase = "ANIMATING"

            goal = LEGS[self.index][1]

            self.log(
                f"Da toi {LEGS[self.index][2]}; "
                f"robot dung de giao hang"
            )

            threading.Thread(
                target=self.animate,

                args=(
                    self.index+1,
                    goal,
                    data
                ),

                daemon=True

            ).start()

        # DA DUNG TRUOC RAO CHAN
        elif state == "BLOCKED" and self.index == 2:

            self.phase = "DONE"

            self.log(
                "LiDAR: Phat hien duong bi chan"
            )

            self.log(
                "DWA: Robot da dung an toan"
            )

            self.log(
                f"MISSION END | "
                f"Da giao {self.delivered}/2 | "
                f"ROBOT STOPPED"
            )

        elif state == "ARRIVED" and self.index == 2:

            self.phase = "ERROR"

            self.get_logger().error(
                "Da toi cuoi duong nhung khong phat hien rao chan"
            )

    # =================================================
    # CHO THEO THOI GIAN MO PHONG
    # =================================================

    def sleep_sim(self, seconds):

        end = self.now()+seconds

        while rclpy.ok() and self.now() < end:

            time.sleep(.02)

        if not rclpy.ok():

            raise RuntimeError(
                "Mission stopped"
            )

    # =================================================
    # ANIMATION GIAO HANG
    # =================================================

    def animate(self, n, goal, data):

        try:

            x = float(data["x"])
            y = float(data["y"])
            yaw = float(data["yaw"])

            sx, sy, sz = STATIONS[goal]

            name = f"parcel_{n}"

            # VI TRI NAP KHI MO HOAC DONG
            def lid(angle):

                delta = (
                    -.275
                    + .275*math.cos(angle)
                )

                return pose_text(
                    "cargo_animation_lid",

                    x+delta*math.cos(yaw),

                    y+delta*math.sin(yaw),

                    ROBOT_TOP_Z+.275*math.sin(angle),

                    yaw,

                    -angle
                )

            # BUOC 1: MO NAP

            self.log(
                "ANIMATION: Mo nap thung hang"
            )

            for k in range(9):

                move_props(
                    lid(1.1*k/8)
                )

                self.sleep_sim(.10)

            # BUOC 2: CHUYEN KIEN HANG

            self.log(
                "ANIMATION: Chuyen kien hang toi diem nhan"
            )

            for k in range(21):

                t = k/20

                z = (
                    (ROBOT_TOP_Z+.12)*(1-t)
                    + sz*t
                    + .5*math.sin(math.pi*t)
                )

                move_props(
                    pose_text(
                        name,
                        x+(sx-x)*t,
                        y+(sy-y)*t,
                        z,
                        yaw
                    )
                )

                self.sleep_sim(.12)

            # BUOC 3: DONG NAP

            self.log(
                "ANIMATION: Dong nap thung hang"
            )

            for k in range(9):

                move_props(
                    lid(1.1*(1-k/8))
                )

                self.sleep_sim(.10)

            # AN MODEL NAP MINH HOA

            move_props(
                pose_text(
                    "cargo_animation_lid",
                    0,
                    0,
                    -5
                )
            )

            self.sleep_sim(.3)

            self.result.put(
                (True, "")
            )

        except Exception as e:

            self.result.put(
                (False, str(e))
            )


def main():

    rclpy.init()

    node = MissionNode()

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