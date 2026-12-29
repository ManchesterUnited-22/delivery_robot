import json
import math
import queue
import re
import subprocess
import threading
import time

import rclpy

from rclpy.node import Node
from rclpy.clock import Clock, ClockType

from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import String

from .campus import (
    WORLD,
    START,
    NODES,
    DOCK_YAW,
    STATIONS,
    PICKUP_STATION,
    ROBOT_TOP_Z,
    camera_config,
    CAMPUS_CX,
    CAMPUS_CY
)


# =====================================================
# MISSION CONFIGURATION
# =====================================================

LEGS = [
    ("DEPOT", "LIBRARY", "Thu vien"),
    ("LIBRARY", "LECTURE", "Giang duong"),
    ("LECTURE", "FINISH", "Duong chinh")
]

PARCEL_Z = ROBOT_TOP_Z + 0.10

TRAY_Z = ROBOT_TOP_Z - 0.035 / 2

LID_MAX_ANGLE = 1.1


# =====================================================
# QUATERNION
# =====================================================

def quat(yaw, pitch=0.0):

    c = math.cos(yaw / 2)

    s = math.sin(yaw / 2)

    cp = math.cos(pitch / 2)

    sp = math.sin(pitch / 2)

    return (
        -s * sp,
        c * sp,
        s * cp,
        c * cp
    )


# =====================================================
# GAZEBO POSE
# =====================================================

def pose_fields(x, y, z, yaw=0.0, pitch=0.0):

    qx, qy, qz, qw = quat(yaw, pitch)

    return (
        f'position {{ x: {x} y: {y} z: {z} }} '
        f'orientation {{ '
        f'x: {qx} y: {qy} z: {qz} w: {qw} '
        f'}}'
    )


def pose_text(name, x, y, z, yaw=0.0, pitch=0.0):

    return (
        f'pose {{ '
        f'name: "{name}" '
        f'{pose_fields(x, y, z, yaw, pitch)} '
        f'}}'
    )


def hide(name):

    return pose_text(
        name,
        0,
        0,
        -5
    )


# =====================================================
# GAZEBO SERVICE WITH RETRY
# =====================================================

def gz_service(
    service,
    reqtype,
    request,
    *,
    attempts=1,
    timeout_ms=2000
):

    command = [
        "gz",
        "service",

        "-s",
        service,

        "--reqtype",
        reqtype,

        "--reptype",
        "gz.msgs.Boolean",

        "--timeout",
        str(timeout_ms),

        "--req",
        request
    ]

    last_error = "No response"

    for attempt in range(1, attempts + 1):

        try:

            result = subprocess.run(
                command,

                capture_output=True,

                text=True,

                timeout=timeout_ms / 1000.0 + 3.0
            )

            if (
                result.returncode == 0

                and re.search(
                    r"\bdata:\s*true\b",
                    result.stdout
                )
            ):
                return

            last_error = (
                (result.stdout or "")
                + "\n"
                + (result.stderr or "")
            ).strip()

            if not last_error:

                last_error = (
                    f"Exit code {result.returncode}"
                )

        except subprocess.TimeoutExpired:

            last_error = (
                "Gazebo service timed out"
            )

        except OSError as exc:

            last_error = str(exc)

        # Retry temporary errors.

        if attempt < attempts:

            print(
                f"[ANIMATION] {service}: "
                f"{last_error} | "
                f"retry {attempt}/{attempts - 1}",

                flush=True
            )

            time.sleep(0.25 * attempt)

    raise RuntimeError(
        f"{service}: "
        f"{last_error} "
        f"after {attempts} attempt(s)"
    )


# =====================================================
# MOVE ANIMATION PROPS
# =====================================================

def move_props(*poses):

    if not poses:
        return

    gz_service(

        f"/world/{WORLD}/set_pose_vector",

        "gz.msgs.Pose_V",

        " ".join(poses),

        attempts=4,

        timeout_ms=5000

    )


# =====================================================
# CARGO LID POSE
# =====================================================

def lid_pose(x, y, yaw, angle):

    delta = (
        -0.275
        + 0.275 * math.cos(angle)
    )

    return pose_text(

        "cargo_animation_lid",

        x + delta * math.cos(yaw),

        y + delta * math.sin(yaw),

        ROBOT_TOP_Z
        + 0.275 * math.sin(angle),

        yaw,

        -angle

    )


# =====================================================
# TRANSFER TRAY POSE
# =====================================================

def tray_pose(src, dst):

    yaw = math.atan2(

        dst[1] - src[1],

        dst[0] - src[0]

    )

    return pose_text(

        "transfer_tray",

        (src[0] + dst[0]) / 2,

        (src[1] + dst[1]) / 2,

        TRAY_Z,

        yaw

    )


# =====================================================
# SMOOTH ANIMATION
# =====================================================

def smoothstep(t):

    return t * t * (3 - 2 * t)


# =====================================================
# CAMERA TRACKING
# =====================================================

def track_camera(
    enable,
    offset=(-5.0, 4.0, 7.0)
):

    x, y, z = offset

    message = (

        'track_mode: 2 '
        'follow_target { name: "delivery_robot" } '

        f'follow_offset {{ '
        f'x: {x:.5f} '
        f'y: {y:.5f} '
        f'z: {z:.5f} '
        f'}} '

        'follow_pgain: 0.2 '
        'track_pgain: 0.2'

        if enable

        else 'track_mode: 0'

    )

    try:

        gz_service(

            "/gui/track",

            "gz.msgs.CameraTrack",

            message

        )

        return

    except (
        RuntimeError,
        subprocess.TimeoutExpired
    ):

        pass

    result = subprocess.run(

        [
            "gz",
            "topic",

            "-t",
            "/gui/track",

            "-m",
            "gz.msgs.CameraTrack",

            "-p",
            message
        ],

        capture_output=True,

        text=True,

        timeout=3

    )

    if result.returncode != 0:

        raise RuntimeError(
            (
                result.stdout
                + result.stderr
            ).strip()
        )


# =====================================================
# CAMERA ORBIT
# =====================================================

def orbit_offset(
    azimuth,
    elevation,
    distance
):

    az = math.radians(azimuth)

    el = math.radians(elevation)

    h = distance * math.cos(el)

    return (

        h * math.cos(az),

        h * math.sin(az),

        distance * math.sin(el)

    )


def move_camera(eye, target):

    dx, dy, dz = (

        target[i] - eye[i]

        for i in range(3)

    )

    yaw = math.atan2(dy, dx)

    pitch = math.atan2(
        -dz,
        math.hypot(dx, dy)
    )

    gz_service(

        "/gui/move_to/pose",

        "gz.msgs.GUICamera",

        f"pose {{ "
        f"{pose_fields(*eye, yaw, pitch)} "
        f"}}"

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

        # ---------------------------------------------
        # CAMERA CONFIGURATION
        # ---------------------------------------------

        self.view_mode, _ = camera_config()

        self.declare_parameter(
            "camera_view",
            self.view_mode
        )

        self.declare_parameter(
            "camera_custom",
            False
        )

        self.declare_parameter(
            "camera_azimuth",
            270.0
        )

        self.declare_parameter(
            "camera_elevation",
            89.9
        )

        self.declare_parameter(
            "camera_distance",
            45.0
        )

        self.declare_parameter(
            "camera_auto_close",
            True
        )

        self.declare_parameter(
            "camera_request_id",
            ""
        )

        self.add_on_set_parameters_callback(
            self.validate_camera_parameter
        )

        self.camera_feedback = self.create_publisher(

            String,

            "/mission/camera_feedback",

            10

        )

        self.camera_lock = threading.Lock()

        self.camera_custom = False

        self.camera_auto_close = True

        self.camera_spec = self.read_camera_spec()

        self.camera_applied = self.camera_spec

        self.camera_busy = False

        self.camera_timer = self.create_timer(

            0.15,

            self.update_view,

            clock=Clock(
                clock_type=ClockType.STEADY_TIME
            )

        )

        self.create_timer(

            0.2,

            self.tick

        )

        self.log("Mission Node san sang")


    # =================================================
    # VALIDATE CAMERA PARAMETERS
    # =================================================

    def validate_camera_parameter(
        self,
        parameters
    ):

        ranges = {

            "camera_azimuth": (0.0, 360.0),

            "camera_elevation": (15.0, 89.9),

            "camera_distance": (3.0, 95.0)

        }

        for p in parameters:

            if (
                p.name == "camera_view"

                and p.value not in (
                    "top",
                    "robot"
                )
            ):

                return SetParametersResult(

                    successful=False,

                    reason="camera_view: top or robot"

                )

            if p.name in ranges:

                lo, hi = ranges[p.name]

                if (
                    not isinstance(
                        p.value,
                        (int, float)
                    )

                    or not math.isfinite(p.value)

                    or not lo <= p.value <= hi
                ):

                    return SetParametersResult(

                        successful=False,

                        reason=f"{p.name}: {lo} - {hi}"

                    )

        return SetParametersResult(
            successful=True
        )


    # =================================================
    # READ CAMERA CONFIGURATION
    # =================================================

    def read_camera_spec(self):

        return tuple(

            self.get_parameter(p).value

            for p in (

                "camera_view",

                "camera_custom",

                "camera_azimuth",

                "camera_elevation",

                "camera_distance",

                "camera_auto_close",

                "camera_request_id"

            )

        )


    # =================================================
    # UPDATE CAMERA
    # =================================================

    def update_view(self):

        spec = self.read_camera_spec()

        self.camera_spec = spec

        self.view_mode, self.camera_custom = spec[:2]

        self.camera_auto_close = spec[5]

        if (
            self.camera_busy

            or spec == self.camera_applied
        ):
            return

        self.camera_busy = True

        threading.Thread(

            target=self.apply_view,

            args=(spec,),

            daemon=True

        ).start()


    # =================================================
    # APPLY CAMERA VIEW
    # =================================================

    def apply_view(self, spec):

        (
            mode,
            custom,
            az,
            el,
            distance,
            auto_close,
            request_id
        ) = spec

        try:

            with self.camera_lock:

                if spec != self.camera_spec:
                    return

                self.apply_camera_pose(spec)

                self.log(
                    f"CAMERA: {mode}"
                )

            self.camera_applied = spec

            ok = True

            reason = ""

        except (
            RuntimeError,
            OSError,
            subprocess.TimeoutExpired
        ) as exc:

            self.camera_applied = spec

            self.get_logger().warning(
                f"Camera: {exc}"
            )

            ok = False

            reason = str(exc)

        finally:

            self.camera_busy = False

        if rclpy.ok():

            self.camera_feedback.publish(

                String(

                    data=json.dumps({

                        "id": request_id,

                        "ok": ok,

                        "mode": mode,

                        "reason": reason

                    })

                )

            )


    # =================================================
    # APPLY CAMERA POSE
    # =================================================

    def apply_camera_pose(self, spec):

        (
            mode,
            custom,
            az,
            el,
            distance,
            _,
            _
        ) = spec

        if mode == "top":

            track_camera(False)

            if custom:

                dx, dy, dz = orbit_offset(

                    az,

                    el,

                    distance

                )

                move_camera(

                    (
                        CAMPUS_CX + dx,

                        CAMPUS_CY + dy,

                        dz
                    ),

                    (
                        CAMPUS_CX,

                        CAMPUS_CY,

                        0.0
                    )

                )

            else:

                _, pose = camera_config("top")

                x, y, z, _, pitch, yaw = map(
                    float,
                    pose.split()
                )

                gz_service(

                    "/gui/move_to/pose",

                    "gz.msgs.GUICamera",

                    f"pose {{ "
                    f"{pose_fields(x, y, z, yaw, pitch)} "
                    f"}}"

                )

        else:

            if custom:

                track_camera(

                    True,

                    orbit_offset(

                        az,

                        el,

                        distance

                    )

                )

            else:

                track_camera(True)


    # =================================================
    # SIMULATION TIME
    # =================================================

    def now(self):

        return (
            self.get_clock().now().nanoseconds
            / 1e9
        )


    def log(self, text):

        self.get_logger().info(text)


    # =================================================
    # START NEXT DELIVERY LEG
    # =================================================

    def start_leg(self):

        start, goal, label = LEGS[self.index]

        self.phase = "DRIVING"

        self.request_pub.publish(

            String(

                data=json.dumps({

                    "id": self.index + 1,

                    "start": start,

                    "goal": goal

                })

            )

        )

        self.log(

            f"CHANG {self.index + 1}: "

            f"{start} -> {label}"

        )


    # =================================================
    # MISSION STATE MACHINE
    # =================================================

    def tick(self):

        if (

            self.phase == "WAIT"

            and self.request_pub.get_subscription_count() > 0

        ):

            self.phase = "LOADING"

            self.log(
                "MISSION START | Nhan 2 kien hang tai kho"
            )

            threading.Thread(

                target=self.animate_pickup,

                daemon=True

            ).start()

        elif self.phase in (

            "LOADING",

            "ANIMATING"

        ):

            try:

                ok, error = self.result.get_nowait()

            except queue.Empty:

                return

            if not ok:

                self.phase = "ERROR"

                self.get_logger().error(error)

                return

            if self.phase == "LOADING":

                self.log(

                    "DA NHAN 2 KIEN HANG TAI KHO "
                    "(MO PHONG)"

                )

            else:

                self.delivered += 1

                self.index += 1

                self.log(

                    f"GIAO HANG THANH CONG "

                    f"{self.delivered}/2"

                )

            self.start_leg()


    # =================================================
    # RECEIVE DWA STATUS
    # =================================================

    def status_cb(self, msg):

        try:

            data = json.loads(msg.data)

            if (

                self.phase != "DRIVING"

                or data["id"] != self.index + 1

            ):

                return

            state = data["state"]

        except (
            ValueError,
            TypeError,
            KeyError
        ):

            return

        # ---------------------------------------------
        # PLANNING ERROR
        # ---------------------------------------------

        if state == "ERROR":

            self.phase = "ERROR"

            self.get_logger().error(

                data.get("reason", "A* error")

            )

        # ---------------------------------------------
        # ARRIVED AT DELIVERY STATION
        # ---------------------------------------------

        elif state == "ARRIVED" and self.index < 2:

            goal = LEGS[self.index][1]

            try:

                x, y, yaw = (

                    float(data[k])

                    for k in ("x", "y", "yaw")

                )

                tx, ty = NODES[goal]

                sx, sy, _ = STATIONS[goal]

                angle = yaw - DOCK_YAW[goal]

                if not all(

                    math.isfinite(v)

                    for v in (x, y, yaw)

                ):

                    raise ValueError(
                        "Pose khong hop le"
                    )

                if (

                    math.hypot(
                        x - tx,
                        y - ty
                    ) > 0.26

                    or abs(

                        math.atan2(

                            math.sin(angle),

                            math.cos(angle)

                        )

                    ) > 0.45

                    or math.hypot(

                        x - sx,

                        y - sy

                    ) > 1.50

                ):

                    raise ValueError(

                        "Robot chua do dung trong o giao nhan"

                    )

            except (

                ValueError,

                KeyError,

                TypeError

            ) as exc:

                self.phase = "ERROR"

                self.get_logger().error(
                    str(exc)
                )

                return

            self.phase = "ANIMATING"

            self.log(

                f"Da do trong o giao nhan "

                f"{LEGS[self.index][2]}"

            )

            threading.Thread(

                target=self.animate_delivery,

                args=(

                    self.index + 1,

                    goal,

                    x,

                    y,

                    yaw

                ),

                daemon=True

            ).start()

        # ---------------------------------------------
        # STOP AT ROAD CLOSURE
        # ---------------------------------------------

        elif state == "BLOCKED" and self.index == 2:

            self.phase = "DONE"

            self.log(

                "LiDAR: Phat hien duong dong do thi cong"

            )

            self.log(

                "DWA: Robot da dung an toan, "

                "khong vuot rao"

            )

            self.log(

                f"MISSION END | "

                f"Da giao {self.delivered}/2 | "

                f"ROBOT STOPPED"

            )

        elif state == "ARRIVED" and self.index == 2:

            self.phase = "ERROR"

            self.get_logger().error(

                "Da toi cuoi duong nhung "

                "khong phat hien rao chan"

            )


    # =================================================
    # SIMULATION SLEEP
    # =================================================

    def sleep_sim(self, seconds):

        end = self.now() + seconds

        while rclpy.ok() and self.now() < end:

            time.sleep(0.02)

        if not rclpy.ok():

            raise RuntimeError(
                "Mission stopped"
            )


    # =================================================
    # CLOSE-UP DELIVERY CAMERA
    # =================================================

    def close_view(
        self,
        x,
        y,
        yaw,
        station
    ):

        with self.camera_lock:

            if (

                self.view_mode != "robot"

                or (

                    self.camera_custom

                    and not self.camera_auto_close

                )

            ):

                return

            try:

                track_camera(False)

                sx, sy, _ = station

                dx = sx - x

                dy = sy - y

                length = max(

                    0.01,

                    math.hypot(dx, dy)

                )

                eye = (

                    x
                    - 5.2 * dx / length
                    - 3.0 * math.cos(yaw),

                    y
                    - 5.2 * dy / length
                    - 3.0 * math.sin(yaw),

                    5.8

                )

                target = (

                    (x + sx) / 2,

                    (y + sy) / 2,

                    0.65

                )

                move_camera(
                    eye,
                    target
                )

            except (

                RuntimeError,

                OSError,

                subprocess.TimeoutExpired

            ) as exc:

                self.get_logger().warning(

                    f"Camera: {exc}; "

                    f"tiep tuc nhiem vu"

                )


    # =================================================
    # FOLLOW ROBOT CAMERA
    # =================================================

    def follow_view(self):

        with self.camera_lock:

            if (

                self.camera_custom

                and not self.camera_auto_close

            ):

                return

            if self.view_mode == "robot":

                try:

                    if self.camera_custom:

                        (
                            _,
                            _,
                            az,
                            el,
                            distance,
                            _,
                            _
                        ) = self.camera_spec

                        track_camera(

                            True,

                            orbit_offset(

                                az,

                                el,

                                distance

                            )

                        )

                    else:

                        track_camera(True)

                except (

                    RuntimeError,

                    OSError,

                    subprocess.TimeoutExpired

                ) as exc:

                    self.get_logger().warning(

                        f"Camera: {exc}; "

                        f"co the xoay thu cong"

                    )


    # =================================================
    # OPEN CARGO LID
    # =================================================

    def open_lid(self, x, y, yaw):

        self.log(
            "ANIMATION: Mo nap khoang hang"
        )

        steps = 6

        for k in range(steps + 1):

            angle = LID_MAX_ANGLE * k / steps

            move_props(

                lid_pose(

                    x,

                    y,

                    yaw,

                    angle

                )

            )

            self.sleep_sim(0.125)


    # =================================================
    # CLOSE CARGO LID
    # =================================================

    def close_lid(self, x, y, yaw):

        self.log(
            "ANIMATION: Dong nap khoang hang"
        )

        steps = 6

        for k in range(steps + 1):

            angle = LID_MAX_ANGLE * (

                1.0 - k / steps

            )

            move_props(

                lid_pose(

                    x,

                    y,

                    yaw,

                    angle

                )

            )

            self.sleep_sim(0.125)

        move_props(

            hide("cargo_animation_lid")

        )


    # =================================================
    # SLIDE PARCEL THROUGH TRANSFER TRAY
    # =================================================

    def slide(self, name, src, dst, yaw):

        move_props(

            tray_pose(src, dst),

            pose_text(name, *src, yaw)

        )

        self.sleep_sim(0.35)

        steps = 12

        for k in range(1, steps + 1):

            t = smoothstep(

                k / steps

            )

            x, y, z = (

                a + (b - a) * t

                for a, b in zip(src, dst)

            )

            move_props(

                pose_text(

                    name,

                    x,

                    y,

                    z,

                    yaw

                )

            )

            self.sleep_sim(0.14)

        self.sleep_sim(0.3)


    # =================================================
    # PICKUP ANIMATION
    # =================================================

    def animate_pickup(self):

        try:

            x, y = START

            yaw = 0.0

            sx, sy, sz = PICKUP_STATION

            self.close_view(

                x,

                y,

                yaw,

                PICKUP_STATION

            )

            self.open_lid(

                x,

                y,

                yaw

            )

            # Pick up two parcels.

            for i, offset in (

                (1, -0.17),

                (2, 0.17)

            ):

                self.log(

                    f"ANIMATION: Nhan kien hang {i}/2"

                )

                self.slide(

                    f"parcel_{i}",

                    (

                        sx + offset,

                        sy,

                        sz

                    ),

                    (

                        x + offset * 0.8,

                        y,

                        PARCEL_Z

                    ),

                    yaw

                )

            # Hide parcels stored inside the cargo box.

            move_props(

                hide("transfer_tray"),

                hide("parcel_1"),

                hide("parcel_2")

            )

            self.close_lid(

                x,

                y,

                yaw

            )

            self.sleep_sim(0.25)

            self.follow_view()

            self.result.put(

                (True, "")

            )

        except Exception as exc:

            self.result.put(

                (

                    False,

                    f"Pickup animation: {exc}"

                )

            )


    # =================================================
    # DELIVERY ANIMATION
    # =================================================

    def animate_delivery(
        self,
        n,
        goal,
        x,
        y,
        yaw
    ):

        try:

            station = STATIONS[goal]

            name = f"parcel_{n}"

            self.close_view(

                x,

                y,

                yaw,

                station

            )

            self.open_lid(

                x,

                y,

                yaw

            )

            self.log(

                f"ANIMATION: Dat kien {n} "

                f"qua khay len ke nhan"

            )

            self.slide(

                name,

                (

                    x,

                    y,

                    PARCEL_Z

                ),

                station,

                yaw

            )

            move_props(

                hide("transfer_tray")

            )

            self.close_lid(

                x,

                y,

                yaw

            )

            self.sleep_sim(0.3)

            self.follow_view()

            self.result.put(

                (True, "")

            )

        except Exception as exc:

            self.result.put(

                (

                    False,

                    f"Delivery animation: {exc}"

                )

            )


# =====================================================
# MAIN
# =====================================================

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