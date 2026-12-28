import json
import math
import numpy as np

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from .campus import (
    START,
    WHEEL_BASE,
    LIDAR_OFFSET,
    ROBOT_RADIUS,
    CLOSURE_FRONT,
    ROADS,
    on_road,
    dist,
    with_curves
)

from .a_star_node import PATH_QOS


# =========================================================
# CONFIGURATION
# =========================================================

MAX_SPEED = 1.2

MAX_STEER = 0.5

DT = 0.1

ACCEL = 0.8

STOP_DISTANCE = 1.35

LOOKAHEAD = 1.5


DETOUR_LABELS = {
    "CART": "Xe day bao tri",
    "WASTE": "Xe thu gom rac",
    "DRAIN": "Khu bao tri ho ga",
    "SERVICE": "Xe phuc vu cang tin",
}


# =========================================================
# MATH HELPERS
# =========================================================

def wrap(a):

    return math.atan2(
        math.sin(a),
        math.cos(a)
    )


def projection(p, a, b):

    dx = b[0] - a[0]
    dy = b[1] - a[1]

    d2 = dx*dx + dy*dy

    if d2 < 1e-9:

        t = 0.0

    else:

        t = max(
            0.0,
            min(
                1.0,
                (
                    (p[0]-a[0])*dx
                    + (p[1]-a[1])*dy
                ) / d2
            )
        )

    return (
        a[0] + t*dx,
        a[1] + t*dy
    )


def nearest(p, path):

    best = (
        float("inf"),
        0,
        path[0]
    )

    for i, (a, b) in enumerate(
        zip(path, path[1:])
    ):

        q = projection(p, a, b)

        d = dist(p, q)

        if d < best[0]:

            best = (d, i, q)

    return best


def target_point(p, path):

    _, i, a = nearest(p, path)

    remaining = LOOKAHEAD

    for b in path[i+1:]:

        length = dist(a, b)

        if length >= remaining and length > 1e-9:

            t = remaining / length

            return (
                a[0] + t*(b[0]-a[0]),
                a[1] + t*(b[1]-a[1])
            )

        remaining -= length

        a = b

    return path[-1]


# =========================================================
# VECTORIZED PATH CLEARANCE
# =========================================================

def path_clear(
    path,
    obstacles,
    margin=ROBOT_RADIUS + .06
):

    if not obstacles:
        return True

    if len(path) < 2:
        return False

    pts = np.asarray(
        path,
        dtype=np.float64
    )

    obs = np.asarray(
        obstacles,
        dtype=np.float64
    ).reshape(-1, 2)

    a = pts[:-1]

    d = pts[1:] - a

    d2 = np.sum(
        d*d,
        axis=1
    )

    rel = (
        obs[:, None, :]
        - a[None, :, :]
    )

    denom = np.where(
        d2 < 1e-9,
        1.0,
        d2
    )

    t = np.clip(
        np.sum(rel*d, axis=2) / denom,
        0.0,
        1.0
    )

    t[:, d2 < 1e-9] = 0.0

    delta = (
        rel
        - t[:, :, None]*d
    )

    return bool(
        np.all(
            np.sum(delta*delta, axis=2)
            >= margin*margin
        )
    )


# =========================================================
# MODIFY GLOBAL PATH
# =========================================================

def splice_path(
    path,
    left,
    right,
    via,
    obstacles,
    cut=.65
):

    if left is None or right is None:
        return None

    if left >= right:
        return None

    middle = with_curves(
        [
            path[left],
            *via,
            path[right]
        ],
        cut=cut
    )

    if (
        all(on_road(*p) for p in middle)
        and path_clear(middle, obstacles)
    ):

        return (
            path[:left]
            + middle
            + path[right+1:]
        )

    return None


# =========================================================
# DETOUR AREA 1
# MAINTENANCE CART
# =========================================================

def first_detour_path(path, obstacles):

    # Right side first, then left side.

    for lane_y in (-1.65, 1.30):

        candidate = splice_path(

            path,

            0,

            len(path)-1,

            [
                (-11.0, lane_y),
                (-6.25, lane_y),
                (-3.0, -1.0)
            ],

            obstacles,

            cut=.8

        )

        if candidate is not None:

            return candidate

    return None


# =========================================================
# DETOUR AREA 2
# WASTE COLLECTION
# =========================================================

def approach_detour_path(path, obstacles):

    right = next(
        (
            i for i, p in enumerate(path)

            if abs(p[0]-7) < .08

            and p[1] >= 3.1
        ),
        None
    )

    alternatives = [

        # Right corridor

        [
            (1.25, -1.65),
            (4.1, -1.65),
            (5.5, -1.4),
            (6.65, -.2)
        ],

        # Left corridor

        [
            (2.0, .85),
            (4.65, .85),
            (6.2, 1.45)
        ]

    ]

    for via in alternatives:

        candidate = splice_path(
            path,
            0,
            right,
            via,
            obstacles,
            cut=.85
        )

        if candidate is not None:

            return candidate

    return None


# =========================================================
# DETOUR AREA 3
# DRAIN MAINTENANCE
# =========================================================

def loop_detour_path(path, obstacles):

    left = next(
        (
            i for i, p in enumerate(path)

            if p[0] >= 9.1

            and abs(p[1]-10.5) < .08
        ),
        None
    )

    right = next(
        (
            i for i, p in enumerate(path)

            if p[0] >= 16.65

            and abs(p[1]-10.5) < .08
        ),
        None
    )

    for lane_y in (11.70, 9.30):

        candidate = splice_path(
            path,
            left,
            right,
            [
                (10.65, lane_y),
                (14.75, lane_y)
            ],
            obstacles
        )

        if candidate is not None:

            return candidate

    return None


# =========================================================
# DETOUR AREA 4
# SERVICE VEHICLE
# =========================================================

def return_detour_path(path, obstacles):

    left = next(
        (
            i for i, p in enumerate(path)

            if p[0] > 18.9

            and 8.35 <= p[1] <= 8.85
        ),
        None
    )

    right = next(
        (
            i for i, p in enumerate(path)

            if abs(p[0]-19) < .08

            and 1.1 <= p[1] <= 1.5
        ),
        None
    )

    for lane_x in (20.20, 17.80):

        candidate = splice_path(
            path,
            left,
            right,
            [
                (lane_x, 7.0),
                (lane_x, 3.7)
            ],
            obstacles
        )

        if candidate is not None:

            return candidate

    return None


# =========================================================
# DETECT RANDOM STATIC OBSTACLES
# =========================================================

def find_detour(
    goal,
    pose,
    path,
    obstacles,
    handled
):

    x, y, _ = pose

    cases = []


    # -----------------------------------------------------
    # AREA 1
    # -----------------------------------------------------

    if (
        goal == "LIBRARY"
        and "CART" not in handled
        and x < -8.0
    ):

        points = [

            (a, b)

            for a, b in obstacles

            if -9.65 <= a <= -7.95

            and -2.6 <= b <= 2.6

        ]

        cases.append((
            "CART",
            first_detour_path,
            points,
            x < -11.7
        ))


    # -----------------------------------------------------
    # AREA 2
    # -----------------------------------------------------

    if (
        goal == "LECTURE"
        and "WASTE" not in handled
        and x < 3.0
        and y < 2.0
    ):

        points = [

            (a, b)

            for a, b in obstacles

            if 2.4 <= a <= 3.65

            and -2.6 <= b <= 2.6

        ]

        cases.append((
            "WASTE",
            approach_detour_path,
            points,
            x < 1.0
        ))


    # -----------------------------------------------------
    # AREA 3
    # -----------------------------------------------------

    if (
        goal == "FINISH"
        and "DRAIN" not in handled
        and y > 7.7
        and x < 12.1
    ):

        points = [

            (a, b)

            for a, b in obstacles

            if 12.15 <= a <= 13.85

            and 8.3 <= b <= 12.7

        ]

        cases.append((
            "DRAIN",
            loop_detour_path,
            points,
            x < 10.45
        ))


    # -----------------------------------------------------
    # AREA 4
    # -----------------------------------------------------

    if (
        goal == "FINISH"
        and "SERVICE" not in handled
        and x > 15.0
        and y > 5.2
    ):

        points = [

            (a, b)

            for a, b in obstacles

            if 16.8 <= a <= 21.2

            and 4.25 <= b <= 5.95

        ]

        cases.append((
            "SERVICE",
            return_detour_path,
            points,
            y > 7.25
        ))


    # -----------------------------------------------------
    # CHECK AND SELECT BYPASS
    # -----------------------------------------------------

    for key, planner, points, early in cases:

        # No obstacle detected

        if not points:

            continue

        # Obstacle does not intersect current route

        if path_clear(
            path,
            points,
            ROBOT_RADIUS + .10
        ):

            continue

        # Search alternative route

        candidate = planner(
            path,
            obstacles
        )

        if candidate is not None and early:

            return candidate, key, False

        # Stop if there is not enough distance

        if not early:

            return None, key, True

    return None, None, False


# =========================================================
# OPTIMIZED DYNAMIC WINDOW APPROACH - NUMPY
# =========================================================

class DWAPlanner:

    def __init__(self):

        self._route_ref = None

        self._footprint = ROBOT_RADIUS * np.array([

            (0, 0),

            (1, 0),

            (-1, 0),

            (0, 1),

            (0, -1),

            (.707, .707),

            (.707, -.707),

            (-.707, .707),

            (-.707, -.707)

        ], dtype=np.float64)

        self._steers = (
            np.arange(
                -10,
                11,
                dtype=np.float64
            ) * .05
        )


    # -----------------------------------------------------
    # CACHE GLOBAL PATH
    # -----------------------------------------------------

    def _prepare_route(self, route):

        if route is self._route_ref:

            return

        self._route_ref = route

        pts = np.asarray(
            route,
            dtype=np.float64
        )

        self._a = pts[:-1]

        self._d = pts[1:] - pts[:-1]

        self._d2 = np.sum(
            self._d*self._d,
            axis=1
        )

        self._denom = np.where(

            self._d2 < 1e-9,

            1.0,

            self._d2

        )


    # -----------------------------------------------------
    # PLAN LOCAL TRAJECTORY
    # -----------------------------------------------------

    def plan(
        self,
        pose,
        current,
        target,
        route,
        obstacles,
        limit
    ):

        x, y, yaw = pose

        vmax = min(

            limit,

            MAX_SPEED,

            max(0.0, current) + ACCEL*DT

        )

        if vmax <= 0 or len(route) < 2:

            return 0.0, 0.0

        vmin = min(

            vmax,

            max(0.0, current-ACCEL*DT)

        )

        speeds = np.array(

            sorted(set([

                vmax,

                (vmax+vmin)/2,

                max(vmin, vmax*.5)

            ])),

            dtype=np.float64

        )

        speeds = speeds[speeds >= .01]

        if not speeds.size:

            return 0.0, 0.0


        # Candidate velocities and steering

        v = np.repeat(
            speeds,
            len(self._steers)
        )

        steer = np.tile(
            self._steers,
            len(speeds)
        )

        omega = (
            v / WHEEL_BASE
            * np.tan(steer)
        )

        n = len(v)

        px = np.full(
            n, x,
            dtype=np.float64
        )

        py = np.full(
            n, y,
            dtype=np.float64
        )

        h = np.full(
            n, yaw,
            dtype=np.float64
        )

        safe = np.ones(
            n,
            dtype=bool
        )

        clearance2 = np.full(
            n,
            4.0
        )


        # Convert obstacle points to array

        obs = np.asarray(
            obstacles,
            dtype=np.float64
        ).reshape(-1, 2)

        if len(obs):

            obs = obs[

                np.sum(
                    (obs-[x, y])**2,
                    axis=1
                ) < 9.0

            ]


        # -------------------------------------------------
        # TRAJECTORY PREDICTION
        # -------------------------------------------------

        for _ in range(8):

            h += omega*.15

            px += v*np.cos(h)*.15

            py += v*np.sin(h)*.15


            # Check road boundaries

            fx = (
                px[:, None]
                + self._footprint[:, 0]
            )

            fy = (
                py[:, None]
                + self._footprint[:, 1]
            )

            inside = np.zeros(
                fx.shape,
                dtype=bool
            )

            for a, b, c, d in ROADS:

                inside |= (

                    (fx >= a)

                    & (fx <= b)

                    & (fy >= c)

                    & (fy <= d)

                )

            safe &= np.all(
                inside,
                axis=1
            )


            # Check collisions

            if len(obs):

                d2 = (

                    (px[:, None]-obs[:, 0])**2

                    + (py[:, None]-obs[:, 1])**2

                )

                closest = np.min(
                    d2,
                    axis=1
                )

                safe &= (
                    closest
                    >= (ROBOT_RADIUS+.04)**2
                )

                clearance2 = np.minimum(
                    clearance2,
                    closest
                )

            if not np.any(safe):

                return 0.0, 0.0


        # -------------------------------------------------
        # GLOBAL PATH DISTANCE
        # -------------------------------------------------

        self._prepare_route(route)

        end = np.column_stack(
            (px, py)
        )

        rel = (
            end[:, None, :]
            - self._a[None, :, :]
        )

        t = np.clip(

            np.sum(
                rel*self._d,
                axis=2
            ) / self._denom,

            0.0,

            1.0

        )

        t[:, self._d2 < 1e-9] = 0.0

        delta = (
            rel
            - t[:, :, None]*self._d
        )

        deviation = np.sqrt(

            np.min(

                np.sum(
                    delta*delta,
                    axis=2
                ),

                axis=1

            )

        )

        safe &= deviation <= .85


        # -------------------------------------------------
        # DESIRED STEERING
        # -------------------------------------------------

        angle = wrap(

            math.atan2(
                target[1]-y,
                target[0]-x
            ) - yaw

        )

        desired = math.atan2(

            2*WHEEL_BASE*math.sin(angle),

            max(
                .1,
                dist((x, y), target)
            )

        )

        desired = max(

            -MAX_STEER,

            min(MAX_STEER, desired)

        )


        # Heading cost

        dh = (

            np.arctan2(
                target[1]-py,
                target[0]-px
            ) - h

        )

        heading = np.abs(

            np.arctan2(
                np.sin(dh),
                np.cos(dh)
            )

        )


        # -------------------------------------------------
        # DWA COST FUNCTION
        # -------------------------------------------------

        cost = (

            np.hypot(
                px-target[0],
                py-target[1]
            )

            + .60*heading

            + .50*np.abs(desired-steer)

            + .75*deviation

            - .20*v

            + .08/(np.sqrt(clearance2)+.1)

        )

        cost[~safe] = np.inf

        i = int(
            np.argmin(cost)
        )

        if not np.isfinite(cost[i]):

            return 0.0, 0.0

        return (
            float(v[i]),
            float(steer[i])
        )


# =========================================================
# ROS 2 DWA NODE
# =========================================================

class DWANode(Node):

    def __init__(self):

        super().__init__("dwa_node")

        self.planner = DWAPlanner()

        self.pose = (*START, 0.0)

        self.offset = None

        self.velocity = 0.0

        self.measured_speed = 0.0

        self.last_odom = None

        self.last_scan = None

        self.obstacles = []

        self.route = []

        self.id = -1

        self.goal = ""

        self.done = False

        self.handled = set()

        self.last_state = ""


        # -------------------------------------------------
        # PUBLISHERS
        # -------------------------------------------------

        self.cmd = self.create_publisher(

            Twist,

            "/cmd_vel",

            10

        )

        self.status = self.create_publisher(

            String,

            "/mission/status",

            10

        )


        # -------------------------------------------------
        # SUBSCRIBERS
        # -------------------------------------------------

        self.create_subscription(

            String,

            "/mission/path",

            self.path_cb,

            PATH_QOS

        )

        self.create_subscription(

            Odometry,

            "/model/delivery_robot/odometry",

            self.odom_cb,

            qos_profile_sensor_data

        )

        self.create_subscription(

            LaserScan,

            "/scan",

            self.scan_cb,

            qos_profile_sensor_data

        )

        self.create_timer(
            DT,
            self.control
        )

        self.get_logger().info(
            "DWA Node san sang"
        )


    # -----------------------------------------------------
    # SIMULATION TIME
    # -----------------------------------------------------

    def now(self):

        return (
            self.get_clock().now().nanoseconds
            / 1e9
        )


    # -----------------------------------------------------
    # REPORT STATUS
    # -----------------------------------------------------

    def report(self, state, reason=""):

        if state == self.last_state:

            return

        self.last_state = state

        data = {

            "id": self.id,

            "state": state,

            "reason": reason,

            "x": self.pose[0],

            "y": self.pose[1],

            "yaw": self.pose[2]

        }

        self.status.publish(

            String(
                data=json.dumps(data)
            )

        )

        self.get_logger().info(
            f"DWA: {state} {reason}"
        )


    # -----------------------------------------------------
    # DRIVE ROBOT
    # -----------------------------------------------------

    def drive(self, v, steer=0.0):

        msg = Twist()

        msg.linear.x = float(v)

        msg.angular.z = float(

            v / WHEEL_BASE
            * math.tan(steer)

        )

        self.cmd.publish(msg)

        self.velocity = v


    # -----------------------------------------------------
    # RECEIVE GLOBAL PATH
    # -----------------------------------------------------

    def path_cb(self, msg):

        try:

            data = json.loads(msg.data)

            id_ = int(data["id"])

            pts = [

                (float(p[0]), float(p[1]))

                for p in data["points"]

            ]

            if id_ <= self.id or len(pts) < 2:

                return

            self.drive(0)

            self.id = id_

            self.goal = data["goal"]

            self.route = pts

            self.done = False

            self.handled = set()

            self.last_state = ""

            self.report("RUNNING")

        except (
            ValueError,
            KeyError,
            TypeError,
            IndexError
        ) as e:

            self.get_logger().error(
                f"Path error: {e}"
            )


    # -----------------------------------------------------
    # ODOMETRY CALLBACK
    # -----------------------------------------------------

    def odom_cb(self, msg):

        p = msg.pose.pose.position

        q = msg.pose.pose.orientation

        if self.offset is None:

            self.offset = (

                START[0]-p.x,

                START[1]-p.y

            )

        yaw = math.atan2(

            2*(q.w*q.z + q.x*q.y),

            1-2*(q.y*q.y + q.z*q.z)

        )

        self.pose = (

            p.x + self.offset[0],

            p.y + self.offset[1],

            yaw

        )

        self.measured_speed = math.hypot(

            msg.twist.twist.linear.x,

            msg.twist.twist.linear.y

        )

        self.last_odom = self.now()


    # -----------------------------------------------------
    # LIDAR CALLBACK
    # -----------------------------------------------------

    def scan_cb(self, msg):

        if self.offset is None:

            return

        x, y, yaw = self.pose

        lx = (
            x
            + LIDAR_OFFSET*math.cos(yaw)
        )

        ly = (
            y
            + LIDAR_OFFSET*math.sin(yaw)
        )

        pts = []

        valid = False

        for i, r in enumerate(msg.ranges):

            if math.isinf(r) and r > 0:

                valid = True

                continue

            if (
                not math.isfinite(r)
                or not msg.range_min <= r <= msg.range_max
            ):

                continue

            valid = True

            if r > 7.0:

                continue

            a = (

                yaw

                + msg.angle_min

                + i*msg.angle_increment

            )

            pts.append((

                lx + r*math.cos(a),

                ly + r*math.sin(a)

            ))

        if valid:

            self.obstacles = pts

            self.last_scan = self.now()


    # -----------------------------------------------------
    # MAIN CONTROL LOOP
    # -----------------------------------------------------

    def control(self):

        now = self.now()

        # Sensor safety check

        if (
            self.done
            or not self.route
            or self.last_odom is None
            or self.last_scan is None
            or now-self.last_odom > 1.5
            or now-self.last_scan > 1.5
        ):

            self.drive(0)

            return

        x, y, yaw = self.pose

        end = self.route[-1]

        distance = dist(
            (x, y),
            end
        )


        # -------------------------------------------------
        # ARRIVAL AT DELIVERY POINT
        # -------------------------------------------------

        if distance <= .32:

            self.drive(0)

            if self.measured_speed < .06:

                self.done = True

                self.report("ARRIVED")

            return


        # -------------------------------------------------
        # RANDOM OBSTACLE AVOIDANCE
        # -------------------------------------------------

        bypass, key, must_stop = find_detour(

            self.goal,

            self.pose,

            self.route,

            self.obstacles,

            self.handled

        )

        if bypass is not None:

            self.route = bypass

            self.handled.add(key)

            self.get_logger().info(

                f"LiDAR: {DETOUR_LABELS[key]} "

                f"- di vong an toan"

            )

        elif must_stop:

            self.drive(0)

            self.report(

                "WAITING",

                f"{DETOUR_LABELS[key]}: "

                f"khong co duong vuot"

            )

            return


        # -------------------------------------------------
        # FINAL ROAD CLOSURE
        # -------------------------------------------------

        if (
            self.goal == "FINISH"
            and x > 21.8
            and abs(y+1) < .9
        ):

            front = [

                ox-x

                for ox, oy in self.obstacles

                if ox > x

                and abs(oy-y) < .67

                and abs(ox-CLOSURE_FRONT) < .75

            ]

            if front and min(front) <= STOP_DISTANCE:

                self.drive(0)

                if self.measured_speed < .06:

                    self.done = True

                    self.report(

                        "BLOCKED",

                        "Duong dong do thi cong; "

                        "khong duoc vuot rao"

                    )

                return


        # -------------------------------------------------
        # LOOKAHEAD TARGET
        # -------------------------------------------------

        target = target_point(

            (x, y),

            self.route

        )

        angle = abs(

            wrap(

                math.atan2(

                    target[1]-y,

                    target[0]-x

                ) - yaw

            )

        )


        # -------------------------------------------------
        # SPEED CONTROL
        # -------------------------------------------------

        if self.handled and (
            self.goal != "FINISH"
            or y > 2.2
        ):

            limit = .80

        else:

            limit = MAX_SPEED


        # Reduce speed when turning

        if angle > .25:

            limit = min(
                limit,
                .65
            )


        # Reduce speed near delivery point

        if distance < 1.5:

            limit = min(

                limit,

                max(.12, distance*.5)

            )


        # Reduce speed near construction area

        if self.goal == "FINISH" and x > 22:

            limit = min(
                limit,
                .40
            )


        # -------------------------------------------------
        # OPTIMIZED DWA PLANNING
        # -------------------------------------------------

        v, steer = self.planner.plan(

            self.pose,

            self.velocity,

            target,

            self.route,

            self.obstacles,

            limit

        )

        self.drive(v, steer)

        if v <= 0:

            self.report(

                "WAITING",

                "Khong co quy dao an toan"

            )

        elif self.last_state == "WAITING":

            self.report(

                "RUNNING",

                "Tiep tuc"

            )


# =========================================================
# MAIN
# =========================================================

def main():

    rclpy.init()

    node = DWANode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if rclpy.ok():

            node.drive(0)

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == "__main__":

    main()