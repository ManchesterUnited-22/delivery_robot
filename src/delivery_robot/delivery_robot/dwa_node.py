"""A* path follower, static-obstacle bypass and Ackermann DWA controller."""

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
    START, WHEEL_BASE, LIDAR_OFFSET, ROBOT_RADIUS, CLOSURE_FRONT,
    ROADS, NODES, DOCK_YAW, on_road, dist, with_curves,
)

from .a_star_node import PATH_QOS


# =========================================================
# CONFIGURATION
# =========================================================

MAX_SPEED = 1.2
MAX_STEER = .5

DT = .1
ACCEL = .8

STOP_DISTANCE = 1.35
LOOKAHEAD = 1.5
DOCK_TOL = .23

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
    return math.atan2(math.sin(a), math.cos(a))


def projection(p, a, b):

    dx, dy = b[0]-a[0], b[1]-a[1]

    d2 = dx*dx+dy*dy

    t = 0.0 if d2 < 1e-9 else max(
        0.0,
        min(
            1.0,
            ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/d2
        )
    )

    return a[0]+t*dx, a[1]+t*dy


def nearest(p, path):

    best = (
        float("inf"),
        0,
        path[0]
    )

    for i, (a, b) in enumerate(zip(path, path[1:])):

        q = projection(p, a, b)

        d = dist(p, q)

        if d < best[0]:
            best = (d, i, q)

    return best


def target_point(p, path, lookahead=LOOKAHEAD):

    _, i, a = nearest(p, path)

    remaining = lookahead

    for b in path[i+1:]:

        length = dist(a, b)

        if length >= remaining and length > 1e-9:

            t = remaining/length

            return (
                a[0]+t*(b[0]-a[0]),
                a[1]+t*(b[1]-a[1])
            )

        remaining -= length
        a = b

    return path[-1]


# =========================================================
# PATH CLEARANCE
# =========================================================

def path_clear(
    path,
    obstacles,
    margin=ROBOT_RADIUS+.06
):

    if not obstacles:
        return True

    if len(path) < 2:
        return False

    pts = np.asarray(path, dtype=np.float64)

    obs = np.asarray(
        obstacles,
        dtype=np.float64
    ).reshape(-1,2)

    a = pts[:-1]
    d = pts[1:]-a

    d2 = np.sum(d*d, axis=1)

    rel = obs[:,None,:]-a[None,:,:]

    denom = np.where(
        d2 < 1e-9,
        1.0,
        d2
    )

    t = np.clip(
        np.sum(rel*d, axis=2)/denom,
        0.0,
        1.0
    )

    t[:, d2 < 1e-9] = 0.0

    delta = rel-t[:,:,None]*d

    return bool(
        np.all(
            np.sum(delta*delta,axis=2)>=margin*margin
        )
    )


# =========================================================
# OBSTACLE ZONES AND CLEARANCE
# =========================================================

# Each zone describes road and obstacle geometry.
# It does not prescribe a fixed bypass lane.

ZONES = {
    "CART": (
        "east", -8.8, 1.20, .80,
        (-14.0, -3.30),
        (-2.6, 2.6),
        0.0
    ),

    "WASTE": (
        "east", 3.0, .90, .76,
        (.50, 7.50),
        (-4.2, 2.6),
        0.0
    ),

    "DRAIN": (
        "east", 14.10, 1.20, .76,
        (9.95, 18.0),
        (8.3, 12.7),
        10.5
    ),

    "SERVICE": (
        "south", -5.10, 1.20, .76,
        (-9.40, -1.0),
        (16.8, 21.2),
        19.0
    ),
}

# Planned clearance from robot body to obstacle
PASS_GAP = .15

# Minimum clearance in the DWA prediction
HARD_GAP = .08

# Reserve for path following error
TRACK_BUFFER = .09

# Reserve from the road edge
ROAD_BUFFER = .035

PASS_CLEARANCE = (
    ROBOT_RADIUS
    + PASS_GAP
    + TRACK_BUFFER
)

FOOTPRINT = (
    ROBOT_RADIUS + ROAD_BUFFER
)*np.array([
    (0., 0.),
    (1., 0.),
    (-1., 0.),
    (0., 1.),
    (0., -1.),
    (.707, .707),
    (-.707, .707),
    (.707, -.707),
    (-.707, -.707),
])


# =========================================================
# LOCAL ROAD COORDINATES
# =========================================================

def to_sl(point, direction):

    x, y = point[:2]

    if direction == "east":
        return x, y

    return -y, x


def to_xy(s, l, direction):

    if direction == "east":
        return s, l

    return l, -s


def smooth01(t):

    t = max(0., min(1., t))

    return t*t*t*(10.+t*(-15.+6.*t))


# =========================================================
# ROAD BOUNDARY CHECK
# =========================================================

def road_envelope_clear(path):

    p = np.asarray(
        path,
        dtype=np.float64
    )

    xy = p[:,None,:]+FOOTPRINT[None,:,:]

    fx = xy[:,:,0]
    fy = xy[:,:,1]

    allowed = np.zeros(
        fx.shape,
        dtype=bool
    )

    for a,b,c,d in ROADS:

        allowed |= (
            (fx >= a)
            & (fx <= b)
            & (fy >= c)
            & (fy <= d)
        )

    return bool(np.all(allowed))


# =========================================================
# ESTIMATE OBSTACLE ENVELOPE
# =========================================================

def obstacle_bounds(key, points, pose):

    direction,sc,length,width,*_ = ZONES[key]

    sl = np.asarray(
        [
            to_sl(p,direction)
            for p in points
        ],
        dtype=np.float64
    )

    s0 = min(
        float(sl[:,0].min()),
        sc-length/2
    )

    s1 = max(
        float(sl[:,0].max()),
        sc+length/2
    )

    l0 = float(sl[:,1].min())
    l1 = float(sl[:,1].max())

    missing = max(
        0.,
        width-(l1-l0)
    )

    # Estimate hidden sides from the known dimensions
    # of static obstacles in the simulation.
    _, vehicle_l = to_sl(pose,direction)

    if l1-l0 < .35*width and vehicle_l < l0:

        l0 -= .15*missing
        l1 += .85*missing

    elif l1-l0 < .35*width and vehicle_l > l1:

        l0 -= .85*missing
        l1 += .15*missing

    else:

        l0 -= missing/2
        l1 += missing/2

    return (
        s0-.025,
        s1+.025,
        l0-.035,
        l1+.035
    )


def envelope_points(bounds, direction):

    s0,s1,l0,l1 = bounds

    ss = np.linspace(
        s0,
        s1,
        max(2,math.ceil((s1-s0)/.12)+1)
    )

    ll = np.linspace(
        l0,
        l1,
        max(2,math.ceil((l1-l0)/.12)+1)
    )

    return [
        to_xy(s,l,direction)
        for s in ss
        for l in (l0,l1)
    ] + [
        to_xy(s,l,direction)
        for l in ll
        for s in (s0,s1)
    ]


# =========================================================
# LOCATE AFFECTED SEGMENT
# =========================================================

def zone_segment(path, key):

    direction,sc,_,_,span,lrange,_ = ZONES[key]

    sl = np.asarray([
        to_sl(p,direction)
        for p in path
    ])

    s = sl[:,0]
    l = sl[:,1]

    matches = np.flatnonzero(
        (s >= span[0]-.01)
        & (s <= span[1]+.01)
        & (l >= lrange[0]-.06)
        & (l <= lrange[1]+.06)
    )

    if not len(matches):
        return None

    m = int(
        matches[
            np.argmin(
                np.abs(s[matches]-sc)
            )
        ]
    )

    lo = hi = m

    indices = set(matches.tolist())

    while lo-1 in indices and s[lo-1] <= s[lo]+.02:

        lo -= 1

    while hi+1 in indices and s[hi+1] >= s[hi]-.02:

        hi += 1

    return (
        (lo,hi,sl)
        if hi-lo >= 3
        else None
    )


# =========================================================
# ADAPTIVE OBSTACLE BYPASS
# =========================================================

def adaptive_bypass(
    path,
    key,
    pose,
    obstacles,
    points
):

    direction,sc,_,_,span,lrange,divider = ZONES[key]

    segment = zone_segment(path,key)

    if segment is None:
        return None

    lo,hi,sl = segment

    bounds = obstacle_bounds(
        key,
        points,
        pose
    )

    s0,s1,l0,l1 = bounds

    inflated = envelope_points(
        bounds,
        direction
    )

    check = list(obstacles)+inflated

    vehicle_s,_ = to_sl(
        pose,
        direction
    )

    plateau0 = s0-PASS_CLEARANCE
    plateau1 = s1+PASS_CLEARANCE

    s = sl[lo:hi+1,0]
    base = sl[lo:hi+1,1]

    base_at = float(
        np.interp(sc,s,base)
    )

    # Calculate the closest safe position on both sides.
    sides = [
        l0-PASS_CLEARANCE,
        l1+PASS_CLEARANCE
    ]

    best = None

    for side,nearest_l in enumerate(sides):

        # Try the smallest displacement first.
        for extra in (0.,.10,.22,.36):

            lane = nearest_l + (
                -extra if side == 0 else extra
            )

            # The entire vehicle must remain within the road.
            if not (
                lrange[0]+ROBOT_RADIUS+ROAD_BUFFER
                <= lane
                <= lrange[1]-ROBOT_RADIUS-ROAD_BUFFER
            ):
                continue

            for lead in (3.4,4.2,2.7):

                start = max(
                    float(s[0]),
                    plateau0-lead,
                    vehicle_s-.15
                )

                end = min(
                    float(s[-1]),
                    plateau1+lead
                )

                if (
                    start >= plateau0-.25
                    or end <= plateau1+.25
                ):
                    continue

                left_d = plateau0-start
                right_d = end-plateau1

                # Quintic transition:
                # smooth deviation and smooth return.
                weights = np.array([
                    smooth01((q-start)/left_d)
                    if q < plateau0
                    else smooth01((end-q)/right_d)
                    if q > plateau1
                    else 1.
                    for q in s
                ])

                new_l = base+(lane-base)*weights

                middle = [
                    to_xy(
                        float(a),
                        float(b),
                        direction
                    )
                    for a,b in zip(s,new_l)
                ]

                if not road_envelope_clear(middle):
                    continue

                if not path_clear(
                    middle,
                    check,
                    ROBOT_RADIUS+PASS_GAP
                ):
                    continue

                # Penalize entering the opposite lane.
                baseline_cross = max(
                    0.,
                    base_at+ROBOT_RADIUS-divider
                )

                crossing = max(
                    0.,
                    lane+ROBOT_RADIUS-divider
                )-baseline_cross

                offset = abs(lane-base_at)

                integrated = float(
                    np.mean(np.abs(new_l-base))
                )

                cost = (
                    4.*max(0.,crossing)
                    + offset
                    + .5*integrated
                    + .35*extra
                )

                if best is None or cost < best[0]:

                    candidate = (
                        path[:lo]
                        + middle
                        + path[hi+1:]
                    )

                    best = (cost,candidate)

    if best is None:
        return None

    return best[1]


# =========================================================
# FILTER LIDAR POINTS BY OBSTACLE ZONE
# =========================================================

def observed_zone_points(key, obstacles):

    direction,sc,length,width,span,lrange,divider = ZONES[key]

    points = []

    for p in obstacles:

        s,l = to_sl(p,direction)

        if (
            abs(s-sc) <= length/2+.27
            and lrange[0] <= l <= lrange[1]
        ):

            if key != "WASTE" or l >= -2.60:

                points.append(p)

    return points


# =========================================================
# LOG OBSTACLE AVOIDANCE
# =========================================================

def detour_summary(
    key,
    old_path,
    new_path,
    pose,
    obstacles
):

    direction,sc,_,_,_,_,divider = ZONES[key]

    before = zone_segment(old_path,key)

    after = zone_segment(new_path,key)

    if before is None or after is None:
        return "duong vong thich nghi"

    def lateral(segment):

        i,j,sl = segment

        return float(
            np.interp(
                sc,
                sl[i:j+1,0],
                sl[i:j+1,1]
            )
        )

    ref = lateral(before)

    dest = lateral(after)

    pts = observed_zone_points(
        key,
        obstacles
    )

    if not pts:

        return (
            f"do lech ngang du kien "
            f"{abs(dest-ref):.2f} m"
        )

    s0,s1,l0,l1 = obstacle_bounds(
        key,
        pts,
        pose
    )

    i,j,sl = after

    local = sl[i:j+1]

    ds = np.maximum(
        np.maximum(
            s0-local[:,0],
            local[:,0]-s1
        ),
        0.
    )

    dl = np.maximum(
        np.maximum(
            l0-local[:,1],
            local[:,1]-l1
        ),
        0.
    )

    gap = float(
        np.min(np.hypot(ds,dl))
    )-ROBOT_RADIUS

    side = (
        "lat trai"
        if dest > ref
        else "lat phai"
    )

    lane = (
        "than xe trong lan"
        if dest+ROBOT_RADIUS <= divider
        else (
            "lan nhe vach giua"
            if dest <= divider
            else "tam xe qua vach giua khi can"
        )
    )

    return (
        f"{side} {abs(dest-ref):.2f} m | "
        f"ho vat can du kien {gap:.2f} m | "
        f"{lane}"
    )


# =========================================================
# DETECT AND PLAN OBSTACLE AVOIDANCE
# =========================================================

def find_detour(
    goal,
    pose,
    path,
    obstacles,
    handled
):

    x,y,_ = pose

    keys = []

    if goal == "LIBRARY" and x < -7.5:

        keys.append("CART")

    if goal == "LECTURE" and x < 4.3 and y < 2.:

        keys.append("WASTE")

    if goal == "FINISH" and y > 7.1 and x < 14.:

        keys.append("DRAIN")

    if goal == "FINISH" and x > 15. and y > 4.5:

        keys.append("SERVICE")

    for key in keys:

        if key in handled:
            continue

        direction,sc,length,width,span,lrange,divider = ZONES[key]

        points = observed_zone_points(
            key,
            obstacles
        )

        if not points:
            continue

        bounds = obstacle_bounds(
            key,
            points,
            pose
        )

        vehicle_s,_ = to_sl(
            pose,
            direction
        )

        # Ignore obstacles that have already been passed.
        if vehicle_s > bounds[1]+ROBOT_RADIUS:
            continue

        check = envelope_points(
            bounds,
            direction
        )

        # Keep the original lane when the path is clear.
        if path_clear(
            path,
            check,
            ROBOT_RADIUS+PASS_GAP
        ):
            continue

        candidate = adaptive_bypass(
            path,
            key,
            pose,
            obstacles,
            points
        )

        if candidate is not None:

            return candidate,key,False

        # Stop when there is no valid bypass.
        if bounds[0]-vehicle_s <= 2.15:

            return None,key,True

    return None,None,False


# =========================================================
# VECTORIZED ACKERMANN DWA
# =========================================================

class DWAPlanner:

    def __init__(self):

        self._route_ref = None

        self._footprint = ROBOT_RADIUS*np.array([
            (0,0),
            (1,0),
            (-1,0),
            (0,1),
            (0,-1),
            (.707,.707),
            (.707,-.707),
            (-.707,.707),
            (-.707,-.707),
        ],dtype=np.float64)

        self._steers = np.arange(
            -10,
            11,
            dtype=np.float64
        )*.05


    def _prepare_route(self,route):

        if route is self._route_ref:
            return

        self._route_ref = route

        pts = np.asarray(
            route,
            dtype=np.float64
        )

        self._a = pts[:-1]

        self._d = pts[1:]-pts[:-1]

        self._d2 = np.sum(
            self._d*self._d,
            axis=1
        )

        self._denom = np.where(
            self._d2 < 1e-9,
            1.0,
            self._d2
        )


    def plan(
        self,
        pose,
        current,
        target,
        route,
        obstacles,
        limit
    ):

        x,y,yaw = pose

        vmax = min(
            limit,
            MAX_SPEED,
            max(0.0,current)+ACCEL*DT
        )

        if vmax <= 0 or len(route) < 2:

            return 0.,0.

        vmin = min(
            vmax,
            max(0.0,current-ACCEL*DT)
        )

        speeds = np.array(
            sorted(set([
                vmax,
                (vmax+vmin)/2,
                max(vmin,vmax*.5)
            ])),
            dtype=np.float64
        )

        speeds = speeds[speeds >= .01]

        if not speeds.size:

            return 0.,0.

        v = np.repeat(
            speeds,
            len(self._steers)
        )

        steer = np.tile(
            self._steers,
            len(speeds)
        )

        omega = (
            v/WHEEL_BASE
            * np.tan(steer)
        )

        n = len(v)

        px = np.full(n,x)
        py = np.full(n,y)
        h = np.full(n,yaw)

        safe = np.ones(
            n,
            dtype=bool
        )

        clearance2 = np.full(
            n,
            4.0
        )

        obs = np.asarray(
            obstacles,
            dtype=np.float64
        ).reshape(-1,2)

        if len(obs):

            obs = obs[
                np.sum(
                    (obs-[x,y])**2,
                    axis=1
                ) < 9.0
            ]

        # Predict candidate trajectories.
        for _ in range(8):

            h += omega*.15

            px += v*np.cos(h)*.15

            py += v*np.sin(h)*.15

            fx = (
                px[:,None]
                + self._footprint[:,0]
            )

            fy = (
                py[:,None]
                + self._footprint[:,1]
            )

            inside = np.zeros(
                fx.shape,
                dtype=bool
            )

            for a,b,c,d in ROADS:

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

            # Collision and minimum clearance.
            if len(obs):

                d2 = (
                    (px[:,None]-obs[:,0])**2
                    + (py[:,None]-obs[:,1])**2
                )

                closest = np.min(
                    d2,
                    axis=1
                )

                safe &= (
                    closest
                    >= (ROBOT_RADIUS+HARD_GAP)**2
                )

                clearance2 = np.minimum(
                    clearance2,
                    closest
                )

            if not np.any(safe):

                return 0.,0.

        # Calculate distance to global route.
        self._prepare_route(route)

        end = np.column_stack(
            (px,py)
        )

        rel = (
            end[:,None,:]
            - self._a[None,:,:]
        )

        t = np.clip(
            np.sum(
                rel*self._d,
                axis=2
            )/self._denom,
            0.,
            1.
        )

        t[:,self._d2 < 1e-9] = 0.

        delta = (
            rel
            - t[:,:,None]*self._d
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

        # Desired steering angle.
        angle = wrap(
            math.atan2(
                target[1]-y,
                target[0]-x
            )-yaw
        )

        desired = math.atan2(
            2*WHEEL_BASE*math.sin(angle),
            max(.1,dist((x,y),target))
        )

        desired = max(
            -MAX_STEER,
            min(MAX_STEER,desired)
        )

        dh = (
            np.arctan2(
                target[1]-py,
                target[0]-px
            )-h
        )

        heading = np.abs(
            np.arctan2(
                np.sin(dh),
                np.cos(dh)
            )
        )

        # DWA cost function.
        cost = (
            np.hypot(
                px-target[0],
                py-target[1]
            )
            + .60*heading
            + .50*np.abs(desired-steer)
            + 1.05*deviation
            - .20*v
            + .08/(np.sqrt(clearance2)+.1)
        )

        cost[~safe] = np.inf

        i = int(
            np.argmin(cost)
        )

        if not np.isfinite(cost[i]):

            return 0.,0.

        return (
            float(v[i]),
            float(steer[i])
        )


# =========================================================
# SPEED AND LOOKAHEAD CONTROL
# =========================================================

def control_parameters(
    pose,
    route,
    goal,
    handled
):

    x,y,yaw = pose

    distance = dist(
        (x,y),
        route[-1]
    )

    dock = (
        goal in DOCK_YAW
        and distance < 3.0
    )

    target = target_point(
        (x,y),
        route,
        1.0 if dock else LOOKAHEAD
    )

    angle = abs(
        wrap(
            math.atan2(
                target[1]-y,
                target[0]-x
            )-yaw
        )
    )

    limit = (
        .80
        if handled and (
            goal != "FINISH"
            or y > 2.2
        )
        else MAX_SPEED
    )

    if angle > .25:

        limit = min(limit,.65)

    if dock:

        limit = min(limit,.45)

    if distance < 1.5:

        limit = min(
            limit,
            max(.10,distance*.50)
        )

    if goal == "FINISH" and x > 22:

        limit = min(limit,.40)

    return target,limit


# =========================================================
# FINAL ROAD CLOSURE
# =========================================================

def barrier_distance(pose, obstacles):

    x,y,_ = pose

    if x <= 21.8 or abs(y+1.45) > .9:

        return None

    front = [
        ox-x
        for ox,oy in obstacles

        if ox > x
        and abs(oy-y) < .67
        and abs(ox-CLOSURE_FRONT) < .75
    ]

    return min(front) if front else None


# =========================================================
# ROS 2 NODE
# =========================================================

class DWANode(Node):

    def __init__(self):

        super().__init__("dwa_node")

        self.planner = DWAPlanner()

        self.pose = (*START,0.)

        self.offset = None

        self.velocity = 0.

        self.measured_speed = 0.

        self.last_odom = None

        self.last_scan = None

        self.obstacles = []

        self.route = []

        self.id = -1

        self.goal = ""

        self.done = False

        self.handled = set()

        self.last_state = ""

        # Publishers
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

        # Subscriptions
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
            "DWA Node san sang - curbside docking"
        )


    def now(self):

        return (
            self.get_clock().now().nanoseconds
            / 1e9
        )


    def report(self,state,reason=""):

        if state == self.last_state:
            return

        self.last_state = state

        self.status.publish(
            String(
                data=json.dumps({
                    "id":self.id,
                    "state":state,
                    "reason":reason,
                    "x":self.pose[0],
                    "y":self.pose[1],
                    "yaw":self.pose[2]
                })
            )
        )

        self.get_logger().info(
            f"DWA: {state} {reason}"
        )


    def drive(self,v,steer=0.):

        msg = Twist()

        msg.linear.x = float(v)

        msg.angular.z = float(
            v/WHEEL_BASE*math.tan(steer)
        )

        self.cmd.publish(msg)

        self.velocity = v


    def path_cb(self,msg):

        try:

            data = json.loads(msg.data)

            id_ = int(data["id"])

            pts = [
                (float(p[0]),float(p[1]))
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


    def odom_cb(self,msg):

        p = msg.pose.pose.position

        q = msg.pose.pose.orientation

        if self.offset is None:

            self.offset = (
                START[0]-p.x,
                START[1]-p.y
            )

        yaw = math.atan2(
            2*(q.w*q.z+q.x*q.y),
            1-2*(q.y*q.y+q.z*q.z)
        )

        self.pose = (
            p.x+self.offset[0],
            p.y+self.offset[1],
            yaw
        )

        self.measured_speed = math.hypot(
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y
        )

        self.last_odom = self.now()


    def scan_cb(self,msg):

        if self.offset is None:

            return

        x,y,yaw = self.pose

        lx = (
            x+LIDAR_OFFSET*math.cos(yaw)
        )

        ly = (
            y+LIDAR_OFFSET*math.sin(yaw)
        )

        pts = []

        valid = False

        for i,r in enumerate(msg.ranges):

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
                lx+r*math.cos(a),
                ly+r*math.sin(a)
            ))

        if valid:

            self.obstacles = pts

            self.last_scan = self.now()


    # =====================================================
    # MAIN CONTROL LOOP
    # =====================================================

    def control(self):

        now = self.now()

        # Stop on missing/stale sensor data.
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

        x,y,yaw = self.pose

        distance = dist(
            (x,y),
            self.route[-1]
        )

        tol = (
            DOCK_TOL
            if self.goal in DOCK_YAW
            else .32
        )

        # Verify the vehicle has entered the delivery bay.
        if distance <= tol:

            self.drive(0)

            if self.measured_speed < .06:

                if (
                    self.goal in DOCK_YAW
                    and abs(
                        wrap(
                            yaw-DOCK_YAW[self.goal]
                        )
                    ) > .45
                ):

                    self.report(
                        "WAITING",
                        "Sai huong do xe; kiem tra o giao nhan"
                    )

                    return

                self.done = True

                self.report(
                    "ARRIVED",
                    "Da vao o giao nhan"
                    if self.goal in DOCK_YAW
                    else ""
                )

            return

        # Adaptive obstacle avoidance.
        bypass,key,must_stop = find_detour(
            self.goal,
            self.pose,
            self.route,
            self.obstacles,
            self.handled
        )

        if bypass is not None:

            detail = detour_summary(
                key,
                self.route,
                bypass,
                self.pose,
                self.obstacles
            )

            self.route = bypass

            self.handled.add(key)

            self.get_logger().info(
                f"LiDAR: {DETOUR_LABELS[key]} | {detail}"
            )

        elif must_stop:

            self.drive(0)

            self.report(
                "WAITING",
                f"{DETOUR_LABELS[key]}: khong co duong vuot"
            )

            return

        # Stop before the construction barrier.
        if self.goal == "FINISH":

            front = barrier_distance(
                self.pose,
                self.obstacles
            )

            if front is not None and front <= STOP_DISTANCE:

                self.drive(0)

                if self.measured_speed < .06:

                    self.done = True

                    self.report(
                        "BLOCKED",
                        "Duong dong do thi cong; khong vuot rao"
                    )

                return

        # Calculate local trajectory.
        target,limit = control_parameters(
            self.pose,
            self.route,
            self.goal,
            self.handled
        )

        v,steer = self.planner.plan(
            self.pose,
            self.velocity,
            target,
            self.route,
            self.obstacles,
            limit
        )

        self.drive(v,steer)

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