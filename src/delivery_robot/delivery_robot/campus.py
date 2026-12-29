import math
import heapq
import random
import os

from pathlib import Path
from xml.sax.saxutils import escape


# =========================================================
# CONFIGURATION
# =========================================================

WORLD = "delivery_world"

START = (-14.0, -1.45)

WHEEL_BASE = 0.70
LIDAR_OFFSET = 0.25
ROBOT_RADIUS = 0.62
ROBOT_TOP_Z = 0.88

CLOSURE_X = 27.2
CLOSURE_FRONT = CLOSURE_X - .65 / 2

CAMPUS_XMIN, CAMPUS_XMAX = -32.0, 44.0
CAMPUS_YMIN, CAMPUS_YMAX = -15.0, 23.0

CAMPUS_WIDTH = CAMPUS_XMAX - CAMPUS_XMIN
CAMPUS_HEIGHT = CAMPUS_YMAX - CAMPUS_YMIN

CAMPUS_CX = (CAMPUS_XMIN + CAMPUS_XMAX) / 2.0
CAMPUS_CY = (CAMPUS_YMIN + CAMPUS_YMAX) / 2.0


# =========================================================
# ROAD MAP
# =========================================================

ROADS = [
    (-31.0, 40.0, -2.6, 2.6),
    (4.8, 9.2, 2.6, 12.7),
    (16.8, 21.2, 2.6, 12.7),
    (9.2, 16.8, 8.3, 12.7),

    # Extra campus road
    (-28.8, -24.6, 2.6, 17.0),

    # Delivery bays
    (-5.90, 6.40, -4.20, -2.60),
    (9.20, 10.90, 3.00, 8.30),
]

DOCK_YAW = {
    "LIBRARY": 0.0,
    "LECTURE": math.pi / 2
}

PICKUP_STATION = (-14.0, -2.95, .98)

NODES = {
    "DEPOT": START,
    "CART_APPROACH": (-11.5, -1.45),
    "CART_EXIT": (-6.30, -1.45),
    "LIB_ENTRY": (-4.90, -1.45),
    "LIB_ALIGN": (-1.65, -3.25),
    "LIBRARY": (.50, -3.25),
    "LIB_EXIT": (2.00, -3.25),
    "LIB_MERGE": (4.80, -1.45),
    "J1": (7.70, -1.45),
    "LEC_TURN": (7.70, 2.80),
    "LEC_ALIGN": (9.95, 5.25),
    "LECTURE": (9.95, 6.60),
    "J2": (9.95, 10.05),
    "J3": (18.00, 10.05),
    "J4": (18.00, -1.45),
    "FINISH": (31.00, -1.45),
}

EDGES = {
    "DEPOT": ["CART_APPROACH"],
    "CART_APPROACH": ["CART_EXIT"],
    "CART_EXIT": ["LIB_ENTRY"],
    "LIB_ENTRY": ["LIB_ALIGN"],
    "LIB_ALIGN": ["LIBRARY"],
    "LIBRARY": ["LIB_EXIT"],
    "LIB_EXIT": ["LIB_MERGE"],
    "LIB_MERGE": ["J1"],
    "J1": ["LEC_TURN"],
    "LEC_TURN": ["LEC_ALIGN"],
    "LEC_ALIGN": ["LECTURE"],
    "LECTURE": ["J2"],
    "J2": ["J3"],
    "J3": ["J4"],
    "J4": ["FINISH"],
    "FINISH": [],
}

STATIONS = {
    "LIBRARY": (.50, -4.45, .98),
    "LECTURE": (11.15, 6.60, .98),
}


# =========================================================
# RANDOM OBSTACLE LAYOUT
# =========================================================

def obstacle_layout(seed=None):

    # =================================================
    # RANDOM SEED
    # =================================================

    if seed is None:

        env_seed = os.environ.get("DELIVERY_SEED")

        seed = (

            int(env_seed)

            if env_seed is not None

            else random.SystemRandom().randrange(2**32)

        )

    rng = random.Random(seed)

    # =================================================
    # VALID OBSTACLE POSITIONS
    # =================================================

    positions = {

        # Maintenance cart.
        # First delivery route.

        "CART": [

            (-8.80, -1.75, "CURB_RIGHT"),

            (-8.80, -1.45, "BLOCK_LANE"),

            (-8.80, -0.55, "CENTER_EDGE"),

        ],

        # Waste collection bins.
        # Obstacle near the library exit.

        "WASTE": [

            (3.00, -1.85, "MERGE_BLOCK"),

            (3.00, -1.65, "MERGE_EDGE"),

        ],

        # Drain maintenance.
        # Road after the lecture hall.

        "DRAIN": [

            (14.10, 9.55, "CURB_RIGHT"),

            (14.10, 10.60, "CENTER"),

            (14.10, 10.80, "CENTER_EDGE"),

        ],

        # Campus service vehicle.
        # Southbound road.

        "SERVICE": [

            (17.55, 5.10, "CURB_RIGHT"),

            (18.80, 5.10, "CENTER_EDGE"),

        ],

    }

    # =================================================
    # GENERATE RANDOM LAYOUT
    # =================================================

    layout = {

        key: rng.choice(options)

        for key, options in positions.items()

    }

    return seed, layout

    if seed is None:

        env_seed = os.environ.get("DELIVERY_SEED")

        seed = (
            int(env_seed)
            if env_seed is not None
            else random.SystemRandom().randrange(2**32)
        )

    rng = random.Random(seed)

    slots = ["LEFT", "RIGHT", "CENTER", "CURB"]
    rng.shuffle(slots)

    layout = {}

    for key, slot in zip(
        ("CART", "WASTE", "DRAIN", "SERVICE"),
        slots
    ):

        main = key in ("CART", "WASTE")

        offset = {
            "LEFT": 1.60 if main else 1.45,
            "RIGHT": -1.60 if main else -1.45,
            "CENTER": 0.0
        }.get(slot)

        if offset is None:

            offset = rng.choice((-1, 1)) * (
                1.75 if main else 1.50
            )

        if key == "CART":

            x, y = -8.8, offset

        elif key == "WASTE":

            x, y = 3.0, offset

        elif key == "DRAIN":

            x, y = 14.10, 10.5 + offset

        else:

            x, y = 19.0 + offset, 5.10

        layout[key] = (x, y, slot)

    return seed, layout


# =========================================================
# A STAR
# =========================================================

def dist(a, b):

    return math.hypot(
        a[0] - b[0],
        a[1] - b[1]
    )


def on_road(x, y):

    samples = [
        (0, 0),
        (1, 0),
        (-1, 0),
        (0, 1),
        (0, -1),
        (.707, .707),
        (.707, -.707),
        (-.707, .707),
        (-.707, -.707)
    ]

    for dx, dy in samples:

        px = x + ROBOT_RADIUS * dx
        py = y + ROBOT_RADIUS * dy

        if not any(
            a <= px <= b and c <= py <= d
            for a, b, c, d in ROADS
        ):
            return False

    return True


def astar(start, goal):

    if start not in NODES or goal not in NODES:

        raise ValueError("Invalid mission node")

    heap = [
        (dist(NODES[start], NODES[goal]), 0.0, start)
    ]

    cost = {start: 0.0}
    parent = {}

    while heap:

        _, g, u = heapq.heappop(heap)

        if g > cost[u] + 1e-9:

            continue

        if u == goal:

            route = [u]

            while u != start:

                u = parent[u]
                route.append(u)

            return route[::-1]

        for v in EDGES[u]:

            ng = g + dist(NODES[u], NODES[v])

            if ng < cost.get(v, float("inf")):

                cost[v] = ng
                parent[v] = u

                heapq.heappush(
                    heap,
                    (
                        ng + dist(NODES[v], NODES[goal]),
                        ng,
                        v
                    )
                )

    raise ValueError("No A* route")


# =========================================================
# PATH SMOOTHING
# =========================================================

def with_curves(points, cut=2.2):

    out = [points[0]]

    for i, p in enumerate(points[1:-1], 1):

        a = points[i - 1]
        b = points[i + 1]

        l1 = dist(a, p)
        l2 = dist(p, b)

        if min(l1, l2) < 1e-6:

            continue

        u = (
            (p[0] - a[0]) / l1,
            (p[1] - a[1]) / l1
        )

        v = (
            (b[0] - p[0]) / l2,
            (b[1] - p[1]) / l2
        )

        if abs(u[0]*v[1] - u[1]*v[0]) < 1e-6:

            out.append(p)

            continue

        r = min(
            cut,
            .45*l1,
            .45*l2
        )

        q = (
            p[0] - r*u[0],
            p[1] - r*u[1]
        )

        s = (
            p[0] + r*v[0],
            p[1] + r*v[1]
        )

        out.append(q)

        for j in range(1, 13):

            t = j / 12

            out.append((
                (1-t)**2*q[0]
                + 2*t*(1-t)*p[0]
                + t*t*s[0],

                (1-t)**2*q[1]
                + 2*t*(1-t)*p[1]
                + t*t*s[1]
            ))

    out.append(points[-1])

    dense = [out[0]]

    for a, b in zip(out, out[1:]):

        n = max(
            1,
            math.ceil(dist(a, b) / .25)
        )

        dense.extend(
            (
                a[0] + (b[0]-a[0])*i/n,
                a[1] + (b[1]-a[1])*i/n
            )
            for i in range(1, n+1)
        )

    return dense


def route_points(start, goal):

    names = astar(start, goal)

    return names, with_curves(
        [NODES[n] for n in names]
    )


# =========================================================
# MATERIAL
# =========================================================

def material(color, texture=None, emissive=None):

    pbr = ""

    if texture:

        pbr = (
            f"<pbr><metal>"
            f"<albedo_map>{escape(str(texture))}</albedo_map>"
            "<roughness>0.9</roughness>"
            "<metalness>0</metalness>"
            "</metal></pbr>"
        )

    emission = (
        f"<emissive>{emissive}</emissive>"
        if emissive else ""
    )

    return (
        f"<material>"
        f"<ambient>{color}</ambient>"
        f"<diffuse>{color}</diffuse>"
        f"<specular>0.04 0.04 0.04 1</specular>"
        f"{emission}{pbr}"
        f"</material>"
    )


# =========================================================
# MODEL BUILDER
# =========================================================

class Mesh:

    def __init__(self):

        self.items = []
        self.n = 0


    def shape(
        self,
        geom,
        pose,
        color,
        collision=False,
        texture=None,
        emissive=None
    ):

        self.n += 1

        name = f"part_{self.n}"

        p = " ".join(map(str, pose))

        if collision:

            self.items.append(
                f'<collision name="c_{name}">'
                f'<pose>{p}</pose>{geom}'
                f'</collision>'
            )

        self.items.append(
            f'<visual name="v_{name}">'
            f'<pose>{p}</pose>{geom}'
            f'{material(color, texture, emissive)}'
            f'</visual>'
        )


    def box(
        self,
        x, y, z,
        sx, sy, sz,
        color,
        collision=False,
        yaw=0,
        texture=None
    ):

        geom = (
            f"<geometry><box>"
            f"<size>{sx} {sy} {sz}</size>"
            f"</box></geometry>"
        )

        self.shape(
            geom,
            (x, y, z, 0, 0, yaw),
            color,
            collision,
            texture
        )


    def cylinder(
        self,
        x, y, z,
        r, h,
        color,
        collision=False
    ):

        geom = (
            f"<geometry><cylinder>"
            f"<radius>{r}</radius>"
            f"<length>{h}</length>"
            f"</cylinder></geometry>"
        )

        self.shape(
            geom,
            (x, y, z, 0, 0, 0),
            color,
            collision
        )


    def sphere(
        self,
        x, y, z,
        r,
        color,
        emissive=None
    ):

        geom = (
            f"<geometry><sphere>"
            f"<radius>{r}</radius>"
            f"</sphere></geometry>"
        )

        self.shape(
            geom,
            (x, y, z, 0, 0, 0),
            color,
            emissive=emissive
        )


    def model(self, name, pose="0 0 0 0 0 0"):

        return (
            f'<model name="{name}">'
            f'<static>true</static>'
            f'<pose>{pose}</pose>'
            f'<link name="body">'
            f'{"".join(self.items)}'
            f'</link></model>'
        )


# =========================================================
# SIGN TEXTURES
# =========================================================

def textures(folder):

    try:

        from PIL import Image, ImageDraw, ImageFont

    except ImportError:

        return {}

    assets = {}

    labels = [
        ("library", "THƯ VIỆN"),
        ("lecture", "GIẢNG ĐƯỜNG"),
        ("depot", "KHO HÀNG"),
        ("school", "KHOA KỸ THUẬT"),
        ("repair", "BẢO TRÌ HỐ GA"),
        ("closure", "ĐƯỜNG ĐÓNG - THI CÔNG"),
        ("cart", "XE BẢO TRÌ"),
        ("waste", "THU GOM RÁC"),
        ("service", "XE CĂNG TIN"),
        ("gym", "NHÀ THỂ CHẤT"),
        ("dorm", "KÝ TÚC XÁ"),
        ("courtyard", "SÂN SINH HOẠT"),
        ("parking", "BÃI ĐỖ XE"),
        ("entrance", "CỔNG TRƯỜNG"),
    ]

    for name, label in labels:

        img = Image.new(
            "RGB",
            (768, 180),
            "#f2eadb"
        )

        draw = ImageDraw.Draw(img)

        try:

            for size in range(86, 39, -2):

                font = ImageFont.truetype(
                    "/usr/share/fonts/truetype/dejavu/"
                    "DejaVuSans-Bold.ttf",
                    size
                )

                if draw.textlength(
                    label,
                    font=font
                ) < 720:

                    break

        except OSError:

            font = ImageFont.load_default()

        draw.text(
            (384, 90),
            label,
            font=font,
            fill="#193756",
            anchor="mm"
        )

        file = folder / (name + ".png")

        img.save(file)

        assets[name] = file

    return assets


def ground_sign(m, x, y, z, sx, sy, asset):

    if asset:

        m.shape(
            f"<geometry><plane>"
            f"<normal>0 0 1</normal>"
            f"<size>{sx} {sy}</size>"
            f"</plane></geometry>",
            (x, y, z, 0, 0, 0),
            "1 1 1 1",
            texture=asset
        )


# =========================================================
# SCHOOL BUILDINGS
# =========================================================

def building(
    m, x, y,
    sx, sy, h,
    label,
    assets,
    side=1
):

    wall = "0.92 0.86 0.75 1"
    window = "0.23 0.41 0.55 1"
    trim = "0.95 0.92 0.85 1"

    m.box(
        x, y, h/2,
        sx, sy, h,
        wall, True
    )

    m.box(
        x, y, h+.13,
        sx+.3, sy+.3, .26,
        "0.42 0.48 0.53 1"
    )

    for sign in (-1, 1):

        m.box(
            x, y+sign*(sy/2+.10), h+.35,
            sx+.30, .10, .18, trim
        )

        m.box(
            x+sign*(sx/2+.10), y, h+.35,
            .10, sy, .18, trim
        )

    ground_sign(
        m, x, y, h+.265,
        4.5, 1.05,
        assets.get(label)
    )

    for z in (1.3, 3.5, 5.7):

        if z + .65 > h:

            continue

        for j in range(int(sx/1.25)):

            px = x - sx/2 + .7 + j*1.25

            for s in (-1, 1):

                m.box(
                    px, y+s*(sy/2+.025), z,
                    .83, .05, 1.02, window
                )

                m.box(
                    px, y+s*(sy/2+.055), z,
                    .055, .025, 1.02,
                    "0.72 0.76 0.77 1"
                )

        for j in range(int(sy/1.25)):

            py = y - sy/2 + .7 + j*1.25

            for s in (-1, 1):

                m.box(
                    x+s*(sx/2+.025), py, z,
                    .05, .83, 1.02, window
                )

    front = y + side*sy/2

    m.box(
        x, front+side*.07, .95,
        1.5, .07, 1.9,
        "0.13 0.27 0.34 1"
    )

    m.box(
        x, front+side*.55, 2.25,
        2.6, 1.15, .16,
        "0.96 0.93 0.85 1"
    )

    m.box(
        x, front+side*.43, .09,
        2.8, .8, .18,
        "0.66 0.66 0.64 1"
    )

    if label in assets:

        roll = math.pi/2

        yaw = math.pi if side == 1 else 0.0

        m.shape(
            "<geometry><plane>"
            "<normal>0 0 1</normal>"
            "<size>3.6 .8</size>"
            "</plane></geometry>",
            (x, front+side*.08, 2.85, roll, 0, yaw),
            "1 1 1 1",
            texture=assets[label]
        )


# =========================================================
# LANDSCAPE
# =========================================================

def tree(m, x, y):

    m.cylinder(
        x, y, 1.15, .14, 2.3,
        "0.49 0.33 0.21 1",
        True
    )

    rng = random.Random(f"{x}:{y}")

    colors = [
        "0.29 0.58 0.20 1",
        "0.46 0.72 0.28 1",
        "0.37 0.66 0.22 1",
        "0.52 0.75 0.31 1",
    ]

    glow = "0.025 0.055 0.015 1"

    m.sphere(
        x, y, 2.78,
        .83, colors[0], glow
    )

    for i in range(6):

        angle = i*math.tau/6 + rng.uniform(-.14, .14)

        m.sphere(
            x+.45*math.cos(angle),
            y+.45*math.sin(angle),
            2.77+rng.uniform(-.18, .18),
            rng.uniform(.49, .62),
            colors[i % len(colors)],
            glow
        )

    m.sphere(
        x-.12, y+.09, 3.37,
        .62, colors[3], glow
    )


def lamp(m, x, y):

    m.cylinder(
        x, y, 1.5, .048, 3.0,
        "0.15 0.18 0.21 1"
    )

    m.cylinder(
        x, y, 3.02, .24, .12,
        "0.12 0.16 0.19 1"
    )

    m.cylinder(
        x, y, 2.91, .15, .10,
        "0.94 0.93 0.82 1"
    )


def bench(m, x, y):

    m.box(
        x, y, .48, 1.45, .43, .10,
        "0.53 0.31 0.17 1"
    )

    m.box(
        x, y-.19, .78, 1.45, .09, .37,
        "0.53 0.31 0.17 1"
    )

    for dx in (-.55, .55):

        m.box(
            x+dx, y, .23, .09, .35, .46,
            "0.18 0.21 0.22 1"
        )


def wheel(
    m, x, y, z,
    r=.16,
    width=.075,
    yaw=0
):

    m.shape(
        f"<geometry><cylinder>"
        f"<radius>{r}</radius>"
        f"<length>{width}</length>"
        f"</cylinder></geometry>",
        (x, y, z, math.pi/2, 0, yaw),
        "0.13 0.15 0.17 1"
    )

    m.shape(
        f"<geometry><cylinder>"
        f"<radius>{r*.48}</radius>"
        f"<length>{width+.012}</length>"
        f"</cylinder></geometry>",
        (x, y, z, math.pi/2, 0, yaw),
        "0.75 0.77 0.78 1"
    )


def cone(m, x, y):

    m.box(
        x, y, .06, .36, .36, .07,
        "0.18 0.19 0.20 1"
    )

    m.cylinder(
        x, y, .17, .145, .18,
        "0.96 0.38 0.05 1"
    )

    m.cylinder(
        x, y, .31, .105, .10,
        "0.98 0.96 0.90 1"
    )

    m.cylinder(
        x, y, .43, .073, .14,
        "0.96 0.38 0.05 1"
    )


# =========================================================
# OBSTACLE 1 - MAINTENANCE CART
# =========================================================

def maintenance_cart(m, assets, x, y):

    orange = "0.91 0.54 0.10 1"
    dark = "0.19 0.22 0.25 1"

    m.box(
        x, y, .68,
        1.20, .80, 1.00,
        orange, True
    )

    m.box(
        x, y, 1.20,
        1.20, .80, .04,
        dark
    )

    for dx in (-.44, .44):

        for dy in (-.36, .36):

            wheel(m, x+dx, y+dy, .18)

    for dy in (-.405, .405):

        m.box(
            x, y+dy, .85,
            .88, .012, .22,
            "0.16 0.32 0.42 1"
        )

        m.box(
            x, y+dy, .43,
            .85, .014, .08,
            "0.98 0.93 0.78 1"
        )

    for dy in (-.28, .28):

        m.cylinder(
            x-.52, y+dy, 1.26,
            .035, .12, dark
        )

    m.box(
        x-.52, y, 1.33,
        .07, .64, .07, dark
    )

    ground_sign(
        m, x+.06, y, 1.225,
        .86, .40,
        assets.get("cart")
    )


# =========================================================
# OBSTACLE 2 - WASTE COLLECTION
# =========================================================

def waste_collection(m, assets, x, y):

    bins = [
        (-.225, "0.16 0.52 0.29 1"),
        (.225, "0.19 0.39 0.63 1")
    ]

    for dx, color in bins:

        px = x + dx

        m.box(
            px, y, .66,
            .45, .76, 1.0,
            color, True
        )

        m.box(
            px, y, 1.18,
            .43, .74, .05,
            "0.15 0.19 0.20 1"
        )

        for dy in (-.29, .29):

            wheel(
                m, px-.08, y+dy,
                .17, .14, .07
            )

        m.box(
            px, y+.37, 1.15,
            .30, .12, .07,
            "0.18 0.21 0.22 1"
        )

    ground_sign(
        m, x, y, 1.211,
        .85, .42,
        assets.get("waste")
    )


# =========================================================
# OBSTACLE 3 - DRAIN MAINTENANCE
# =========================================================

def drain_repair(m, assets, x, y):

    m.cylinder(
        x, y, .054,
        .30, .02,
        "0.16 0.18 0.19 1"
    )

    for dx in (-.54, .54):

        m.box(
            x+dx, y, .60,
            .12, .76, 1.20,
            "0.91 0.47 0.10 1",
            True
        )

        for j in range(3):

            m.box(
                x+dx-.061,
                y-.25+j*.25,
                .81,
                .012, .12, .22,
                "0.98 0.96 0.89 1"
            )

        m.box(
            x+dx, y, 1.22,
            .17, .76, .07,
            "0.20 0.24 0.26 1"
        )

    for dy in (-.35, .35):

        m.box(
            x, y+dy, .85,
            .96, .06, .08,
            "0.94 0.55 0.10 1"
        )

    m.box(
        x-.28, y, 1.25,
        .54, .70, .05,
        "0.96 0.92 0.82 1"
    )

    ground_sign(
        m, x-.28, y, 1.28,
        .52, .35,
        assets.get("repair")
    )

    cone(m, x+.22, y)


# =========================================================
# OBSTACLE 4 - SERVICE VEHICLE
# =========================================================

def service_vehicle(m, assets, x, y):

    m.box(
        x, y, .66,
        .76, 1.20, 1.00,
        "0.85 0.89 0.92 1",
        True
    )

    for dx in (-.32, .32):

        for dy in (-.42, .42):

            wheel(
                m, x+dx, y+dy,
                .18, .16, .09,
                math.pi/2
            )

    m.box(
        x, y-.31, .92,
        .72, .56, .38,
        "0.13 0.30 0.40 1"
    )

    for side in (-1, 1):

        m.box(
            x+side*.384, y+.20, .78,
            .012, .48, .50,
            "0.12 0.44 0.62 1"
        )

        m.box(
            x+side*.384, y-.30, .91,
            .012, .38, .27,
            "0.19 0.37 0.48 1"
        )

        m.box(
            x+side*.28, y-.603, .47,
            .15, .012, .13,
            "0.97 0.93 0.76 1"
        )

        m.box(
            x+side*.26, y+.603, .47,
            .14, .012, .13,
            "0.81 0.14 0.11 1"
        )

    m.box(
        x, y, 1.20,
        .76, 1.20, .06,
        "0.12 0.40 0.57 1"
    )

    ground_sign(
        m, x, y, 1.234,
        .72, .58,
        assets.get("service")
    )


# =========================================================
# FINAL ROAD CLOSURE
# =========================================================

def roadworks(m, assets):

    x = CLOSURE_FRONT + .08

    # Full-width physical barrier
    m.box(
        x, 0, .68,
        .16, 5.2, 1.04,
        "0.89 0.34 0.10 1",
        True
    )

    m.box(
        x, 0, 1.17,
        .20, 5.2, .08,
        "0.22 0.24 0.25 1"
    )

    for y in (-2.50, -.83, .83, 2.50):

        m.box(
            x, y, .65,
            .24, .13, 1.3,
            "0.22 0.24 0.25 1"
        )

        m.box(
            x, y, .10,
            .52, .22, .12,
            "0.22 0.24 0.25 1"
        )

    # Reflective strips
    for y in [i*.33 for i in range(-7, 8)]:

        for side in (-1, 1):

            m.box(
                x+side*.083, y, .83,
                .012, .16, .46,
                "0.98 0.96 0.90 1"
            )

    # Warning lights
    for y in (-2.40, 0, 2.40):

        m.box(
            x, y, 1.26,
            .36, .14, .19,
            "0.19 0.21 0.23 1"
        )

        m.sphere(
            x, y, 1.40, .11,
            "1.0 0.72 0.08 1",
            "0.15 0.09 0.0 1"
        )

    # Construction area
    m.box(
        30.2, 0, .054,
        3.4, 1.75, .022,
        "0.36 0.28 0.20 1"
    )

    m.box(
        30.2, 0, .069,
        2.95, 1.27, .012,
        "0.19 0.20 0.20 1"
    )

    for px in (28.8, 31.9):

        for py in (-1.65, 1.65):

            cone(m, px, py)

    m.box(
        30.3, 0, 1.25,
        4.45, .85, .09,
        "0.96 0.92 0.82 1"
    )

    for dx in (-1.8, 1.8):

        m.cylinder(
            30.3+dx, 0, .62,
            .055, 1.24,
            "0.24 0.26 0.27 1"
        )

    ground_sign(
        m, 30.3, 0, 1.30,
        4.30, .80,
        assets.get("closure")
    )


# =========================================================
# BICYCLES
# =========================================================

def bicycle(m, x, y, color):

    for dx in (-.46, .46):

        wheel(m, x+dx, y, .32, .28, .045)

    m.box(
        x, y, .57,
        .66, .08, .10,
        color
    )

    m.box(
        x-.18, y, .80,
        .13, .18, .07,
        "0.16 0.19 0.20 1"
    )

    m.cylinder(
        x-.18, y, .68,
        .036, .25,
        "0.23 0.25 0.26 1"
    )

    m.cylinder(
        x+.43, y, .60,
        .033, .58,
        "0.38 0.40 0.41 1"
    )

    m.box(
        x+.43, y, .91,
        .10, .46, .045,
        "0.21 0.23 0.24 1"
    )


# =========================================================
# CAMPUS EXTENSION
# =========================================================

def paved_area(
    m,
    xmin, xmax,
    ymin, ymax,
    color,
    z=.025
):

    m.box(
        (xmin+xmax)/2,
        (ymin+ymax)/2,
        z,
        xmax-xmin,
        ymax-ymin,
        .03,
        color
    )


def simple_facility(
    m, x, y,
    sx, sy, h,
    label,
    assets
):

    wall = "0.90 0.86 0.78 1"
    glass = "0.26 0.45 0.58 1"
    trim = "0.97 0.95 0.88 1"

    m.box(
        x, y, h/2,
        sx, sy, h,
        wall, True
    )

    m.box(
        x, y, h+.12,
        sx+.24, sy+.24, .24,
        "0.36 0.46 0.52 1"
    )

    for z in (1.45, 3.55, 5.65):

        if z+.45 >= h:

            continue

        for sign in (-1, 1):

            m.box(
                x, y+sign*(sy/2+.026), z,
                sx-.90, .045, .82,
                glass
            )

            m.box(
                x+sign*(sx/2+.026), y, z,
                .045, sy-.70, .82,
                glass
            )

        for i in (-1, 0, 1):

            m.box(
                x+i*sx/4, y-sy/2-.052, z,
                .095, .045, .86,
                trim
            )

    m.box(
        x, y-sy/2-.035, .98,
        1.65, .06, 1.96,
        "0.13 0.26 0.33 1"
    )

    m.box(
        x, y-sy/2-.50, 2.25,
        2.65, 1.06, .14,
        trim
    )

    ground_sign(
        m, x, y, h+.245,
        min(sx-.6, 5.5),
        1.15,
        assets.get(label)
    )


def campus_extension(m, assets):

    stone = "0.81 0.81 0.75 1"
    plaza = "0.72 0.76 0.70 1"
    edge = "0.96 0.95 0.88 1"

    # School entrance
    for y in (-3.75, 3.75):

        m.box(
            -29.85, y, 1.65,
            .72, .72, 3.30,
            "0.85 0.80 0.69 1",
            True
        )

        m.box(
            -29.85, y, 3.35,
            .96, .96, .16,
            "0.36 0.45 0.50 1"
        )

    m.box(
        -29.85, 0, 3.62,
        .62, 8.30, .45,
        "0.34 0.43 0.49 1"
    )

    if assets.get("entrance"):

        m.shape(
            "<geometry><plane><normal>0 0 1</normal>"
            "<size>7.4 .56</size></plane></geometry>",
            (-29.85, 0, 3.854, 0, 0, math.pi/2),
            "1 1 1 1",
            texture=assets["entrance"]
        )

    # Gymnasium
    paved_area(
        m, -24.6, -14.0,
        15.10, 16.15, stone
    )

    simple_facility(
        m, -19.0, 18.90,
        9.0, 4.70, 4.30,
        "gym", assets
    )

    # Activity courtyard
    paved_area(
        m, -5.5, 9.5,
        15.0, 21.0, plaza
    )

    paved_area(
        m, -14.0, -5.5,
        15.10, 16.15, stone
    )

    paved_area(
        m, 9.5, 21.5,
        15.10, 16.15, stone
    )

    for x in (-5.28, 9.28):

        m.box(
            x, 18.0, .046,
            .10, 5.6, .008,
            edge
        )

    for y in (15.22, 20.78):

        m.box(
            2.0, y, .046,
            14.5, .10, .008,
            edge
        )

    ground_sign(
        m, 2.0, 18.0, .047,
        6.0, 1.35,
        assets.get("courtyard")
    )

    for x in (-3.7, 7.7):

        m.box(
            x, 19.95, .32,
            1.35, .62, .64,
            "0.55 0.57 0.49 1"
        )

        m.box(
            x, 19.95, .67,
            1.24, .55, .12,
            "0.29 0.55 0.28 1"
        )

    # Dormitory
    paved_area(
        m, 21.5, 30.0,
        15.10, 16.15, stone
    )

    paved_area(
        m, 21.0, 21.65,
        13.35, 15.10, stone
    )

    simple_facility(
        m, 30.0, 18.85,
        9.0, 5.00, 5.90,
        "dorm", assets
    )

    # Parking lot
    asphalt = "0.30 0.33 0.35 1"

    paved_area(
        m, 35.0, 40.0,
        2.6, 4.65, asphalt
    )

    paved_area(
        m, 34.5, 42.0,
        4.65, 12.75, asphalt
    )

    for y in (5.0, 7.4, 9.8, 12.2):

        m.box(
            39.9, y, .045,
            3.7, .085, .008,
            edge
        )

    m.box(
        41.72, 8.60, .045,
        .085, 7.2, .008,
        edge
    )

    for y, color in (
        (6.2, "0.23 0.44 0.59 1"),
        (11.0, "0.70 0.73 0.76 1")
    ):

        m.box(
            39.85, y, .48,
            3.15, 1.55, .65,
            color, True
        )

        m.box(
            39.70, y, 1.02,
            1.68, 1.42, .52,
            "0.22 0.29 0.33 1"
        )

        for dx in (-1.03, 1.03):

            for dy in (-.77, .77):

                m.box(
                    39.85+dx, y+dy, .23,
                    .48, .17, .43,
                    "0.14 0.16 0.18 1"
                )

    ground_sign(
        m, 36.0, 10.55, .048,
        2.2, 1.05,
        assets.get("parking")
    )

    # Low-cost decorative trees
    for x, y in [
        (-30.0, 20.0),
        (-11.5, 20.6),
        (12.0, 20.4),
        (22.5, 20.0),
        (39.8, 19.5),
        (41.5, -9.0)
    ]:

        m.cylinder(
            x, y, 1.15, .14, 2.3,
            "0.49 0.33 0.21 1"
        )

        m.sphere(
            x, y, 2.74, .88,
            "0.35 0.65 0.24 1"
        )

        m.sphere(
            x-.36, y+.10, 2.96, .60,
            "0.49 0.72 0.30 1"
        )

        m.sphere(
            x+.35, y-.09, 3.20, .62,
            "0.43 0.69 0.26 1"
        )


# =========================================================
# CAMERA PRESETS
# =========================================================

def camera_config(mode=None):

    mode = (
        mode or os.environ.get("DELIVERY_VIEW", "top")
    ).strip().lower()

    if mode in ("robot", "follow", "close"):

        mode = "robot"

        cx = START[0] - 6.0
        cy = START[1] - 8.0
        cz = 8.5

        dx = START[0]-cx
        dy = START[1]-cy

        yaw = math.atan2(dy, dx)

        pitch = math.atan2(
            cz-.75,
            math.hypot(dx,dy)
        )

    else:

        mode = "top"

        cx = CAMPUS_CX
        cy = CAMPUS_CY-.08
        cz = 45.0

        yaw = math.pi/2

        pitch = math.atan2(
            cz,
            CAMPUS_CY-cy
        )

    return mode, (
        f"{cx} {cy} {cz} "
        f"0 {pitch:.5f} {yaw:.5f}"
    )


# =========================================================
# NATIVE GAZEBO CAMERA CONTROL
# =========================================================

def camera_panel_plugins(quiet_gui):

    # Check the Gazebo user plugin folder.
    paths = [
        Path.home() / ".gz" / "gui" / "plugins"
    ]

    paths += [
        Path(x)
        for x in os.environ.get(
            "GZ_GUI_PLUGIN_PATH",
            ""
        ).split(os.pathsep)
        if x
    ]

    installed = any(
        (folder / "libDeliveryCameraPanel.so").is_file()
        for folder in paths
    )

    docked = """
        <gz-gui>
            <property key="state" type="string">docked</property>
            <property key="width" type="double">340</property>
            <property key="height" type="double">395</property>
            <property key="showTitleBar" type="bool">true</property>
            <property key="resizable" type="bool">true</property>
        </gz-gui>
    """

    if installed:

        print(
            "[CAMPUS] Native Camera Control panel enabled",
            flush=True
        )

        return f"""
            <plugin
                filename="DeliveryCameraPanel"
                name="Camera Control">

                {docked}

                <center_x>{CAMPUS_CX}</center_x>
                <center_y>{CAMPUS_CY}</center_y>

            </plugin>

            <plugin
                filename="ViewAngle"
                name="View Angle">

                {quiet_gui}

            </plugin>
        """

    print(
        "[CAMPUS] Native panel not installed; "
        "showing built-in Gazebo controls",
        flush=True
    )

    return """
        <plugin
            filename="ViewAngle"
            name="View Angle"/>

        <plugin
            filename="CameraTrackingConfig"
            name="Camera Tracking Config"/>
    """


# =========================================================
# CREATE WORLD
# =========================================================

def create_world(folder):

    folder = Path(folder)

    folder.mkdir(
        parents=True,
        exist_ok=True
    )

    assets = textures(folder)

    m = Mesh()

    # Ground
    m.box(
        CAMPUS_CX, CAMPUS_CY, -.10,
        CAMPUS_WIDTH, CAMPUS_HEIGHT, .20,
        "0.48 0.67 0.34 1",
        True
    )

    # Asphalt roads
    asphalt = "0.25 0.28 0.31 1"

    for a, b, c, d in ROADS:

        m.box(
            (a+b)/2,
            (c+d)/2,
            .031,
            b-a,
            d-c,
            .022,
            asphalt
        )

    # Sidewalks
    walkways = [
        (-31, -5.90, -3.25, -2.6),
        (6.40, 40, -3.25, -2.6),
        (-31, -28.8, 2.6, 3.25),
        (-24.6, 4.8, 2.6, 3.25),
        (9.2, 16.8, 2.6, 3.25),
        (21.2, 35, 2.6, 3.25),

        (-29.45, -28.8, 3.25, 17.0),
        (-24.6, -23.95, 3.25, 17.0),
        (-29.45, -23.95, 17.0, 17.65),

        (4.15, 4.8, 3.25, 13.35),
        (21.2, 21.85, 3.25, 13.35),
        (4.8, 21.2, 12.7, 13.35),
        (10.90, 11.55, 3.25, 8.05),
        (16.25, 16.8, 3.25, 8.3),
        (9.75, 16.25, 7.75, 8.3),
    ]

    for a, b, c, d in walkways:

        m.box(
            (a+b)/2,
            (c+d)/2,
            .021,
            b-a,
            d-c,
            .03,
            "0.80 0.79 0.73 1"
        )

    # Road markings
    white = "0.96 0.96 0.91 1"

    for x in range(-29, 40, 3):

        if min(
            abs(x-7),
            abs(x-19),
            abs(x+26.7)
        ) > 2.5:

            m.box(
                x, 0, .051,
                1.35, .10, .008,
                white
            )

    # Leave delivery bay entrances open
    m.box(
        (-31-5.9)/2,
        -2.48, .051,
        25.1, .10, .008,
        white
    )

    m.box(
        (6.4+40)/2,
        -2.48, .051,
        33.6, .10, .008,
        white
    )

    m.box(
        .25, -4.10, .051,
        12.1, .10, .008,
        white
    )

    for a, b in [
        (-31, -28.8),
        (-24.6, 4.8),
        (9.2, 16.8),
        (21.2, 35)
    ]:

        m.box(
            (a+b)/2, 2.48, .051,
            b-a, .10, .008,
            white
        )

    for x, y0, y1 in [
        (4.94, 2.65, 12.51),
        (21.06, 2.65, 12.51),
        (9.06, 2.65, 3.0),
        (16.94, 2.65, 8.11)
    ]:

        m.box(
            x, (y0+y1)/2, .051,
            .09, y1-y0, .008,
            white
        )

    m.box(
        13, 12.56, .051,
        16.21, .09, .008,
        white
    )

    m.box(
        13.9, 8.44, .051,
        5.96, .09, .008,
        white
    )

    m.box(
        10.79, 5.65, .051,
        .09, 5.10, .008,
        white
    )

    # Western access road markings
    for x in (-28.66, -24.74):

        m.box(
            x, 9.80, .051,
            .09, 14.10, .008,
            white
        )

    m.box(
        -26.7, 16.86, .051,
        4.0, .09, .008,
        white
    )

    for y in (5.8, 8.8, 11.8, 14.8):

        m.box(
            -26.7, y, .051,
            .09, 1.35, .008,
            white
        )

    # =====================================================
    # BUILDINGS
    # =====================================================

    building(
        m, -14, -6.5,
        6.3, 4.4, 3.7,
        "depot", assets
    )

    building(
        m, 0, -7.65,
        8.0, 4.7, 6.8,
        "library", assets
    )

    building(
        m, 14.25, 5.7,
        5.0, 4.1, 5.4,
        "lecture", assets,
        side=-1
    )

    building(
        m, -11, 9.5,
        9.0, 4.6, 6.8,
        "school", assets,
        side=-1
    )

    building(
        m, 27, 6,
        7.0, 4.0, 5.4,
        "school", assets,
        side=-1
    )

    # =====================================================
    # TREES
    # =====================================================

    tree_positions = [
        (-20, -4),
        (-18, 4),
        (-13, 4),
        (-8, -3.9),
        (-4, 4),
        (1, 4),
        (6.95, -5.0),
        (11, -4),
        (14, -4),
        (23, -4),
        (29, -4),
        (24, 13),
        (4, 13),
        (-5, 13),
        (-17, 13)
    ]

    for x, y in tree_positions:

        tree(m, x, y)

    # Street lamps
    for x in (-19, -10, 11, 16, 24, 31):

        lamp(m, x, -3.15)

    # Benches and planters
    for x, y in [
        (-11, 4.0),
        (-3, 4.1),
        (12, -3.65),
        (23, 4.1)
    ]:

        bench(m, x, y)

        m.box(
            x+1.4, y, .24,
            .65, .65, .48,
            "0.67 0.65 0.59 1"
        )

        m.sphere(
            x+1.4, y, .58, .30,
            "0.40 0.67 0.24 1",
            "0.025 0.055 0.015 1"
        )

    # Basketball court
    m.box(
        -3.0, 8.0, .03,
        6.0, 6.8, .035,
        "0.24 0.42 0.61 1"
    )

    for x in (-5.85, -.15):

        m.box(
            x, 8, .055,
            .06, 6.6, .008,
            white
        )

    for y in (4.75, 8.0, 11.25):

        m.box(
            -3, y, .055,
            5.7, .06, .008,
            white
        )

    for y in (5.0, 11.0):

        m.cylinder(
            -3, y, 1.35,
            .06, 2.7,
            "0.23 0.24 0.25 1"
        )

        m.box(
            -3, y, 2.55,
            .85, .07, .50,
            white
        )

    # =====================================================
    # DELIVERY BAYS
    # =====================================================

    bay_color = "0.24 0.49 0.44 1"

    for x, y, w, h in (
        (.50, -3.25, 2.8, 1.65),
        (9.95, 6.60, 1.65, 2.8)
    ):

        m.box(
            x, y, .046,
            w, h, .006,
            bay_color
        )

        for side in (-1, 1):

            m.box(
                x+side*(w/2-.035),
                y, .053,
                .06, h, .008,
                white
            )

            m.box(
                x,
                y+side*(h/2-.035), .053,
                w, .06, .008,
                white
            )

    m.box(
        .50, -3.25, .055,
        .12, .9, .008,
        white
    )

    m.box(
        9.95, 6.60, .055,
        .9, .12, .008,
        white
    )

    # Pickup and delivery counters
    for x, y, z in [
        PICKUP_STATION,
        *STATIONS.values()
    ]:

        m.box(
            x, y, .42,
            .68, .68, .84,
            "0.13 0.48 0.37 1",
            True
        )

        m.box(
            x, y, .84,
            .75, .75, .08,
            "0.81 0.83 0.81 1"
        )

    # =====================================================
    # RANDOM STATIC OBSTACLES
    # =====================================================

    seed, layout = obstacle_layout()

    print(
        f"[CAMPUS] Obstacle seed: {seed}",
        flush=True
    )

    for key, (x, y, slot) in layout.items():

        print(
            f"[CAMPUS] {key}: {slot} "
            f"({x:.2f}, {y:.2f})",
            flush=True
        )

    maintenance_cart(
        m, assets,
        *layout["CART"][:2]
    )

    waste_collection(
        m, assets,
        *layout["WASTE"][:2]
    )

    drain_repair(
        m, assets,
        *layout["DRAIN"][:2]
    )

    service_vehicle(
        m, assets,
        *layout["SERVICE"][:2]
    )

    roadworks(m, assets)

    # Bicycle parking
    m.box(
        -19, 7, .026,
        5.0, 3.0, .025,
        "0.69 0.71 0.68 1"
    )

    for i, color in enumerate((
        "0.18 0.47 0.70 1",
        "0.82 0.31 0.20 1",
        "0.19 0.56 0.36 1"
    )):

        bicycle(
            m, -19,
            6.1+i*.85,
            color
        )

    # Campus extension
    campus_extension(m, assets)

    # =====================================================
    # DELIVERY ANIMATION PROPS
    # =====================================================

    models = [
        m.model("campus")
    ]

    for i in (1, 2):

        prop = Mesh()

        prop.box(
            0, 0, 0,
            .24, .21, .20,
            "0.66 0.40 0.19 1"
        )

        prop.box(
            0, 0, .103,
            .06, .21, .008,
            "0.88 0.77 0.54 1"
        )

        models.append(
            prop.model(
                f"parcel_{i}",
                f"{PICKUP_STATION[0]+(-.17 if i==1 else .17)} "
                f"{PICKUP_STATION[1]} "
                f"{PICKUP_STATION[2]} 0 0 0"
            )
        )

    # Cargo lid
    lid = Mesh()

    lid.box(
        0, 0, 0,
        .55, .46, .055,
        "0.08 0.17 0.32 1"
    )

    models.append(
        lid.model(
            "cargo_animation_lid",
            "0 0 -5 0 0 0"
        )
    )

    # Transfer tray
    tray = Mesh()

    tray.box(
        0, 0, 0,
        1.10, .31, .035,
        "0.68 0.73 0.75 1"
    )

    models.append(
        tray.model(
            "transfer_tray",
            "0 0 -5 0 0 0"
        )
    )

    # =====================================================
    # CAMERA
    # =====================================================

    view_mode, camera_pose = camera_config("top")

    print(
        f"[CAMPUS] Size: "
        f"{CAMPUS_WIDTH:g} x {CAMPUS_HEIGHT:g} m"
        f" | Camera: {view_mode} | {camera_pose}",
        flush=True
    )

    quiet_gui = """
    <gz-gui>
        <property key="resizable" type="bool">false</property>
        <property key="width" type="double">5</property>
        <property key="height" type="double">5</property>
        <property key="state" type="string">floating</property>
        <property key="showTitleBar" type="bool">false</property>
    </gz-gui>
    """

    # =====================================================
    # GAZEBO SDF WORLD
    # =====================================================

    sdf = f"""<?xml version="1.0"?>

<sdf version="1.10">

    <world name="{WORLD}">

        <physics name="physics" type="ignored">
            <max_step_size>0.004</max_step_size>
            <real_time_factor>1</real_time_factor>
        </physics>

        <plugin
            filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>

        <plugin
            filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>

        <plugin
            filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>

        <plugin
            filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">

            <render_engine>ogre2</render_engine>

        </plugin>

        <plugin
            filename="gz-sim-imu-system"
            name="gz::sim::systems::Imu"/>

        <plugin
            filename="gz-sim-navsat-system"
            name="gz::sim::systems::NavSat"/>

        <spherical_coordinates>

            <surface_model>EARTH_WGS84</surface_model>

            <latitude_deg>10.77</latitude_deg>
            <longitude_deg>106.69</longitude_deg>
            <elevation>0</elevation>
            <heading_deg>0</heading_deg>

        </spherical_coordinates>

        <scene>

            <ambient>0.75 0.77 0.75 1</ambient>

            <background>0.79 0.87 0.94 1</background>

            <shadows>true</shadows>

            <grid>false</grid>

            <origin_visual>false</origin_visual>

        </scene>

        <light name="sun" type="directional">

            <cast_shadows>true</cast_shadows>

            <pose>0 0 15 0 0 0</pose>

            <diffuse>0.95 0.95 0.90 1</diffuse>

            <specular>0.15 0.14 0.15 1</specular>

            <direction>-0.35 0.25 -1</direction>

        </light>

        <gui fullscreen="0">

            <plugin
                filename="MinimalScene"
                name="3D View">

                <gz-gui>

                    <property
                        type="string"
                        key="state">docked</property>

                    <property
                        type="bool"
                        key="showTitleBar">false</property>

                </gz-gui>

                <engine>ogre2</engine>

                <scene>scene</scene>

                <ambient_light>
                    0.75 0.77 0.75 1
                </ambient_light>

                <background_color>
                    0.79 0.87 0.94 1
                </background_color>

                <camera_pose>
                    {camera_pose}
                </camera_pose>

                <view_controller>orbit</view_controller>

                <horizontal_fov>90</horizontal_fov>

                <camera_clip>
                    <near>0.1</near>
                    <far>300</far>
                </camera_clip>

            </plugin>

            <plugin
                filename="GzSceneManager"
                name="Scene Manager">

                {quiet_gui}

            </plugin>

            <plugin
                filename="InteractiveViewControl"
                name="Interactive View Control">

                {quiet_gui}

            </plugin>

            <plugin
                filename="CameraTracking"
                name="Camera Tracking">

                {quiet_gui}

            </plugin>

            {camera_panel_plugins(quiet_gui)}

            <plugin
                filename="WorldControl"
                name="World Control">

                <play_pause>true</play_pause>

                <start_paused>false</start_paused>

            </plugin>

            <plugin
                filename="EntityTree"
                name="Entity Tree"/>

        </gui>

        {"".join(models)}

    </world>

</sdf>
"""

    filename = folder / "delivery_campus.sdf"

    filename.write_text(
        sdf,
        encoding="utf-8"
    )

    return str(filename)