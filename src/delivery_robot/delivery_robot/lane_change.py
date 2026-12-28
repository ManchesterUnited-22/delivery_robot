import math
import time
import threading
import subprocess


# ==============================================
# ĐIỀU KHIỂN XI NHAN GAZEBO
# ==============================================

class TurnSignals:

    def __init__(self):

        self.service = "/world/default/visual_config"

        self.lamps = {
            "signal_front_left": "LEFT",
            "signal_rear_left": "LEFT",
            "signal_front_right": "RIGHT",
            "signal_rear_right": "RIGHT"
        }

        self.last = {
            name: False for name in self.lamps
        }

        self.side = "OFF"
        self.phase_start = time.monotonic()
        self.on_since = None

        self.lock = threading.Lock()
        self.stop_event = threading.Event()

        self.worker = threading.Thread(
            target=self.run,
            daemon=True
        )

        self.worker.start()

    def set(self, side):

        with self.lock:

            if self.side != side:

                self.side = side
                self.phase_start = time.monotonic()
                self.on_since = None

    def ready(self, side):

        with self.lock:

            return (
                self.side == side
                and self.on_since is not None
                and time.monotonic() - self.on_since >= 1.2
            )

    def apply(self, name, on):

        if on:
            r, g, b = 1.0, 0.45, 0.0
        else:
            r, g, b = 0.18, 0.07, 0.01

        emissive = (
            "r: 1.0 g: 0.45 b: 0.0 a: 1.0"
            if on else
            "r: 0.0 g: 0.0 b: 0.0 a: 1.0"
        )

        request = (
            f'name: "{name}" '
            'parent_name: "chassis" '
            'material { '
            f'ambient {{ r: {r} g: {g} b: {b} a: 1 }} '
            f'diffuse {{ r: {r} g: {g} b: {b} a: 1 }} '
            f'emissive {{ {emissive} }} '
            '}'
        )

        try:

            result = subprocess.run(
                [
                    "gz", "service",
                    "-s", self.service,
                    "--reqtype", "gz.msgs.Visual",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", "600",
                    "--req", request
                ],
                capture_output=True,
                text=True,
                timeout=1.5
            )

            return (
                result.returncode == 0
                and "data: true" in result.stdout.lower()
            )

        except (
            OSError,
            subprocess.TimeoutExpired
        ):

            return False

    def run(self):

        while not self.stop_event.is_set():

            with self.lock:
                side = self.side
                start = self.phase_start

            # Nhấp nháy mỗi 0.5 giây
            blink = (
                int((time.monotonic() - start) / 0.5)
                % 2 == 0
            )

            ok = True

            for name, direction in self.lamps.items():

                on = (
                    side == direction
                    and blink
                )

                if self.last[name] != on:

                    if self.apply(name, on):
                        self.last[name] = on
                    else:
                        ok = False

            with self.lock:

                if self.side == side:

                    if not ok:

                        self.on_since = None

                    elif (
                        side != "OFF"
                        and blink
                        and self.on_since is None
                    ):

                        self.on_since = time.monotonic()

            self.stop_event.wait(0.1)

    def close(self):

        self.set("OFF")

        self.stop_event.set()
        self.worker.join(timeout=3.0)

        for name in self.lamps:

            if self.last[name]:
                self.apply(name, False)


# ==============================================
# THEO DÕI VẬT CẢN
# ==============================================

class LaneTraffic:

    def __init__(self):

        self.points = []
        self.tracks = []
        self.stamp = None
        self.frames = 0

    def update(self, points, stamp):

        groups = []

        # Gom các điểm LiDAR gần nhau thành cụm
        for p in points:

            if (
                not groups
                or math.dist(groups[-1][-1], p) > 0.45
            ):

                groups.append([p])

            else:

                groups[-1].append(p)

        if (
            len(groups) > 1
            and math.dist(
                groups[0][0],
                groups[-1][-1]
            ) <= 0.45
        ):

            groups[0] = groups[-1] + groups[0]
            groups.pop()

        centers = []

        for group in groups:

            x = sum(p[0] for p in group) / len(group)
            y = sum(p[1] for p in group) / len(group)

            radius = min(
                0.8,
                max(
                    0.20,
                    max(
                        math.dist((x, y), p)
                        for p in group
                    )
                )
            )

            centers.append((x, y, radius))

        dt = (
            stamp - self.stamp
            if self.stamp is not None
            else 0
        )

        if 0 < dt < 0.02:
            return

        old = (
            self.tracks
            if 0.02 <= dt <= 1.0
            else []
        )

        candidates = []

        # Liên kết vật cản giữa hai lần quét
        for i, (x, y, radius) in enumerate(centers):

            for j, track in enumerate(old):

                ox, oy, vx, vy, _, age = track

                distance = math.hypot(
                    x - ox - vx * dt,
                    y - oy - vy * dt
                )

                if distance <= 0.6 + 2 * dt:

                    candidates.append((
                        distance, i, j
                    ))

        matches = {}
        used = set()

        for _, i, j in sorted(candidates):

            if i not in matches and j not in used:

                matches[i] = j
                used.add(j)

        self.tracks = []

        for i, (x, y, radius) in enumerate(centers):

            if i in matches:

                ox, oy, vx, vy, _, age = old[
                    matches[i]
                ]

                # Vận tốc vật cản theo thời gian
                vx = 0.5 * vx + 0.5 * (x - ox) / dt
                vy = 0.5 * vy + 0.5 * (y - oy) / dt

                self.tracks.append((
                    x, y, vx, vy,
                    radius, age + 1
                ))

            else:

                self.tracks.append((
                    x, y, 0.0, 0.0,
                    radius, 1
                ))

        self.points = list(points)
        self.stamp = stamp

        self.frames = (
            self.frames + 1
            if 0.02 <= dt <= 1.0
            else 1
        )

    # ==========================================
    # KIỂM TRA LÀN DỰ ĐỊNH CHUYỂN
    # ==========================================

    def clear(self, robot_xy, target, direction):

        if self.frames < 3:

            return False, "Chua du du lieu Lidar"

        ux, uy = direction
        nx, ny = -uy, ux

        rx, ry = robot_xy

        def local(x, y):

            return (
                (x - rx) * ux + (y - ry) * uy,

                (x - target[0]) * nx
                + (y - target[1]) * ny
            )

        # Kiểm tra vật cản động
        for track in self.tracks:

            x, y, vx, vy, radius, age = track

            u, v = local(x, y)

            vu = vx * ux + vy * uy
            vv = vx * nx + vy * ny

            in_lane = abs(v) <= 0.8 + radius

            if (
                age < 3
                and in_lane
                and -7.0 <= u <= 8.0
            ):

                return False, "Chua xac dinh chuyen dong"

            # Xe ngược chiều đang tiến tới
            if (
                in_lane
                and 0 < u <= 8.0
                and vu < -0.15
            ):

                return False, "Co xe dang toi tu phia truoc"

            # Xe đang tới từ phía sau
            if (
                in_lane
                and -7.0 <= u < 0
                and vu > 0.15
            ):

                return False, "Co xe dang toi tu phia sau"

            if math.hypot(vx, vy) < 0.15:
                continue

            # Dự đoán chuyển động trong 6 giây
            for k in range(13):

                t = k * 0.5

                future_u = u + (vu - 0.50) * t
                future_v = v + vv * t

                if (
                    -1.5 - radius <= future_u <= 2.5 + radius
                    and abs(future_v) <= 0.8 + radius
                ):

                    return False, "Vat can sap cat qua lan dich"

        # Kiểm tra vật cản tĩnh trong làn đích
        for x, y in self.points:

            u, v = local(x, y)

            if (
                abs(v) <= 0.80
                and -1.0 <= u <= 5.0
            ):

                return False, "Lan dich dang co vat can"

        return True, "An toan"


# ==============================================
# BỘ ĐIỀU KHIỂN CHUYỂN LÀN
# ==============================================

class LaneChange:

    def __init__(self):
        self.reset()

    def reset(self, signal=None):

        self.state = "NORMAL"

        self.out_path = []
        self.back_path = []

        self.clear_since = None

        if signal:
            signal.set("OFF")

    def start(self, detour):

        q = detour[0]
        end = detour[-1]

        dx = end[0] - q[0]
        dy = end[1] - q[1]

        length = math.hypot(dx, dy)

        if length < 0.1:
            return False

        self.direction = (
            dx / length,
            dy / length
        )

        ux, uy = self.direction

        self.normal = (
            -uy, ux
        )

        nx, ny = self.normal

        lateral = [
            (p[0] - q[0]) * nx
            + (p[1] - q[1]) * ny
            for p in detour
        ]

        offset = max(lateral, key=abs)

        if abs(offset) < 0.5:
            return False

        plateau = [
            i for i, v in enumerate(lateral)
            if abs(v) >= abs(offset) * 0.98
        ]

        split = plateau[-1]

        # Đường chuyển sang làn bên cạnh
        self.out_path = detour[:split + 1]

        # Đường quay về làn cũ
        self.back_path = detour[split:]

        self.target_out = detour[plateau[0]]
        self.target_back = end

        self.out_side = (
            "LEFT" if offset > 0
            else "RIGHT"
        )

        self.back_side = (
            "RIGHT" if offset > 0
            else "LEFT"
        )

        self.clear_since = None
        self.state = "WAIT_OUT"

        return True

    def step(self, pose, traffic, signal, now):

        xy = pose[:2]

        if self.state == "NORMAL":

            return None, False, False, ""

        # ======================================
        # BẬT XI NHAN VÀ CHỜ LÀN AN TOÀN
        # ======================================

        if self.state in ("WAIT_OUT", "WAIT_BACK"):

            out = self.state == "WAIT_OUT"

            side = (
                self.out_side if out
                else self.back_side
            )

            target = (
                self.target_out if out
                else self.target_back
            )

            signal.set(side)

            clear, reason = traffic.clear(
                xy,
                target,
                self.direction
            )

            if not clear:

                self.clear_since = None

                return None, True, False, reason

            if self.clear_since is None:
                self.clear_since = now

            # Làn phải an toàn liên tục 1 giây
            # và xi nhan đã hoạt động ít nhất 1.2 giây
            if (
                now - self.clear_since < 1.0
                or not signal.ready(side)
            ):

                return (
                    None, True, False,
                    "Dang bat xi nhan va kiem tra lan"
                )

            self.clear_since = None

            self.state = (
                "OUT" if out else "BACK"
            )

        # ======================================
        # ĐANG CHUYỂN LÀN
        # ======================================

        if self.state in ("OUT", "BACK"):

            out = self.state == "OUT"

            side = (
                self.out_side if out
                else self.back_side
            )

            target = (
                self.target_out if out
                else self.target_back
            )

            signal.set(side)

            if not signal.ready(side):

                return (
                    None, True, False,
                    "Dang cho xi nhan"
                )

            clear, reason = traffic.clear(
                xy,
                target,
                self.direction
            )

            if not clear:

                return None, True, False, reason

            nx, ny = self.normal

            lat = abs(
                (xy[0] - target[0]) * nx
                + (xy[1] - target[1]) * ny
            )

            ux, uy = self.direction

            angle = math.atan2(uy, ux) - pose[2]

            angle = abs(
                math.atan2(
                    math.sin(angle),
                    math.cos(angle)
                )
            )

            if out and lat < 0.25 and angle < 0.30:

                self.state = "PASS"

                signal.set("OFF")

            elif (
                not out
                and math.dist(
                    xy, self.back_path[-1]
                ) < 0.40
            ):

                self.reset(signal)

                return (
                    None, False, True,
                    "Da tro ve lan ban dau"
                )

            return (
                self.out_path if out else self.back_path,
                False, False, ""
            )

        # ======================================
        # ĐÃ SANG LÀN, ĐANG VƯỢT VẬT CẢN
        # ======================================

        if self.state == "PASS":

            if math.dist(
                xy,
                self.out_path[-1]
            ) < 0.40:

                self.state = "WAIT_BACK"

                signal.set(self.back_side)

                self.clear_since = None

                return (
                    None, True, False,
                    "Chuan bi tro ve lan phai"
                )

            return self.out_path, False, False, ""

        return None, True, False, ""