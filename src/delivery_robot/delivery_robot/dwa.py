import math
from .grid_map import GridMap


class DWAPlanner:

    def __init__(self):

        self.max_speed = 0.75
        self.max_accel = 0.5
        self.max_steering = 0.5

        self.wheel_base = 0.70
        self.predict_time = 1.2
        self.dt = 0.1

        self.map = GridMap()

    @staticmethod
    def normalize_angle(angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )

    # ==========================================
    # DỰ ĐOÁN QUỸ ĐẠO ACKERMANN
    # ==========================================

    def trajectory(self, pose, speed, steering):

        x, y, yaw = pose

        omega = (
            speed / self.wheel_base
            * math.tan(steering)
        )

        for _ in range(round(
            self.predict_time / self.dt
        )):

            mid_yaw = yaw + omega * self.dt / 2

            x += speed * math.cos(mid_yaw) * self.dt
            y += speed * math.sin(mid_yaw) * self.dt

            yaw = self.normalize_angle(
                yaw + omega * self.dt
            )

            yield x, y, yaw

    # ==========================================
    # KHOẢNG CÁCH TỪ THÂN XE ĐẾN VẬT CẢN
    # ==========================================

    def clearance(self, pose, obstacles):

        x, y, yaw = pose

        c = math.cos(yaw)
        s = math.sin(yaw)

        best = 1.5

        for ox, oy in obstacles:

            dx = ox - x
            dy = oy - y

            if abs(dx) > 2 or abs(dy) > 2:
                continue

            # Tọa độ vật cản trong hệ tọa độ xe
            lx = c * dx + s * dy
            ly = -s * dx + c * dy

            # Khoảng cách đến khung xe
            ddx = max(
                -0.59 - lx,
                0.0,
                lx - 0.62
            )

            ddy = max(
                abs(ly) - 0.40,
                0.0
            )

            best = min(
                best,
                math.hypot(ddx, ddy)
            )

        return best

    # ==========================================
    # DWA LOCAL PLANNER
    # ==========================================

    def plan(
        self,
        robot_pose,
        current_speed,
        goal,
        obstacles=(),
        speed_limit=None
    ):

        x, y, yaw = robot_pose

        distance = math.hypot(
            goal[0] - x,
            goal[1] - y
        )

        if distance < 0.01:
            return 0.0, 0.0

        error = self.normalize_angle(
            math.atan2(
                goal[1] - y,
                goal[0] - x
            ) - yaw
        )

        desired = math.atan2(
            2 * self.wheel_base * math.sin(error),
            max(distance, 0.1)
        )

        desired = max(
            -self.max_steering,
            min(self.max_steering, desired)
        )

        max_v = min(
            self.max_speed,
            current_speed + self.max_accel * self.dt,
            max(0.10, distance * 0.8)
        )

        if speed_limit is not None:
            max_v = min(max_v, speed_limit)

        if max_v <= 0:
            return 0.0, 0.0

        # Chỉ xét các vật cản gần xe
        nearby = [
            p for p in obstacles
            if math.dist((x, y), p) <= 3.0
        ]

        best_cost = float("inf")
        best_speed = 0.0
        best_steering = 0.0

        speeds = [
            max_v,
            max_v * 0.75,
            max_v * 0.5,
            max_v * 0.25
        ]

        steerings = [
            i * 0.05
            for i in range(-10, 11)
        ] + [desired]

        for speed in speeds:

            for steering in steerings:

                points = list(
                    self.trajectory(
                        robot_pose,
                        speed,
                        steering
                    )
                )

                # Khoảng cách dự phòng phanh
                safe = (
                    0.13
                    + speed * speed / (2 * 0.75)
                )

                clear = 1.5
                valid = True

                for p in points:

                    # Không cho chạy ra khỏi đường
                    if not self.map.is_pose_on_road(*p):

                        valid = False
                        break

                    clear = min(
                        clear,
                        self.clearance(p, nearby)
                    )

                    # Loại bỏ quỹ đạo va chạm
                    if clear < safe:

                        valid = False
                        break

                if not valid:
                    continue

                ex, ey, eyaw = points[-1]

                dist = math.hypot(
                    goal[0] - ex,
                    goal[1] - ey
                )

                heading = abs(
                    self.normalize_angle(
                        math.atan2(
                            goal[1] - ey,
                            goal[0] - ex
                        ) - eyaw
                    )
                )

                # Hàm đánh giá quỹ đạo
                cost = (
                    dist
                    + 0.6 * heading
                    + 0.5 * abs(desired - steering)
                    - 0.15 * speed
                    + 0.12 / max(clear, 0.15)
                )

                if cost < best_cost:

                    best_cost = cost
                    best_speed = speed
                    best_steering = steering

        return best_speed, best_steering

    # ==========================================
    # TẠO ĐƯỜNG TẠM ĐỂ NÉ VẬT CẢN
    # ==========================================

    def make_detour(
        self,
        robot_pose,
        path,
        index,
        obstacles
    ):

        if len(path) < 2:
            return []

        xy = robot_pose[:2]
        best = None

        # Tìm đoạn đường gần xe
        for i in range(
            max(0, index - 1),
            min(index + 5, len(path) - 1)
        ):

            a = path[i]
            b = path[i + 1]

            dx = b[0] - a[0]
            dy = b[1] - a[1]

            length = math.hypot(dx, dy)

            if length < 1e-6:
                continue

            ux = dx / length
            uy = dy / length

            s = (
                (xy[0] - a[0]) * ux
                + (xy[1] - a[1]) * uy
            )

            s = max(0.0, min(length, s))

            q = (
                a[0] + s * ux,
                a[1] + s * uy
            )

            distance = math.dist(xy, q)

            if best is None or distance < best[0]:

                best = (
                    distance,
                    i,
                    q,
                    ux,
                    uy
                )

        if best is None:
            return []

        _, i, q, ux, uy = best

        # Vector hướng sang bên trái
        nx = -uy
        ny = ux

        # Không đổi làn khi đang rẽ gấp
        heading_error = abs(
            self.normalize_angle(
                math.atan2(uy, ux) - robot_pose[2]
            )
        )

        if heading_error > 0.50:
            return []

        # Tính chiều dài đoạn đường thẳng phía trước
        straight = math.dist(q, path[i + 1])

        for j in range(i + 1, len(path) - 1):

            a = path[j]
            b = path[j + 1]

            dx = b[0] - a[0]
            dy = b[1] - a[1]

            d = math.hypot(dx, dy)

            if d < 1e-6:
                continue

            if (dx * ux + dy * uy) / d < 0.99:
                break

            straight += d

        # Xác định vật cản nằm trên làn hiện tại
        blockers = []

        for ox, oy in obstacles:

            dx = ox - q[0]
            dy = oy - q[1]

            u = dx * ux + dy * uy
            v = dx * nx + dy * ny

            if (
                1.0 <= u <= 5.5
                and abs(v) <= 0.70
            ):

                blockers.append((u, v))

        if not blockers:
            return []

        first = min(u for u, v in blockers)

        # Quá gần thì không đánh lái tránh đột ngột
        if first < 3.2:
            return []

        last = max(
            u for u, v in blockers
            if u <= first + 1.5
        )
        blocking_points = []

        for ox, oy in obstacles:

            dx = ox - q[0]
            dy = oy - q[1]

            u = dx * ux + dy * uy
            v = dx * nx + dy * ny

            if (
                first - 0.4 <= u <= last + 1.5
                and abs(v) <= 1.1
            ):

                blocking_points.append((ox, oy))

        lead = first - 1.2
        pass_end = last + 2.7
        finish = pass_end + 3.8

        # Không đủ đường để vượt an toàn
        if finish > straight:
            return []

        def smooth(t):

            t = max(0.0, min(1.0, t))

            return (
                0.5 - 0.5 * math.cos(math.pi * t)
            )

        # Thử né trái và phải
        for offset in (1.7, -1.7, 2.0, -2.0):

            points = []
            valid = True

            steps = math.ceil(finish / 0.25)

            for k in range(steps + 1):

                s = finish * k / steps

                if s < lead:

                    lateral = offset * smooth(
                        s / lead
                    )

                elif s <= pass_end:

                    lateral = offset

                else:

                    lateral = offset * (
                        1 - smooth(
                            (s - pass_end)
                            / (finish - pass_end)
                        )
                    )

                points.append((
                    q[0] + s * ux + lateral * nx,
                    q[1] + s * uy + lateral * ny
                ))

            # Kiểm tra đường né vật cản
            for k, p in enumerate(points):

                p0 = points[max(0, k - 1)]

                p1 = points[
                    min(len(points) - 1, k + 1)
                ]

                yaw = math.atan2(
                    p1[1] - p0[1],
                    p1[0] - p0[0]
                )

                pose = (p[0], p[1], yaw)

                if not self.map.is_pose_on_road(*pose):

                    valid = False
                    break

                if self.clearance(pose, blocking_points) < 0.25:

                    valid = False
                    break

            if valid:
                return points

        return []